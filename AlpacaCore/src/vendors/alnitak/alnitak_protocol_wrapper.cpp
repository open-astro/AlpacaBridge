// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/util/serial_scan.h>
#include <alpacacore/vendor/alnitak/alnitak_protocol_wrapper.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <termios.h>

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::alnitak {

namespace {

constexpr const char* kLog = "Alnitak";
constexpr const char* kSerialOwner = "Alnitak flat panel";  // the serial registry's owner, for the probe and the link
constexpr std::size_t kReplyLen = 8;                        // '*', letter, two id digits, three characters, LF
constexpr std::size_t kMaxLine = 32;                        // room for boot noise before a reply
// The handshake asks again this often, so a board that restarted when the port opened is met soon after its boot.
constexpr std::chrono::milliseconds kPingTimeout{500};
// Nothing answers the resynchronising line on a healthy board, so it gets a shorter wait.
constexpr std::chrono::milliseconds kResyncTimeout{200};
constexpr std::chrono::milliseconds kProbeBound{2500};

// Optec's list: 10 is the XL and 15 the L. The ArduinoFlatBox sketch has those two names the other way round.
constexpr AlnitakModel kModels[] = {
    {10, "Alnitak Flat-Man XL", false, true}, {15, "Alnitak Flat-Man L", false, true},
    {19, "Alnitak Flat-Man", false, true},    {98, "Alnitak Dust Cover", true, false},
    {99, "Alnitak Flip-Flat", true, true},
};

void configure_line(struct termios& tty) {
    util::make_raw_8n1(tty, B9600);
    // DTR stays up on a close, so the next open has no edge that restarts the board where the USB bridge allows it.
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);
}

// open_link()'s second half; a by-value parameter, as in the SV242 wrapper (#2896).
util::SerialLink drop_rts(util::SerialLink link) {
    if (!link) return link;
    // Optec wants RTS negated; Linux raises it at the open. DTR stays up: a Leonardo sends nothing with both lines low.
    int lines = TIOCM_RTS;
    if (::ioctl(link.fd(), TIOCMBIC, &lines) != 0) {  // a pty has no modem lines
        ALPACA_LOG_DEBUG(kLog, "Could not drop RTS on " + link.path() + ": " + util::errno_string(errno));
    }
    return link;
}

util::SerialLink open_link(const std::string& port_path, util::SerialClaimKind kind, std::string* error) {
    return drop_rts(util::SerialLink::open(port_path, kind, kSerialOwner, configure_line, error));
}

// The unused places hold zeros, as INDI sends them, and not the letter O of Optec's list. The ArduinoFlatBox takes the
// second byte of a line as the command without checking the first, so a ">POOO" that lost its first bytes to the
// board's boot reads as Open and drives the cover. No byte of a cut request may be a cover command.
constexpr const char* kPing = ">P000";
// Six filler bytes before a ping. A board left with the end of a cut line (a CR within its first 5 bytes) reads that
// end when the next ping starts and keeps the end of the ping in turn, for ever, because every ping is 6 bytes long.
// This line is long enough to be used up whole, so the plain ping after it is read from its start.
constexpr const char* kResyncPing = "000000>P000";

struct Reply {
    int product_id = 0;
    std::string data;
};

// One request and its reply, which answers @p letter. Lines that answer something else (boot noise, a late reply) are
// skipped. nullopt when none came in time or the port is gone (link.lost()). @p written says whether the request went
// out.
std::optional<Reply> exchange_on(util::SerialLink& link, const std::string& request, char letter,
                                 std::chrono::milliseconds timeout, bool& written) {
    tcflush(link.fd(), TCIFLUSH);
    written = link.write_all(request + "\r");
    if (!written) return std::nullopt;
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "\n";
    spec.skip = "\r";  // not the default "\r\n": a skipped LF never ends the read
    spec.max_len = kMaxLine;
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    for (;;) {
        const auto line = util::read_until(link, spec, deadline);
        if (line.outcome != util::ReadOutcome::Terminator && line.outcome != util::ReadOutcome::Overflow) {
            return std::nullopt;
        }
        Reply reply;
        if (auto data = parse_alnitak_reply(line.bytes, letter, reply.product_id)) {
            reply.data = std::move(*data);
            return reply;
        }
    }
}

// Asks >P until a device answers or @p bound has passed: the board may still boot, or hold bytes that spoil a ping.
// Every second line resynchronises it.
std::optional<int> handshake(util::SerialLink& link, std::chrono::milliseconds bound) {
    const auto deadline = std::chrono::steady_clock::now() + bound;
    for (bool resync = false; std::chrono::steady_clock::now() < deadline; resync = !resync) {
        bool written = false;
        const auto reply =
            exchange_on(link, resync ? kResyncPing : kPing, 'P', resync ? kResyncTimeout : kPingTimeout, written);
        if (reply) return reply->product_id;
        if (link.lost()) return std::nullopt;
        if (!written) std::this_thread::sleep_for(kPingTimeout);  // a failed write returns at once; do not spin on it
    }
    return std::nullopt;
}

std::optional<int> probe_port(const std::string& port_path) {
    std::string error;
    util::SerialLink link = open_link(port_path, util::SerialClaimKind::Probe, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kLog, "Not probing " + port_path + ": " + error);
        return std::nullopt;
    }
    const auto product_id = handshake(link, kProbeBound);
    if (!product_id || find_alnitak_model(*product_id) == nullptr) return std::nullopt;
    return product_id;
}

bool is_digit(char c) { return c >= '0' && c <= '9'; }

}  // namespace

const AlnitakModel* find_alnitak_model(int product_id) {
    for (const auto& model : kModels) {
        if (model.product_id == product_id) return &model;
    }
    return nullptr;
}

std::optional<std::string> parse_alnitak_reply(const std::string& line, char letter, int& product_id) {
    if (line.size() < kReplyLen || line.back() != '\n') return std::nullopt;
    const std::string reply = line.substr(line.size() - kReplyLen);  // what precedes it is noise
    if (reply[0] != '*' || reply[1] != letter || !is_digit(reply[2]) || !is_digit(reply[3])) return std::nullopt;
    product_id = (reply[2] - '0') * 10 + (reply[3] - '0');
    return reply.substr(4, 3);
}

std::optional<int> parse_alnitak_number(const std::string& text) {
    int value = 0;
    for (const char c : text) {
        if (!is_digit(c)) return std::nullopt;
        value = value * 10 + (c - '0');
    }
    return value;
}

const std::vector<std::string>& alnitak_usb_tokens() {
    // Genuine boards only. A clone's CH340 and an Optec unit's bridge are shared with mounts and power boxes that an
    // open can restart, so those need their port named.
    static const std::vector<std::string> tokens{"2341", "2a03", "Arduino"};
    return tokens;
}

std::vector<AlnitakPortInfo> enumerate_alnitak_ports(const catalog::AttachedDeviceRoots& roots) {
    // The vendor ids match the descriptor only: a serial number in a by-id name can contain the same digits.
    static const std::vector<std::string> by_id{"Arduino"};
    const auto raw = [](const std::string&, const auto& descriptor) {
        return descriptor && util::usb_tty_descriptor_matches(*descriptor, alnitak_usb_tokens());
    };
    const auto warn = [](std::size_t count) {
        ALPACA_LOG_WARN(kLog, "Looking for an Alnitak flat panel on " + std::to_string(count) +
                                  " Arduino port(s); opening a port can restart the board behind it. Set the serial "
                                  "port to avoid the search");
    };
    std::vector<AlnitakPortInfo> results;
    for (auto& port : util::scan_serial_ports<int>(
             roots, {kSerialOwner, by_id, raw, "an Alnitak flat panel", probe_port, kLog}, warn)) {
        results.push_back({std::move(port.path), port.info.value_or(0)});
    }
    return results;
}

class AlnitakProtocolWrapper::Impl {
public:
    AlnitakIdentity connect(const AlnitakConnectionConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;
        config_ = config;
        // note_unplugged() finds a cable pulled while disconnected; it answers true only to the call that latches it.
        const bool held = link_.is_open() && util::canonical_serial_path(config_.serial_port) == link_.key() &&
                          !link_.lost() && !link_.note_unplugged();
        if (!held) {
            link_.close();
            std::string error;
            link_ = open_link(config_.serial_port, util::SerialClaimKind::Link, &error);
            if (!link_) throw AlpacaException(error, AlpacaError::NotConnected);
        }
        try {
            AlnitakIdentity identity = identify_locked();
            identity.opened_port = !held;
            connected_ = true;
            return identity;
        } catch (...) {
            connected_ = false;
            // Before the throw leaves: serial_endpoint_stale() would take this claim for another device's.
            link_.close();
            link_.clear_loss();  // a connect that failed leaves no lost link behind
            throw;
        }
    }

    bool disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;
        if (link_.lost() || link_.note_unplugged()) link_.close();
        link_.clear_loss();
        return link_.is_open();
    }

    void release_port() {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;
        link_.close();
    }

    bool link_alive() const noexcept { return !link_.lost(); }
    std::string link_fault() const { return link_.fault(); }

    AlnitakStatus get_status() {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::string state = exchange_locked(">S000", config_.reply_timeout_ms);
        const auto digits = parse_alnitak_number(state);
        if (!digits || state[0] > '1' || state[1] > '1' || state[2] > '3') throw_bad_reply(">S000");
        AlnitakStatus status;
        status.motor_running = state[0] == '1';
        status.light_on = state[1] == '1';
        status.cover = static_cast<AlnitakCover>(state[2] - '0');
        if (model_->has_light) {
            const auto level = parse_alnitak_number(exchange_locked(">J000", config_.reply_timeout_ms));
            if (!level) throw_bad_reply(">J000");
            status.brightness = *level;
        }
        return status;
    }

    void move_cover(bool open) {
        std::lock_guard<std::mutex> lock(mutex_);
        (void)exchange_locked(open ? ">O000" : ">C000", config_.reply_timeout_ms);
    }

    void set_light(bool on, int brightness) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!on) {
            (void)exchange_locked(">D000", config_.reply_timeout_ms);
            return;
        }
        char level[8];
        std::snprintf(level, sizeof(level), ">B%03d", brightness);
        if (parse_alnitak_number(exchange_locked(level, config_.reply_timeout_ms)) != brightness) {
            throw_bad_reply(level);
        }
        (void)exchange_locked(">L000", config_.reply_timeout_ms);
    }

private:
    AlnitakIdentity identify_locked() {
        const auto product_id = handshake(link_, std::chrono::milliseconds(config_.connect_bound_ms));
        if (!product_id) {
            throw AlpacaException("No Alnitak flat panel or dust cover answered on " + config_.serial_port +
                                      ". Check the port, the USB cable and the panel's power",
                                  AlpacaError::NotConnected);
        }
        model_ = find_alnitak_model(*product_id);
        if (model_ == nullptr) {
            throw AlpacaException("The device on " + config_.serial_port + " reports Alnitak product id " +
                                      std::to_string(*product_id) +
                                      ", which is not a known flat panel or dust cover (10, 15, 19, 98 or 99)",
                                  AlpacaError::NotConnected);
        }
        link_.clear_loss();  // a hangup the retries absorbed is not a loss (#2262)
        AlnitakIdentity identity;
        identity.model = model_;
        connected_ = true;  // for the exchange
        try {
            identity.firmware = exchange_locked(">V000", static_cast<int>(kPingTimeout.count()));
        } catch (const UnconfirmedCommand&) {
            ALPACA_LOG_DEBUG(kLog, "No answer to the firmware query on " + config_.serial_port);
        }
        return identity;
    }

    [[noreturn]] static void throw_bad_reply(const std::string& request) {
        throw AlpacaException("The Alnitak device sent an unexpected reply to " + request,
                              AlpacaError::DriverException);
    }

    // One command and the three characters of its reply.
    std::string exchange_locked(const std::string& request, int timeout_ms) {
        // The port stays open across a Disconnect, so the session flag and not the fd refuses a late command.
        if (!connected_) throw AlpacaException("Alnitak device not connected", AlpacaError::NotConnected);
        bool written = false;
        auto reply = exchange_on(link_, request, request[1], std::chrono::milliseconds(timeout_ms), written);
        if (reply) return std::move(reply->data);
        if (link_.lost()) {
            const std::string reason = link_.fault();
            ALPACA_LOG_ERROR(kLog, "Link lost on " + config_.serial_port + ": " + reason + " (port released)");
            connected_ = false;
            link_.close();  // keeps the verdict; a held fd would keep the kernel from reusing the port's name
            throw AlpacaException(reason, AlpacaError::NotConnected);
        }
        if (!written) {
            throw AlpacaException("Could not send " + request + " to the Alnitak device", AlpacaError::DriverException);
        }
        throw UnconfirmedCommand("The Alnitak device did not answer " + request);
    }

    mutable std::mutex mutex_;  // the per-link I/O lock: one exchange at a time
    AlnitakConnectionConfig config_;
    const AlnitakModel* model_ = nullptr;
    bool connected_ = false;
    util::SerialLink link_;
};

AlnitakProtocolWrapper::AlnitakProtocolWrapper() : impl_(std::make_unique<Impl>()) {}
AlnitakProtocolWrapper::~AlnitakProtocolWrapper() = default;

AlnitakIdentity AlnitakProtocolWrapper::connect(const AlnitakConnectionConfig& config) {
    return impl_->connect(config);
}
bool AlnitakProtocolWrapper::disconnect() { return impl_->disconnect(); }
void AlnitakProtocolWrapper::release_port() { impl_->release_port(); }
bool AlnitakProtocolWrapper::link_alive() const noexcept { return impl_->link_alive(); }
std::string AlnitakProtocolWrapper::link_fault() const { return impl_->link_fault(); }
AlnitakStatus AlnitakProtocolWrapper::get_status() { return impl_->get_status(); }
void AlnitakProtocolWrapper::move_cover(bool open) { impl_->move_cover(open); }
void AlnitakProtocolWrapper::set_light(bool on, int brightness) { impl_->set_light(on, brightness); }

}  // namespace alpacacore::vendor::alnitak
