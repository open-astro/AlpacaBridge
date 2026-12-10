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

// Protocol reference: INDI 3rd-party indi-qhy/qhy_focuser.cpp (QHY's own
// contribution) and INDIGO indigo_focuser_qhy.c, cross-checked against a
// Q-Focuser (firmware 20231207, board 208) on 2026-09-13.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/qhy/qhy_qfocuser_protocol_wrapper.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace alpacacore::vendor::qhy {

namespace {

constexpr const char* kLogTag = "QHY";
// Operator-facing owner name for the serial-port registry (#1202), shared by
// the probe and the connected link so the auto-detect scan can tell a
// connected Q-Focuser from another vendor's device.
constexpr const char* kSerialOwner = "QHY Q-Focuser";
constexpr int kMaxReplyLen = 256;  // INDI's USB_CDC_RX_LEN is 128; the longest seen reply is ~80 bytes
constexpr int kHandshakeRetries = 3;
constexpr int kHandshakeTimeoutMs = 3000;  // full runtime budget for the first exchange on a fresh open
// The GD32 CDC-ACM firmware transmits a reply only on a USB OUT packet
// boundary, and computes a command's reply AFTER transmitting on that
// command's own OUT, so the reply to command N does not reach the host until
// the NEXT OUT is written -- a naive "write, read" is always exactly one
// reply behind. (It looked fine on the dev VM only because VMware's USB proxy
// coalesced the traffic; a Raspberry Pi's native xHCI shows the real one-
// behind behaviour.) transact_locked handles this by writing the command,
// tcdrain-ing it out as its own packet, then writing a newline "kick" -- the
// firmware parser waits for '{' and ignores the newline, but its OUT packet
// clocks out the pending reply -- and reading until the idx we asked for
// appears, skipping the previous command's reply that the kick shakes loose
// first. A newline never computes a new reply, so it only re-transmits the
// last one; alignment is therefore done per command and never by draining in
// a loop (which would re-read the same reply forever). When a command's idx
// repeats the last reply's, the first matching reply is that stale one and
// the read goes on for the kicked fresh one (#2042, kFreshReplyWaitMs).
constexpr int kKickSliceMs = 200;  // fallback read window before sending another kick
// #2042: when a command's idx repeats the last reply's, the first matching reply is that previous reply
// (re-transmitted on this command's own OUT) and the kick's fresh one follows within about a millisecond on
// the Pi. transact_locked() reads on for it this long and returns it; a link that is not one behind (the pty
// fake, VMware's USB proxy) answers once and pays this wait per repeated exchange.
constexpr int kFreshReplyWaitMs = 50;
// Floor on the gap between fallback kicks. read_json_object() returns early
// (not just at the slice deadline) on a poll() error or an overlong reply
// with no closing brace; without a floor those paths re-kick in a tight loop
// until the transaction deadline (issue #527).
constexpr int kEmptyReplyPauseMs = 50;
// #3244: after every telemetry request (cmd_id 4) the firmware goes quiet for about 0.4-0.6 s and then sends a
// second, corrupt idx-4 frame. A command written in that window is read with it, but its reply waits for another
// OUT: the kick went out while the firmware was busy. So once the read skips a reply (that frame, or any reply
// with another idx), the next kick goes after this short wait, not after a full kKickSliceMs. A fresh reply comes
// within about a millisecond of its kick, so a normal one-behind exchange never waits this long.
constexpr int kSkippedReplyKickMs = 50;
// #3244: how often a state-poll read waiting on the wire checks whether a client command (Move, Halt, a setting)
// is waiting for the port. It gives way within this bound instead of holding the port for its whole exchange.
constexpr int kGiveWayCheckMs = 10;
constexpr int kProbeTimeoutMs = 1500;
// Bound on the drain before the kick (#2030): a unit whose CDC endpoint has stopped taking data
// never empties the TX queue, and a bare tcdrain() parked the connect forever with the port held.
// A command is one USB packet, so a healthy unit drains in well under a millisecond.
constexpr int kDrainTimeoutMs = 500;
// o_t at or below this is the firmware's no-probe sentinel (#2032). With the probe socket empty the
// reading floats: the rig saw -86957 to -111311 on 2026-12-05, so a -100 C floor let
// -98024 through as a reading (ConformU: "Temperature < -50.0"). No observing site reads -60 C.
constexpr std::int32_t kNoProbeFloorMilliC = -60000;

// Command ids (INDI create_cmd()).
constexpr int kCmdVersion = 1;
constexpr int kCmdAbort = 3;
constexpr int kCmdTelemetry = 4;
constexpr int kCmdPosition = 5;
constexpr int kCmdAbsoluteMove = 6;
constexpr int kCmdReverse = 7;
constexpr int kCmdHoldForce = 12;
constexpr int kCmdSpeed = 13;
constexpr int kCmdHoldCurrent = 16;
// {"cmd_id":19,"pdn_d":N} (power-down mode) exists in INDI but is not
// answered by every firmware; deliberately not used here.
// {"idx":-1} is an unsolicited reboot notice; replies carrying it are skipped.

// Edits its own copy in place: a local built and returned here left a closing line that only its exception
// cleanup runs (#2887).
std::string printable(std::string raw) {
    for (char& ch : raw) {
        if (!std::isprint(static_cast<unsigned char>(ch))) ch = '.';
    }
    return raw;
}

bool parse_int(const std::map<std::string, std::string>& fields, const char* key, std::int32_t& out) {
    auto it = fields.find(key);
    if (it == fields.end() || it->second.empty()) return false;
    char* end = nullptr;
    const long value = std::strtol(it->second.c_str(), &end, 10);
    if (end == it->second.c_str() || *end != '\0') return false;
    out = static_cast<std::int32_t>(value);
    return true;
}

bool parse_device_info(const std::map<std::string, std::string>& fields, QFocuserDeviceInfo& out) {
    std::int32_t idx = 0;
    if (!parse_int(fields, "idx", idx) || idx != kCmdVersion) return false;
    std::int32_t version = 0;
    if (!parse_int(fields, "version", version)) return false;  // INDI: missing "version" = not a Q-Focuser
    auto id = fields.find("id");
    if (id == fields.end()) return false;
    out.id = printable(id->second);
    out.firmware = version;
    std::int32_t bv = 0;
    out.board_version = parse_int(fields, "bv", bv) ? bv : 0;
    return true;
}

// 9600 8N1 raw. The fd stays non-blocking (SerialLink): with O_NONBLOCK set,
// the real GD32 CDC-ACM port answers the first write() with EAGAIN while its
// USB bulk endpoint is still idle (seen on hardware 2026-09-13), which a bare
// write_all() reported as a hard error. util::tty_write_all() waits that
// EAGAIN out on poll(POLLOUT) instead, and util::tty_read() bounds every read
// with poll(), so a retune to VMIN=1 by another program cannot park one
// (#1202). A pty fake never returns that EAGAIN, so the unit tests cannot
// catch a regression of the write side.
void configure_tty(struct termios& tty) { util::make_raw_8n1(tty, B9600); }

// Reads one {...} object within timeout_ms. Anything before the opening brace
// (a stale partial reply, a reboot-notice fragment) is discarded. Sets
// link_dead = true (and returns
// empty at once) when the port has gone away -- a hangup, EOF, or a hard
// errno that util::is_serial_loss_errno() counts (EIO/ENXIO/ENODEV/EBADF) -- so
// the caller can fail the transaction immediately instead of re-kicking at 100%
// CPU until the deadline (a bare "return {}" on those looks like an ordinary
// silent slice). An ordinary empty/timeout leaves link_dead false. With
// @p commands_waiting set (a state-poll read, #3244) it also returns empty, within
// kGiveWayCheckMs, once a client command is waiting for the port; the caller tells
// that apart by reading the counter.
// `read_byte` has util::tty_read()'s contract for one byte: the connected path
// passes util::SerialLink::read(), which also latches the link's verdict (#2262).
template <typename ReadByte>
std::string read_json_object(ReadByte read_byte, int timeout_ms, bool& link_dead,
                             const std::atomic<int>* commands_waiting = nullptr) {
    link_dead = false;
    std::string buf;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        // A give-way mid-frame drops the bytes read so far on purpose: the command's own read skips the rest as
        // leading garbage (no '{') and its tcflush clears what is left. Returning the partial buffer would hand
        // the caller a frame that does not parse.
        if (commands_waiting != nullptr && commands_waiting->load() > 0) return {};
        auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
        if (commands_waiting != nullptr) remaining = std::min<long long>(remaining, kGiveWayCheckMs);
        char ch = 0;
        // tty_read reports a hangup (EOF, POLLHUP with nothing to read) as
        // -1/EIO and a closed fd (POLLNVAL) as -1/EBADF, never as a quiet 0.
        const ssize_t n = read_byte(&ch, static_cast<int>(remaining > 0 ? remaining : 0));
        if (n == 0) continue;  // nothing within the window; the deadline check ends the loop
        if (n < 0) {
            link_dead = util::is_serial_loss_errno(errno);
            return {};
        }
        if (buf.empty()) {
            if (ch != '{') continue;  // skip leading garbage
        }
        buf += ch;
        if (ch == '}') return buf;
        if (buf.size() >= static_cast<std::size_t>(kMaxReplyLen)) return {};
    }
    return {};
}

}  // namespace

std::map<std::string, std::string> parse_qfocuser_reply(std::string_view text) {
    std::map<std::string, std::string> fields;
    std::size_t i = 0;
    auto skip_ws = [&] {
        while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i]))) ++i;
    };
    auto read_string = [&](std::string& out) -> bool {
        if (i >= text.size() || text[i] != '"') return false;
        ++i;
        while (i < text.size() && text[i] != '"') {
            if (text[i] == '\\') {
                // Escapes only occur in the opaque MCU id; collapse each to
                // a placeholder rather than decoding \uXXXX into raw bytes.
                ++i;
                if (i < text.size() && text[i] == 'u') i += 4;
                out += '.';
            } else {
                out += text[i];
            }
            ++i;
        }
        if (i >= text.size()) return false;
        ++i;  // closing quote
        return true;
    };

    skip_ws();
    if (i >= text.size() || text[i] != '{') return {};
    ++i;
    skip_ws();
    if (i < text.size() && text[i] == '}') return fields;  // empty object
    while (i < text.size()) {
        skip_ws();
        std::string key;
        if (!read_string(key)) return {};
        skip_ws();
        if (i >= text.size() || text[i] != ':') return {};
        ++i;
        skip_ws();
        std::string value;
        if (i < text.size() && text[i] == '"') {
            if (!read_string(value)) return {};
        } else {
            while (i < text.size() && text[i] != ',' && text[i] != '}' &&
                   !std::isspace(static_cast<unsigned char>(text[i]))) {
                value += text[i++];
            }
            if (value.empty()) return {};
        }
        fields[key] = value;
        skip_ws();
        if (i >= text.size()) return {};
        if (text[i] == ',') {
            ++i;
            continue;
        }
        if (text[i] == '}') return fields;
        return {};
    }
    return {};
}

// Probe a serial port with the version handshake. Returns true (and fills
// `info`) only if a reply with idx 1 and a "version" field comes back. The
// probe claim (#1202) is held for exactly the probe: a port a connected
// device holds is refused before it is opened (DEBUG log, "not found").
// Public so a hardware-free test can run it on a pty (#2040).
bool probe_qfocuser_port(const std::string& port_path, QFocuserDeviceInfo& info) {
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_tty, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kLogTag, "Not probing " + port_path + " for Q-Focuser: " + error);
        return false;
    }
    const int fd = link.fd();

    for (int attempt = 0; attempt < 2; ++attempt) {
        // The GD32 CDC-ACM bridge needs no DTR settle, but give the first
        // open a moment before the port is flushed and written.
        std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 500));
        tcflush(fd, TCIOFLUSH);
        const std::string cmd = "{\"cmd_id\":1}";
        if (!util::tty_write_all(fd, cmd.c_str(), cmd.size())) continue;
        // Same one-behind handling as transact_locked(): drain the command out
        // as its own packet and kick so the reply is clocked out on this
        // attempt rather than only on the next one. Without it the probe burns
        // the full kProbeTimeoutMs on attempt 0 on real hardware (~2 s per
        // candidate port); the kick brings it back to the handshake latency.
        if (!util::tty_drain_bounded(fd, kDrainTimeoutMs)) {
            // Not taking data: not this device, or a stalled Q-Focuser (#2030); the next attempt tries again.
            ALPACA_LOG_DEBUG(kLogTag, "Q-Focuser probe: the port is not taking data (USB endpoint stalled); skipped");
            continue;
        }
        static const char kick = '\n';
        (void)util::tty_write_all(fd, &kick, sizeof(kick));
        bool link_dead = false;
        const std::string reply = read_json_object([fd](char* c, int ms) { return util::tty_read(fd, c, 1, ms); },
                                                   kProbeTimeoutMs, link_dead);
        if (link_dead) break;  // node vanished mid-probe; not our device
        if (reply.empty()) continue;
        QFocuserDeviceInfo parsed;
        if (parse_device_info(parse_qfocuser_reply(reply), parsed)) {
            info = parsed;
            return true;
        }
    }
    return false;
}

namespace {
// The raw /dev/ttyACMn fallback has no by-id symlink name to filter on;
// restrict it to the GigaDevice GD32 CDC-ACM interface the Q-Focuser ships
// with so the scan never opens an unrelated ACM device (a mount hand
// controller, a GPS puck) just to send it JSON.
bool raw_port_looks_like_qfocuser_candidate(const std::string& port_path, const std::filesystem::path& tty_class) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path, tty_class);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, qfocuser_usb_tokens());
}
}  // namespace

std::vector<QFocuserPortInfo> enumerate_qfocuser_ports(const catalog::AttachedDeviceRoots& roots) {
    std::vector<QFocuserPortInfo> results;

    std::set<std::string> probed;

    struct Candidate {
        std::string path;
        std::string name;
        bool sibling = false;  // held by a connected Q-Focuser: listed, never probed
    };
    std::vector<Candidate> candidates;

    // #1202: a port another vendor's connected device holds is never opened.
    // A port a connected Q-Focuser holds is not probed either but keeps its
    // place in the scan order, so the auto-detect index of every other
    // focuser stays stable; a driver that picks it is refused by its link
    // claim, which names the holder.
    auto add_candidate = [&candidates](const std::string& resolved, const std::string& name) {
        switch (util::serial_candidate_use(resolved, kSerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG(kLogTag, "Skipping " + resolved + ": held by another connected device");
                return;
            case util::SerialCandidateUse::HeldBySibling:
                candidates.push_back({resolved, name, true});
                return;
            case util::SerialCandidateUse::Free:
                candidates.push_back({resolved, name, false});
                return;
        }
    };

    if (alpacacore::util::path_exists(roots.serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(roots.serial_by_id)) {
            const std::string& name = sym.name;
            // udev name seen on hardware: usb-GigaDevice_GD32-CDC_ACM_<serial>-if00
            const bool is_candidate = (name.find("GigaDevice") != std::string::npos) ||
                                      (name.find("GD32") != std::string::npos) ||
                                      (name.find("28e9") != std::string::npos);
            if (!is_candidate) continue;

            std::error_code canon_ec;
            std::string resolved = std::filesystem::canonical(sym.path, canon_ec).string();
            if (canon_ec) continue;
            probed.insert(resolved);
            add_candidate(resolved, name);
        }
    }

    // Raw /dev/ttyACM* pass, run unconditionally (not only when by-id is
    // empty): two identical GigaDevice adapters collide on their by-id name
    // and only one gets a symlink, so the other is visible only here. It is
    // filtered by USB descriptor and deduped against the by-id pass above.
    for (int i = 0; i < 10; ++i) {
        const std::filesystem::path port = roots.dev / ("ttyACM" + std::to_string(i));
        if (!alpacacore::util::path_exists(port)) continue;
        std::error_code canon_ec;
        std::string resolved = std::filesystem::canonical(port, canon_ec).string();
        if (canon_ec) continue;
        if (probed.count(resolved) != 0) continue;
        if (!raw_port_looks_like_qfocuser_candidate(resolved, roots.tty_class)) continue;
        probed.insert(resolved);
        add_candidate(resolved, "");
    }

    // Probe candidates concurrently so a silent port costs one timeout, not
    // one per adapter (issue #218 lesson).
    std::vector<QFocuserDeviceInfo> infos(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) continue;
        ALPACA_LOG_INFO(kLogTag,
                        "Probing " + c.path + (c.name.empty() ? "" : " (" + c.name + ")") + " for Q-Focuser...");
        workers.emplace_back([&, i] { found[i] = probe_qfocuser_port(candidates[i].path, infos[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_DEBUG(kLogTag, "Not probing " + c.path + ": a connected Q-Focuser holds it");
            results.push_back({c.path, c.name, QFocuserDeviceInfo{}});
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO(kLogTag, "Found Q-Focuser on " + c.path + " (firmware " + std::to_string(infos[i].firmware) +
                                     ", board " + std::to_string(infos[i].board_version) + ")");
        results.push_back({c.path, c.name, infos[i]});
    }

    return results;
}

class QFocuserProtocolWrapper::Impl {
public:
    Impl() = default;
    ~Impl() { disconnect(); }

    QFocuserDeviceInfo connect(const QFocuserConnectionConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (connected_) {
            throw AlpacaException("Q-Focuser already connected", AlpacaError::InvalidOperation);
        }
        config_ = config;
        last_reply_idx_ = -2;
        open_port_locked();  // a newly opened link: its loss verdict starts clear

        QFocuserDeviceInfo info;
        bool success = false;
        std::string last_error;  // the last attempt's reason, carried into the refusal the client reads
        in_connect_ = true;
        for (int attempt = 0; attempt < kHandshakeRetries && !success; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 500));
            // Each attempt judges the link afresh: the one-off hangup an earlier attempt met must not fail this one.
            link_.clear_loss();
            try {
                // INDI retries once when the first reply is not idx 1: the
                // firmware can answer a fresh open with a stale or reboot
                // ({"idx":-1}) message before it services the command.
                auto fields = transact_locked("{\"cmd_id\":1}", kCmdVersion, kHandshakeTimeoutMs);
                success = parse_device_info(fields, info);
                if (!success) last_error = "the reply carried no version";
            } catch (const std::exception& e) {
                last_error = e.what();
                ALPACA_LOG_WARN(kLogTag,
                                "Q-Focuser handshake attempt " + std::to_string(attempt + 1) + " failed: " + e.what());
            }
        }
        in_connect_ = false;
        // The handshake retries absorb a half-enumerated node's one-off hangup at open (see fail_link_locked()), so
        // a loss seen inside it is not a loss of this connection, and a connect that failed keeps none either.
        link_.clear_loss();
        if (!success) {
            close_port_locked();
            throw AlpacaException("Q-Focuser handshake failed after " + std::to_string(kHandshakeRetries) +
                                      " attempts on " + config_.serial_port + ": " + last_error,
                                  AlpacaError::NotConnected);
        }

        connected_ = true;
        ALPACA_LOG_INFO(kLogTag, "Q-Focuser connected on " + config_.serial_port + " (firmware " +
                                     std::to_string(info.firmware) + ", board " + std::to_string(info.board_version) +
                                     ", id " + info.id + ")");
        return info;
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;  // state first, then the close (#1202)
        close_port_locked();
        link_.clear_loss();  // decision 0009 rule 5: a Disconnect clears the verdict
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_;
    }

    // Lock-free on purpose: the driver's get_connected() is a FAST-timing
    // property and must not queue behind an in-flight transaction. The latch is
    // the util::SerialLink verdict (#2262), kept across the port release.
    bool link_alive() const noexcept { return !link_.lost(); }

    std::int32_t get_position() {
        auto fields = poll_exchange("{\"cmd_id\":5}", kCmdPosition, config_.serial_timeout_ms);
        std::int32_t pos = 0;
        if (!parse_int(fields, "pos", pos)) {
            throw AlpacaException("Q-Focuser position reply missing \"pos\"", AlpacaError::DriverException);
        }
        return pos;
    }

    QFocuserTelemetry get_telemetry(int timeout_ms) {
        auto fields = poll_exchange("{\"cmd_id\":4}", kCmdTelemetry, timeout_ms);
        std::int32_t o_t = 0, c_t = 0, c_r = 0;
        if (!parse_int(fields, "o_t", o_t) || !parse_int(fields, "c_t", c_t) || !parse_int(fields, "c_r", c_r)) {
            throw AlpacaException("Q-Focuser telemetry reply missing o_t/c_t/c_r", AlpacaError::DriverException);
        }
        QFocuserTelemetry t;
        t.external_temperature_c = o_t / 1000.0;
        t.chip_temperature_c = c_t / 1000.0;
        t.voltage_v = c_r / 10.0;
        t.external_probe_present = o_t > kNoProbeFloorMilliC;
        return t;
    }

    void move_to(std::int32_t position) {
        const CommandTurn turn(*this);  // ahead of the poll's reads (#3244); before the lock
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        transact_locked("{\"cmd_id\":6,\"tar\":" + std::to_string(position) + "}", kCmdAbsoluteMove,
                        config_.serial_timeout_ms);
    }

    void halt() {
        const CommandTurn turn(*this);  // ahead of the poll's reads (#3244); before the lock
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        // INDIGO accepts idx 3 or idx 5 here: some firmware answers the
        // abort with a position report.
        transact_locked("{\"cmd_id\":3}", kCmdAbort, config_.serial_timeout_ms, kCmdPosition);
    }

    void set_reverse(bool reversed) {
        const CommandTurn turn(*this);  // ahead of the poll's reads (#3244); before the lock
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        transact_locked(std::string("{\"cmd_id\":7,\"rev\":") + (reversed ? "1" : "0") + "}", kCmdReverse,
                        config_.serial_timeout_ms);
    }

    void set_speed(int speed) {
        const CommandTurn turn(*this);  // ahead of the poll's reads (#3244); before the lock
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        transact_locked("{\"cmd_id\":13,\"speed\":" + std::to_string(speed) + "}", kCmdSpeed,
                        config_.serial_timeout_ms);
    }

    void set_hold_force(bool enabled) {
        const CommandTurn turn(*this);  // ahead of the poll's reads (#3244); before the lock
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        transact_locked(std::string("{\"cmd_id\":12,\"force\":") + (enabled ? "1" : "0") + "}", kCmdHoldForce,
                        config_.serial_timeout_ms);
    }

    void set_hold_current(int ihold, int irun) {
        const CommandTurn turn(*this);  // ahead of the poll's reads (#3244); before the lock
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        transact_locked("{\"cmd_id\":16,\"ihold\":" + std::to_string(ihold) + ",\"irun\":" + std::to_string(irun) + "}",
                        kCmdHoldCurrent, config_.serial_timeout_ms);
    }

private:
    // A client command goes ahead of the state poll's reads (#3244). It counts itself waiting from before it
    // queues for mutex_ until after it has released it: a poll read waits for the count to reach zero before it
    // writes, and one already on the wire gives way within kGiveWayCheckMs. Construct it before the lock_guard, so
    // it is destroyed after the lock is released; the decrement takes mutex_ so a read about to wait cannot miss
    // the notify.
    class CommandTurn {
    public:
        explicit CommandTurn(Impl& impl) : impl_(impl) { impl_.commands_waiting_.fetch_add(1); }
        ~CommandTurn() {
            {
                std::lock_guard<std::mutex> lock(impl_.mutex_);
                impl_.commands_waiting_.fetch_sub(1);
            }
            impl_.give_way_cv_.notify_all();
        }
        CommandTurn(const CommandTurn&) = delete;
        CommandTurn& operator=(const CommandTurn&) = delete;

    private:
        Impl& impl_;
    };

    // A state-poll read (position, telemetry): it waits while a client command is waiting for the port, and an
    // exchange a command cuts short is asked again once the command is done (#3244). On the rig a Halt queued
    // behind the poll's position and telemetry exchanges, each of them slowed by the firmware's corrupt duplicate
    // telemetry frame, and took 1.24 s against ConformU's 1 s target. Each attempt has the full timeout_ms.
    std::map<std::string, std::string> poll_exchange(const std::string& cmd, int expected_idx, int timeout_ms) {
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            give_way_cv_.wait(lock, [this] { return commands_waiting_.load() == 0; });
            ensure_connected_locked();  // a command that met a lost link released the port meanwhile
            auto fields = exchange_locked(cmd, expected_idx, timeout_ms, -2, true);
            if (!fields.empty()) return fields;
        }
    }

    void ensure_connected_locked() const {
        if (!connected_) {
            throw AlpacaException("Q-Focuser not connected", AlpacaError::NotConnected);
        }
    }

    // Claim, open, lock and configure the port (#1202). A port another
    // connected device holds is refused before it is opened, and the reason
    // (naming the holder) is the connect refusal the client sees.
    void open_port_locked() {
        std::string error;
        link_ = util::SerialLink::open(config_.serial_port, util::SerialClaimKind::Link, kSerialOwner, configure_tty,
                                       &error);
        if (!link_) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        serial_fd_ = link_.fd();
        tcflush(serial_fd_, TCIOFLUSH);
    }

    // The alias first, then the link (TIOCNXCL, close, registry claim).
    void close_port_locked() {
        serial_fd_ = -1;
        link_.close();
    }

    // Send one command and return the parsed reply whose "idx" is
    // `expected_idx` (or `alt_idx`). Replies with any other idx (a stale
    // answer the kick shook loose first, or a {"idx":-1} reboot notice) are
    // skipped until the deadline.
    // The port is gone (unplug / re-enumeration): the #445 shape. A removed
    // node never comes back on this fd, and holding it keeps the kernel from
    // reusing the name when the focuser is replugged, so release it now and
    // fail the call with NotConnected. The link has already latched its
    // verdict (util::SerialLink::lost(), #2262), a lock-free flag the driver's
    // Connected getter reads, since this is a request/response wrapper with no
    // background reader to keep link health current; the release keeps it, and
    // only a new connect() or a disconnect() clears it. While connect() itself is still inside
    // its handshake loop the port is NOT released: a half-enumerated CDC-ACM
    // node can POLLHUP once at open time, and the retry loop exists to absorb
    // exactly that; connect() clears the verdict after the loop and closes the
    // port itself if every attempt fails. Caller holds mutex_. Always throws.
    [[noreturn]] void fail_link_locked() {
        if (!in_connect_) {
            ALPACA_LOG_ERROR(kLogTag, "Q-Focuser link lost on " + config_.serial_port + " (port released)");
            connected_ = false;
            close_port_locked();
        }
        throw AlpacaException("Q-Focuser link lost on " + config_.serial_port, AlpacaError::NotConnected);
    }

    std::map<std::string, std::string> transact_locked(const std::string& cmd, int expected_idx, int timeout_ms,
                                                       int alt_idx = -2) {
        return exchange_locked(cmd, expected_idx, timeout_ms, alt_idx, false);
    }

    // transact_locked(), and with @p give_way (a state-poll read, #3244) an empty map when a client command is
    // waiting for the port: before the write, or within kGiveWayCheckMs while the read waits for its reply. A reply
    // is never empty (it holds at least "idx"), so the caller tells a give-way apart by that.
    std::map<std::string, std::string> exchange_locked(const std::string& cmd, int expected_idx, int timeout_ms,
                                                       int alt_idx, bool give_way) {
        if (give_way && commands_waiting_.load() > 0) return {};
        // The port is open here: connect() opens it first, and every other caller checks connected_, which a
        // link-loss release clears with the close (fail_link_locked()).
        ALPACA_LOG_TRACE(kLogTag, "Q-Focuser command: " + cmd);
        tcflush(serial_fd_, TCIOFLUSH);
        if (!link_.write_all(cmd)) {
            const int err = errno;
            // A write is as good a witness of a removed node as a read
            // (driver-lifecycle.instructions.md #445; the link's verdict, util::is_serial_loss_errno()).
            if (link_.lost()) fail_link_locked();
            throw AlpacaException("Q-Focuser write failed: " + util::errno_string(err), AlpacaError::DriverException);
        }
        // The bounded drain (util::tty_drain_bounded) forces the command out as
        // its OWN USB OUT packet before the kick is written; without it the
        // kernel coalesces the command and
        // the kick into one packet and the reply is never clocked out (the
        // device only transmits on a packet boundary). Draining then kicking
        // brings the reply back in ~1 ms on a Raspberry Pi, versus the ~150 ms
        // a wait-then-kick costs -- which is what blew ConformU's 0.1 s FAST
        // target on DeviceState/IsMoving.
        if (!util::tty_drain_bounded(serial_fd_, kDrainTimeoutMs)) {
            // The unit is not taking data (#2030): the kernel queued the command and nothing clocked it out.
            // Not a removed node, so no loss latch; the poll's fault latch and staleness bound decide.
            throw AlpacaException("Q-Focuser on " + config_.serial_port +
                                      " is not taking data (USB endpoint stalled); unplug and replug it",
                                  AlpacaError::DriverException);
        }
        static const char kick = '\n';
        (void)link_.write_all(&kick, sizeof(kick));
        if (link_.lost()) fail_link_locked();  // the kick met the removed node first
        // #2042: this command's idx repeats the last reply's, so the first matching reply is that stale one and
        // the kicked fresh one follows; `stale` holds the first match while the read goes on for the second.
        // last_reply_idx_ is -2 after a connect and the default alt_idx is -2 too: a reply idx is never negative
        // (the reboot notice's -1 is skipped above), so only a recorded idx counts.
        const bool repeats = last_reply_idx_ >= 0 && (last_reply_idx_ == expected_idx || last_reply_idx_ == alt_idx);
        std::optional<std::map<std::string, std::string>> stale;
        std::int32_t stale_idx = -2;  // the stale reply's own idx: what the firmware holds when no fresh one comes
        auto finish = [&](std::int32_t idx) { last_reply_idx_ = idx; };
        bool kick_soon = false;  // a reply was skipped: kick after kSkippedReplyKickMs, not kKickSliceMs (#3244)
        // A client command is waiting for the port (#3244). The firmware still answers this command, and that reply
        // is the one it holds for the next OUT, so the command reads past it as a stale reply. Checked at the top of
        // each slice and as soon as a read comes back empty, before the fallback pause and kick, so a read gives way
        // within kGiveWayCheckMs and sends no OUT while a command waits.
        auto gives_way = [&] {
            if (!give_way || commands_waiting_.load() == 0) return false;
            ALPACA_LOG_TRACE(kLogTag, "Q-Focuser " + cmd + " gives way to a waiting command");
            finish(expected_idx);
            return true;
        };
        // Cut to the fresh reply's window once a first match is held; the first match is returned after the loop.
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            if (gives_way()) return {};
            bool link_dead = false;
            const auto slice_start = std::chrono::steady_clock::now();
            int slice_ms = kick_soon ? kSkippedReplyKickMs : kKickSliceMs;
            kick_soon = false;
            if (stale.has_value()) {
                // Read no further than the window's end.
                const auto left = std::chrono::ceil<std::chrono::milliseconds>(deadline - slice_start).count();
                slice_ms = static_cast<int>(std::clamp<long long>(left, 0, slice_ms));
            }
            const std::string reply = read_json_object([this](char* c, int ms) { return link_.read(c, 1, ms); },
                                                       slice_ms, link_dead, give_way ? &commands_waiting_ : nullptr);
            if (link_dead) fail_link_locked();
            if (reply.empty()) {
                if (gives_way()) return {};
                if (stale.has_value()) {
                    // No fresh reply yet. The first match is returned once the window has run out: the link is not
                    // one behind (or the fresh reply was lost). No re-kick: a kick only re-transmits what is
                    // already read.
                    continue;
                }
                // Fallback: the proactive kick did not clock the reply out
                // (should not happen once the command packet is drained), so
                // send another. A newline is ignored by the firmware parser
                // but its OUT packet transmits the pending reply. If the read
                // came back before its slice elapsed (poll error, or a stream
                // of garbage with no closing brace), pace the re-kick so a
                // present-but-babbling tty cannot spin a core to the deadline.
                const auto slice_elapsed = std::chrono::steady_clock::now() - slice_start;
                if (slice_elapsed < std::chrono::milliseconds(kEmptyReplyPauseMs)) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(kEmptyReplyPauseMs) - slice_elapsed);
                }
                (void)link_.write_all(&kick, sizeof(kick));
                if (link_.lost()) fail_link_locked();
                continue;
            }
            ALPACA_LOG_TRACE(kLogTag, "Q-Focuser reply: " + printable(reply));
            auto fields = parse_qfocuser_reply(reply);
            std::int32_t idx = 0;
            if (!parse_int(fields, "idx", idx)) {
                // The firmware's corrupt duplicate telemetry frame lands here (#3244); this command's own reply
                // may be held behind it, waiting for an OUT, so the next kick goes soon.
                ALPACA_LOG_DEBUG(kLogTag, "Q-Focuser reply without idx ignored: " + printable(reply));
                kick_soon = true;
                continue;
            }
            // Return on the first matching idx, unless this command's idx repeats the last reply's (#2042):
            // then the command's own OUT re-transmitted the PREVIOUS reply, same idx, and the kick's fresh
            // reply is on its way, so the first match is kept aside and the read goes on for the second one for
            // kFreshReplyWaitMs. Before #2042 the stale one was returned and the fresh one dropped by the next
            // command's tcflush: since #2031 the poll sends cmd_id 5 on every tick and cmd_id 4 at most once a
            // second, so back-to-back position polls were the norm and Position/IsMoving lagged one poll period
            // during a move, with an arrival shown one tick late.
            if (idx == expected_idx || idx == alt_idx) {
                if (repeats && !stale.has_value()) {
                    stale = std::move(fields);
                    stale_idx = idx;
                    deadline = std::min(
                        deadline, std::chrono::steady_clock::now() + std::chrono::milliseconds(kFreshReplyWaitMs));
                    continue;
                }
                finish(idx);
                return fields;
            }
            ALPACA_LOG_DEBUG(kLogTag, "Q-Focuser reply idx " + std::to_string(idx) + " while waiting for " +
                                          std::to_string(expected_idx) + "; skipping");
            kick_soon = true;
        }
        if (stale.has_value()) {
            finish(stale_idx);
            return *stale;
        }
        throw AlpacaException("Q-Focuser timed out waiting for reply to " + cmd, AlpacaError::DriverException);
    }

    mutable std::mutex mutex_;
    QFocuserConnectionConfig config_;
    bool connected_ = false;
    bool in_connect_ = false;  // guarded by mutex_; see fail_link_locked()
    // The idx of the last reply a transaction returned (#2042): the one the firmware re-transmits on the next
    // command's OUT. -2 after a connect (no reply yet); a timeout leaves it, since the firmware's held reply is
    // still that one. Guarded by mutex_.
    std::int32_t last_reply_idx_ = -2;
    // Client commands waiting for, or holding, the port (#3244, CommandTurn). Incremented with no lock held;
    // decremented under mutex_, then give_way_cv_ is notified. A state-poll read waits on give_way_cv_ under
    // mutex_ for it to reach zero.
    std::atomic<int> commands_waiting_{0};
    std::condition_variable give_way_cv_;
    // The connected port (#1202): registry claim + fd + TIOCEXCL, and the lost-link verdict link_alive() reads
    // (#2262, issue #527's latch), kept across the port release until the next connect() or a disconnect().
    util::SerialLink link_;
    int serial_fd_ = -1;  // link_.fd() while the link is open, else -1
};

QFocuserProtocolWrapper::QFocuserProtocolWrapper() : impl_(std::make_unique<Impl>()) {}
QFocuserProtocolWrapper::~QFocuserProtocolWrapper() = default;

QFocuserDeviceInfo QFocuserProtocolWrapper::connect(const QFocuserConnectionConfig& config) {
    return impl_->connect(config);
}
void QFocuserProtocolWrapper::disconnect() { impl_->disconnect(); }
bool QFocuserProtocolWrapper::is_connected() const { return impl_->is_connected(); }
bool QFocuserProtocolWrapper::link_alive() const noexcept { return impl_->link_alive(); }
std::int32_t QFocuserProtocolWrapper::get_position() { return impl_->get_position(); }
QFocuserTelemetry QFocuserProtocolWrapper::get_telemetry(int timeout_ms) { return impl_->get_telemetry(timeout_ms); }
void QFocuserProtocolWrapper::move_to(std::int32_t position) { impl_->move_to(position); }
void QFocuserProtocolWrapper::halt() { impl_->halt(); }
void QFocuserProtocolWrapper::set_reverse(bool reversed) { impl_->set_reverse(reversed); }
void QFocuserProtocolWrapper::set_speed(int speed) { impl_->set_speed(speed); }
void QFocuserProtocolWrapper::set_hold_force(bool enabled) { impl_->set_hold_force(enabled); }
void QFocuserProtocolWrapper::set_hold_current(int ihold, int irun) { impl_->set_hold_current(ihold, irun); }

const std::vector<std::string>& qfocuser_usb_tokens() {
    static const std::vector<std::string> tokens{"28e9", "GigaDevice", "GD32"};
    return tokens;
}

}  // namespace alpacacore::vendor::qhy
