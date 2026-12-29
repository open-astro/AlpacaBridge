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
#include <alpacacore/util/serial_read.h>
#include <alpacacore/util/serial_scan.h>
#include <alpacacore/vendor/svbony/svbony_sv242_protocol_wrapper.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <termios.h>

#include <chrono>
#include <thread>
#include <utility>

namespace alpacacore::vendor::svbony {

namespace {

constexpr const char* kOwner = "SVBONY SV242";  // the serial registry's owner name, for the probe and the link
constexpr std::uint8_t kHeader1 = 0x21;
constexpr std::uint8_t kHeader2 = 0xAB;
constexpr std::size_t kMinFrame = 5;
constexpr std::size_t kMaxFrame = 64;
constexpr std::uint32_t kNoTemperature = 0xFFFFFFFF;

constexpr std::chrono::milliseconds kReplyTimeout{1000};
// The handshake asks again this often, so a focuser that restarts when the port opens is met soon after its boot.
constexpr std::chrono::milliseconds kHandshakeTimeout{500};
// TODO(svbony): size both bounds from a real boot. The connect's stays under ConformU's 5 s Connect() budget.
constexpr std::chrono::milliseconds kConnectBound{4000};
constexpr std::chrono::milliseconds kProbeBound{2500};

std::uint8_t u8(char c) { return static_cast<std::uint8_t>(c); }

std::uint8_t checksum(const std::string& bytes, std::size_t n) {
    unsigned sum = 0;
    for (std::size_t i = 0; i < n; ++i) sum += u8(bytes[i]);
    return static_cast<std::uint8_t>(sum & 0xFFU);
}

std::uint32_t big_endian(const std::string& data, std::size_t at) {
    std::uint32_t value = 0;
    for (std::size_t i = 0; i < 4; ++i) value = (value << 8) | u8(data[at + i]);
    return value;
}

std::string code_text(Sv242Command command) { return std::to_string(static_cast<int>(command)); }

void configure_tty(struct termios& tty) {
    util::make_raw_8n1(tty, B115200);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // a close sends the focuser no line edge
}

// A scan also opens ports of other CH340 devices. The SV241 driver parks its port at B0, and a change from B0 to a real
// speed restarts that power box with its outputs on (SV241-protocol.md). So a parked port stays parked: the CH340 still
// runs at its last real rate. A focuser on a parked port at another rate is not found; its port can be named.
void configure_probe_tty(struct termios& tty) {
    const bool parked = cfgetospeed(&tty) == B0;
    configure_tty(tty);
    if (parked) cfsetspeed(&tty, B0);
}

// open_link()'s second half. The link is a by-value parameter: a local returned by NRVO leaves its exception cleanup
// alone on the closing brace, which gcov counts as a line no test runs (#2896).
util::SerialLink drop_modem_lines(util::SerialLink link, const std::string& port_path) {
    if (!link) return link;
    // Linux raises DTR and RTS at the open; the vendor driver runs with both low. On the SV241 both high holds its
    // ESP32 in reset. One request, so the focuser never sees one line without the other. A pty has no modem lines.
    // TODO(svbony): check on hardware whether the open restarts the SV242.
    int lines = TIOCM_DTR | TIOCM_RTS;
    if (::ioctl(link.fd(), TIOCMBIC, &lines) != 0) {
        ALPACA_LOG_DEBUG(kOwner, "Could not drop DTR/RTS on " + port_path + ": " + util::errno_string(errno));
    }
    return link;
}

util::SerialLink open_link(const std::string& port_path, util::SerialClaimKind kind, std::string* error) {
    const auto configure = kind == util::SerialClaimKind::Probe ? configure_probe_tty : configure_tty;
    return drop_modem_lines(util::SerialLink::open(port_path, kind, kOwner, configure, error), port_path);
}

enum class Outcome : std::uint8_t { Ok, Rejected, NoReply, WriteFailed };

struct Exchange {
    Outcome outcome = Outcome::NoReply;
    std::string data;
};

// One request and its reply. Frames that answer something else (a late reply to an earlier request) are skipped. A
// dead port reads as NoReply or WriteFailed with link.lost() set.
Exchange exchange_on(util::SerialLink& link, Sv242Command command, const std::string& data,
                     std::chrono::milliseconds timeout) {
    tcflush(link.fd(), TCIFLUSH);
    if (!link.write_all(sv242_request(command, data))) return {Outcome::WriteFailed, {}};
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::string buffer;
    for (;;) {
        Sv242Frame frame;
        const std::size_t missing = sv242_take_frame(buffer, frame);
        if (missing == 0) {
            if (frame.command == static_cast<std::uint8_t>(command)) return {Outcome::Ok, std::move(frame.data)};
            if (frame.command == static_cast<std::uint8_t>(Sv242Command::Error)) return {Outcome::Rejected, {}};
            continue;
        }
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Length;
        spec.length = missing;
        spec.skip.clear();  // binary
        const util::ReadResult read = util::read_until(link, spec, deadline);
        if (read.outcome != util::ReadOutcome::Length) return {};
        buffer += read.bytes;
    }
}

// Asks for the version until a focuser answers or @p bound has passed.
std::optional<std::string> handshake(util::SerialLink& link, std::chrono::milliseconds bound) {
    const auto deadline = std::chrono::steady_clock::now() + bound;
    while (std::chrono::steady_clock::now() < deadline) {
        const Exchange reply = exchange_on(link, Sv242Command::Version, {}, kHandshakeTimeout);
        if (reply.outcome == Outcome::Ok) {
            if (auto version = sv242_parse_version(reply.data)) return version;
        }
        if (link.lost()) return std::nullopt;
        // An answer that is not a version comes back at once; do not spin on it.
        if (reply.outcome != Outcome::NoReply) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return std::nullopt;
}

}  // namespace

std::string sv242_request(Sv242Command command, const std::string& data) {
    std::string frame;
    frame += static_cast<char>(kHeader1);
    frame += static_cast<char>(kHeader2);
    frame += static_cast<char>(kMinFrame + data.size());
    frame += static_cast<char>(command);
    frame += data;
    return frame + static_cast<char>(checksum(frame, frame.size()));  // a temporary, as drop_modem_lines() explains
}

std::string sv242_int32(std::int32_t value) {
    const auto bits = static_cast<std::uint32_t>(value);
    return {static_cast<char>(bits >> 24), static_cast<char>(bits >> 16), static_cast<char>(bits >> 8),
            static_cast<char>(bits)};
}

std::size_t sv242_take_frame(std::string& buffer, Sv242Frame& out) {
    for (;;) {
        buffer.erase(0, buffer.find(static_cast<char>(kHeader1)));  // npos drops it all
        if (buffer.size() < 2) return kMinFrame - buffer.size();
        if (u8(buffer[1]) != kHeader2) {
            buffer.erase(0, 1);
            continue;
        }
        if (buffer.size() < 3) return kMinFrame - buffer.size();
        const std::size_t length = u8(buffer[2]);
        if (length < kMinFrame || length > kMaxFrame) {
            buffer.erase(0, 1);
            continue;
        }
        if (buffer.size() < length) return length - buffer.size();
        if (checksum(buffer, length - 1) != u8(buffer[length - 1])) {
            buffer.erase(0, 1);
            continue;
        }
        out.command = u8(buffer[3]);
        out.data = buffer.substr(4, length - kMinFrame);
        buffer.erase(0, length);
        return 0;
    }
}

std::optional<Sv242Config> sv242_parse_config(const std::string& data) {
    if (data.size() < 19) return std::nullopt;
    Sv242Config config;
    config.position = static_cast<std::int32_t>(big_endian(data, 0));
    config.max_position = static_cast<std::int32_t>(big_endian(data, 4));
    config.state = u8(data[16]);
    return config;
}

std::optional<std::string> sv242_parse_version(const std::string& data) {
    if (data.size() < 3) return std::nullopt;
    return std::to_string(u8(data[0])) + "." + std::to_string(u8(data[1])) + "." + std::to_string(u8(data[2]));
}

std::optional<double> sv242_temperature_c(std::uint32_t raw) {
    if (raw == kNoTemperature || raw == 0) return std::nullopt;  // 0 would be -255 degC
    return raw / 100.0 - 255.0;
}

std::string sv242_fault_text(const std::string& data) {
    if (data.size() < 3) return {};
    std::string text;
    const auto add = [&text, flags = u8(data[2])](unsigned bit, const char* what) {
        if ((flags & bit) == 0) return;
        if (!text.empty()) text += ", ";
        text += what;
    };
    add(0x01, "stall");
    add(0x02, "over-current");
    add(0x04, "over-temperature");
    return text;
}

const std::vector<std::string>& sv242_usb_tokens() {
    // TODO(svbony): confirm the bridge chip on hardware. The CH340 is assumed because the SV241 has one.
    static const std::vector<std::string> tokens = {"1a86", "CH340"};
    return tokens;
}

std::optional<std::string> probe_sv242_port(const std::string& port_path) {
    std::string error;
    util::SerialLink link = open_link(port_path, util::SerialClaimKind::Probe, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kOwner, "Not probing " + port_path + ": " + error);
        return std::nullopt;
    }
    return handshake(link, kProbeBound);
}

std::vector<Sv242PortInfo> enumerate_sv242_ports(const catalog::AttachedDeviceRoots& roots) {
    const auto matches = [](const std::string&, const auto& descriptor) {
        return descriptor && util::usb_tty_descriptor_matches(*descriptor, sv242_usb_tokens());
    };
    auto ports = util::scan_serial_ports<std::string>(
        roots, {kOwner, sv242_usb_tokens(), matches, "SV242 focuser", probe_sv242_port, "SVBONY"});
    std::vector<Sv242PortInfo> results;
    results.reserve(ports.size());
    for (auto& port : ports) {
        results.push_back({std::move(port.path), std::move(port.by_id_name), std::move(port.info).value_or("")});
    }
    return results;
}

std::string Sv242ProtocolWrapper::connect(const std::string& port_path) {
    std::lock_guard<std::mutex> lock(io_mutex_);
    std::string error;
    link_ = open_link(port_path, util::SerialClaimKind::Link, &error);
    if (!link_) throw AlpacaException(error, AlpacaError::NotConnected);
    const auto version = handshake(link_, kConnectBound);
    if (!version) {
        link_.close();
        link_.clear_loss();  // a connect that failed leaves no lost link behind
        throw AlpacaException("No SVBONY SV242 answered on " + port_path +
                                  ". Check the focuser's USB cable and power, and that no other program uses the port",
                              AlpacaError::NotConnected);
    }
    return *version;
}

void Sv242ProtocolWrapper::disconnect() {
    std::lock_guard<std::mutex> lock(io_mutex_);
    link_.close();
    link_.clear_loss();
}

std::string Sv242ProtocolWrapper::exchange(Sv242Command command, const std::string& data) {
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (!link_) throw AlpacaException("SV242 not connected", AlpacaError::NotConnected);
    Exchange reply = exchange_on(link_, command, data, kReplyTimeout);
    if (link_.lost()) {
        ALPACA_LOG_ERROR(kOwner, link_.fault() + " on " + link_.path() + "; port released");
        link_.close();  // keeps the verdict; a held fd would keep the kernel from reusing the port's name
        throw AlpacaException("SV242 link lost; Connect again once the focuser is back", AlpacaError::NotConnected);
    }
    switch (reply.outcome) {
        case Outcome::Ok:
            return std::move(reply.data);
        case Outcome::Rejected:
            throw AlpacaException("The SV242 answered command " + code_text(command) + " with an error",
                                  AlpacaError::DriverException);
        case Outcome::WriteFailed:
            throw AlpacaException("Could not send command " + code_text(command) + " to the SV242",
                                  AlpacaError::DriverException);
        case Outcome::NoReply:
            break;
    }
    throw UnconfirmedCommand("The SV242 did not answer command " + code_text(command));
}

Sv242Config Sv242ProtocolWrapper::read_config() {
    const auto config = sv242_parse_config(exchange(Sv242Command::Config));
    if (!config) throw AlpacaException("The SV242's configuration reply is too short", AlpacaError::DriverException);
    return *config;
}

bool Sv242ProtocolWrapper::is_moving() {
    const std::string data = exchange(Sv242Command::IsMoving);
    if (data.empty()) throw AlpacaException("The SV242's motion reply is empty", AlpacaError::DriverException);
    return data[0] == 1;
}

std::optional<double> Sv242ProtocolWrapper::read_temperature() {
    const std::string data = exchange(Sv242Command::Temperature);
    if (data.size() < 4) {
        throw AlpacaException("The SV242's temperature reply is too short", AlpacaError::DriverException);
    }
    return sv242_temperature_c(big_endian(data, 0));
}

std::string Sv242ProtocolWrapper::read_fault() { return sv242_fault_text(exchange(Sv242Command::Diagnostics)); }

void Sv242ProtocolWrapper::stop() { (void)exchange(Sv242Command::Stop); }

void Sv242ProtocolWrapper::move_to(std::int32_t position) {
    const std::string data = exchange(Sv242Command::MoveTo, sv242_int32(position));
    if (!data.empty() && data[0] == 0) {
        throw AlpacaException("The SV242 refused the move to " + std::to_string(position),
                              AlpacaError::DriverException);
    }
}

}  // namespace alpacacore::vendor::svbony
