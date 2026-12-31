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
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_scan.h>
#include <alpacacore/vendor/pegasusastro/pegasusastro_falcon_protocol_wrapper.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <termios.h>
#endif

namespace alpacacore::vendor::pegasusastro {

namespace {

constexpr std::size_t kMaxReplyLen = 128;  // INDI DRIVER_LEN
constexpr int kHandshakeRetries = 3;
constexpr int kHandshakeReadTimeoutMs = 1500;
constexpr const char* kSerialOwner = "Pegasus Astro Falcon Rotator v2";
constexpr const char* kLog = "PegasusAstro";

#ifndef _WIN32
void configure_line(struct termios& tty) { util::make_raw_8n1(tty, B115200); }

util::ReadResult read_line(util::SerialLink& link, int timeout_ms) {
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "\n";
    spec.skip = "\r";
    spec.max_len = kMaxReplyLen;
    return util::read_until(link, spec, std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms));
}
#endif

}  // namespace

bool parse_falcon_status(const std::string& reply, FalconStatus& status) {
    double position = 0.0;
    double speed = 0.0;
    double microsteps = 0.0;
    int running = 0;
    int direction = 0;
    char trailing = 0;
    if (std::sscanf(reply.c_str(), "F2R:%lf:%d:%lf:%lf:%d%c", &position, &running, &speed, &microsteps, &direction,
                    &trailing) != 5) {
        return false;
    }
    if (!std::isfinite(position)) return false;
    status.position_deg = position;
    status.running = running != 0;
    status.reversed = direction != 0;
    return true;
}

bool is_falcon_v2_id(const std::string& reply) { return reply.starts_with("F2R_"); }

std::string format_falcon_angle(double degrees) {
    // Rounded first, so 359.996 wraps to 0.00 and never goes out as 360.00.
    const double rounded = util::wrap_degrees(std::round(util::wrap_degrees(degrees) * 100.0) / 100.0);
    char text[16];
    std::snprintf(text, sizeof(text), "%.2f", rounded);
    return text;
}

const std::vector<std::string>& falcon_usb_tokens() {
    // The unit's VID:PID is 303a:9002, but 303a is Espressif's (every ESP32-S3 board has it), so the scan goes by the
    // product name. "PegasusAstro" is left out: the maker's other devices have it too.
    static const std::vector<std::string> tokens{"FalconRotator2"};
    return tokens;
}

#ifndef _WIN32
namespace {

// One F# exchange on an open probe link.
bool probe_link(util::SerialLink& link, std::string& device_id) {
    for (int attempt = 0; attempt < 2; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 800));
        tcflush(link.fd(), TCIOFLUSH);
        if (!link.write_all(std::string("F#\n"))) return false;
        auto r = read_line(link, kHandshakeReadTimeoutMs);
        if (r.outcome != util::ReadOutcome::Terminator) continue;
        r.bytes.pop_back();  // the terminator
        if (is_falcon_v2_id(r.bytes)) {
            device_id = r.bytes;
            return true;
        }
    }
    return false;
}

}  // namespace
#endif

bool probe_falcon_port(const std::string& port_path, std::string& device_id) {
#ifndef _WIN32
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_line, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kLog, "Falcon Rotator v2 probe skipped " + port_path + ": " + error);
        return false;
    }
    return probe_link(link, device_id);
#else
    (void)port_path;
    (void)device_id;
    return false;
#endif
}

namespace {
FalconScanHooks& scan_hooks() {
    static FalconScanHooks hooks;
    return hooks;
}
}  // namespace

void set_falcon_scan_hooks_for_testing(FalconScanHooks hooks) { scan_hooks() = std::move(hooks); }

std::vector<FalconPortInfo> enumerate_falcon_ports(const catalog::AttachedDeviceRoots& roots) {
    if (const auto& enumerate = scan_hooks().enumerate) return enumerate();
    std::vector<FalconPortInfo> results;
    const auto raw = [](const std::string&, const auto& descriptor) {
        return descriptor && util::usb_tty_descriptor_matches(*descriptor, falcon_usb_tokens());
    };
    const auto identify = [](const std::string& path) -> std::optional<std::string> {
        std::string device_id;
        if (!probe_falcon_port(path, device_id)) return std::nullopt;
        return device_id;
    };
    for (auto& port : util::scan_serial_ports<std::string>(
             roots, {kSerialOwner, falcon_usb_tokens(), raw, "a Pegasus Astro Falcon Rotator v2", identify, kLog})) {
        results.push_back({std::move(port.path), std::move(port.info).value_or("")});
    }
    return results;
}

class FalconProtocolWrapper::Impl {
public:
    ~Impl() { disconnect(); }

    FalconInfo connect(const FalconConnectionConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        disconnect_locked();
        config_ = config;
#ifndef _WIN32
        std::string error;
        link_ = util::SerialLink::open(config_.serial_port, util::SerialClaimKind::Link, kSerialOwner, configure_line,
                                       &error);
        if (!link_) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        FalconInfo info;
        for (int attempt = 0; attempt < kHandshakeRetries && info.device_id.empty(); ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 800));
            try {
                const std::string id = exchange_locked("F#", kHandshakeReadTimeoutMs);
                if (is_falcon_v2_id(id)) info.device_id = id;
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLog, "Falcon Rotator v2 handshake attempt " + std::to_string(attempt + 1) +
                                          " failed: " + e.what());
            }
        }
        if (info.device_id.empty()) {
            disconnect_locked();
            throw AlpacaException("No Pegasus Astro Falcon Rotator v2 answered F# on " + config_.serial_port +
                                      "; check the port and the USB cable",
                                  AlpacaError::NotConnected);
        }
        // A hangup the retries absorbed is not a loss (#2262).
        link_.clear_loss();
        info.firmware = optional_value_locked("FV");
        const std::string limit = optional_value_locked("FLIM");
        if (limit == "0" || limit == "1") info.cable_limit = limit == "1";
        if (link_.lost()) {
            const std::string reason = link_.fault();
            disconnect_locked();
            throw AlpacaException(reason, AlpacaError::NotConnected);
        }
        connected_ = true;
        ALPACA_LOG_INFO(kLog, "Falcon Rotator v2 connected on " + config_.serial_port + " (" + info.device_id +
                                  ", firmware " + (info.firmware.empty() ? "unknown" : info.firmware) + ")");
        return info;
#else
        throw AlpacaException("Pegasus Astro Falcon Rotator v2 driver is Linux-only", AlpacaError::DriverException);
#endif
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        disconnect_locked();
#ifndef _WIN32
        link_.clear_loss();
#endif
    }

    bool link_alive() const noexcept {
#ifndef _WIN32
        return !link_.lost();
#else
        return true;
#endif
    }

    std::string link_fault() const {
#ifndef _WIN32
        return link_.lost() ? link_.fault() : std::string();
#else
        return {};
#endif
    }

    FalconStatus get_status() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const std::string reply = exchange_locked("FA", config_.reply_timeout_ms);
        FalconStatus status;
        if (!parse_falcon_status(reply, status)) {
            throw AlpacaException("Falcon Rotator v2 sent a malformed reply to FA", AlpacaError::DriverException);
        }
        return status;
    }

    void move_to(double degrees, const std::function<void()>& before_send) {
        const std::string cmd = "MD:" + format_falcon_angle(degrees);
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        before_send();
        // The vendor's list has the answer as MD:<degrees>; INDI checks the "MD:" only. No refusal is documented, so
        // any other line leaves it open whether the motor turns.
        if (!exchange_locked(cmd, config_.reply_timeout_ms).starts_with("MD:")) {
            throw UnconfirmedCommand("Falcon Rotator v2 gave an unexpected answer to " + cmd,
                                     AlpacaError::DriverException);
        }
    }

    void halt() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        for (int attempt = 0;; ++attempt) {
            try {
                if (exchange_locked("FH", config_.reply_timeout_ms) == "FH:1") return;
                throw UnconfirmedCommand("Falcon Rotator v2 gave an unexpected answer to FH",
                                         AlpacaError::DriverException);
            } catch (const AlpacaException& e) {
                // Not answered, or not written on a link that is still up: a stop is worth a second try.
                if (attempt > 0 || !connected_) throw;
                ALPACA_LOG_WARN(kLog, std::string(e.what()) + " (Halt); sent again");
            }
        }
    }

private:
    void ensure_connected_locked() const {
        // Every exchange that sees the loss clears connected_ (fail_link_locked), and a connect clears the loss.
        if (!connected_) {
            throw AlpacaException("Falcon Rotator v2 not connected", AlpacaError::NotConnected);
        }
    }

    void disconnect_locked() {
        connected_ = false;
#ifndef _WIN32
        link_.close();
#endif
    }

#ifndef _WIN32
    // The port is gone: release it so a replugged unit can be reopened, and fail NotConnected.
    [[noreturn]] void fail_link_locked() {
        const std::string reason = link_.fault();
        if (connected_) {
            ALPACA_LOG_ERROR(
                kLog, "Falcon Rotator v2 link lost on " + config_.serial_port + ": " + reason + " (port released)");
            connected_ = false;
            link_.close();  // keeps the loss verdict for link_alive()/link_fault()
        }
        throw AlpacaException(reason, AlpacaError::NotConnected);
    }

    // The value of a "<query>:<value>" answer, or empty when the unit does not answer it: not worth a failed connect.
    std::string optional_value_locked(const std::string& query) {
        try {
            const std::string reply = exchange_locked(query, kHandshakeReadTimeoutMs);
            if (reply.starts_with(query + ":")) return reply.substr(query.size() + 1);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN(kLog, "Falcon Rotator v2: " + std::string(e.what()));
        }
        return {};
    }
#endif

    // One command line and its answer line, without the terminators. UnconfirmedCommand when the command went out and
    // no whole line came back.
    std::string exchange_locked(const std::string& cmd, int timeout_ms) {
#ifndef _WIN32
        ALPACA_LOG_TRACE(kLog, "Falcon command: " + cmd);
        tcflush(link_.fd(), TCIOFLUSH);
        if (!link_.write_all(cmd + "\n")) {
            if (link_.lost()) fail_link_locked();
            throw AlpacaException("Falcon Rotator v2 write failed", AlpacaError::DriverException);
        }
        auto r = read_line(link_, timeout_ms);
        switch (r.outcome) {
            case util::ReadOutcome::Terminator:
                break;
            case util::ReadOutcome::LinkDead:
                fail_link_locked();
            case util::ReadOutcome::Overflow:
                throw UnconfirmedCommand("Falcon Rotator v2 reply to " + cmd + " too long",
                                         AlpacaError::DriverException);
            default:
                throw UnconfirmedCommand("Falcon Rotator v2 did not answer " + cmd, AlpacaError::DriverException);
        }
        r.bytes.pop_back();  // the terminator
        ALPACA_LOG_TRACE(kLog, "Falcon reply: " + r.bytes);
        return r.bytes;
#else
        (void)cmd;
        (void)timeout_ms;
        throw AlpacaException("Pegasus Astro Falcon Rotator v2 driver is Linux-only", AlpacaError::DriverException);
#endif
    }

    mutable std::mutex mutex_;  // the per-link I/O lock: one exchange at a time
    FalconConnectionConfig config_;
    bool connected_ = false;
#ifndef _WIN32
    util::SerialLink link_;
#endif
};

FalconProtocolWrapper::FalconProtocolWrapper() : impl_(std::make_unique<Impl>()) {}
FalconProtocolWrapper::~FalconProtocolWrapper() = default;

FalconInfo FalconProtocolWrapper::connect(const FalconConnectionConfig& config) { return impl_->connect(config); }
void FalconProtocolWrapper::disconnect() { impl_->disconnect(); }
bool FalconProtocolWrapper::link_alive() const noexcept { return impl_->link_alive(); }
std::string FalconProtocolWrapper::link_fault() const { return impl_->link_fault(); }
FalconStatus FalconProtocolWrapper::get_status() { return impl_->get_status(); }
void FalconProtocolWrapper::move_to(double degrees, const std::function<void()>& before_send) {
    impl_->move_to(degrees, before_send);
}
void FalconProtocolWrapper::halt() { impl_->halt(); }

}  // namespace alpacacore::vendor::pegasusastro
