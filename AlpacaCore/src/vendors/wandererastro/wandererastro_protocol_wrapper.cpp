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
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/vendor/wandererastro/wandererastro_protocol_wrapper.h>
#include <termios.h>

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <thread>

#include "wandererastro_serial_scan.h"
#include "wandererastro_stream_session.h"

namespace alpacacore::vendor::wandererastro {

namespace {

// Any version of the product whose status frame parses (#2204).
constexpr char kModelPrefix[] = "WandererCover";

// The cover streams its status line at ~1 Hz; this much silence means the
// link is dead, not slow (issue #237).
constexpr int kCoverLinkSilenceMs = 10000;
constexpr int MAX_LINE_LEN = 256;

// The registry owner name for this wrapper's probe AND connected link
// (issue #1202): every port is opened through util::SerialLink, so a scan
// never opens a port another connected device holds, and a port a connected
// cover holds still counts toward the cover auto-detect index.
constexpr const char* kSerialOwner = "WandererCover";

// 19200 8N1 raw. HUPCL is cleared so DTR stays asserted on close: the CH340
// adapter asserts DTR on open, which pulses the cover's MCU reset line;
// keeping DTR high across close means a subsequent reopen does not reset the
// controller again.
void configure_line(struct termios& tty) {
    util::make_raw_8n1(tty, B19200);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // keep DTR high on close — avoids CH340 MCU reset on reopen
}

// Parse one 'A'-delimited status line into a WandererStatus. Returns false if
// the line does not look like a WandererCover status frame.
bool parse_status_line(const std::string& line, WandererStatus& out) {
    std::vector<std::string> tokens;
    std::stringstream ss(line);
    std::string tok;
    while (std::getline(ss, tok, 'A')) {
        // Keep empty tokens so every field stays at a fixed index. A malformed
        // frame with a blank field is then rejected by the numeric parse below
        // (std::stod/std::stoi throw on "") rather than silently shifting later
        // fields left — which could transpose close/open positions and report
        // the wrong cover state. A well-formed frame's trailing 'A' yields one
        // trailing empty token past the real fields, which is simply ignored.
        tokens.push_back(tok);
    }
    // Need at least model + firmware + the three cover angles to be useful.
    if (tokens.size() < 5) {
        return false;
    }
    if (tokens[0].rfind(kModelPrefix, 0) != 0) {
        return false;
    }

    WandererStatus s;
    s.model = tokens[0];
    try {
        s.firmware_version = std::stoi(tokens[1]);
        s.close_position = std::stod(tokens[2]);
        s.open_position = std::stod(tokens[3]);
        s.current_position = std::stod(tokens[4]);
        if (tokens.size() > 5) s.voltage = std::stod(tokens[5]);
        if (tokens.size() > 6) {
            s.brightness = std::stoi(tokens[6]);
            s.has_brightness = true;
        }
        if (tokens.size() > 7) s.dew_heater = std::stoi(tokens[7]);
        if (tokens.size() > 8) s.asiair_control = (std::stoi(tokens[8]) != 0);
    } catch (const std::exception&) {
        return false;  // malformed numeric field — ignore this frame
    }
    s.valid = true;
    out = s;
    return true;
}

// Open a candidate port, listen for up to ~2.5s for a streamed status frame,
// and report the model/firmware if one identifies a WandererCover. Returns true
// on a positive identification.
bool probe_port(const std::string& port_path, WandererPortInfo& info) {
    // The probe claim is held for exactly this function: a driver that claimed
    // the port first refuses the probe before it opens anything, so the probe
    // never reads (steals) bytes from a connected device's stream.
    std::string error;
    util::SerialLink probe =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_line, &error);
    if (!probe) {
        ALPACA_LOG_DEBUG("WandererAstro", "WandererCover probe skipped " + port_path + ": " + error);
        return false;
    }
    const int fd = probe.fd();
    tcflush(fd, TCIOFLUSH);

    WandererStatus status;
    bool found = false;
    std::chrono::steady_clock::time_point read_at{};
    // One read_until per line: a CR or LF ends it (and is not part of it). A
    // line of MAX_LINE_LEN + 1 bytes without one is Overflow and is dropped.
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "\r\n";
    spec.skip.clear();
    spec.max_len = MAX_LINE_LEN + 1;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
    // Checked per line: read_until() only times out on a quiet line (see the Box probe).
    while (std::chrono::steady_clock::now() < deadline) {
        const util::ReadResult line = util::read_until(fd, spec, deadline);
        if (line.outcome == util::ReadOutcome::Terminator) {
            if (parse_status_line(line.bytes.substr(0, line.bytes.size() - 1), status)) {
                found = true;
                read_at = std::chrono::steady_clock::now();
                break;
            }
        } else if (line.outcome == util::ReadOutcome::LinkDead ||
                   (line.outcome == util::ReadOutcome::Timeout && line.err != 0)) {
            // Persistent read error (e.g. the device was unplugged mid-probe):
            // back off to avoid spinning a CPU core for the rest of the probe window.
            if (std::chrono::steady_clock::now() >= deadline) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        // A quiet line: read_until() reports Timeout (no error) only once the deadline has passed, so the loop
        // condition ends the probe: not this device.
    }

    // Put back the HUPCL-clear settings if anything changed them, so DTR stays
    // asserted across the close below.
    probe.restore_line_settings();
    probe.close();

    if (found) {
        info.model = status.model;
        info.firmware_version = status.firmware_version;
        info.scan_frame = status;
        info.scan_frame_at = read_at;
        return true;
    }
    return false;
}

}  // namespace

std::vector<WandererPortInfo> enumerate_wanderer_ports(const catalog::AttachedDeviceRoots& roots) {
    const auto matches = [](const std::string&, const std::optional<util::UsbTtyDescriptor>& descriptor) {
        return descriptor && util::usb_tty_descriptor_matches(*descriptor, wanderer_cover_usb_tokens());
    };
    return detail::scan_ports(roots, kSerialOwner, wanderer_cover_usb_tokens(), matches, probe_port);
}

class WandererProtocolWrapper::Impl {
public:
    explicit Impl(util::TaskClock& clock) : session_(clock, device()) {}

    std::string connect(const ConnectionConfig& config) {
        // Any frame that parses identifies a cover: the parser accepts the WandererCover model prefix only. A fresh
        // frame from the auto-detect scan of this port stands for the first one.
        const auto result = session_.handshake(
            config.serial_port, config.serial_timeout_s * 1000, line_parser(), [] { return true; },
            detail::scan_seed(config.scan_frame, config.scan_frame_at, pending_));
        if (result != detail::StreamSession::Handshake::Ready) {
            // No status stream (not a WandererCover, or the wrong port), or the port hung up.
            throw AlpacaException("No WandererCover status detected on " + config.serial_port,
                                  AlpacaError::NotConnected);
        }
        const WandererStatus s = get_status();  // no reader yet: nothing else writes the cache
        session_.publish();
        ALPACA_LOG_INFO("WandererAstro",
                        "Connected to " + s.model + " (firmware " + std::to_string(s.firmware_version) + ")");
        return s.model;
    }

    void disconnect() { session_.disconnect(); }

    bool link_alive() const { return session_.link_alive(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return session_.consume_link_lost_at(); }

    bool is_connected() const { return session_.is_connected(); }

    std::optional<std::string> link_fault() const { return session_.link_fault(); }

    WandererStatus get_status() const {
        const auto lock = session_.lock_state();
        return status_;
    }

    std::optional<std::string> get_firmware_date() const {
        const auto lock = session_.lock_state();
        if (firmware_date_.empty()) {
            return std::nullopt;
        }
        return firmware_date_;
    }

    void open_cover() { session_.send("1001"); }
    void close_cover() { session_.send("1000"); }
    void turn_off_light() { session_.send("9999"); }

    void set_byte_hook(std::function<void(char)> hook) { session_.set_byte_hook(std::move(hook)); }

    void set_brightness(int brightness) {
        // Wrapper-level precondition: brightness must be >= 0. 0 is the
        // intentional off command (9999); a negative value is a caller bug, so
        // reject it rather than silently treating it as off.
        if (brightness < 0) {
            throw AlpacaException("Brightness must be >= 0, got " + std::to_string(brightness),
                                  AlpacaError::InvalidValue);
        }
        if (brightness == 0) {
            session_.send("9999");
        } else {
            session_.send(std::to_string(brightness));
        }
    }

private:
    detail::StreamDevice device() {
        return {
            .name = "WandererCover",
            .log_name = "WandererCover",
            .unit = "cover",
            .fault_note = "",
            .serial_owner = kSerialOwner,
            .model_prefix = kModelPrefix,
            .terminator = '\n',
            .land = [this] { return land(); },
            .clear =
                [this] {
                    status_ = WandererStatus{};
                    firmware_date_.clear();
                },
            .invalidate = [this] { status_.valid = false; },
            .silence_limit = [] { return std::chrono::milliseconds(kCoverLinkSilenceMs); },
        };
    }

    // The connection's line parser: one status line per CR or LF, an overlong line dropped. Runs on the reading
    // thread (the handshake's, then the reader's) with no lock held; a parsed line waits in pending_ for land().
    std::function<bool(char)> line_parser() {
        return [this, buffer = std::string{}](char ch) mutable {
            if (ch == '\n' || ch == '\r') {
                const bool parsed = parse_status_line(buffer, pending_);
                buffer.clear();
                return parsed;
            }
            buffer += ch;
            if (buffer.size() > MAX_LINE_LEN) buffer.clear();
            return false;
        };
    }

    // Under the session's state lock.
    bool land() {
        const WandererStatus last = status_;
        status_ = pending_;
        status_.frame = last.frame + 1;
        status_.closed_frame = cover_at_closed_end(status_) ? status_.frame : last.closed_frame;
        status_.open_frame = cover_at_open_end(status_) ? status_.frame : last.open_frame;
        // Cache the firmware date once (YYYYMMDD int -> YYYY-MM-DD).
        if (firmware_date_.empty() && pending_.firmware_version > 0) {
            const int fw = pending_.firmware_version;
            const int year = fw / 10000;
            const int month = (fw / 100) % 100;
            const int day = fw % 100;
            char buf[16];
            if (month >= 1 && month <= 12 && day >= 1 && day <= 31) {
                std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d", year, month, day);
            } else {
                // Not a plausible YYYYMMDD — surface the raw firmware
                // integer rather than an invalid date like 2024-13-99.
                std::snprintf(buf, sizeof(buf), "%d", fw);
            }
            firmware_date_ = buf;
        }
        return true;
    }

    WandererStatus pending_;  // the line parser's last parse; the reading thread only
    WandererStatus status_;   // guarded by the session's state lock
    // Firmware date (YYYY-MM-DD), captured once from the first valid frame and
    // cleared on disconnect; guarded by the session's state lock alongside status_.
    std::string firmware_date_;
    detail::StreamSession session_;  // last: its destructor joins the reader before the cache dies
};

// --- WandererProtocolWrapper public interface forwarding ---

WandererProtocolWrapper::WandererProtocolWrapper(util::TaskClock& clock) : impl_(std::make_unique<Impl>(clock)) {}

WandererProtocolWrapper::~WandererProtocolWrapper() = default;

std::string WandererProtocolWrapper::connect(const ConnectionConfig& config) { return impl_->connect(config); }

void WandererProtocolWrapper::disconnect() { impl_->disconnect(); }

bool WandererProtocolWrapper::is_connected() const { return impl_->is_connected(); }

WandererStatus WandererProtocolWrapper::get_status() const { return impl_->get_status(); }

std::optional<std::string> WandererProtocolWrapper::get_firmware_date() const { return impl_->get_firmware_date(); }

std::optional<std::string> WandererProtocolWrapper::link_fault() const { return impl_->link_fault(); }

bool WandererProtocolWrapper::link_alive() const { return impl_->link_alive(); }

std::optional<util::TaskClock::clock::time_point> WandererProtocolWrapper::consume_link_lost_at() {
    return impl_->consume_link_lost_at();
}

void WandererProtocolWrapper::open_cover() { impl_->open_cover(); }

void WandererProtocolWrapper::close_cover() { impl_->close_cover(); }

void WandererProtocolWrapper::set_brightness(int brightness) { impl_->set_brightness(brightness); }

void WandererProtocolWrapper::turn_off_light() { impl_->turn_off_light(); }

void WandererProtocolWrapper::set_byte_hook_for_testing(std::function<void(char)> hook) {
    impl_->set_byte_hook(std::move(hook));
}

const std::vector<std::string>& wanderer_cover_usb_tokens() {
    static const std::vector<std::string> tokens{"1a86", "CH340", "CH341", "USB_Serial"};
    return tokens;
}

}  // namespace alpacacore::vendor::wandererastro
