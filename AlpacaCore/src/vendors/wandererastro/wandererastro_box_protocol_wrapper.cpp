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
#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <termios.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "wandererastro_serial_scan.h"
#include "wandererastro_stream_session.h"

namespace alpacacore::vendor::wandererastro {

namespace {

constexpr int MAX_TOKEN_LEN = 64;

// Fields following the identity token in one status frame (firmware + 21
// values, per the INDI reference field order documented on BoxState).
constexpr int kBoxFrameFieldCount = 22;

// The controller streams unprompted (a frame every few seconds); this much
// silence means the link is dead, not slow (issue #237). Generous against the
// ~3.5 s frame period connect() already allows for, so a single dropped frame
// never trips it.
constexpr int kBoxLinkSilenceMs = 10000;

// The registry owner name for this wrapper's probe AND connected link
// (issue #1202), see enumerate_wandererbox_ports().
constexpr const char* kSerialOwner = "WandererBox";

// Dew point from DHT22 humidity/temperature via the Magnus formula — same
// expression as the INDI reference (and the vendor's WandererEmpire app).
// Undefined at 0% RH: the one caller passes a humidity above 0 only.
double magnus_dew_point(double temp_c, double humidity_pct) {
    const double gamma = (17.27 * temp_c) / (237.7 + temp_c) + std::log(humidity_pct / 100.0);
    return (237.7 * gamma) / (17.27 - gamma);
}

// 19200 8N1 raw. HUPCL is cleared so DTR stays asserted on close: the CH340
// adapter asserts DTR on open, which pulses the controller's MCU reset line;
// keeping DTR high across close means a subsequent reopen does not reset the
// controller again.
void configure_line(struct termios& tty) {
    util::make_raw_8n1(tty, B19200);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // keep DTR high on close — avoids CH340 MCU reset on reopen
}

// Parse the 22 fields that follow the identity token into a BoxState. Both
// callers pass exactly kBoxFrameFieldCount fields.
// Returns std::nullopt on any malformed numeric field.
std::optional<BoxState> parse_frame_fields(const std::vector<std::string>& f) {
    BoxState s;
    try {
        s.firmware_version = std::stoi(f[0]);
        s.probe_temps[0] = std::stod(f[1]);
        s.probe_temps[1] = std::stod(f[2]);
        s.probe_temps[2] = std::stod(f[3]);
        s.humidity = std::stod(f[4]);
        s.ambient_temp = std::stod(f[5]);
        s.total_current = std::stod(f[6]);
        s.v19_current = std::stod(f[7]);
        s.adj_current = std::stod(f[8]);
        s.input_voltage = std::stod(f[9]);
        s.usb31_1 = (std::stoi(f[10]) != 0);
        s.usb31_2 = (std::stoi(f[11]) != 0);
        s.usb31_3 = (std::stoi(f[12]) != 0);
        s.usb2_13 = (std::stoi(f[13]) != 0);
        s.usb2_46 = (std::stoi(f[14]) != 0);
        s.dc3_4 = (std::stoi(f[15]) != 0);
        s.dc5_pwm = std::stoi(f[16]);
        s.dc6_pwm = std::stoi(f[17]);
        s.dc7_pwm = std::stoi(f[18]);
        s.dc8_9 = (std::stoi(f[19]) != 0);
        s.dc10_11 = (std::stoi(f[20]) != 0);
        s.dc3_4_voltage = std::stod(f[21]) / 10.0;  // frame carries volts x 10
    } catch (const std::exception&) {
        return std::nullopt;
    }
    // The firmware streams literal "nan" for an absent/unread DHT22 sensor and
    // std::stod parses it as NaN. NaN cannot survive into the Alpaca layer:
    // nlohmann::json serializes NaN as JSON null, which crashes ConformU's
    // DeviceState parser (verified on real hardware, firmware 20250410). Map
    // non-finite readings to the DS18B20 "unconnected" convention (-127 degC)
    // for temperatures and to 0 for humidity/power values.
    for (auto& t : s.probe_temps) {
        if (!std::isfinite(t)) t = -127.0;
    }
    if (!std::isfinite(s.ambient_temp)) s.ambient_temp = -127.0;
    if (!std::isfinite(s.humidity)) s.humidity = 0.0;
    if (!std::isfinite(s.total_current)) s.total_current = 0.0;
    if (!std::isfinite(s.v19_current)) s.v19_current = 0.0;
    if (!std::isfinite(s.adj_current)) s.adj_current = 0.0;
    if (!std::isfinite(s.input_voltage)) s.input_voltage = 0.0;
    if (!std::isfinite(s.dc3_4_voltage)) s.dc3_4_voltage = 0.0;
    s.dew_point = (s.humidity > 0.0 && s.ambient_temp > -100.0)
                      ? magnus_dew_point(s.ambient_temp, s.humidity)
                      : -127.0;  // sensor absent — same unconnected convention
    if (!std::isfinite(s.dew_point)) s.dew_point = -127.0;
    s.valid = true;
    return s;
}

// Any Pro version whose frame parses (#2204); a Plus or other Box product has another frame layout.
bool is_box_model_token(const std::string& token) { return token.rfind("ZXWBPro", 0) == 0; }

// Listen on an already-configured fd for one complete status frame: wait for
// the identity token, then collect the following 22 fields. The controller
// streams continuously, so a bounded listen suffices.
std::optional<BoxState> await_frame(int fd, int timeout_ms) {
    std::string model;
    std::vector<std::string> fields;
    bool in_frame = false;
    // One read_until per 'A'-terminated token, CR/LF skipped. A token of
    // MAX_TOKEN_LEN + 1 bytes without its 'A' is Overflow: garbage, dropped
    // so the next token resynchronises.
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "A";
    spec.max_len = MAX_TOKEN_LEN + 1;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    // Checked per token: read_until() only times out on a quiet line, and a stream that never goes quiet would
    // otherwise keep the loop going past the deadline.
    while (std::chrono::steady_clock::now() < deadline) {
        const util::ReadResult reply = util::read_until(fd, spec, deadline);
        if (reply.outcome == util::ReadOutcome::Overflow) {
            continue;
        }
        if (reply.outcome != util::ReadOutcome::Terminator) {
            break;  // silent until the deadline, or the line is gone
        }
        const std::string token = reply.bytes.substr(0, reply.bytes.size() - 1);
        if (is_box_model_token(token)) {
            in_frame = true;
            fields.clear();
            model = token;
            continue;
        }
        if (!in_frame) {
            continue;  // mid-frame join — wait for the next identity token
        }
        fields.push_back(token);
        if (fields.size() == static_cast<std::size_t>(kBoxFrameFieldCount)) {
            auto state = parse_frame_fields(fields);
            if (state.has_value()) {
                state->model = model;
                return state;
            }
            in_frame = false;  // malformed — resynchronise on the next identity token
            fields.clear();
        }
    }
    return std::nullopt;
}

// Open a candidate port and listen for the streamed identity. Returns true on
// a positive identification. Fully passive.
bool probe_box_port(const std::string& port_path, BoxPortInfo& info) {
    // The probe claim is held for exactly this function: a driver that claimed
    // the port first refuses the probe before it opens anything, so the probe
    // never listens on a connected device's stream.
    std::string error;
    util::SerialLink probe =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_line, &error);
    if (!probe) {
        ALPACA_LOG_DEBUG("WandererAstro", "WandererBox probe skipped " + port_path + ": " + error);
        return false;
    }
    tcflush(probe.fd(), TCIOFLUSH);

    // 3.5 s covers one full frame period plus a mid-frame join.
    auto state = await_frame(probe.fd(), 3500);
    const auto read_at = std::chrono::steady_clock::now();

    // Put back the HUPCL-clear settings if anything changed them, so DTR stays
    // asserted across the close below.
    probe.restore_line_settings();
    probe.close();

    if (state.has_value()) {
        info.port_path = port_path;
        info.model = state->model;
        info.firmware_version = state->firmware_version;
        info.scan_frame = std::move(state);
        info.scan_frame_at = read_at;
        return true;
    }
    return false;
}

// The raw /dev/ttyUSBn fallback below has no by-id symlink name to filter
// on, so without this check it would open EVERY serial device on the box --
// unrelated FTDI dongles, GPS receivers, or a mount controller sharing the
// ttyUSB namespace -- not just CH340/CH341-class box hardware. Filters the
// raw fallback exactly as narrowly as the by-id loop below.
bool raw_port_looks_like_box_candidate(const std::string& port_path, const std::filesystem::path& tty_class_dir) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path, tty_class_dir);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, wandererbox_usb_tokens());
}

catalog::AttachedDeviceRoots& scan_roots() {
    static catalog::AttachedDeviceRoots roots;
    return roots;
}

}  // namespace

void set_wandererbox_scan_roots_for_testing(catalog::AttachedDeviceRoots roots) { scan_roots() = std::move(roots); }

std::vector<BoxPortInfo> enumerate_wandererbox_ports(std::size_t max_results) {
    const catalog::AttachedDeviceRoots& roots = scan_roots();
    std::vector<BoxPortInfo> results;

    // Resolved (canonical) paths already probed via by-id, so the raw-node
    // pass below never re-opens a port the by-id pass already tried.
    std::set<std::string> probed;

    const std::filesystem::path& serial_by_id = roots.serial_by_id;
    if (alpacacore::util::path_exists(serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(serial_by_id)) {
            if (results.size() >= max_results) break;  // the requested match is listed
            const std::string& name = sym.name;

            // WandererBox boards use a CH340/CH341 USB-serial adapter (vendor 1a86).
            bool is_candidate = (name.find("USB_Serial") != std::string::npos) ||
                                (name.find("CH340") != std::string::npos) ||
                                (name.find("CH341") != std::string::npos) || (name.find("1a86") != std::string::npos);
            if (!is_candidate) continue;

            // error_code overload: a device unplugged after the directory scan leaves
            // a dangling symlink; skip it instead of aborting the enumeration.
            std::error_code ec;
            std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (ec) continue;
            probed.insert(resolved);

            if (!detail::admit_serial_candidate(resolved, name, kSerialOwner, results)) continue;
            std::string probe_msg = "Probing ";
            probe_msg.append(resolved).append(" (").append(name).append(") for WandererBox Pro V3...");
            ALPACA_LOG_INFO("WandererAstro", probe_msg);

            BoxPortInfo info;
            if (probe_box_port(resolved, info)) {
                info.device_id = name;
                ALPACA_LOG_INFO("WandererAstro", "Found " + info.model + " on " + resolved + " (firmware " +
                                                     std::to_string(info.firmware_version) + ")");
                results.push_back(info);
            }
        }
    }

    // Always also probe raw /dev/ttyUSB* nodes directly, not only when
    // /dev/serial/by-id is absent. Generic CH340/CH341 adapters (used by
    // this box, and commonly also by other devices on the same box) report
    // identical descriptor strings with no per-device serial number, so when
    // two such adapters are plugged in at once, udev's by-id naming collides
    // and only ONE of them gets a symlink -- the other is silently absent
    // from by-id even though the directory itself exists, so the loop above
    // never sees it. Deduplicated by resolved canonical path so a port
    // already tried via by-id isn't opened (and reset) a second time.
    for (int i = 0; i < 10 && results.size() < max_results; ++i) {
        std::string port = (roots.dev / ("ttyUSB" + std::to_string(i))).string();
        if (!alpacacore::util::path_exists(port)) continue;

        std::error_code ec;
        std::string resolved = std::filesystem::canonical(port, ec).string();
        if (ec) continue;
        if (probed.count(resolved) != 0) continue;
        if (!raw_port_looks_like_box_candidate(resolved, roots.tty_class)) continue;
        probed.insert(resolved);

        if (!detail::admit_serial_candidate(resolved, std::string(), kSerialOwner, results)) continue;
        ALPACA_LOG_INFO("WandererAstro", "Probing " + resolved + " for WandererBox Pro V3...");
        BoxPortInfo info;
        if (probe_box_port(resolved, info)) {
            ALPACA_LOG_INFO("WandererAstro", "Found " + info.model + " on " + resolved + " (firmware " +
                                                 std::to_string(info.firmware_version) + ")");
            results.push_back(info);
        }
    }

    return results;
}

class WandererBoxProtocolWrapper::Impl {
public:
    explicit Impl(util::TaskClock& clock) : session_(clock, device()) {}

    std::string connect(const BoxConnectionConfig& config) {
        // The protocol is fixed at 19200 8N1; the session's line setup hardcodes
        // B19200, so reject any other configured rate instead of silently
        // ignoring it (the stored config value must not imply control it
        // doesn't have — PR #152 review).
        if (config.baud_rate != 19200) {
            throw AlpacaException("WandererBox baud rate is fixed at 19200, got " + std::to_string(config.baud_rate),
                                  AlpacaError::InvalidValue);
        }
        // The controller streams unprompted; wait up to the configured timeout
        // plus one frame period for the first complete frame, unless the
        // auto-detect scan's frame from this port is fresh enough to stand for it.
        const auto result = session_.handshake(
            config.serial_port, config.serial_timeout_s * 1000 + 3500, frame_parser(), [] { return true; },
            detail::scan_seed(config.scan_frame, config.scan_frame_at, pending_));
        if (result != detail::StreamSession::Handshake::Ready) {
            throw AlpacaException(
                "No WandererBox Pro V3 detected on " + config.serial_port + " (no status frame received)",
                AlpacaError::NotConnected);
        }
        const BoxState state = get_state();  // no reader yet: nothing else writes the cache
        if (state.firmware_version < kBoxCalibratedPowerMinFirmware) {
            // Not fatal (INDI behaviour): older firmware just lacks calibrated
            // current readings.
            ALPACA_LOG_WARN("WandererAstro", "WandererBox firmware " + std::to_string(state.firmware_version) +
                                                 " predates calibrated power readings (min " +
                                                 std::to_string(kBoxCalibratedPowerMinFirmware) +
                                                 "); consider a firmware upgrade");
        }
        session_.publish();
        ALPACA_LOG_INFO("WandererAstro", "Connected to " + state.model + " (firmware " +
                                             std::to_string(state.firmware_version) + ") on " + config.serial_port);
        return state.model;
    }

    void disconnect() { session_.disconnect(); }

    bool is_connected() const { return session_.is_connected(); }

    bool link_alive() const { return session_.link_alive(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return session_.consume_link_lost_at(); }

    std::optional<std::string> link_fault() const { return session_.link_fault(); }

    BoxState get_state() const {
        const auto lock = session_.lock_state();
        return state_;
    }

    std::optional<std::string> get_firmware_date() const {
        const auto lock = session_.lock_state();
        if (firmware_date_.empty()) {
            return std::nullopt;
        }
        return firmware_date_;
    }

    void set_dc3_4(bool on) { session_.send(on ? "101" : "100"); }

    void set_frame_hook(std::function<void()> hook) { session_.set_frame_hook(std::move(hook)); }

    void set_dc3_4_voltage(double volts) {
        if (volts < kBoxDc34VoltageMin || volts > kBoxDc34VoltageMax) {
            throw AlpacaException("DC3-4 voltage must be within [5.0, 13.2] V, got " + std::to_string(volts),
                                  AlpacaError::InvalidValue);
        }
        char cmd[8];
        std::snprintf(cmd, sizeof(cmd), "20%03d", static_cast<int>(std::lround(volts * 10.0)));
        session_.send(cmd);
    }

    void set_pwm(int channel, int value) {
        if (channel < 5 || channel > 7) {
            throw AlpacaException("PWM channel must be 5, 6 or 7, got " + std::to_string(channel),
                                  AlpacaError::InvalidValue);
        }
        if (value < 0 || value > kBoxPwmMax) {
            throw AlpacaException("PWM value must be within [0, 255], got " + std::to_string(value),
                                  AlpacaError::InvalidValue);
        }
        char cmd[8];
        std::snprintf(cmd, sizeof(cmd), "%d%03d", channel, value);
        session_.send(cmd);
    }

    void set_dc8_9(bool on) { session_.send(on ? "201" : "200"); }

    void set_dc10_11(bool on) { session_.send(on ? "211" : "210"); }

    void set_usb(int group, bool on) {
        // Command families 11x..15x: USB3.1-1, USB3.1-2, USB3.1-3,
        // USB2.0(1-3), USB2.0(4-6) — per the INDI reference.
        if (group < 0 || group > 4) {
            throw AlpacaException("USB group must be within [0, 4], got " + std::to_string(group),
                                  AlpacaError::InvalidValue);
        }
        const std::string cmd = std::to_string(11 + group) + (on ? "1" : "0");
        session_.send(cmd);
    }

private:
    detail::StreamDevice device() {
        return {
            .name = "WandererBox",
            .log_name = "WandererBox",
            .unit = "box",
            .fault_note = " and reads will fail",
            .serial_owner = kSerialOwner,
            .terminator = '\n',
            .land =
                [this] {
                    state_ = pending_;
                    firmware_date_ = format_firmware_date(pending_.firmware_version);
                    return true;
                },
            .clear =
                [this] {
                    state_ = BoxState{};
                    firmware_date_.clear();
                },
            .invalidate = [this] { state_.valid = false; },
            .silence_limit = [] { return std::chrono::milliseconds(kBoxLinkSilenceMs); },
        };
    }

    static std::string format_firmware_date(int fw) {
        const int year = fw / 10000;
        const int month = (fw / 100) % 100;
        const int day = fw % 100;
        char buf[16];
        if (month >= 1 && month <= 12 && day >= 1 && day <= 31) {
            std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d", year, month, day);
        } else {
            // Not a plausible YYYYMMDD — surface the raw integer instead of an
            // invalid date like 2024-13-99.
            std::snprintf(buf, sizeof(buf), "%d", fw);
        }
        return buf;
    }

    // The connection's frame parser: a rolling 'A'-terminated token stream (CR/LF skipped, an overlong token dropped)
    // that resynchronises on the identity token and collects 22 fields per frame. Runs on the reading thread (the
    // handshake's, then the reader's) with no lock held; a complete, well-formed frame waits in pending_ for land().
    std::function<bool(char)> frame_parser() {
        return [this, token = std::string{}, fields = std::vector<std::string>{}, model = std::string{},
                in_frame = false](char ch) mutable {
            if (ch == '\r' || ch == '\n') {
                return false;
            }
            if (ch != 'A') {
                token += ch;
                if (token.size() > MAX_TOKEN_LEN) {
                    token.clear();  // garbage — resynchronise on the next delimiter
                }
                return false;
            }
            std::string done;
            done.swap(token);
            if (is_box_model_token(done)) {
                in_frame = true;
                fields.clear();
                model = done;
                return false;
            }
            if (!in_frame) {
                return false;  // mid-frame join — wait for the next identity token
            }
            fields.push_back(done);
            if (fields.size() != static_cast<std::size_t>(kBoxFrameFieldCount)) {
                return false;
            }
            auto state = parse_frame_fields(fields);
            in_frame = false;
            fields.clear();
            if (!state.has_value()) {
                return false;  // malformed — resynchronise on the next identity token
            }
            state->model = model;
            pending_ = *state;
            return true;
        };
    }

    BoxState pending_;               // the frame parser's last frame; the reading thread only
    BoxState state_;                 // guarded by the session's state lock
    std::string firmware_date_;      // YYYY-MM-DD, from the status stream; guarded by the session's state lock
    detail::StreamSession session_;  // last: its destructor joins the reader before the cache dies
};

// --- WandererBoxProtocolWrapper public interface forwarding ---

WandererBoxProtocolWrapper::WandererBoxProtocolWrapper(util::TaskClock& clock) : impl_(std::make_unique<Impl>(clock)) {}

WandererBoxProtocolWrapper::~WandererBoxProtocolWrapper() = default;

std::string WandererBoxProtocolWrapper::connect(const BoxConnectionConfig& config) { return impl_->connect(config); }

void WandererBoxProtocolWrapper::disconnect() { impl_->disconnect(); }

bool WandererBoxProtocolWrapper::is_connected() const { return impl_->is_connected(); }

BoxState WandererBoxProtocolWrapper::get_state() const { return impl_->get_state(); }

std::optional<std::string> WandererBoxProtocolWrapper::get_firmware_date() const { return impl_->get_firmware_date(); }

std::optional<std::string> WandererBoxProtocolWrapper::link_fault() const { return impl_->link_fault(); }

bool WandererBoxProtocolWrapper::link_alive() const { return impl_->link_alive(); }

std::optional<util::TaskClock::clock::time_point> WandererBoxProtocolWrapper::consume_link_lost_at() {
    return impl_->consume_link_lost_at();
}

void WandererBoxProtocolWrapper::set_dc3_4(bool on) { impl_->set_dc3_4(on); }

void WandererBoxProtocolWrapper::set_dc3_4_voltage(double volts) { impl_->set_dc3_4_voltage(volts); }

void WandererBoxProtocolWrapper::set_pwm(int channel, int value) { impl_->set_pwm(channel, value); }

void WandererBoxProtocolWrapper::set_dc8_9(bool on) { impl_->set_dc8_9(on); }

void WandererBoxProtocolWrapper::set_dc10_11(bool on) { impl_->set_dc10_11(on); }

void WandererBoxProtocolWrapper::set_usb(int group, bool on) { impl_->set_usb(group, on); }

void WandererBoxProtocolWrapper::set_frame_hook_for_testing(std::function<void()> hook) {
    impl_->set_frame_hook(std::move(hook));
}

const std::vector<std::string>& wandererbox_usb_tokens() {
    static const std::vector<std::string> tokens{"1a86", "CH340", "CH341", "USB_Serial"};
    return tokens;
}

}  // namespace alpacacore::vendor::wandererastro
