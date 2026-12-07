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
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <errno.h>
#include <termios.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "wandererastro_serial_scan.h"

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

// Each single read waits at most this long, the old VTIME=5 window. The fd is
// non-blocking (SerialLink) and every read is bounded by poll(), so a retune
// to VMIN=1/VTIME=0 by another program can no longer park the reader in
// read() and hang Disconnect (#1202).
constexpr int kReadWindowMs = 500;

// Dew point from DHT22 humidity/temperature via the Magnus formula — same
// expression as the INDI reference (and the vendor's WandererEmpire app).
// Undefined at 0% RH: the one caller passes a humidity above 0 only.
double magnus_dew_point(double temp_c, double humidity_pct) {
    const double gamma = (17.27 * temp_c) / (237.7 + temp_c) + std::log(humidity_pct / 100.0);
    return (237.7 * gamma) / (17.27 - gamma);
}

// A read error that ends the connected link's read loop: the one serial rule (util::SerialLink, #2262: EIO, ENXIO,
// ENODEV, EBADF). The connected paths feed it to serial_link_.note_error(), which keeps the verdict on the link.
bool is_hangup_errno(int err) { return util::is_serial_loss_errno(err); }

// 19200 8N1 raw. HUPCL is cleared so DTR stays asserted on close: the CH340
// adapter asserts DTR on open, which pulses the controller's MCU reset line;
// keeping DTR high across close means a subsequent reopen does not reset the
// controller again.
void configure_line(struct termios& tty) {
    util::make_raw_8n1(tty, B19200);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // keep DTR high on close — avoids CH340 MCU reset on reopen
}

// Read one 'A'-terminated token from the port, skipping CR/LF, within
// timeout_ms. Returns std::nullopt on timeout or read error.
//
// @p carry holds partial token bytes across calls (a token straddling a poll
// window must not lose its leading characters — the rotator wrapper lesson).
// @p read_errno, when non-null, receives the errno of the last persistent
// read failure so the caller can name it in a link-fault reason (issue #237).
// A hangup errno ends the read at once: the device is gone, and the caller
// loses the link (decision 0009 point 2(a), issue #1988).
std::optional<std::string> read_token(int fd, int timeout_ms, std::string& carry, int* read_errno = nullptr) {
    std::string token = std::move(carry);
    carry.clear();
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() <
           timeout_ms) {
        char ch = 0;
        // Intentional bounded read under the caller's lock: poll() caps each
        // read at the read window whatever VMIN/VTIME the port carries.
        ssize_t r = util::tty_read(fd, &ch, 1, kReadWindowMs);
        if (r == 1) {
            if (ch == 'A') {
                return token;
            }
            if (ch == '\r' || ch == '\n') {
                continue;
            }
            token += ch;
            if (token.size() > MAX_TOKEN_LEN) {
                token.clear();  // garbage — resynchronise on the next delimiter
            }
        } else if (r < 0) {
            const int err = errno;
            if (read_errno != nullptr) *read_errno = err;
            if (is_hangup_errno(err)) {
                break;
            }
            // Another persistent read error: the read window bounds only the
            // no-data path, so back off to avoid spinning for the whole window.
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
    carry = std::move(token);  // preserve the partial token for the next call
    return std::nullopt;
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

    // Put back the HUPCL-clear settings if anything changed them, so DTR stays
    // asserted across the close below.
    probe.restore_line_settings();
    probe.close();

    if (state.has_value()) {
        info.port_path = port_path;
        info.model = state->model;
        info.firmware_version = state->firmware_version;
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

std::vector<BoxPortInfo> enumerate_wandererbox_ports() {
    const catalog::AttachedDeviceRoots& roots = scan_roots();
    std::vector<BoxPortInfo> results;

    // Resolved (canonical) paths already probed via by-id, so the raw-node
    // pass below never re-opens a port the by-id pass already tried.
    std::set<std::string> probed;

    const std::filesystem::path& serial_by_id = roots.serial_by_id;
    if (alpacacore::util::path_exists(serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(serial_by_id)) {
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
    for (int i = 0; i < 10; ++i) {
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
    explicit Impl(util::TaskClock& clock) : clock_(clock) {}

    ~Impl() { disconnect(); }

    std::string connect(const BoxConnectionConfig& config) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (connected_) {
            throw AlpacaException("WandererBox already connected; call disconnect() first",
                                  AlpacaError::InvalidOperation);
        }
        // The protocol is fixed at 19200 8N1; configure_line() hardcodes
        // B19200, so reject any other configured rate instead of silently
        // ignoring it (the stored config value must not imply control it
        // doesn't have — PR #152 review).
        if (config.baud_rate != 19200) {
            throw AlpacaException("WandererBox baud rate is fixed at 19200, got " + std::to_string(config.baud_rate),
                                  AlpacaError::InvalidValue);
        }
        config_ = config;
        open_serial_locked();

        // The controller streams unprompted; wait up to the configured timeout
        // plus one frame period for the first complete frame.
        auto state = await_frame(serial_link_.fd(), config_.serial_timeout_s * 1000 + 3500);
        if (!state.has_value()) {
            close_serial_locked();
            throw AlpacaException(
                "No WandererBox Pro V3 detected on " + config_.serial_port + " (no status frame received)",
                AlpacaError::NotConnected);
        }
        if (state->firmware_version < kBoxCalibratedPowerMinFirmware) {
            // Not fatal (INDI behaviour): older firmware just lacks calibrated
            // current readings.
            ALPACA_LOG_WARN("WandererAstro", "WandererBox firmware " + std::to_string(state->firmware_version) +
                                                 " predates calibrated power readings (min " +
                                                 std::to_string(kBoxCalibratedPowerMinFirmware) +
                                                 "); consider a firmware upgrade");
        }

        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_ = *state;
            firmware_date_ = format_firmware_date(state->firmware_version);
            link_.reset(clock_.now());
            loss_reason_.clear();
        }
        link_lost_.store(false);
        (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
        connected_ = true;
        reader_running_.store(true);
        reader_thread_ = std::thread([this] { reader_loop(); });
        ALPACA_LOG_INFO("WandererAstro", "Connected to " + state->model + " (firmware " +
                                             std::to_string(state->firmware_version) + ") on " + config_.serial_port);
        return state->model;
    }

    void disconnect() {
        // Mark disconnected under io_mutex_ FIRST so a concurrent command can
        // no longer write to the fd after we join. Then join WITHOUT holding
        // io_mutex_ (the reader locks it each iteration to fetch the fd), and
        // only then close the fd.
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            connected_ = false;
        }
        stop_reader();
        std::lock_guard<std::mutex> lock(io_mutex_);
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_ = BoxState{};
            firmware_date_.clear();
            link_.reset(clock_.now());
            loss_reason_.clear();  // decision 0009 point 5: a Disconnect clears the loss reason
        }
        close_serial_locked();  // a no-op after a lost link: the reader released the port
        link_lost_.store(false);
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(io_mutex_);
        return connected_;
    }

    bool link_alive() const { return !link_lost_.load(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return link_lost_at_.consume(); }

    std::optional<std::string> link_fault() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!loss_reason_.empty()) {
            return loss_reason_;
        }
        if (!link_.faulted()) {
            return std::nullopt;
        }
        return link_.fault();
    }

    BoxState get_state() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return state_;
    }

    std::optional<std::string> get_firmware_date() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (firmware_date_.empty()) {
            return std::nullopt;
        }
        return firmware_date_;
    }

    void set_dc3_4(bool on) { send_command(on ? "101" : "100"); }

    void set_frame_hook(std::function<void()> hook) { frame_hook_ = std::move(hook); }

    void set_dc3_4_voltage(double volts) {
        if (volts < kBoxDc34VoltageMin || volts > kBoxDc34VoltageMax) {
            throw AlpacaException("DC3-4 voltage must be within [5.0, 13.2] V, got " + std::to_string(volts),
                                  AlpacaError::InvalidValue);
        }
        char cmd[8];
        std::snprintf(cmd, sizeof(cmd), "20%03d", static_cast<int>(std::lround(volts * 10.0)));
        send_command(cmd);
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
        send_command(cmd);
    }

    void set_dc8_9(bool on) { send_command(on ? "201" : "200"); }

    void set_dc10_11(bool on) { send_command(on ? "211" : "210"); }

    void set_usb(int group, bool on) {
        // Command families 11x..15x: USB3.1-1, USB3.1-2, USB3.1-3,
        // USB2.0(1-3), USB2.0(4-6) — per the INDI reference.
        if (group < 0 || group > 4) {
            throw AlpacaException("USB group must be within [0, 4], got " + std::to_string(group),
                                  AlpacaError::InvalidValue);
        }
        const std::string cmd = std::to_string(11 + group) + (on ? "1" : "0");
        send_command(cmd);
    }

private:
    void ensure_connected_locked() const {
        if (!connected_) {
            throw AlpacaException("WandererBox not connected", AlpacaError::NotConnected);
        }
        if (link_lost_.load()) {
            throw AlpacaException("WandererBox link lost; Connect again once the box is back",
                                  AlpacaError::NotConnected);
        }
    }

    // Decision 0009 point 3 (issue #1988): the port is gone. Caller holds
    // io_mutex_ and connected_ is true. The cached state and firmware date are
    // cleared before link_lost_ is stored, both under state_mutex_, where the
    // reader re-checks link_lost_ before it stores a frame, so a frame that
    // races the loss never refills the cache. The reader stops and releases
    // the port on its way out (it is the only thread reading the fd, so a
    // writer never closes it underneath a read).
    void lose_link_locked(const std::string& reason) {
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_ = BoxState{};
            firmware_date_.clear();
            loss_reason_ = reason;
            // Decision 0009 rule 3: stamped once, on the task clock, by the call that latched the loss. Before the
            // latch shows, so a client that sees the loss and moves time finds the instant it happened.
            link_lost_at_.note(clock_.now());
            link_lost_.store(true);
        }
        reader_running_.store(false);
        ALPACA_LOG_ERROR("WandererAstro",
                         "WandererBox link lost on " + config_.serial_port + ": " + reason + " (port released)");
    }

    // The reader met a hangup or a fault that stood past the staleness bound.
    // After disconnect() has marked the wrapper disconnected nothing latches,
    // and a loss a command write already latched is kept as it is: one
    // reason, one log line.
    void end_link_from_reader(const std::string& reason) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (connected_ && !link_lost_.load()) {
            lose_link_locked(reason);
        }
    }

    void send_command(const std::string& code) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_connected_locked();
        const std::string payload = code + "\n";
        ALPACA_LOG_TRACE("WandererAstro", "Box command: " + code);
        if (!serial_link_.write_all(payload)) {
            const int err = errno;
            if (serial_link_.lost()) {  // the link's verdict (#2262)
                const std::string reason = "Serial link lost (errno " + std::to_string(err) + ")";
                lose_link_locked(reason);
                throw AlpacaException("WandererBox " + reason, AlpacaError::NotConnected);
            }
            throw AlpacaException("Serial write failed: " + util::errno_string(err), AlpacaError::DriverException);
        }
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

    // Consume the controller's continuous status stream: a rolling token
    // stream resynchronising on the identity token, collecting 22 fields per
    // frame and committing each complete, well-formed frame to the cache.
    void reader_loop() {
        std::string carry;  // partial-token bytes preserved across poll windows
        std::vector<std::string> fields;
        bool in_frame = false;
        while (reader_running_.load()) {
            // Open for the reader's whole life: connect() opens it first, and
            // disconnect() and a lost link close it only after the reader stops.
            int fd;
            {
                std::lock_guard<std::mutex> lock(io_mutex_);
                fd = serial_link_.fd();
            }
            int read_errno = 0;
            auto token = read_token(fd, 600, carry, &read_errno);
            if (is_hangup_errno(read_errno) &&
                serial_link_.note_error(read_errno)) {  // the link's verdict (#2262); not after our own close
                // The device is gone (decision 0009 point 2(a)): a lost link
                // at once, not a silence to wait out.
                end_link_from_reader("Serial link lost (errno " + std::to_string(read_errno) + ")");
                break;
            }
            if (read_errno != 0) {
                std::lock_guard<std::mutex> state_lock(state_mutex_);
                link_.note_read_error(read_errno);
            }
            if (check_link_silence(fd)) {
                break;  // the fault stood past the staleness bound: the link is lost
            }
            if (!token.has_value()) {
                continue;
            }
            if (is_box_model_token(*token)) {
                in_frame = true;
                fields.clear();
                continue;
            }
            if (!in_frame) {
                continue;
            }
            fields.push_back(*token);
            if (fields.size() == static_cast<std::size_t>(kBoxFrameFieldCount)) {
                auto state = parse_frame_fields(fields);
                in_frame = false;
                fields.clear();
                if (state.has_value()) {
                    if (frame_hook_) frame_hook_();
                    bool restored = false;
                    {
                        std::lock_guard<std::mutex> state_lock(state_mutex_);
                        if (link_lost_.load()) {
                            continue;  // a write met the loss: the cache stays cleared
                        }
                        state_ = *state;
                        firmware_date_ = format_firmware_date(state->firmware_version);
                        restored = link_.on_frame(clock_.now());
                    }
                    if (restored) {
                        ALPACA_LOG_INFO("WandererAstro",
                                        "WandererBox: serial link restored, status frames are flowing again");
                    }
                }
            }
        }
        if (link_lost_.load()) {
            // Release the port of a lost link here, on the one thread that
            // reads its fd (decision 0009 point 3). The next connect() or
            // disconnect() joins this thread.
            std::lock_guard<std::mutex> lock(io_mutex_);
            close_serial_locked();
        }
    }

    // Issue #237: latch a link fault after kBoxLinkSilenceMs without a frame.
    // The cache is invalidated (valid=false) and the driver refuses to serve
    // it until the next frame clears the latch in reader_loop(). On the
    // latching pass only, put back the line settings if another program
    // retuned the port (#1202): a stream arriving at the wrong baud never
    // times out a read, so tty_read()'s own restore would never run. A fault
    // that has stood for util::kLinkStalenessBound is a lost link (decision
    // 0009 point 2(b), issue #1988): returns true, and the reader stops. One
    // clock read per pass serves both checks.
    bool check_link_silence(int fd) {
        std::optional<std::string> latched;
        std::optional<std::string> stale;
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            const auto now = clock_.now();
            latched = link_.check_silence(now, std::chrono::milliseconds(kBoxLinkSilenceMs));
            if (latched.has_value()) {
                state_.valid = false;
            }
            if (link_.fault_stale(now)) {
                stale = link_.fault();
            }
        }
        if (latched.has_value()) {
            ALPACA_LOG_ERROR("WandererAstro",
                             "WandererBox: serial link faulted (" + *latched +
                                 "); cached status is invalid and reads will fail until frames resume");
            util::restore_serial_line_settings(fd);
        }
        if (stale.has_value()) {
            end_link_from_reader(*stale);
            return true;
        }
        return false;
    }

    void stop_reader() {
        reader_running_.store(false);
        if (reader_thread_.joinable()) {
            reader_thread_.join();
        }
    }

    void open_serial_locked() {
        // SerialLink claims the port before it opens it (a port another
        // connected device holds is refused untouched, a scan's probe is waited
        // for) and holds it exclusively until close_serial_locked() (#1202).
        std::string error;
        serial_link_ = util::SerialLink::open(config_.serial_port, util::SerialClaimKind::Link, kSerialOwner,
                                              configure_line, &error);
        if (!serial_link_) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        tcflush(serial_link_.fd(), TCIOFLUSH);
    }

    void close_serial_locked() {
        serial_link_.close();  // releases the port's claim with the fd
    }

    mutable std::mutex io_mutex_;     // guards serial fd + connected_/config_
    mutable std::mutex state_mutex_;  // guards state_ + firmware_date_
    BoxConnectionConfig config_;
    bool connected_ = false;

    BoxState state_;
    std::string firmware_date_;    // YYYY-MM-DD, from the status stream
    util::StreamLinkHealth link_;  // issue #237; guarded by state_mutex_
    util::TaskClock& clock_;       // link_ timing only (issue #730); outlives the wrapper
    // Decision 0009 (issue #1988): the loss reason for link_fault(), guarded by
    // state_mutex_; link_lost_ is the lock-free latch link_alive() reads. Both
    // are cleared by the next connect() or disconnect().
    std::string loss_reason_;
    std::atomic<bool> link_lost_{false};
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next connect()

    std::atomic<bool> reader_running_{false};
    std::thread reader_thread_;

    std::function<void()> frame_hook_;  // set_frame_hook_for_testing(); set before connect(), read by the reader
    util::SerialLink serial_link_;  // the claimed, exclusively held port; guarded by io_mutex_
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
