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
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_protocol_wrapper.h>
#include <errno.h>
#include <termios.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>

#include "wandererastro_serial_scan.h"

namespace alpacacore::vendor::wandererastro {

namespace {

// Any version of the product whose handshake parses (#2204); a Mini gets the known name, the rest a generic one.
constexpr char kRotatorModelPrefix[] = "WandererRotator";
constexpr int MAX_TOKEN_LEN = 64;

// The motor sweeps roughly 1 degree per 240 ms (INDI reference constant); used
// only to extrapolate the reported angle while a move is in flight and to
// bound how long the completion monitor waits for the device's reply.
constexpr double kMsPerDegree = 240.0;

// The registry owner name for this wrapper's probe AND connected link
// (issue #1202), see enumerate_wanderer_rotator_ports().
constexpr const char* kSerialOwner = "WandererRotator";

// Each single read waits at most this long, the old VTIME=5 window. The fd is
// non-blocking (SerialLink) and every read is bounded by poll(), so a retune
// to VMIN=1/VTIME=0 by another program can no longer park the move monitor in
// read() and hang Disconnect (#1202).
constexpr int kReadWindowMs = 500;

// A read error that ends the connected link's read loop: the one serial rule (util::SerialLink, #2262: EIO, ENXIO,
// ENODEV, EBADF). The connected paths feed it to serial_link_.note_error(), which keeps the verdict on the link.
bool is_hangup_errno(int err) { return util::is_serial_loss_errno(err); }

// 19200 8N1 raw. HUPCL is cleared so DTR stays asserted on close: the CH340
// adapter asserts DTR on open, which pulses the rotator's MCU reset line;
// keeping DTR high across close means a subsequent reopen does not reset the
// controller again.
void configure_line(struct termios& tty) {
    util::make_raw_8n1(tty, B19200);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // keep DTR high on close — avoids CH340 MCU reset on reopen
}

// Read one 'A'-terminated token from the port, skipping CR/LF, within
// timeout_ms. Returns std::nullopt on timeout or read error.
//
// @p carry holds partial token bytes across calls: a token that arrives
// straddling a timeout boundary must NOT lose its already-read leading
// characters. Without this, the move-completion monitor (which polls in short
// windows for the whole multi-second move) intermittently dropped the leading
// digit or sign of the report ("136.02" -> "36.02", "-40.00" -> "40.00"),
// producing ConformU position failures of exactly +100/-90 degrees.
//
// @p read_errno receives the errno of a failing read. A hangup errno ends the
// read at once: the device is gone, and the caller loses the link (decision
// 0009 point 2(a), issue #1989).
std::optional<std::string> read_section(int fd, int timeout_ms, std::string& carry, int& read_errno) {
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
            read_errno = errno;
            if (is_hangup_errno(read_errno)) {
                break;
            }
            // Another persistent read error: the read window bounds only the
            // no-data path, so back off to avoid spinning for the whole window.
            // The partial token is kept: the bytes after the error continue it.
            ALPACA_LOG_DEBUG("WandererAstro",
                             "WandererRotator read failed (" + util::errno_string(read_errno) + "); retrying");
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
    carry = std::move(token);  // preserve the partial token for the next call
    return std::nullopt;
}

constexpr const char* kMoveFaultPositionNote =
    " Position is the last confirmed angle until the next move, Halt, Sync or reconnect";

// One 'A'-terminated field of the identity handshake, CR/LF skipped, within
// timeout_ms. A field of MAX_TOKEN_LEN + 1 bytes without its 'A' is Overflow:
// garbage, dropped and read past. Returns std::nullopt on timeout or hangup.
// The connected reader keeps read_section() for its carry across windows.
std::optional<std::string> read_handshake_section(int fd, int timeout_ms) {
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "A";
    spec.max_len = MAX_TOKEN_LEN + 1;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    // Checked per read: endless overlong input would otherwise keep the loop going past the deadline.
    while (std::chrono::steady_clock::now() < deadline) {
        util::ReadResult reply = util::read_until(fd, spec, deadline);
        if (reply.outcome == util::ReadOutcome::Terminator) {
            reply.bytes.pop_back();
            return std::move(reply.bytes);
        }
        if (reply.outcome != util::ReadOutcome::Overflow) {
            return std::nullopt;
        }
    }
    return std::nullopt;
}

// Past this many degrees either way of its zero a unit is reset at connect, like the INDI reference.
constexpr double kMaxCountDegrees = 400.0;

struct HandshakeResult {
    std::string model;
    int firmware = 0;
    double mechanical_angle = 0.0;  // degrees, signed, over every turn
    double backlash = 0.0;          // degrees
    bool reverse = false;
};

// Perform the "1500001" identity handshake on an already-configured fd.
// The reply is five 'A'-terminated fields:
//   <name>A<firmware>A<angle*1000>A<backlash>A<reverse>A
// Returns std::nullopt if the port does not answer like a WandererRotator.
//
// @p reset_angle null (a port scan): the angle is taken as it is and the unit is
// left alone. Otherwise an angle past 400 degrees either way triggers one
// "1500002" reset + re-handshake, and *reset_angle receives the angle the reset
// drops: the Sync offset is measured from the unit's zero, so the caller must
// add it (issue #3912). @p resets_left bounds that recovery: if the angle is
// STILL out of range the handshake fails cleanly instead of recursing forever
// (a device whose reset never takes effect would otherwise hang the connect
// path), and *reset_angle is cleared, since nothing was dropped.
std::optional<HandshakeResult> do_handshake(int fd, int timeout_ms, std::optional<double>* reset_angle,
                                            int resets_left = 1) {
    tcflush(fd, TCIOFLUSH);
    // The controller parses the bare digit string; no terminator is sent
    // (matches the INDI reference, which only appends '\n' to config commands).
    if (!util::tty_write_all(fd, std::string("1500001"))) {
        return std::nullopt;
    }
    auto name = read_handshake_section(fd, timeout_ms);
    if (!name.has_value() || name->empty()) {
        // One retry: the first write can race leftover garbage in the MCU's
        // command buffer (same retry the INDI reference performs).
        tcflush(fd, TCIOFLUSH);
        if (!util::tty_write_all(fd, std::string("1500001"))) {
            return std::nullopt;
        }
        name = read_handshake_section(fd, timeout_ms);
        if (!name.has_value() || name->empty()) {
            return std::nullopt;
        }
    }

    HandshakeResult result;
    result.model = *name;
    try {
        auto firmware = read_handshake_section(fd, timeout_ms);
        auto angle = read_handshake_section(fd, timeout_ms);
        auto backlash = read_handshake_section(fd, timeout_ms);
        auto reverse = read_handshake_section(fd, timeout_ms);
        if (!firmware || !angle || !backlash || !reverse) {
            return std::nullopt;
        }
        result.firmware = std::stoi(*firmware);
        const double raw_angle = std::stod(*angle);
        if (!std::isfinite(raw_angle)) {
            return std::nullopt;  // "nan" and "inf" parse as numbers
        }
        // Angle field format differs by firmware generation (verified on real
        // Mini V2 hardware, ConformU 2026-07-23): V1 firmware reports
        // (degrees * 1000) as a bare integer (the INDI convention); V2 reports
        // decimal degrees (token contains a '.'). Distinguish by the token text.
        const bool decimal_degrees = (angle->find('.') != std::string::npos);
        result.mechanical_angle = decimal_degrees ? raw_angle : raw_angle / 1000.0;
        if (reset_angle != nullptr && std::fabs(result.mechanical_angle) > kMaxCountDegrees) {
            reset_angle->reset();
            if (resets_left <= 0) {
                // The reset already ran and the angle is still implausible —
                // fail cleanly rather than resetting (and recursing) forever.
                ALPACA_LOG_WARN("WandererAstro",
                                "Rotator virtual mechanical angle still out of range after reset; handshake failed");
                return std::nullopt;
            }
            // Accumulated virtual angle is implausible — reset to zero like the
            // INDI reference, then re-handshake once for a consistent snapshot.
            const char reset_cmd[] = "1500002\n";
            if (!util::tty_write_all(fd, reset_cmd, sizeof(reset_cmd) - 1)) {
                return std::nullopt;
            }
            *reset_angle = result.mechanical_angle;
            ALPACA_LOG_WARN("WandererAstro", "Rotator virtual mechanical angle out of range; reset to zero");
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            return do_handshake(fd, timeout_ms, reset_angle, resets_left - 1);
        }
        result.backlash = std::stod(*backlash);
        result.reverse = (std::stod(*reverse) != 0.0);
    } catch (const std::exception&) {
        return std::nullopt;  // malformed numeric field
    }
    tcflush(fd, TCIFLUSH);
    return result;
}

// Open a candidate port, handshake, and report the model/firmware if it
// identifies a WandererRotator. Returns true on a positive identification.
bool probe_rotator_port(const std::string& port_path, RotatorPortInfo& info) {
    // The probe claim is held for exactly this function: a driver that claimed
    // the port first refuses the probe before it opens anything, so the probe
    // never injects a handshake into a connected device's command stream.
    std::string error;
    util::SerialLink probe =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_line, &error);
    if (!probe) {
        ALPACA_LOG_DEBUG("WandererAstro", "WandererRotator probe skipped " + port_path + ": " + error);
        return false;
    }
    tcflush(probe.fd(), TCIOFLUSH);

    // Opening a CH340 resets the MCU and a handshake written during its boot is lost, so the probe allows what a
    // manual connect does: the retry must land after the boot (#2203). It never resets the unit's count: a scan has
    // no Sync offset to correct for it (issue #3912).
    auto handshake = do_handshake(probe.fd(), RotatorConnectionConfig{}.serial_timeout_s * 1000, nullptr);

    // Put back the HUPCL-clear settings if anything changed them, so DTR stays
    // asserted across the close below.
    probe.restore_line_settings();
    probe.close();

    if (handshake.has_value() && handshake->model.rfind(kRotatorModelPrefix, 0) == 0) {
        info.port_path = port_path;
        info.model = handshake->model;
        info.firmware_version = handshake->firmware;
        return true;
    }
    return false;
}

catalog::AttachedDeviceRoots& scan_roots() {
    static catalog::AttachedDeviceRoots roots;
    return roots;
}

}  // namespace

void set_wanderer_rotator_scan_roots_for_testing(catalog::AttachedDeviceRoots roots) {
    scan_roots() = std::move(roots);
}

// The raw /dev/ttyUSBn fallback below has no by-id symlink name to filter
// on, so without this check it would open EVERY serial device on the box --
// unrelated FTDI dongles, GPS receivers, or a mount controller sharing the
// ttyUSB namespace -- not just CH340/CH341-class rotator hardware. Filters
// the raw fallback exactly as narrowly as the by-id loop below, and names
// the reason for each node it skips (issue #2212).
std::optional<std::string> detail::raw_rotator_skip_reason(const std::optional<util::UsbTtyDescriptor>& descriptor) {
    if (!descriptor) {
        return std::string("USB descriptor unreadable");
    }
    if (util::usb_tty_descriptor_matches(*descriptor, wanderer_rotator_usb_tokens())) {
        return std::nullopt;
    }
    return "not a CH340/CH341 device (vendor " + descriptor->vendor_id + ", product \"" + descriptor->product + "\")";
}

std::vector<RotatorPortInfo> enumerate_wanderer_rotator_ports(std::size_t max_results) {
    const catalog::AttachedDeviceRoots& roots = scan_roots();
    std::vector<RotatorPortInfo> results;

    // Resolved (canonical) paths already probed via by-id, so the raw-node
    // pass below never re-opens a port the by-id pass already tried.
    std::set<std::string> probed;

    const std::filesystem::path& serial_by_id = roots.serial_by_id;
    if (alpacacore::util::path_exists(serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(serial_by_id)) {
            if (results.size() >= max_results) break;  // the requested match is listed
            const std::string& name = sym.name;

            // WandererRotator boards use a CH340/CH341 USB-serial adapter (vendor 1a86).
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
            probe_msg.append(resolved).append(" (").append(name).append(") for WandererRotator...");
            ALPACA_LOG_INFO("WandererAstro", probe_msg);

            RotatorPortInfo info;
            if (probe_rotator_port(resolved, info)) {
                info.device_id = name;
                ALPACA_LOG_INFO("WandererAstro", "Found " + info.model + " on " + resolved + " (firmware " +
                                                     std::to_string(info.firmware_version) + ")");
                results.push_back(info);
            }
        }
    }

    // Always also probe raw /dev/ttyUSB* nodes directly, not only when
    // /dev/serial/by-id is absent. Generic CH340/CH341 adapters (used by
    // this rotator, and commonly also by other devices on the same box)
    // report identical descriptor strings with no per-device serial number,
    // so when two such adapters are plugged in at once, udev's by-id naming
    // collides and only ONE of them gets a symlink -- the other is silently
    // absent from by-id even though the directory itself exists, so the loop
    // above never sees it. Deduplicated by resolved canonical path so a port
    // already tried via by-id isn't opened (and reset) a second time.
    for (int i = 0; i < 10 && results.size() < max_results; ++i) {
        std::string port = (roots.dev / ("ttyUSB" + std::to_string(i))).string();
        if (!alpacacore::util::path_exists(port)) continue;

        std::error_code ec;
        std::string resolved = std::filesystem::canonical(port, ec).string();
        if (ec) continue;
        if (probed.count(resolved) != 0) continue;
        // Every existing node the descriptor filter drops gets one DEBUG line
        // (issue #2212), so a log tells a node that was never there from one
        // that was skipped. Missing nodes and by-id-probed ones stay quiet.
        if (const auto skip = detail::raw_rotator_skip_reason(
                alpacacore::util::read_raw_tty_usb_descriptor(resolved, roots.tty_class))) {
            ALPACA_LOG_DEBUG("WandererAstro", "WandererRotator scan skipped " + resolved + ": " + *skip);
            continue;
        }
        probed.insert(resolved);

        if (!detail::admit_serial_candidate(resolved, std::string(), kSerialOwner, results)) continue;
        ALPACA_LOG_INFO("WandererAstro", "Probing " + resolved + " for WandererRotator...");
        RotatorPortInfo info;
        if (probe_rotator_port(resolved, info)) {
            ALPACA_LOG_INFO("WandererAstro", "Found " + info.model + " on " + resolved + " (firmware " +
                                                 std::to_string(info.firmware_version) + ")");
            results.push_back(info);
        }
    }

    return results;
}

class WandererRotatorProtocolWrapper::Impl {
public:
    explicit Impl(util::TaskClock& clock) : clock_(clock) {}

    ~Impl() { disconnect(); }

    std::string connect(const RotatorConnectionConfig& config) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (connected_) {
            throw AlpacaException("WandererRotator already connected; call disconnect() first",
                                  AlpacaError::InvalidOperation);
        }
        config_ = config;
        open_serial_locked();

        auto handshake = do_handshake(serial_link_.fd(), config_.serial_timeout_s * 1000, &reset_angle_);
        if (!handshake.has_value() || handshake->model.rfind(kRotatorModelPrefix, 0) != 0) {
            const std::string found = handshake.has_value() ? (" (device reported '" + handshake->model + "')") : "";
            close_serial_locked();
            throw AlpacaException("No WandererRotator detected on " + config_.serial_port + found,
                                  AlpacaError::NotConnected);
        }
        if (handshake->firmware < kRotatorMiniMinFirmware) {
            close_serial_locked();
            throw AlpacaException("WandererRotator firmware " + std::to_string(handshake->firmware) +
                                      " is older than the minimum supported " +
                                      std::to_string(kRotatorMiniMinFirmware) + "; please upgrade the firmware",
                                  AlpacaError::NotConnected);
        }
        if (handshake->firmware < kRotatorMiniLatestFirmware) {
            ALPACA_LOG_INFO("WandererAstro", "WandererRotator firmware " + std::to_string(handshake->firmware) +
                                                 " is older than the latest release " +
                                                 std::to_string(kRotatorMiniLatestFirmware) +
                                                 "; WandererAstro's Firmware Upgrade Tool updates it");
        }

        // The relink consumes the loss stamp (decision 0009 rule 3) before the session opens: a getter's node check
        // that latches once it is open stamps this session's loss, and nothing after it may discard that (issue #3481).
        (void)link_lost_at_.consume();
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_ = RotatorState{};
            state_.valid = true;
            state_.model = handshake->model;
            state_.firmware_version = handshake->firmware;
            state_.mechanical_angle = handshake->mechanical_angle;
            state_.backlash = handshake->backlash;
            state_.reverse = handshake->reverse;
            firmware_date_ = format_firmware_date(handshake->firmware);
            loss_reason_.clear();
            link_lost_.store(false);
            session_open_ = true;
        }
        connected_ = true;
        ALPACA_LOG_INFO("WandererAstro", "Connected to " + handshake->model + " (firmware " +
                                             std::to_string(handshake->firmware) + ") on " + config_.serial_port);
        // A pull a getter's node check saw during this connect (issue #3481): before the session opened it latched
        // only the link, and after that its try_lock found io_mutex_ held. Either way the port is released here.
        if (serial_link_.lost()) {
            latch_loss_locked(serial_link_.fault());  // a no-op when the getter already latched it
            release_port_locked();
        }
        return handshake->model;
    }

    std::optional<double> consume_reset_angle() {
        std::lock_guard<std::mutex> lock(io_mutex_);
        return std::exchange(reset_angle_, std::nullopt);
    }

    void disconnect() {
        // Order matters (PR #148 review): mark disconnected under io_mutex_
        // FIRST so a concurrent move_relative() — which holds io_mutex_ for its
        // whole body and checks connected_ — can no longer spawn a fresh
        // monitor thread after we join. Then join WITHOUT holding io_mutex_
        // (the monitor locks it each iteration to fetch the fd, so joining
        // under the lock would deadlock), and only then close the fd — never
        // while a monitor that could still read it is alive.
        // The session closes with connected_ (issue #3481): a getter's node check that lands while the monitor is
        // joined below latches, stamps and logs nothing.
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            connected_ = false;
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            session_open_ = false;
        }
        stop_monitor();
        std::lock_guard<std::mutex> lock(io_mutex_);
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_ = RotatorState{};
            firmware_date_.clear();
            loss_reason_.clear();  // decision 0009 point 5: a Disconnect clears the loss reason
            link_lost_.store(false);
        }
        close_serial_locked();  // a no-op when a lost link already released the port
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(io_mutex_);
        return connected_;
    }

    // Never waits: the leaf state_mutex_ on the one call that latches, and a try_lock of io_mutex_ to release the
    // port. The rotator has no poll and is silent between moves, so a pull with no command under way fails nothing;
    // the node check finds it here, so Connected reads false at once (issue #3481, decision 0009 point 2a).
    bool link_alive() noexcept {
        if (serial_link_.note_unplugged()) {
            lose_unplugged_link();
        } else if (link_lost_.load()) {
            release_lost_port();
        }
        return !link_lost_.load();
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return link_lost_at_.consume(); }

    std::string link_fault() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return loss_reason_;
    }

    RotatorState get_state() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        RotatorState s = state_;
        if (s.moving) {
            s.mechanical_angle = extrapolated_angle_locked();
        }
        return s;
    }

    std::optional<std::string> get_firmware_date() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (firmware_date_.empty()) {
            return std::nullopt;
        }
        return firmware_date_;
    }

    void move_relative(double delta_degrees) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_connected_locked();
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            if (state_.moving) {
                throw AlpacaException("WandererRotator is already moving; halt first", AlpacaError::InvalidOperation);
            }
        }
        // The previous monitor has finished (moving == false) but may not have
        // been joined yet.
        join_monitor();
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_.completion_missing = false;
            state_.move_fault.clear();
        }

        const int steps = static_cast<int>(delta_degrees * kRotatorMiniStepsPerDegree);
        if (steps == 0) {
            return;  // sub-step request — nothing the hardware can do
        }
        const std::string cmd = std::to_string(steps + 1000000);
        const double commanded = static_cast<double>(steps) / kRotatorMiniStepsPerDegree;

        // The monitor thread exists before the command goes out, so a refused thread leaves the motor still (issue
        // #3912). It waits here until the write has gone, and ends without a read when it has not.
        std::promise<bool> written;
        monitor_running_.store(true);
        try {
            std::function<void()> body = [this, commanded, go = written.get_future().share()] {
                if (go.get()) {
                    monitor_move(commanded);
                }
            };
            monitor_thread_ = monitor_spawn_ ? monitor_spawn_(std::move(body)) : std::thread(std::move(body));
        } catch (const std::exception& error) {
            monitor_running_.store(false);
            throw AlpacaException(
                std::string("WandererRotator could not start the move's monitor thread, so no move was sent: ") +
                    error.what(),
                AlpacaError::DriverException);
        }
        try {
            tcflush(serial_link_.fd(), TCIFLUSH);  // stale completion bytes would fake an instant arrival
            write_command_locked(cmd, /*terminator=*/false);
        } catch (...) {
            written.set_value(false);
            stop_monitor();
            throw;
        }
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            move_start_angle_ = state_.mechanical_angle;
            move_delta_ = commanded;
            move_start_time_ = std::chrono::steady_clock::now();
            state_.moving = true;
        }
        monitor_reading_ = true;  // under io_mutex_, before the monitor can read the fd
        written.set_value(true);
    }

    void set_monitor_spawn(std::function<std::thread(std::function<void()>)> spawn) {
        monitor_spawn_ = std::move(spawn);
    }

    // Acknowledge a missing completion report (Sync does this: the client has
    // re-established where the rotator is).
    void clear_completion_missing() {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        state_.completion_missing = false;
        state_.move_fault.clear();
    }

    void halt() {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_connected_locked();
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_.completion_missing = false;
            state_.move_fault.clear();
            if (!state_.moving) {
                return;  // nothing in flight — ASCOM Halt when idle is a no-op
            }
        }
        // "Stop" is sent bare (no terminator), matching the INDI reference. The
        // controller decelerates and then reports its final angle; the monitor
        // thread picks that up and clears the moving flag.
        write_command_locked("Stop", /*terminator=*/false);
    }

    void set_reverse(bool reverse) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_connected_locked();
        ensure_not_moving("set reverse");
        write_command_locked(reverse ? "1700001" : "1700000", /*terminator=*/true);
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        state_.reverse = reverse;
    }

    void set_backlash(double degrees) {
        if (degrees < 0.0 || degrees > 3.0) {
            throw AlpacaException("Backlash must be within [0, 3] degrees, got " + std::to_string(degrees),
                                  AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_connected_locked();
        ensure_not_moving("set backlash");
        write_command_locked(std::to_string(static_cast<int>(degrees * 10.0) + 1600000), /*terminator=*/true);
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        state_.backlash = degrees;
    }

    void set_zero() {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_connected_locked();
        ensure_not_moving("set zero");
        write_command_locked("1500002", /*terminator=*/true);
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        state_.mechanical_angle = 0.0;
    }

private:
    // Caller holds io_mutex_. A loss a getter latched while a command held io_mutex_ is released by the next command
    // here (issue #3481).
    void ensure_connected_locked() {
        if (!connected_) {
            throw AlpacaException("WandererRotator not connected", AlpacaError::NotConnected);
        }
        if (link_lost_.load()) {
            release_port_locked();
            throw AlpacaException("WandererRotator link lost; Connect again once the rotator is back",
                                  AlpacaError::NotConnected);
        }
    }

    // Decision 0009 point 3 (issue #1989): the port is gone. Takes only the
    // leaf state_mutex_, so any thread may call it. Resets the cached state and
    // firmware date as disconnect() does and keeps the reason, then stores
    // link_lost_ in the same critical section, so only one caller latches and
    // stamps, and a node check that races a Disconnect (session_open_ false)
    // latches nothing (issue #3481). A move in flight keeps `moving` until its
    // monitor has released the port: move_relative() joins the monitor under
    // io_mutex_ only after it sees `moving` false, so the monitor must never
    // wait for io_mutex_ after clearing it. Returns true for the call that
    // latched.
    bool latch_loss(const std::string& reason) {
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            if (!session_open_ || link_lost_.load()) {
                return false;
            }
            const bool moving = state_.moving;
            state_ = RotatorState{};
            state_.moving = moving;
            firmware_date_.clear();
            loss_reason_ = reason;
            link_lost_.store(true);
        }
        // Decision 0009 rule 3: stamped once, on the task clock, by the call that latched the loss.
        link_lost_at_.note(clock_.now());
        return true;
    }

    // The loss under io_mutex_ (a command write, the monitor's exit, connect()). The caller releases the port.
    void latch_loss_locked(const std::string& reason) {
        if (latch_loss(reason)) {
            ALPACA_LOG_ERROR("WandererAstro", "WandererRotator link lost on " + config_.serial_port + ": " + reason +
                                                  " (port released)");
        }
    }

    // Caller holds io_mutex_ and the loss is latched. A move monitor that still
    // reads the fd, and has not yet taken io_mutex_ for its exit, sees the loss
    // there and releases the port on its way out; otherwise it is closed now.
    void release_port_locked() {
        if (monitor_reading_) {
            monitor_running_.store(false);
        } else {
            close_serial_locked();
        }
    }

    // note_unplugged() latched the link from a getter (issue #3481): latch the
    // session, stamp and log once, and release the port now unless a command,
    // the monitor or connect() holds io_mutex_ (then the next getter that finds
    // it free, the next command, the monitor's exit or connect()'s own check
    // releases it; decision 0009 rule 3). Never waits on io_mutex_ (decision
    // 0016), and no caller holds it: link_alive() has no caller inside this
    // wrapper. config_ is read only under io_mutex_.
    void lose_unplugged_link() noexcept {
        try {
            const std::string reason = serial_link_.fault();
            if (!latch_loss(reason)) {
                return;  // a Disconnect, a connect() not yet done, or a loss already latched owns the verdict
            }
            std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
            if (lock.owns_lock() && connected_ && link_lost_.load()) {
                ALPACA_LOG_ERROR("WandererAstro", "WandererRotator link lost on " + config_.serial_port + ": " +
                                                      reason + " (port released)");
                release_port_locked();
                return;
            }
            ALPACA_LOG_ERROR("WandererAstro", "WandererRotator link lost: " + reason + " (port released when free)");
        } catch (...) {  // NOLINT(bugprone-empty-catch): a getter must not throw
            // Past latch_loss() only the log can have failed: Connected reads false whatever it did. Before it (the
            // fault text copy), the session stays unlatched and the next command meets the dead fd.
        }
    }

    // A loss latched while io_mutex_ was busy (issue #3481): the holder may end without touching the dead fd (a
    // command whose write had already gone, connect() past its own check), so the next getter that finds io_mutex_
    // free releases the port, and so does the next command (ensure_connected_locked). Never waits on io_mutex_, and
    // nothing here throws (try_lock, the atomics and SerialLink::close() are noexcept), so it needs no catch.
    void release_lost_port() noexcept {
        std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
        if (lock.owns_lock() && connected_ && link_lost_.load() && serial_link_) {
            release_port_locked();
        }
    }

    void ensure_not_moving(const char* what) const {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        if (state_.moving) {
            throw AlpacaException(std::string("Cannot ") + what + " while the rotator is moving",
                                  AlpacaError::InvalidOperation);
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

    // Extrapolate the in-flight angle at ~1 degree / 240 ms toward the target.
    // Caller must hold state_mutex_.
    double extrapolated_angle_locked() const {
        const auto elapsed_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - move_start_time_)
                .count();
        const double travelled = static_cast<double>(elapsed_ms) / kMsPerDegree;
        if (travelled >= std::fabs(move_delta_)) {
            return move_start_angle_ + move_delta_;
        }
        return move_start_angle_ + std::copysign(travelled, move_delta_);
    }

    // Write an ASCII command. Caller must hold io_mutex_. terminator selects
    // whether a trailing '\n' is appended (config commands) or not (handshake /
    // move / stop), matching the INDI reference byte-for-byte.
    void write_command_locked(const std::string& code, bool terminator) {
        const std::string payload = terminator ? code + "\n" : code;
        ALPACA_LOG_TRACE("WandererAstro", "Rotator command: " + code);
        if (!serial_link_.write_all(payload)) {
            const int err = errno;
            if (serial_link_.lost()) {  // the link's verdict (#2262)
                const std::string reason = "Serial link lost (errno " + std::to_string(err) + ")";
                latch_loss_locked(reason);  // a no-op when a getter's node check latched it first (issue #3481)
                release_port_locked();
                throw AlpacaException("WandererRotator " + reason, AlpacaError::NotConnected);
            }
            throw AlpacaException("Serial write failed: " + util::errno_string(err), AlpacaError::DriverException);
        }
    }

    // Wait for the device's end-of-move report. The controller is silent while
    // the motor runs and then emits 'A'-terminated numeric token(s) whose last
    // value is (mechanicalAngle * 1000). A halt produces the same report early.
    void monitor_move(double commanded_degrees) {
        const auto expected_ms = static_cast<long long>(std::fabs(commanded_degrees) * kMsPerDegree);
        // Budget: the full sweep, plus deceleration/backlash slack, plus margin
        // for a halted-then-reported move. Beyond this the rotator is presumed
        // unpowered (DC in absent) — the serial link stays alive in that state.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(expected_ms * 2 + 5000);

        std::optional<std::string> last_token;
        std::string move_fault;
        std::string carry;    // partial-token bytes preserved across poll windows
        bool hangup = false;  // the port is gone (decision 0009 point 2(a))
        int hangup_errno = 0;
        // A loss a getter's node check latched (issue #3481) ends the wait too: its try_lock may have met this
        // monitor holding io_mutex_ for the fd, and the port is released at the exit below.
        while (monitor_running_.load() && !link_lost_.load() && std::chrono::steady_clock::now() < deadline) {
            // Open for the monitor's whole life: move_relative() starts it on an open port, a write that meets a
            // loss leaves the close to it (monitor_reading_), and disconnect() closes only after the join.
            int fd;
            {
                std::lock_guard<std::mutex> lock(io_mutex_);
                fd = serial_link_.fd();
            }
            // A bounded window (each read inside it is poll()-bounded too):
            // monitor_running_ is re-checked about once a second, so
            // disconnect()'s join returns promptly (#1202).
            int read_errno = 0;
            auto token = read_section(fd, 600, carry, read_errno);
            if (is_hangup_errno(read_errno) &&
                serial_link_.note_error(read_errno)) {  // the link's verdict (#2262); not after our own close
                hangup = true;
                hangup_errno = read_errno;
                break;
            }
            // Firmware 20261025 answers a refused move with a bare "NP\n" or "LIMIT\n" line
            // (INDI wanderer_rotator_base.cpp); it has no 'A', so it stays in carry.
            const std::string& reply = token.has_value() ? *token : carry;
            if (reply.rfind("NP", 0) == 0) {
                move_fault = "WandererRotator reported no motor power (NP); check the DC power supply." +
                             std::string(kMoveFaultPositionNote);
                ALPACA_LOG_WARN("WandererAstro", move_fault);
                break;
            }
            if (reply.rfind("LIMIT", 0) == 0) {
                move_fault = "WandererRotator refused the move: position limit reached (LIMIT)." +
                             std::string(kMoveFaultPositionNote);
                ALPACA_LOG_INFO("WandererAstro", move_fault);  // a client's target can cause this (0007 rule 9)
                break;
            }
            if (token.has_value() && !token->empty()) {
                ALPACA_LOG_TRACE("WandererAstro", "Rotator move report token: " + *token);
                try {
                    if (std::isfinite(std::stod(*token))) {  // keep only numeric tokens; "nan" and "inf" parse too
                        last_token = *token;
                    }
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): a non-numeric token is skipped
                    // non-numeric garbage on the wire — skip the token and keep
                    // listening for the real completion report.
                }
                continue;  // drain any follow-up token before declaring arrival
            }
            if (last_token.has_value()) {
                break;  // report received and the line went quiet — move done
            }
        }

        // Every exit takes io_mutex_ once, where a write path that met a loss
        // looks at monitor_reading_: the monitor stops reading the fd here, and
        // a loss latched before (by a write) or now (by its own hangup, unless
        // disconnect() is under way) releases the port here. The lock is
        // released before `moving` is cleared (issue #1989).
        bool lost = false;
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            monitor_reading_ = false;
            if (hangup && connected_ && !link_lost_.load()) {
                latch_loss_locked("Serial link lost (errno " + std::to_string(hangup_errno) + ")");
            }
            lost = link_lost_.load();
            if (lost) {
                close_serial_locked();
            }
        }

        std::lock_guard<std::mutex> state_lock(state_mutex_);
        if (lost) {
            // A lost link: no completion_missing and no arrival.
            state_.moving = false;
            return;
        }
        if (!move_fault.empty()) {
            state_.move_fault = move_fault;
        } else if (last_token.has_value()) {
            // Completion-report semantics differ by firmware generation
            // (verified on real Mini V2 hardware, ConformU 2026-07-23):
            //   - V1 (INDI convention): ABSOLUTE accumulated angle, signed, as
            //     a bare integer of (degrees * 1000).
            //   - V2: RELATIVE distance travelled in decimal degrees (the
            //     token contains a '.'), reported as a magnitude.
            // Distinguish by the token text, exactly like the handshake parse.
            const double value = std::stod(*last_token);
            if (last_token->find('.') != std::string::npos) {
                state_.mechanical_angle = move_start_angle_ + std::copysign(std::fabs(value), move_delta_);
            } else {
                state_.mechanical_angle = value / 1000.0;  // its sign is part of the angle (issue #3912)
            }
        } else if (monitor_running_.load()) {
            // No report inside the budget: the classic cause is missing DC power
            // (motor dead, MCU alive). The real angle is unknown, so keep the
            // last confirmed one (the move start) and let IsMoving report the
            // fault instead of claiming an arrival that never happened.
            state_.completion_missing = true;
            ALPACA_LOG_WARN(
                "WandererAstro",
                "Rotator move completion report not received; check DC power. Position kept at move start.");
        }
        state_.moving = false;
    }

    void stop_monitor() {
        monitor_running_.store(false);
        join_monitor();
    }

    void join_monitor() {
        if (monitor_thread_.joinable()) {
            monitor_thread_.join();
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
    mutable std::mutex state_mutex_;  // guards state_ + move bookkeeping + firmware_date_
    RotatorConnectionConfig config_;
    bool connected_ = false;
    // The count a connect() dropped when it reset the unit, until consume_reset_angle(); guarded by io_mutex_.
    std::optional<double> reset_angle_;

    RotatorState state_;
    std::string firmware_date_;  // YYYY-MM-DD, from the handshake
    // Decision 0009 (issue #1989): the loss reason for link_fault(), guarded by
    // state_mutex_; link_lost_ is the lock-free latch link_alive() reads,
    // written only under state_mutex_. Both are cleared by the next connect()
    // or disconnect(). No silence latch and no staleness bound: the rotator is
    // request/response and silent between moves, so an idle pull is found by
    // link_alive()'s node check (issue #3481) or the next command.
    std::string loss_reason_;
    std::atomic<bool> link_lost_{false};
    // True from connect()'s handshake to disconnect() (guarded by state_mutex_): a loss latches only inside a session.
    bool session_open_ = false;
    util::TaskClock& clock_;            // the loss stamp only; outlives the wrapper
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next connect()

    // In-flight move bookkeeping (guarded by state_mutex_).
    double move_start_angle_ = 0.0;
    double move_delta_ = 0.0;
    std::chrono::steady_clock::time_point move_start_time_{};

    std::atomic<bool> monitor_running_{false};
    std::thread monitor_thread_;
    std::function<std::thread(std::function<void()>)> monitor_spawn_;  // test seam; empty in production
    // True from a move's start until its monitor's exit takes io_mutex_
    // (guarded by io_mutex_): a write that meets a loss in that span leaves the
    // close to the monitor, which still reads the fd (issue #1989).
    bool monitor_reading_ = false;

    util::SerialLink serial_link_;  // the claimed, exclusively held port; guarded by io_mutex_
};

// --- WandererRotatorProtocolWrapper public interface forwarding ---

WandererRotatorProtocolWrapper::WandererRotatorProtocolWrapper(util::TaskClock& clock)
    : impl_(std::make_unique<Impl>(clock)) {}

WandererRotatorProtocolWrapper::~WandererRotatorProtocolWrapper() = default;

std::string WandererRotatorProtocolWrapper::connect(const RotatorConnectionConfig& config) {
    return impl_->connect(config);
}

std::optional<double> WandererRotatorProtocolWrapper::consume_reset_angle() { return impl_->consume_reset_angle(); }

void WandererRotatorProtocolWrapper::disconnect() { impl_->disconnect(); }

bool WandererRotatorProtocolWrapper::is_connected() const { return impl_->is_connected(); }

bool WandererRotatorProtocolWrapper::link_alive() const { return impl_->link_alive(); }

std::optional<util::TaskClock::clock::time_point> WandererRotatorProtocolWrapper::consume_link_lost_at() {
    return impl_->consume_link_lost_at();
}

std::string WandererRotatorProtocolWrapper::link_fault() const { return impl_->link_fault(); }

RotatorState WandererRotatorProtocolWrapper::get_state() const { return impl_->get_state(); }

std::optional<std::string> WandererRotatorProtocolWrapper::get_firmware_date() const {
    return impl_->get_firmware_date();
}

void WandererRotatorProtocolWrapper::move_relative(double delta_degrees) { impl_->move_relative(delta_degrees); }

void WandererRotatorProtocolWrapper::halt() { impl_->halt(); }

void WandererRotatorProtocolWrapper::clear_completion_missing() { impl_->clear_completion_missing(); }

void WandererRotatorProtocolWrapper::set_reverse(bool reverse) { impl_->set_reverse(reverse); }

void WandererRotatorProtocolWrapper::set_backlash(double degrees) { impl_->set_backlash(degrees); }

void WandererRotatorProtocolWrapper::set_zero() { impl_->set_zero(); }

void WandererRotatorProtocolWrapper::set_monitor_spawn_for_testing(
    std::function<std::thread(std::function<void()>)> spawn) {
    impl_->set_monitor_spawn(std::move(spawn));
}

const std::vector<std::string>& wanderer_rotator_usb_tokens() {
    static const std::vector<std::string> tokens{"1a86", "CH340", "CH341", "USB_Serial"};
    return tokens;
}

}  // namespace alpacacore::vendor::wandererastro
