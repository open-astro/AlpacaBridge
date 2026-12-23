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

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/wandererastro/wandererastro_covercalibrator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "wandererastro_serial_scan.h"

namespace alpacacore::vendor::wandererastro {

namespace {
// Issue #3380: a move that has not reached its angle by then is a failed move. A full travel takes 12.5 s on the
// bench unit (conformu/WandererAstro/WandererCover V4/Linux-arm64.txt), so a slow but working cover stays well
// inside it (#2181).
constexpr auto kMoveTimeout = std::chrono::seconds(120);
// Maximum flat panel PWM level per the WandererCover serial protocol.
constexpr int kMaxBrightness = 255;

// The first frame that surely began after a command sent while frame @p landed was the newest one here: the next one
// can already have been on the wire.
constexpr std::uint64_t first_frame_after(std::uint64_t landed) { return landed + 2; }
}  // namespace

class WandererCoverCalibratorDriver : public CoverCalibratorDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    enum class CoverTarget : std::uint8_t { None, Opening, Closing };

    WandererCoverCalibratorDriver(int device_number, ConnectionConfig config, util::TaskClock& clock,
                                  util::ConnectionResolver<ConnectionConfig> resolver = {})
        : AsyncConnectable("WandererAstro"),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          connected_(false),
          protocol_(clock),
          clock_(clock) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~WandererCoverCalibratorDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_.load()) {
            // Tear down directly rather than via the virtual set_connected(),
            // which must not be dispatched during destruction. The wrapper's
            // disconnect() does not throw: it joins its own thread, takes its
            // own locks and closes through the noexcept SerialLink::close().
            protocol_.disconnect();
            connected_.store(false);
        }
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        return unlisted_model_.load() ? "WandererAstro Cover Calibrator" : "WandererAstro WandererCover V4";
    }

    DeviceType get_device_type() const override { return DeviceType::CoverCalibrator; }

    std::string fallback_unique_id() const override {
        return "WANDERERASTRO_COVERCALIBRATOR_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "WandererAstro WandererCover V4 CoverCalibrator Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore WandererAstro CoverCalibrator Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Firmware date (YYYY-MM-DD), cached in the protocol wrapper from the first
    // streamed status frame and cleared there on disconnect. Surfaced in the web
    // UI only, never in DriverInfo. Cheap and non-blocking — no driver-side cache
    // to keep coherent and no status re-read/re-format per poll.
    std::optional<std::string> get_device_firmware() const override { return protocol_.get_firmware_date(); }

    // ICoverCalibratorV2 (ASCOM Platform 7): adds CoverMoving, CalibratorChanging,
    // Connecting and DeviceState, all of which this driver implements.
    int get_interface_version() const override { return 2; }

    // Connected follows the serial link (decision 0009, issue #1988): once the
    // wrapper has lost the link (a hangup, or a fault standing past
    // util::kLinkStalenessBound) it has released the port. Both reads are
    // lock-free.
    bool get_connected() const override { return connected_.load() && protocol_.link_alive(); }

    // Decision 0009 point 5: the fault text while faulted, the loss reason
    // after a loss until the next Connect or Disconnect.
    std::string get_link_fault() const override {
        const auto fault = protocol_.link_fault();
        return fault ? *fault : std::string{};
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return protocol_.consume_link_lost_at();
    }

    // The test seams, for seams_for_testing().
    WandererCoverCalibratorSeams& seams() { return seams_; }

    void set_connected(bool connected) override {
        // Serialize the whole connect/disconnect transition. Without this, two
        // threads racing to set the same target both pass the load() guard and
        // both run the body — e.g. concurrent disconnects would call
        // protocol_.disconnect() -> reader_thread_.join() twice on one thread
        // object (undefined behavior). Holding this for the duration also makes
        // the guard check-then-act atomic w.r.t. other transitions.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        const bool live = get_connected();
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down. The disconnect gate reads
        // the raw flag, so a lost link still runs the teardown; the connect
        // gate reads the link-aware value, so Connect over a lost link
        // reconnects (decision 0009 point 4, as the Gemini flat panel).
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        // Over a lost link the pending disconnect is consumed here without a
        // teardown, so the raw connected_ may stay true. That is harmless: the
        // port is already released, Connected reads false, and the next
        // Disconnect or Connect runs teardown().
        if (connected && consume_pending_disconnect(live)) {
            return;
        }
        if (connected ? live : !connected_.load()) {
            return;
        }
        if (connected) {
            if (connected_.load()) {
                teardown();  // a lost link: drop it before reconnecting, never reopen it as it was
            }
            // A saved serial entry with no port (#508 item 1) is registered so it stays listed;
            // refuse here, in words an operator can act on, instead of opening "".
            if (!resolver_ && config_.serial_port.empty()) {
                throw AlpacaException(
                    "WandererCover: portPath is required when connectionType is 'serial' (or use 'auto').",
                    AlpacaError::NotConnected);
            }
            const std::string model = detail::connect_serial(protocol_, config_, resolved_, resolver_);
            unlisted_model_.store(model.rfind("WandererCoverV4", 0) != 0);
            if (unlisted_model_.load()) {
                ALPACA_LOG_WARN("WandererAstro", "Cover reports an unlisted model '" + model + "'; unvalidated");
            }
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                commanded_ = CoverTarget::None;
                move_failed_ = false;
                // The panel is served from the stream from the first frame on, so one already lit reads Ready at its
                // brightness. The last command is kept: after a CalibratorOn(0) a dark panel stays Ready at 0
                // across a reconnect of the same device.
                calibrator_frame_ = 0;
            }
            if (!protocol_.link_alive()) {
                // The port died before the session was published: fail this
                // connect. disconnect() also clears the loss reason, so a
                // connect that never completed leaves get_link_fault() empty.
                protocol_.disconnect();
                throw AlpacaException("WandererCover link lost during connect", AlpacaError::NotConnected);
            }
            connected_.store(true);
            ALPACA_LOG_INFO("WandererAstro", "Cover connected");
        } else {
            teardown();
            ALPACA_LOG_INFO("WandererAstro", "Cover disconnected");
        }
    }

    // --- CoverCalibrator interface: calibrator ---

    int get_max_brightness() const override {
        ensure_connected();
        return kMaxBrightness;
    }

    int get_brightness() const override {
        ensure_connected();
        const WandererStatus s = protocol_.get_status();
        // A number cannot say "unknown" (issue #237). Checked after the snapshot, which a fault clears.
        ensure_link_up();
        std::lock_guard<std::mutex> lock(state_mutex_);
        return panel_locked(s).brightness;
    }

    CalibratorState get_calibrator_state() const override {
        ensure_connected();
        const bool faulted = protocol_.link_fault().has_value();
        const WandererStatus s = protocol_.get_status();  // not valid when a fault latched since that check
        if (faulted || !s.valid) {
            // A loss, not a fault, is NotConnected (see ensure_link_up()).
            ensure_connected();
            // The panel is unreachable: the commanded state is no longer
            // known to match it (issue #237). ASCOM has a word for that.
            return CalibratorState::Unknown;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        return panel_locked(s).ready ? CalibratorState::Ready : CalibratorState::Off;
    }

    bool get_calibrator_changing() const override {
        // Brightness changes take effect immediately; the calibrator is never
        // in a transient NotReady state. A faulted link throws, as
        // CalibratorState is Unknown then.
        ensure_connected();
        ensure_link_up();
        return false;
    }

    void calibrator_on(int brightness) override {
        // Brightness 0 is a VALID "on at zero brightness" request, NOT off:
        // ASCOM ICoverCalibratorV2 and ConformU require CalibratorOn(0) to
        // leave CalibratorState == Ready (ConformU's CoverCalibratorTester calls
        // TestCalibratorOn(0) and flags an issue if the state is anything but
        // Ready, and a separate issue if 0 throws InvalidValue). So 0 must
        // neither be rejected nor routed through CalibratorOff(). On this EL
        // panel brightness 0 is physically dark (PWM 0 == the off command 9999),
        // so CalibratorOn(0) and CalibratorOff() look identical at the hardware
        // but are intentionally distinct driver states (Ready@0 vs Off) per the
        // spec — a caller that wants illumination requests a non-zero brightness.
        // Only values outside [0, MaxBrightness] are invalid.
        //
        // Validate the range first so an out-of-range request is rejected with
        // InvalidValue regardless of connection state (ConformU exercises the
        // boundaries while connected; the order is equivalent there).
        if (brightness < 0 || brightness > kMaxBrightness) {
            throw AlpacaException("Brightness " + std::to_string(brightness) + " out of range [0, " +
                                      std::to_string(kMaxBrightness) + "]",
                                  AlpacaError::InvalidValue);
        }
        ensure_connected();
        ensure_link_up();
        // Hold state_mutex_ across the write so a concurrent calibrator_off()
        // can't interleave between the state update and the command (which would
        // leave the panel on while the driver reports Off, or vice versa).
        std::lock_guard<std::mutex> lock(state_mutex_);
        const int prev_brightness = commanded_brightness_;
        const bool prev_engaged = calibrator_engaged_;
        commanded_brightness_ = brightness;
        calibrator_engaged_ = true;  // "on" even at brightness 0 (ASCOM: Ready)
        try {
            protocol_.set_brightness(brightness);
        } catch (...) {
            // The command never reached the panel — restore the prior reported
            // state so the driver doesn't claim Ready at a brightness the panel
            // never applied.
            commanded_brightness_ = prev_brightness;
            calibrator_engaged_ = prev_engaged;
            throw;
        }
        calibrator_frame_ = first_frame_after(protocol_.get_status().frame);
    }

    void calibrator_off() override {
        ensure_connected();
        ensure_link_up();
        std::lock_guard<std::mutex> lock(state_mutex_);
        const int prev_brightness = commanded_brightness_;
        const bool prev_engaged = calibrator_engaged_;
        commanded_brightness_ = 0;
        calibrator_engaged_ = false;
        try {
            protocol_.turn_off_light();
        } catch (...) {
            commanded_brightness_ = prev_brightness;
            calibrator_engaged_ = prev_engaged;
            throw;
        }
        calibrator_frame_ = first_frame_after(protocol_.get_status().frame);
    }

    void set_brightness(int brightness) override {
        // Not part of the ASCOM HTTP surface (brightness is set via CalibratorOn),
        // but provided for completeness; mirrors calibrator_on validation.
        calibrator_on(brightness);
    }

    // --- CoverCalibrator interface: cover ---

    CoverState get_cover_state() const override {
        ensure_connected();
        const WandererStatus s = protocol_.get_status();
        std::lock_guard<std::mutex> lock(state_mutex_);
        return cover_state_locked(s);
    }

    bool get_cover_moving() const override {
        ensure_connected();
        // Derive from the same single status snapshot + the active target, the
        // way get_cover_state() does, rather than calling get_cover_state()
        // again — so a single caller gets a self-consistent CoverState /
        // CoverMoving pair. (Two *separate* HTTP reads of a moving cover are
        // still non-atomic by nature; DeviceState is the atomic snapshot.)
        const WandererStatus s = protocol_.get_status();
        // A faulted link and a failed move throw: false would say the cover is
        // still (decision 0030). Checked after the snapshot, which a fault clears.
        ensure_link_up();
        std::lock_guard<std::mutex> lock(state_mutex_);
        const CoverState state = cover_state_locked(s);
        if (move_failed_) {
            throw AlpacaException("WandererCover cover move failed: " + move_failure_text(),
                                  AlpacaError::DriverException);
        }
        return state == CoverState::Moving;
    }

    // Deliberately NO per-vendor get_device_state() override: per ascom-contract.instructions.md the
    // CoverCalibratorDriver base builds the DeviceState bag from these same
    // getters, DeviceState is intentionally non-atomic, and a single-lock vendor
    // override is explicitly disallowed (ASCOM doesn't require cross-property
    // atomicity; ConformU only checks per-property DeviceState↔GET consistency).

    void open_cover() override {
        ensure_connected();
        ensure_link_up();
        // Hold state_mutex_ across the write so the target and the command can't
        // be separated by a concurrent close_cover(): otherwise the last target
        // recorded could differ from the last command sent.
        // (Lock order is always state_mutex_ -> protocol mutex; the protocol
        // never calls back into the driver, so there's no deadlock. The write is
        // a fire-and-forget 5-byte send.)
        std::lock_guard<std::mutex> lock(state_mutex_);
        const CoverTarget prev = commanded_;
        commanded_ = CoverTarget::Opening;
        try {
            protocol_.open_cover();
        } catch (...) {
            commanded_ = prev;  // the command never reached the controller
            throw;
        }
        command_at_ = clock_.now();
        command_frame_ = first_frame_after(protocol_.get_status().frame);
        move_failed_ = false;
    }

    void close_cover() override {
        ensure_connected();
        ensure_link_up();
        std::lock_guard<std::mutex> lock(state_mutex_);
        const CoverTarget prev = commanded_;
        commanded_ = CoverTarget::Closing;
        try {
            protocol_.close_cover();
        } catch (...) {
            commanded_ = prev;
            throw;
        }
        command_at_ = clock_.now();
        command_frame_ = first_frame_after(protocol_.get_status().frame);
        move_failed_ = false;
    }

    // The WandererCover protocol has no halt command: the move goes on and
    // stays reported (decision 0030).
    void halt_cover() override {
        ensure_connected();
        throw AlpacaException("The WandererCover has no command to stop its cover", AlpacaError::MethodNotImplemented);
    }

private:
    // NotConnected while disconnected and once the link is lost (decision
    // 0009 point 3), before any cache or fault check is reached.
    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("WandererCover not connected", AlpacaError::NotConnected);
        }
        if (!protocol_.link_alive()) {
            throw AlpacaException("WandererCover link lost; Connect again once the cover is back",
                                  AlpacaError::NotConnected);
        }
    }

    // Driver state first, then the wrapper teardown (joins the reader, clears
    // the cached status, firmware date and loss reason, closes the port if the
    // loss has not already released it). Caller holds transition_mutex_.
    void teardown() {
        connected_.store(false);
        protocol_.disconnect();
    }

    // Issue #237: the status cache the reads are served from is only as good
    // as the link that fills it. While the wrapper has the link latched
    // faulted, the invalidated cache already makes CoverState read Unknown
    // (cover_state_locked); commands and Brightness throw DriverException
    // (Connected is still true, so not NotConnected) until frames resume.
    void ensure_link_up() const {
        if (const auto fault = protocol_.link_fault()) {
            // A loss that latched after ensure_connected() passed: the wrapper
            // stores its reason and link_lost_ under one lock, so link_alive()
            // is already false and this is NotConnected (decision 0009 point 3).
            ensure_connected();
            throw AlpacaException("WandererCover communications compromised: " + *fault, AlpacaError::DriverException);
        }
    }

    struct Panel {
        int brightness;
        bool ready;
    };

    // The panel as the cover streams it, so a light changed outside the driver is seen. The stream lags a command by
    // up to a second or two, but a client (and ConformU) reads Brightness and CalibratorState right after
    // CalibratorOn: until the first frame that surely began after the command, and on a cover that streams no
    // brightness, the commanded state stands. A dark panel is Ready only after CalibratorOn(0). Caller must hold
    // state_mutex_.
    Panel panel_locked(const WandererStatus& s) const {
        if (!s.valid || !s.has_brightness || s.frame < calibrator_frame_) {
            return {commanded_brightness_, calibrator_engaged_};
        }
        return {s.brightness, s.brightness > 0 || (calibrator_engaged_ && commanded_brightness_ == 0)};
    }

    // Cover-state computation from a status snapshot + the active command
    // target. Caller must hold state_mutex_. A move is over once a frame that
    // surely began after its command finds the cover at the wanted end; the
    // wrapper records that as the frame lands, so it needs no client read, and
    // from then on the angle alone gives the state: a later move from outside
    // the driver is not this one. No read changes the target, so repeated reads
    // of an idle cover always return the same value and get_cover_moving()
    // agrees with get_cover_state(). The one side effect is latching a
    // timed-out move as failed (see moving_or_failed_locked()), which only a
    // cover command or reconnect clears.
    CoverState cover_state_locked(const WandererStatus& s) const {
        if (move_failed_) {
            return CoverState::Error;
        }
        if (!s.valid) {
            return CoverState::Unknown;
        }
        if (commanded_ != CoverTarget::None &&
            (commanded_ == CoverTarget::Opening ? s.open_frame : s.closed_frame) < command_frame_) {
            return moving_or_failed_locked();
        }
        const bool at_close = cover_at_closed_end(s);
        const bool at_open = cover_at_open_end(s);
        // If the configured open/close angles are within tolerance of each
        // other (misconfigured hardware) a single position can match both. The
        // last command tells them apart; without one, report Unknown rather
        // than silently favouring Closed.
        if (at_close && at_open) {
            if (commanded_ == CoverTarget::None) return CoverState::Unknown;
            return commanded_ == CoverTarget::Opening ? CoverState::Open : CoverState::Closed;
        }
        if (at_close) return CoverState::Closed;
        return at_open ? CoverState::Open : CoverState::Unknown;
    }

    // A commanded move that has not arrived: Moving until kMoveTimeout, then a
    // failed move kept as CoverState::Error (ascom-contract.instructions.md, "A
    // failed async operation body keeps its error"). Caller must hold state_mutex_.
    CoverState moving_or_failed_locked() const {
        if (clock_.now() - command_at_ <= kMoveTimeout) {
            return CoverState::Moving;
        }
        move_failed_ = true;
        ALPACA_LOG_WARN("WandererAstro", "Cover move failed: " + move_failure_text());
        return CoverState::Error;
    }

    static std::string move_failure_text() {
        return "the cover did not reach its target angle within " + std::to_string(kMoveTimeout.count()) + " s";
    }

    int device_number_;
    WandererCoverCalibratorSeams seams_;  // test seams, bound in the constructor; empty in production
    ConnectionConfig config_;
    util::ConnectionResolver<ConnectionConfig> resolver_;
    bool resolved_ = false;
    std::atomic<bool> unlisted_model_{false};
    std::atomic<bool> connected_;
    WandererProtocolWrapper protocol_;
    util::TaskClock& clock_;

    mutable std::mutex state_mutex_;
    CoverTarget commanded_ = CoverTarget::None;
    util::TaskClock::clock::time_point command_at_{};  // when the last Open/Close reached the controller
    std::uint64_t command_frame_ = 0;                  // the first frame that can show that move's arrival
    mutable bool move_failed_ = false;                 // latched by a read once a move times out
    // The last CalibratorOn/Off, served until the lagging status stream shows it (panel_locked()).
    int commanded_brightness_ = 0;
    bool calibrator_engaged_ = false;
    std::uint64_t calibrator_frame_ = 0;  // the first frame that surely began after it

    std::mutex transition_mutex_;  // serializes set_connected() connect/disconnect transitions
};

std::unique_ptr<CoverCalibratorDriver> create_wandererastro_covercalibrator(int device_number,
                                                                            const std::string& serial_port,
                                                                            int baud_rate, util::TaskClock& clock) {
    ConnectionConfig config;
    config.type = ConnectionType::Serial;
    config.serial_port = serial_port;
    config.baud_rate = baud_rate;
    return std::make_unique<WandererCoverCalibratorDriver>(device_number, std::move(config), clock);
}

std::unique_ptr<CoverCalibratorDriver> create_wandererastro_covercalibrator_by_index(
    int device_number, int cover_index, const catalog::AttachedDeviceRoots& roots) {
    auto resolve = [cover_index, roots] {
        return detail::select_port<ConnectionConfig>(enumerate_wanderer_ports(roots), cover_index, "WandererCover",
                                                     "Cover");
    };
    return std::make_unique<WandererCoverCalibratorDriver>(device_number, ConnectionConfig{},
                                                           util::default_task_clock(), std::move(resolve));
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CoverCalibratorDriver& driver) {
    return dynamic_cast<WandererCoverCalibratorDriver&>(driver).consume_link_lost_at_for_testing();
}

WandererCoverCalibratorSeams& seams_for_testing(CoverCalibratorDriver& driver) {
    return dynamic_cast<WandererCoverCalibratorDriver&>(driver).seams();
}

}  // namespace alpacacore::vendor::wandererastro
