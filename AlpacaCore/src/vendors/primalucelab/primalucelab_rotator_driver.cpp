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
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/ttl_status_cache.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_rotator_driver.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "primalucelab_session.h"

namespace alpacacore::vendor::primalucelab {

namespace {

// IsMoving stays true from the MOVE_ABS until a frame shows the motor running or at its target (INDI waits 2 s).
constexpr auto kMoveHold = std::chrono::milliseconds(2000);
// INDI: a move can stop further off than the tolerance and settle within 3 s.
constexpr auto kSettleHold = std::chrono::milliseconds(3000);
constexpr auto kStatusTtl = std::chrono::milliseconds(150);
// 1 arcsec per step (PrimaLuceLab ARCO 2" product page).
constexpr double kStepSizeDegrees = 1.0 / 3600.0;
// INDI's arrival tolerance.
constexpr double kArrivalToleranceDegrees = 0.01;
constexpr const char* kCacheLabel = "PrimaLuceLab ARCO";  // the status cache's label, its fault text prefix
constexpr const char* kLog = "PrimaLuceLab";

double wrap(double degrees) { return util::wrap_degrees(degrees); }

// The signed distance between two angles, in (-180, 180].
double angle_between(double a, double b) {
    double d = std::fmod(a - b, 360.0);
    if (d > 180.0) d -= 360.0;
    if (d <= -180.0) d += 360.0;
    return d;
}

// The ARCO's frame is -180..+180, positive counter-clockwise looking from behind (INDI). MechanicalPosition is
// that angle in 0..360; Reverse mirrors it, as INDI's ReverseRotator does (the native REVERSE is not used).
double mechanical_of(double device_degrees, bool reversed) { return wrap(reversed ? -device_degrees : device_degrees); }

// The ARCO angle a mechanical angle is at, inside its -180..+180 travel.
double device_for_mechanical(double mechanical, bool reversed) {
    const double m = wrap(reversed ? -mechanical : mechanical);
    return m > 180.0 ? m - 360.0 : m;
}

}  // namespace

class PrimaLuceRotatorDriver : public RotatorDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    PrimaLuceRotatorDriver(int device_number, PrimaLuceConnectionConfig config,
                           util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock)
        : AsyncConnectable(kLog),
          clock_(clock),
          device_number_(device_number),
          session_(std::move(config), std::move(resolver), clock),
          status_cache_(kCacheLabel, kStatusTtl, 3, kLog, clock) {}

    ~PrimaLuceRotatorDriver() override {
        shutdown_connection();
        // The session holder member then drops this driver's hold on the link; the last holder closes the port.
    }

    int get_device_number() const override { return device_number_; }
    void set_hooks_for_testing(PrimaLuceMotionHooks hooks) { hooks_ = std::move(hooks); }
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return session_.consume_link_lost_at();
    }
    std::string get_name() const override { return "PrimaLuceLab ARCO"; }
    DeviceType get_device_type() const override { return DeviceType::Rotator; }
    std::string fallback_unique_id() const override { return "PRIMALUCELAB_ROTATOR_" + std::to_string(device_number_); }
    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        std::string d = "PrimaLuceLab ARCO rotator";
        if (!host_.empty()) d += " plugged into the " + host_;
        if (!port_.empty()) d += " (" + port_ + ")";
        if (!serial_.empty()) d += ", SN " + serial_;
        return d;
    }
    std::string get_driver_info() const override { return "AlpacaCore PrimaLuceLab ARCO Rotator Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 4; }

    bool get_connected() const override { return connected_.load() && session_.alive(); }
    std::string get_link_fault() const override {
        std::string lost = session_.link_fault();
        if (!lost.empty()) return lost;
        return status_cache_.fault();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        if (connected && consume_pending_disconnect(connected_.load())) return;
        if (connected ? connected_.load() && session_.alive() : !connected_.load()) return;

        if (!connected) {
            teardown_locked();
            ALPACA_LOG_INFO(kLog, "ARCO disconnected");
            return;
        }
        teardown_locked();
        (void)session_.consume_link_lost_at();  // the relink consumes the loss stamp (decision 0009 rule 3)
        std::shared_ptr<PrimaLuceLink> link = session_.open();
        {
            // The unit now on the port, even if the rest of the connect fails (the focuser driver's rule).
            std::lock_guard<std::mutex> lock(identity_mutex_);
            host_ = link->info().model.label;
            port_ = link->port();
            serial_.clear();
        }
        std::string arco_serial;
        try {
            // INDI enables a disabled ARCO port and warns it needs calibrating; this driver writes nothing to the
            // unit at connect and says what to do instead.
            if (!link->arco_enabled()) {
                throw AlpacaException("The " + std::string(link->info().model.label) + " on " + link->port() +
                                          " reports its ARCO port disabled. Enable and calibrate the ARCO in "
                                          "PrimaLuceLab's software, then Connect again.",
                                      AlpacaError::NotConnected);
            }
            arco_serial = link->arco_serial();
            const PrimaLuceRotatorStatus status = link->rotator_status();
            ALPACA_LOG_INFO(kLog, "ARCO connected on " + link->port() + " at " + std::to_string(status.device_degrees) +
                                      " deg (ARCO frame)");
        } catch (...) {
            link.reset();
            session_.close();
            throw;
        }
        // The Sync offset persists across reconnects and restarts (IRotatorV4, decision 0008), keyed by the
        // stored ID (decision 0018). A new driver has no legacy key to adopt.
        const double saved_offset = util::RotatorSyncOffsetStore::load(get_unique_id());
        {
            std::lock_guard<std::mutex> lock(identity_mutex_);
            serial_ = arco_serial;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            sync_offset_ = saved_offset;
        }
        status_cache_.reset();
        session_.publish(std::move(link));
        connected_.store(true);
    }

    // --- Rotator ---

    bool get_can_reverse() const override { return true; }

    // IRotatorV4: Reverse must be implemented. The ARCO's own REVERSE is not used (INDI: "it has some bugs"), so
    // Reverse is the driver's: it mirrors the angle read and the angle each move sends, and never reaches the wire.
    bool get_reverse() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        return reverse_;
    }

    void set_reverse(bool reverse) override {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        ensure_link_healthy(*link);
        std::lock_guard<std::mutex> lock(mutex_);
        reverse_ = reverse;
    }

    bool get_is_moving() const override {
        const PrimaLuceRotatorStatus status = read_status();
        const auto now = clock_.now();
        std::lock_guard<std::mutex> lock(mutex_);
        // Judged in the ARCO's own frame, against the angle sent: a Sync, a Reverse change or a TargetPosition write
        // during a move turns nothing, so it does not change the answer (#3913).
        const double off = angle_between(status.device_degrees, move_target_device_);
        const bool at_target = settle_on_target_ && std::fabs(off) <= kArrivalToleranceDegrees;
        if (status.moving) {
            move_hold_.clear();
            settle_hold_.clear();
            saw_moving_ = true;
            return true;
        }
        if (move_hold_.active(now)) {
            if (!at_target) return true;  // the motor has not started yet
            move_hold_.clear();
        }
        if (saw_moving_ && settle_on_target_ && !at_target) {
            // Stopped off the target: INDI gives the ARCO up to 3 s to settle.
            if (settle_hold_.until() == util::HoldWindow::mono::min()) settle_hold_.arm(now, kSettleHold);
            if (settle_hold_.active(now)) return true;
            ALPACA_LOG_WARN(kLog, "ARCO stopped " + std::to_string(off) + " deg from the angle it was sent to (" +
                                      std::to_string(move_target_device_) + " deg in its own frame)");
        }
        saw_moving_ = false;
        settle_hold_.clear();
        return false;
    }

    double get_mechanical_position() const override {
        const PrimaLuceRotatorStatus status = read_status();
        std::lock_guard<std::mutex> lock(mutex_);
        return mechanical_of(status.device_degrees, reverse_);
    }

    double get_position() const override {
        const PrimaLuceRotatorStatus status = read_status();
        std::lock_guard<std::mutex> lock(mutex_);
        return wrap(mechanical_of(status.device_degrees, reverse_) + sync_offset_);
    }

    double get_step_size() const override {
        ensure_connected();
        return kStepSizeDegrees;
    }

    double get_target_position() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        return has_target_position_ ? target_position_ : 0.0;
    }

    void set_target_position(double position) override {
        validate_angle(position);  // InvalidValue before NotConnected
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        target_position_ = wrap(position);
        has_target_position_ = true;
    }

    void halt() override {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        // Before the calls below wait for the wire, which a move may get first (#3922).
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++motion_generation_;
            end_move_locked();  // a halted move does not settle; TargetPosition stays the last target
        }
        if (hooks_.halt_before_stop) hooks_.halt_before_stop();
        lose_link_if_fault_stale(*link);
        // Sent even while a fault stands: a stop is never withheld. A latched fault still fails the call below.
        try {
            if (link->rotator_stop() == PrimaLuceAck::Refused) ALPACA_LOG_WARN(kLog, "ARCO refused MOT_STOP (Halt)");
        } catch (...) {
            status_cache_.invalidate();
            throw;
        }
        status_cache_.invalidate();
        throw_if_faulted();
    }

    void move(double position) override {
        // IRotator.Move: relative to the current Position.
        validate_angle(position);
        const std::uint64_t generation = motion_generation();
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        status_cache_.invalidate();  // relative to the live angle, not a frame up to one TTL old
        const double current = get_position();
        start_move(link, wrap(current + position), generation);
    }

    void move_absolute(double position) override {
        validate_angle(position);
        const std::uint64_t generation = motion_generation();
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        start_move(connected_link(), wrap(position), generation);
    }

    void move_mechanical(double position) override {
        validate_angle(position);
        const std::uint64_t generation = motion_generation();
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        double target = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            target = wrap(wrap(position) + sync_offset_);
        }
        start_move(link, target, generation);
    }

    void sync(double position) override {
        validate_angle(position);
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        ensure_link_healthy(*link);
        status_cache_.invalidate();
        const double mechanical = get_mechanical_position();
        const double new_offset = wrap(wrap(position) - mechanical);
        // IRotatorV4: the offset must persist. A Sync that cannot store it has failed, so it throws and keeps the
        // previous offset (decision 0008).
        if (!util::RotatorSyncOffsetStore::save(get_unique_id(), new_offset)) {
            throw AlpacaException(
                "PrimaLuceLab ARCO: Sync could not save the offset, so it was not applied. "
                "Check that the service can write config/rotator_sync_offsets.json.",
                AlpacaError::DriverException);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        sync_offset_ = new_offset;
        target_position_ = wrap(position);
        has_target_position_ = true;
    }

private:
    static void validate_angle(double position) {
        if (!std::isfinite(position))
            throw AlpacaException("Rotator position is not finite", AlpacaError::InvalidValue);
    }

    void ensure_connected() const {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        (void)connected_link();
    }

    // One read of the session: a Disconnect racing this call leaves either the whole link or none.
    std::shared_ptr<PrimaLuceLink> connected_link() const {
        auto link = connected_.load() ? session_.current() : nullptr;
        if (!link) throw AlpacaException("Rotator not connected", AlpacaError::NotConnected);
        if (!link->link_alive()) {
            throw AlpacaException("PrimaLuceLab link lost; Connect again once the focuser is back",
                                  AlpacaError::NotConnected);
        }
        return link;
    }

    PrimaLuceRotatorStatus read_status() const {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        try {
            return status_cache_.get([&link] { return link->rotator_status(); });
        } catch (const AlpacaException&) {
            lose_link_if_fault_stale(*link);
            throw;
        }
    }

    // Decision 0009 rule 2, as on the focuser: the loss is the session's, so the focuser reads Connected false too.
    void lose_link_if_fault_stale(PrimaLuceLink& link) const {
        const std::string fault = status_cache_.fault();
        if (link.lose_link_if([this] { return status_cache_.fault_stale(); },
                              "ARCO status fault stood for " + std::to_string(util::kLinkStalenessBound.count()) +
                                  " s with no good reply: " + fault)) {
            throw AlpacaException("PrimaLuceLab link lost; Connect again once the focuser is back",
                                  AlpacaError::NotConnected);
        }
    }

    void throw_if_faulted() const {
        if (const std::string fault = status_cache_.fault(); !fault.empty()) {
            throw AlpacaException(std::string(kCacheLabel) + " communications compromised: " + fault,
                                  AlpacaError::DriverException);
        }
    }

    void ensure_link_healthy(PrimaLuceLink& link) const {
        lose_link_if_fault_stale(link);
        throw_if_faulted();
    }

    // @p target is a Position (synced, in the current direction). The ARCO is sent the angle in its own frame,
    // inside its travel, so it never turns through its +-180 stop.
    // @p generation is motion_generation() at the start of the client's call.
    void start_move(const std::shared_ptr<PrimaLuceLink>& link, double target, std::uint64_t generation) {
        ensure_link_healthy(*link);
        double device_target = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            device_target = device_for_mechanical(wrap(target - sync_offset_), reverse_);
        }
        if (hooks_.move_before_send) hooks_.move_before_send();
        PrimaLuceAck ack = PrimaLuceAck::Silent;
        try {
            ack = link->rotator_move(device_target, [&] {
                std::lock_guard<std::mutex> lock(mutex_);
                throw_if_cancelled_locked(generation);
                target_position_ = target;
                has_target_position_ = true;
                move_target_device_ = device_target;
                settle_on_target_ = true;
                saw_moving_ = false;
                settle_hold_.clear();
                move_hold_.arm(clock_.now(), kMoveHold);
            });
        } catch (...) {
            clear_holds(generation);
            status_cache_.invalidate();
            throw;
        }
        status_cache_.invalidate();
        if (ack == PrimaLuceAck::Refused) {
            clear_holds(generation);
            throw AlpacaException("The ARCO refused the move to " + std::to_string(target) + " deg",
                                  AlpacaError::DriverException);
        }
        // Silent: the answer had no "done" (logged by the link); the move is watched through the status frame.
    }

    // Caller holds mutex_. Issue #3922: a Halt or a Disconnect since @p generation cancels the move, which is then
    // never sent. Called under the session's I/O lock, right before the command, so no stop can go out in between.
    void throw_if_cancelled_locked(std::uint64_t generation) const {
        if (generation == motion_generation_) return;
        if (!connected_.load()) throw AlpacaException("Rotator not connected", AlpacaError::NotConnected);
        throw AlpacaException("The move was cancelled by a Halt or a Disconnect before it was sent",
                              AlpacaError::InvalidOperation);
    }

    // The Halts and Disconnects so far. A move reads it before anything else.
    std::uint64_t motion_generation() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return motion_generation_;
    }

    // A move that failed or was refused. After a Halt or a Disconnect there is nothing of it left, and the state may
    // be a newer move's.
    void clear_holds(std::uint64_t generation) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (generation == motion_generation_) end_move_locked();
    }

    // Caller holds mutex_. No move is under way any more (halted, failed, refused, torn down).
    void end_move_locked() {
        move_hold_.clear();
        settle_hold_.clear();
        saw_moving_ = false;
        settle_on_target_ = false;
    }

    void teardown_locked() {
        connected_.store(false);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++motion_generation_;
            end_move_locked();
            has_target_position_ = false;
            target_position_ = 0.0;
        }
        status_cache_.reset();
        session_.close();
    }

    util::TaskClock& clock_;
    const int device_number_;
    detail::PrimaLuceSessionHolder session_;
    std::atomic<bool> connected_{false};
    std::mutex transition_mutex_;        // set_connected() against set_connected() only (#528)
    mutable std::mutex identity_mutex_;  // leaf: the description's parts
    std::string host_;
    std::string port_;
    std::string serial_;
    PrimaLuceMotionHooks hooks_;  // test seam, set before any other thread uses the driver
    // Leaf state lock: target, holds, Reverse and the Sync offset. Never held across an exchange; taken under the
    // session's I/O lock right before a move goes out.
    mutable std::mutex mutex_;
    mutable util::HoldWindow move_hold_;
    mutable util::HoldWindow settle_hold_;
    mutable bool saw_moving_ = false;
    double target_position_ = 0.0;
    bool has_target_position_ = false;
    double move_target_device_ = 0.0;      // the angle last sent, in the ARCO's own frame
    bool settle_on_target_ = false;        // a move went out to move_target_device_; Halt and a failed move clear it
    bool reverse_ = false;                 // the client's Reverse; kept across a reconnect, not across a restart
    double sync_offset_ = 0.0;             // Position - MechanicalPosition; persisted by RotatorSyncOffsetStore
    std::uint64_t motion_generation_ = 0;  // Halts and Disconnects so far; a move that sees it change is not sent
    mutable util::TtlStatusCache<PrimaLuceRotatorStatus> status_cache_;
};

std::unique_ptr<RotatorDriver> create_primalucelab_rotator(int device_number, const std::string& serial_port,
                                                           util::TaskClock& clock) {
    PrimaLuceConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<PrimaLuceRotatorDriver>(device_number, std::move(config),
                                                    util::ConnectionResolver<PrimaLuceConnectionConfig>{}, clock);
}

std::unique_ptr<RotatorDriver> create_primalucelab_rotator_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("PrimaLuceLab ARCO: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<PrimaLuceRotatorDriver>(device_number, PrimaLuceConnectionConfig{}, std::move(resolver),
                                                    clock);
}

std::unique_ptr<RotatorDriver> create_primalucelab_rotator_by_index(int device_number, int index,
                                                                    util::TaskClock& clock) {
    return create_primalucelab_rotator_deferred(
        device_number, [index] { return resolve_primalucelab_by_index(index); }, clock);
}

std::optional<util::TaskClock::clock::time_point> consume_primalucelab_rotator_link_lost_at_for_testing(
    RotatorDriver& driver) {
    return dynamic_cast<PrimaLuceRotatorDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_primalucelab_rotator_hooks_for_testing(RotatorDriver& driver, PrimaLuceMotionHooks hooks) {
    dynamic_cast<PrimaLuceRotatorDriver&>(driver).set_hooks_for_testing(std::move(hooks));
}

}  // namespace alpacacore::vendor::primalucelab
