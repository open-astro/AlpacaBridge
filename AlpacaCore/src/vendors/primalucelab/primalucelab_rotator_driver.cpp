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
#include <alpacacore/util/device_description.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/stale_fault_loss.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/ttl_status_cache.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_rotator_driver.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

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
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return session_.consume_link_lost_at();
    }
    std::string get_name() const override { return "PrimaLuceLab ARCO"; }
    DeviceType get_device_type() const override { return DeviceType::Rotator; }
    std::string fallback_unique_id() const override { return "PRIMALUCELAB_ROTATOR_" + std::to_string(device_number_); }
    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        if (port_.empty()) return "PrimaLuceLab ARCO rotator";
        return util::describe_device("PrimaLuceLab ARCO rotator",
                                     {" on " + host_, " (" + std::string(util::short_port_name(port_)) + ")",
                                      serial_.empty() ? std::string() : ", SN " + serial_});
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
        if (connected && consume_pending_disconnect(get_connected())) return;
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
        (void)connected_link();
        // After a Sync or a move that is being sent: its angle was worked out in the direction set now.
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        const auto link = connected_link();
        ensure_link_healthy(*link);
        std::lock_guard<std::mutex> lock(mutex_);
        reverse_ = reverse;
    }

    bool get_is_moving() const override {
        const PrimaLuceRotatorStatus status = read_status();
        const auto now = clock_.now();
        std::lock_guard<std::mutex> lock(mutex_);
        // After the device read, so a unit unplugged after a missed move still becomes a lost link.
        throw_if_move_failed_locked();
        if (status.moving) {
            motion_.move_hold.clear();
            motion_.settle_hold.clear();
            motion_.settle_armed = false;
            return true;
        }
        if (!motion_.in_flight) return false;
        // Judged in the ARCO's own frame: a Sync, a Reverse change or a TargetPosition write during the move turns
        // nothing, so it does not make the move miss.
        const double off = angle_between(status.device_degrees, motion_.target_device);
        if (std::fabs(off) <= kArrivalToleranceDegrees) {
            end_move_locked();
            return false;
        }
        if (motion_.move_hold.active(now)) return true;  // the motor has not started yet
        // Stopped off the target, or never started: INDI gives the ARCO up to 3 s to settle.
        if (!motion_.settle_armed) {
            motion_.settle_hold.arm(now, kSettleHold);
            motion_.settle_armed = true;
        }
        if (motion_.settle_hold.active(now)) return true;
        move_failure_ = "ARCO stopped " + std::to_string(off) + " deg from the angle it was sent to (" +
                        std::to_string(motion_.target_device) + " deg in its own frame)";
        end_move_locked();
        ALPACA_LOG_WARN(kLog, move_failure_);
        throw AlpacaException(move_failure_, AlpacaError::DriverException);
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
        // Only for a stale fault: losing the link takes the I/O lock, and a move that waits for that lock must be
        // cancelled first.
        if (status_cache_.fault_stale()) lose_link_if_fault_stale(*link);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++motion_generation_;  // a move that waits, behind a Sync or for the wire, is not sent after this stop
            end_move_locked();     // a halted move does not settle; TargetPosition stays the last target
            move_failure_.clear();
        }
        seams_.halt_before_stop();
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
        start_move([this, position] {
            status_cache_.invalidate();  // relative to the live angle, not a frame up to one TTL old
            return wrap(get_position() + position);
        });
    }

    void move_absolute(double position) override {
        validate_angle(position);
        start_move([position] { return wrap(position); });
    }

    void move_mechanical(double position) override {
        validate_angle(position);
        start_move([this, position] {
            std::lock_guard<std::mutex> lock(mutex_);
            return wrap(wrap(position) + sync_offset_);
        });
    }

    void sync(double position) override {
        validate_angle(position);
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        (void)connected_link();
        // Held from the read to the new offset: no move, Reverse change or other Sync falls between. Halt does not
        // take it.
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        const auto link = connected_link();
        ensure_link_healthy(*link);
        status_cache_.invalidate();
        const double mechanical = get_mechanical_position();
        seams_.sync_before_apply();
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

    // The test seams, for seams_for_testing().
    PrimaLuceRotatorSeams& seams() { return seams_; }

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
                              util::stale_fault_reason(kCacheLabel, fault))) {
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

    // Every move: @p target_position reads what it needs and returns the Position (synced, in the current direction) to
    // turn to. The read and the send are one step under initiator_mutex_, so no Sync, Reverse change or other move
    // falls between. The ARCO is sent the angle in its own frame, inside its travel, so it never turns through its
    // +-180 stop.
    void start_move(const std::function<double()>& target_position) {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        std::uint64_t generation = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            generation = motion_generation_;
        }
        (void)connected_link();
        seams_.move_before_lock();
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        const auto link = connected_link();
        const double target = target_position();
        ensure_link_healthy(*link);
        double device_target = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            device_target = device_for_mechanical(wrap(target - sync_offset_), reverse_);
        }
        seams_.move_before_send();
        std::optional<Motion> replaced;  // set once the move is published
        // The unit never took this move, so one it replaced is still under way and still judged.
        const auto put_back = [&] {
            std::lock_guard<std::mutex> lock(mutex_);
            if (motion_generation_ == generation && replaced) motion_ = *replaced;
        };
        PrimaLuceAck ack = PrimaLuceAck::Silent;
        try {
            // Under the session's I/O lock: a Halt or Disconnect that came before this turn cancels the move, and one
            // that comes after it sends its stop after the move.
            ack = link->rotator_move(device_target, [&] {
                std::lock_guard<std::mutex> lock(mutex_);
                if (motion_generation_ != generation) {
                    if (!connected_.load()) throw AlpacaException("Rotator not connected", AlpacaError::NotConnected);
                    throw AlpacaException("The move was cancelled by a Halt or a Disconnect before it was sent",
                                          AlpacaError::InvalidOperation);
                }
                replaced = motion_;
                end_move_locked();
                move_failure_.clear();
                target_position_ = target;
                has_target_position_ = true;
                motion_.target_device = device_target;
                motion_.in_flight = true;
                motion_.move_hold.arm(clock_.now(), kMoveHold);
            });
        } catch (...) {
            // Not written: the unit never got it (#3922). Lost: nothing is in flight that this session can report.
            // Cancelled: the Halt or Disconnect has ended it.
            put_back();
            status_cache_.invalidate();
            throw;
        }
        status_cache_.invalidate();
        if (ack == PrimaLuceAck::Refused) {
            put_back();
            throw AlpacaException("The ARCO refused the move to " + std::to_string(target) + " deg",
                                  AlpacaError::DriverException);
        }
        // Silent or Unclear: no "done" came (logged by the link); the move is watched through the status frame.
    }

    // Caller holds mutex_. The failed-async rule (ascom-contract.instructions.md, issue #3913): a move that ended off
    // its target is raised by IsMoving until the next Move, Halt, Disconnect or Connect.
    void throw_if_move_failed_locked() const {
        if (!move_failure_.empty()) throw AlpacaException(move_failure_, AlpacaError::DriverException);
    }

    // Caller holds mutex_. The move is over (arrived, missed, halted, torn down).
    void end_move_locked() const { motion_ = Motion{}; }

    void teardown_locked() {
        connected_.store(false);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++motion_generation_;  // a move from this session is never sent in the next one
            end_move_locked();
            move_failure_.clear();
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
    // Lock order: transition_mutex_, initiator_mutex_, the status cache's mutex, the session's I/O lock, mutex_.
    std::mutex transition_mutex_;        // set_connected() against set_connected() only (#528)
    mutable std::mutex identity_mutex_;  // leaf: the description's parts
    std::string host_;
    std::string port_;
    std::string serial_;
    // Held over a whole Sync, a Reverse change, and the read and send of a move, so each sees one frame of the unit.
    // Never taken by Halt, a getter or set_connected().
    std::mutex initiator_mutex_;
    struct Motion {
        bool in_flight = false;      // a move of ours is under way to target_device
        double target_device = 0.0;  // the angle sent, in the ARCO's own frame
        util::HoldWindow move_hold;
        util::HoldWindow settle_hold;
        bool settle_armed = false;  // the settle window was armed for this stop
    };
    // Leaf state lock: the motion, its generation and failure, the target, Reverse and the Sync offset. Never held
    // across an exchange; taken in a before-send check under the session's I/O lock.
    mutable std::mutex mutex_;
    std::uint64_t motion_generation_ = 0;  // a Halt or a teardown cancels every move not sent yet
    mutable Motion motion_;
    mutable std::string move_failure_;  // the last move ended off its target; empty when none
    double target_position_ = 0.0;
    bool has_target_position_ = false;
    bool reverse_ = false;         // the client's Reverse; kept across a reconnect, not across a restart
    double sync_offset_ = 0.0;     // Position - MechanicalPosition; persisted by RotatorSyncOffsetStore
    PrimaLuceRotatorSeams seams_;  // test seams; empty in production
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

PrimaLuceRotatorSeams& seams_for_testing(RotatorDriver& driver) {
    return dynamic_cast<PrimaLuceRotatorDriver&>(driver).seams();
}

std::optional<util::TaskClock::clock::time_point> consume_primalucelab_rotator_link_lost_at_for_testing(
    RotatorDriver& driver) {
    return dynamic_cast<PrimaLuceRotatorDriver&>(driver).consume_link_lost_at_for_testing();
}

}  // namespace alpacacore::vendor::primalucelab
