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
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/device_description.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/stale_fault_loss.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/ttl_status_cache.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <optional>
#include <string>

#include "primalucelab_session.h"

namespace alpacacore::vendor::primalucelab {

namespace {

// IsMoving stays true from the GOTO until a frame shows the motor running or at its target, so a poll that lands
// before the motor starts never reads as arrived (INDI waits 2 s for the same reason).
constexpr auto kMoveHold = std::chrono::milliseconds(2000);
// The ESATTO ends a move in two stages: a run that stops a few hundred steps short, a pause, then a short final
// approach (ESATTO 2" LP: 216884, stopped, then 217418, the pause under 0.2 s). A stop short of the target is read as
// that pause for this long before it counts as the end of the move (an end stop, a stall).
constexpr auto kSettleHold = std::chrono::milliseconds(1500);
// A move that ends further than this from its target has failed: IsMoving raises it. Nearer is logged only: 10 steps
// is 0.34 microns on an ESATTO, far inside any focus zone.
// TODO(primalucelab): how close a good move lands is not measured on a rig; ConformU's moves landed on the step.
constexpr int kMissSteps = 10;
// A SESTO SENSO 3 SC that takes a GOTO 14 ms after the frame showing it at the last target runs the whole move at
// its final-approach creep speed (about 14 steps/s instead of 2500; fork rig 2026-12-12, #3600). A move that follows
// an arrival goes out no sooner than this after it; a script's there-and-back a few hundred ms apart ran at full speed.
constexpr auto kArrivalQuiet = std::chrono::milliseconds(250);
// After MOT_STOP an ESATTO (3.05.28) keeps every position key on a stale value, the start of a short move included,
// until a get of ABS_POS once it has stopped (fork rig 2026-12-19, #3599). After a Halt the driver sends that get on
// the first stopped frame, and IsMoving stays true until stopped frames have shown one position for kHaltSettle, or
// kHaltSettleLimit has passed.
constexpr auto kHaltSettle = std::chrono::milliseconds(500);
constexpr auto kHaltSettleLimit = std::chrono::milliseconds(5000);
// The vendor driver caches replies for 200 ms; a status frame is two exchanges.
constexpr auto kStatusTtl = std::chrono::milliseconds(150);
constexpr auto kTemperatureTtl = std::chrono::seconds(2);
constexpr const char* kCacheLabel = "PrimaLuceLab focuser";  // the status cache's label, its fault text prefix
constexpr const char* kLog = "PrimaLuceLab";

}  // namespace

class PrimaLuceFocuserDriver : public FocuserDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    PrimaLuceFocuserDriver(int device_number, PrimaLuceConnectionConfig config,
                           util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock)
        : AsyncConnectable(kLog),
          clock_(clock),
          device_number_(device_number),
          session_(std::move(config), std::move(resolver), clock),
          status_cache_(kCacheLabel, kStatusTtl, 3, kLog, clock),
          temperature_cache_(std::string(kCacheLabel) + " temperature", kTemperatureTtl, 3, kLog, clock) {}

    ~PrimaLuceFocuserDriver() override {
        // Blocks new connection tasks and joins the one in flight: first, before the members it touches go.
        shutdown_connection();
        // The session holder member then drops this driver's hold on the link; the last holder closes the port.
    }

    int get_device_number() const override { return device_number_; }
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return session_.consume_link_lost_at();
    }
    // Brand and model; the model is the unit's MODNAME, learned at the first connect and kept after a
    // disconnect so the name does not flip back (the iOptron iEAF lesson).
    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        return modname_.empty() ? std::string("PrimaLuceLab Focuser") : util::branded_name("PrimaLuceLab", modname_);
    }
    DeviceType get_device_type() const override { return DeviceType::Focuser; }
    std::string fallback_unique_id() const override { return "PRIMALUCELAB_FOCUSER_" + std::to_string(device_number_); }
    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        if (port_.empty()) return "PrimaLuceLab focuser over USB serial";
        return util::describe_device("PrimaLuceLab focuser", {" on " + std::string(util::short_port_name(port_)),
                                                              serial_.empty() ? std::string() : ", SN " + serial_});
    }
    std::string get_driver_info() const override { return "AlpacaCore PrimaLuceLab Focuser Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 4; }

    // Web UI only, never DriverInfo. Read from the session's connect-time info; hidden once the link is lost.
    std::optional<std::string> get_device_firmware() const override {
        if (!connected_.load()) return std::nullopt;
        const auto link = session_.current();
        if (!link || !link->link_alive() || link->info().firmware.empty()) return std::nullopt;
        return link->info().firmware;
    }

    // Lock-free (decision 0016 rule 3): the flag and the session's loss latch.
    bool get_connected() const override { return connected_.load() && session_.alive(); }
    // Decision 0009 rules 1 and 5: the session's loss reason, kept after a loss, else the status fault the cache
    // latched (Connected stays true). Both are leaf-mutex reads; neither waits on the wire.
    std::string get_link_fault() const override {
        std::string lost = session_.link_fault();
        if (!lost.empty()) return lost;
        return status_cache_.fault();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // Whole transitions are serialized against each other (#528); getters never take this lock.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        if (connected && consume_pending_disconnect(get_connected())) return;
        // Connect over a lost link reconnects (decision 0009 rule 4); a disconnect after a loss still tears down.
        if (connected ? connected_.load() && session_.alive() : !connected_.load()) return;

        if (!connected) {
            teardown_locked();
            ALPACA_LOG_INFO(kLog, "Focuser disconnected");
            return;
        }
        teardown_locked();
        (void)session_.consume_link_lost_at();  // the relink consumes the loss stamp (decision 0009 rule 3)
        std::shared_ptr<PrimaLuceLink> link = session_.open();
        {
            // The unit now on the port, even if the rest of the connect fails: Name and Description never name
            // the unit that was there before (a SESTO SENSO 3 SC refused its travel and the ESATTO 2 it replaced
            // was still named, fork rig 2026-12-06).
            std::lock_guard<std::mutex> lock(identity_mutex_);
            modname_ = link->info().submodel.empty() ? link->info().modname : link->info().submodel;
            serial_ = link->info().serial;
            port_ = link->port();
        }
        std::int32_t max_step = 0;
        PrimaLuceFocuserStatus status{};
        std::optional<double> temperature;
        try {
            // The travel from the unit's last calibration: the vendor driver's MaxStep and MaxIncrement.
            max_step = link->focuser_max_position();
            if (max_step <= 0) {
                throw AlpacaException(link->info().modname + " on " + link->port() +
                                          " reports no calibrated travel (CAL_MAXPOS 0). Calibrate it in "
                                          "PrimaLuceLab's software, then Connect again.",
                                      AlpacaError::NotConnected);
            }
            // One frame before Connected is published, so every getter has an answer.
            status = link->focuser_status();
            // The temperature too, which also settles whether an external probe is plugged in: the first
            // DeviceState after Connect then serves it from the cache, and a later reading costs one exchange,
            // not two. A SESTO SENSO 3 SC answers each get in about 35 ms, and a cold DeviceState's three
            // exchanges took 0.10-0.135 s, past ConformU's 0.1 s target (fork rig 2026-12-13, #3620).
            temperature = link->focuser_temperature();
            ALPACA_LOG_INFO(kLog, link->info().modname + " focuser connected on " + link->port() + " at step " +
                                      std::to_string(status.position) + " of " + std::to_string(max_step));
        } catch (...) {
            link.reset();
            session_.close();
            throw;
        }
        max_step_.store(max_step);
        step_size_.store(primalucelab_step_size_microns(link->info().modname).value_or(0.0));
        status_cache_.reset();
        temperature_cache_.reset();
        (void)status_cache_.get([&status] { return status; });
        (void)temperature_cache_.get([&temperature] { return temperature; });
        session_.publish(std::move(link));
        connected_.store(true);
    }

    // --- Focuser ---

    bool get_absolute() const override { return true; }

    bool get_is_moving() const override {
        PrimaLuceFocuserStatus status = read_status();
        if (!status.moving && claim_halt_refresh()) {
            refresh_position_after_halt();
            status = read_status();
        }
        const auto now = clock_.now();
        std::lock_guard<std::mutex> lock(mutex_);
        // After the device read, so a unit unplugged after a missed move still becomes a lost link.
        throw_if_move_failed_locked();
        if (status.moving) {
            motion_.move_hold.clear();  // the motor started: the start hold has done its job
            motion_.settle_hold.clear();
            motion_.settle_armed = false;
            motion_.halt_stop_seen.reset();  // still braking after a Halt: the stopped position is not in yet
            return true;
        }
        if (motion_.halt_settling) return halt_settling_locked(status.position, now);
        if (!motion_.has_target) return false;  // no move of ours in flight (connected idle, or after Halt)
        if (status.position == motion_.target) {
            end_move_locked();
            arrived_at_ = now;
            return false;
        }
        // Not started yet: the start hold answers until the motor runs or its deadline passes.
        if (motion_.move_hold.active(now)) return true;
        // Stopped short: the pause before the ESATTO's final approach, until the settle window ends.
        if (!motion_.settle_armed) {
            motion_.settle_hold.arm(now, kSettleHold);
            motion_.settle_armed = true;
        }
        if (motion_.settle_hold.active(now)) return true;
        const int off = motion_.target - status.position;
        const std::string miss = "Focuser stopped at " + std::to_string(status.position) + ", " + std::to_string(off) +
                                 " steps from the target " + std::to_string(motion_.target);
        ALPACA_LOG_WARN(kLog, miss);
        end_move_locked();
        if (std::abs(off) > kMissSteps) move_failure_ = miss;
        throw_if_move_failed_locked();
        return false;
    }

    int get_max_step() const override {
        ensure_connected();
        return max_step_.load();
    }

    int get_max_increment() const override {
        ensure_connected();
        return max_step_.load();
    }

    int get_position() const override { return read_status().position; }

    double get_step_size() const override {
        ensure_connected();
        const double s = step_size_.load();
        // The vendor driver's table has no step size for this model (the 2" LP, the SESTO SENSO 3): it returns 0,
        // which ASCOM clients would divide by. Not implemented is the honest answer.
        if (s <= 0.0) {
            throw AlpacaException("PrimaLuceLab publishes no step size for this model",
                                  AlpacaError::PropertyNotImplemented);
        }
        return s;
    }

    bool get_temp_comp_available() const override {
        ensure_connected();
        return false;
    }

    bool get_temp_comp() const override {
        ensure_connected();
        return false;
    }

    void set_temp_comp(bool) override {
        ensure_connected();
        // TODO(primalucelab): the firmware has TCOMP; the vendor ASCOM driver's use of it is not read yet.
        throw AlpacaException("Temperature compensation is not supported by this driver",
                              AlpacaError::PropertyNotImplemented);
    }

    double get_temperature() const override {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        // focuser_temperature() throws only once the link is lost (NotConnected); a missing reading is nullopt.
        const std::optional<double> t = temperature_cache_.get([&link] { return link->focuser_temperature(); });
        if (!t) {
            throw AlpacaException("The focuser reports no temperature (no probe and no motor sensor reading)",
                                  AlpacaError::DriverException);
        }
        return *t;
    }

    void halt() override {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        // Only for a stale fault: losing the link takes the I/O lock, and a move that waits for that lock must be
        // cancelled first.
        if (status_cache_.fault_stale()) lose_link_if_fault_stale(*link);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++motion_generation_;  // a move that was not sent yet is not sent after this stop
            const bool in_flight = motion_.has_target || motion_.halt_settling;
            end_move_locked();
            move_failure_.clear();
            if (in_flight) {
                // A move of ours is stopped: wait for the position the motor really stopped at (#3599). Armed in
                // the same lock that ends the move, before MOT_STOP goes out: a Move() after this point always ends
                // this wait, never the reverse.
                motion_.halt_settling = true;
                motion_.halt_limit.arm(clock_.now(), kHaltSettleLimit);
            }
        }
        seams_.halt_before_stop();
        // Sent even while a fault stands: a stop is never withheld. A latched fault still fails the call below.
        try {
            if (link->focuser_stop() == PrimaLuceAck::Refused) ALPACA_LOG_WARN(kLog, "Focuser refused MOT_STOP (Halt)");
        } catch (...) {
            status_cache_.invalidate();
            throw;
        }
        status_cache_.invalidate();
        throw_if_faulted();
    }

    void move(int position) override {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        std::uint64_t generation = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            generation = motion_generation_;
        }
        (void)connected_link();
        seams_.move_before_lock();
        // One move at a time, so a refused one puts back what it replaced. Halt does not take it.
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        const auto link = connected_link();
        ensure_link_healthy(*link);
        // A target outside 0..MaxStep goes to that limit: ConformU moves below 0 and above MaxStep and expects the
        // focuser to stop there, not an InvalidValue (ascom-contract.instructions.md, issue #2028).
        position = std::clamp(position, 0, std::max(max_step_.load(), 0));
        wait_out_arrival_quiet();
        seams_.move_before_send();
        std::optional<Motion> replaced;  // set once the move is published
        // The unit never took this move, so one it replaced is still under way and still judged.
        const auto put_back = [&] {
            std::lock_guard<std::mutex> lock(mutex_);
            if (motion_generation_ == generation && replaced) motion_ = *replaced;
        };
        PrimaLuceAck ack = PrimaLuceAck::Silent;
        try {
            // Under the session's I/O lock, before each command: a Halt or Disconnect that came before this turn
            // cancels the move, and one that comes after it sends its stop after the move.
            ack = link->focuser_goto(position, [&] {
                std::lock_guard<std::mutex> lock(mutex_);
                if (motion_generation_ != generation) {
                    if (!connected_.load()) throw AlpacaException("Focuser not connected", AlpacaError::NotConnected);
                    throw AlpacaException("The move was cancelled by a Halt or a Disconnect before it was sent",
                                          AlpacaError::InvalidOperation);
                }
                if (replaced) return;  // MOVE_ABS after a refused GOTO: published already
                replaced = motion_;
                end_move_locked();  // a move after a Halt ends the wait for the halted position
                move_failure_.clear();
                motion_.target = position;
                motion_.has_target = true;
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
        // TODO(primalucelab): where the "done" of a GOTO sits is unconfirmed on the rig; an answer without one
        // (Unclear) is logged by the link and the move is watched through the status frame.
        if (ack != PrimaLuceAck::Refused) return;
        put_back();
        const PrimaLuceFocuserStatus now = link->focuser_status();
        if (now.position == position) return;  // already there
        throw AlpacaException("The focuser refused the move to " + std::to_string(position) + " (it is at " +
                                  std::to_string(now.position) + ")",
                              AlpacaError::DriverException);
    }

    // The test seams, for seams_for_testing().
    PrimaLuceFocuserSeams& seams() { return seams_; }

private:
    void ensure_connected() const {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        (void)connected_link();
    }

    // One read of the session: a Disconnect racing this call leaves either the whole link or none.
    std::shared_ptr<PrimaLuceLink> connected_link() const {
        auto link = connected_.load() ? session_.current() : nullptr;
        if (!link) throw AlpacaException("Focuser not connected", AlpacaError::NotConnected);
        if (!link->link_alive()) {
            throw AlpacaException("PrimaLuceLab link lost; Connect again once the focuser is back",
                                  AlpacaError::NotConnected);
        }
        return link;
    }

    PrimaLuceFocuserStatus read_status() const {
        const detail::PrimaLuceSessionHolder::LossStamp loss_stamp{session_};
        const auto link = connected_link();
        try {
            return status_cache_.get([&link] { return link->focuser_status(); });
        } catch (const AlpacaException&) {
            // A loss inside the refill is NotConnected however many reads failed before it (decision 0009 rule 3),
            // and so is a fault that has now stood past the staleness bound (rule 2).
            lose_link_if_fault_stale(*link);
            throw;
        }
    }

    // Decision 0009 rule 2: a status fault that has stood past util::kLinkStalenessBound on the task clock loses
    // the link, found by the next failed read or write. The loss is the session's, so an ARCO on the same unit
    // reads Connected false too. Takes no driver lock: the session's I/O lock, then the cache's leaf fault mutex.
    void lose_link_if_fault_stale(PrimaLuceLink& link) const {
        const std::string fault = status_cache_.fault();
        if (link.lose_link_if([this] { return status_cache_.fault_stale(); },
                              util::stale_fault_reason(kCacheLabel, fault))) {
            throw AlpacaException("PrimaLuceLab link lost; Connect again once the focuser is back",
                                  AlpacaError::NotConnected);
        }
    }

    // Decision 0009 rule 1: a latched fault fails a write as it fails a read. Only a good status frame clears it.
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

    // The rest of kArrivalQuiet since the last arrival this driver saw, slept outside every lock (#3600).
    void wait_out_arrival_quiet() {
        std::chrono::nanoseconds rest{0};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (arrived_at_) {
                rest = kArrivalQuiet - (clock_.now() - *arrived_at_);
                arrived_at_.reset();
            }
        }
        if (rest > std::chrono::nanoseconds::zero()) clock_.sleep_for(rest);
    }

    // Caller holds mutex_. The failed-async rule (ascom-contract.instructions.md, issue #3913): a move that ended off
    // its target is raised by IsMoving until the next Move, Halt, Disconnect or Connect.
    void throw_if_move_failed_locked() const {
        if (!move_failure_.empty()) throw AlpacaException(move_failure_, AlpacaError::DriverException);
    }

    // Caller holds mutex_. The move is over (arrived, halted, torn down): no hold, no target to settle onto.
    void end_move_locked() const { motion_ = Motion{}; }

    // The first stopped frame after a Halt claims the one ABS_POS get (#3599); later frames and other callers do not.
    bool claim_halt_refresh() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!motion_.halt_settling || motion_.halt_refreshed) return false;
        motion_.halt_refreshed = true;
        return true;
    }

    // Outside mutex_ (an exchange). A refused or unanswered get leaves the settle window to judge the position; a lost
    // link fails the read as any other.
    void refresh_position_after_halt() const {
        const auto link = connected_link();
        try {
            link->focuser_refresh_position();
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) throw;
            ALPACA_LOG_WARN(kLog, std::string("ABS_POS get after Halt failed: ") + e.what());
        }
        status_cache_.invalidate();
    }

    // Caller holds mutex_; the motor reads stopped after a Halt. Moving until stopped frames have shown @p position
    // for kHaltSettle (a changed position starts the wait again), or until kHaltSettleLimit after the Halt.
    bool halt_settling_locked(int position, util::TaskClock::clock::time_point now) const {
        if (!motion_.halt_stop_seen || motion_.halt_stop_position != position) {
            motion_.halt_stop_seen = now;
            motion_.halt_stop_position = position;
        }
        if (now - *motion_.halt_stop_seen < kHaltSettle) {
            if (motion_.halt_limit.active(now)) return true;
            ALPACA_LOG_WARN(kLog, "Focuser position still changing 5 s after Halt; reporting it stopped at " +
                                      std::to_string(position));
        }
        end_move_locked();
        arrived_at_ = now;  // the next move waits out kArrivalQuiet from here, as after an arrival (#3600)
        return false;
    }

    // Caller holds transition_mutex_. Driver state first, then the session (driver-lifecycle: state is cleared
    // before the close, so a throwing close cannot trap the driver half-connected).
    void teardown_locked() {
        connected_.store(false);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++motion_generation_;  // a move from this session is never sent in the next one
            end_move_locked();
            move_failure_.clear();
        }
        status_cache_.reset();
        temperature_cache_.reset();
        session_.close();
    }

    util::TaskClock& clock_;
    const int device_number_;
    detail::PrimaLuceSessionHolder session_;
    std::atomic<bool> connected_{false};
    std::atomic<std::int32_t> max_step_{0};
    std::atomic<double> step_size_{0.0};
    // Lock order: transition_mutex_, initiator_mutex_, a status cache's mutex, the session's I/O lock, mutex_.
    std::mutex transition_mutex_;  // set_connected() against set_connected() only (#528)
    // Leaf: the identity learned at connect (name, description). Never held across an exchange.
    mutable std::mutex identity_mutex_;
    std::string modname_;
    std::string serial_;
    std::string port_;
    // Held over a whole move(). Never taken by Halt, a getter or set_connected().
    std::mutex initiator_mutex_;
    // What this driver has in flight: a move, or the wait for the stopped position after a Halt of one (#3599).
    struct Motion {
        bool has_target = false;  // a move of ours is in flight
        int target = 0;
        util::HoldWindow move_hold;
        util::HoldWindow settle_hold;
        bool settle_armed = false;  // the settle window was armed for this stop
        bool halt_settling = false;
        bool halt_refreshed = false;  // the ABS_POS get for this Halt was sent
        util::HoldWindow halt_limit;
        std::optional<util::TaskClock::clock::time_point> halt_stop_seen;  // first stopped frame at this position
        int halt_stop_position = 0;
    };
    // Leaf state lock: the motion, its generation and its failure. Never held across an exchange; taken after a refill
    // returns, or in a before-send check under the session's I/O lock.
    mutable std::mutex mutex_;
    std::uint64_t motion_generation_ = 0;  // a Halt or a teardown cancels every move not sent yet
    mutable Motion motion_;
    mutable std::string move_failure_;  // the last move ended off its target; empty when none
    // When get_is_moving() last saw a move of ours arrive; the next move() waits out kArrivalQuiet from it.
    mutable std::optional<util::TaskClock::clock::time_point> arrived_at_;
    PrimaLuceFocuserSeams seams_;  // test seams; empty in production
    // Each cache's lock is held across its refill and then the session's I/O lock: cache -> I/O -> nothing else.
    mutable util::TtlStatusCache<PrimaLuceFocuserStatus> status_cache_;
    mutable util::TtlStatusCache<std::optional<double>> temperature_cache_;
};

std::unique_ptr<FocuserDriver> create_primalucelab_focuser(int device_number, const std::string& serial_port,
                                                           util::TaskClock& clock) {
    PrimaLuceConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<PrimaLuceFocuserDriver>(device_number, std::move(config),
                                                    util::ConnectionResolver<PrimaLuceConnectionConfig>{}, clock);
}

std::unique_ptr<FocuserDriver> create_primalucelab_focuser_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("PrimaLuceLab focuser: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<PrimaLuceFocuserDriver>(device_number, PrimaLuceConnectionConfig{}, std::move(resolver),
                                                    clock);
}

PrimaLuceConnectionConfig resolve_primalucelab_by_index(int index, const catalog::AttachedDeviceRoots& roots) {
    const auto ports = enumerate_primalucelab_ports(roots);
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("PrimaLuceLab focuser"),
                              AlpacaError::NotConnected);
    }
    if (index < 0 || index >= static_cast<int>(ports.size())) {
        throw AlpacaException("PrimaLuceLab index " + std::to_string(index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::InvalidValue);
    }
    PrimaLuceConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(index)].port_path;
    ALPACA_LOG_INFO(kLog, "Auto-detected a PrimaLuceLab focuser at " + config.serial_port);
    return config;
}

std::unique_ptr<FocuserDriver> create_primalucelab_focuser_by_index(int device_number, int index,
                                                                    util::TaskClock& clock) {
    return create_primalucelab_focuser_deferred(
        device_number, [index] { return resolve_primalucelab_by_index(index); }, clock);
}

PrimaLuceFocuserSeams& seams_for_testing(FocuserDriver& driver) {
    return dynamic_cast<PrimaLuceFocuserDriver&>(driver).seams();
}

std::optional<util::TaskClock::clock::time_point> consume_primalucelab_focuser_link_lost_at_for_testing(
    FocuserDriver& driver) {
    return dynamic_cast<PrimaLuceFocuserDriver&>(driver).consume_link_lost_at_for_testing();
}

}  // namespace alpacacore::vendor::primalucelab
