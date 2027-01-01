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
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_owner.h>
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/util/move_axis_cap.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/slew_settle.h>
#include <alpacacore/util/telescope_command_gate.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/bisque/bisque_protocol_wrapper.h>
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace alpacacore::vendor::bisque {

namespace {

// Decision 0010, Bisque adoption. util::PolledState polls TheSkyX every kStatusPollPeriod (start to start; ticks missed
// behind a slow link are skipped, never made up) and the getters and DeviceState serve its frame from memory and never
// touch the socket. kSnapshotMaxAge is the FRESHNESS bound: an older frame reads `stale` and is still served. It is not
// the bound at which a getter refuses: that is the link-loss policy of decision 0009, which the module holds
// (kPositionLinkFailureThreshold failed ticks latch a fault, util::kLinkStalenessBound of fault, or of a frame no tick
// refreshed, makes the link lost and closes the transport through on_lost).
constexpr auto kStatusPollPeriod = std::chrono::milliseconds(1000);
constexpr auto kSnapshotMaxAge = std::chrono::milliseconds(3000);
static_assert(kSnapshotMaxAge >= 2 * kStatusPollPeriod, "two poll periods, or a healthy link reads stale");
static_assert(kSnapshotMaxAge < util::kLinkStalenessBound, "freshness must undercut the link-loss bound");
constexpr int kPositionLinkFailureThreshold = 3;

// #2410 (#2396 AB-8, AB-4), #2699: the stops the driver sends itself (the async slew's util::slew_time_budget(), the
// synchronous wait's 120 s deadline, an unconfirmed slew) run on their own slot (slew_stop_, run_slew_stop()) through
// util::enforce_motion_deadline()'s verified stop, and Slewing raises the outcome. A stop that does not verify is
// tried again kFailedStopRetry later. AbortSlew's own stop is checked by util::run_verified_stop() on its own slot
// (abort_verify_, #2966). The MoveAxis cap (move_axis_time_limit()) is not here: it is util::MoveAxisCap
// (move_axis_cap_, #2651, #3304).
constexpr auto kFailedStopRetry = std::chrono::seconds(10);
constexpr auto kSyncSlewDeadline = std::chrono::seconds(120);
// How often SlewToCoordinates looks whether its settle time is over.
constexpr auto kSettlePoll = std::chrono::milliseconds(250);

// #2719: nobody has recorded what IsSlewComplete reads right after an asynchronous SlewToRaDec. A "complete" read
// off target while the mount is far from its target, still at its start position, or at an unknown start may come
// before the motion starts, so it is a landing only once the slew is this old (complete_predates_motion_locked()).
// Any other "complete" lands at once (decision 0022 rule 3). 8 s is the hold the driver kept before #2719.
constexpr auto kSlewStartGrace = std::chrono::seconds(8);

// #4049: nobody has recorded whether SetTracking (or Unpark, or a command with no reply) ends a FindHome in TheSkyX. A
// home that reads complete with no "not complete" read this long after such a command may have stopped short of home.
constexpr auto kHomeStopGrace = std::chrono::seconds(5);

// One polled frame of operational state. Small and copyable: the snapshot copies it under its mutex. A field the
// last read could not fill keeps its previous value; an explicit unavailable UTC mode clears its anchor.
struct PolledFrame {
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
    bool equatorial_known = false;
    double alt_degrees = 0.0;
    double az_degrees = 0.0;
    bool altaz_known = false;
    int side_of_pier = 0;  // ASCOM value
    bool pier_known = false;
    bool tracking = false;
    bool tracking_known = false;
    bool tracking_at_rest = false;  // the client's write, or a read with no motion of the driver under way
    util::UtcOffset utc;
    util::TaskClock::clock::time_point utc_sampled_at{};
    std::string utc_error;
    int utc_error_code = AlpacaError::InvalidOperation;
};

// Sidereal rate in arcseconds per second (INDI TRACKRATE_SIDEREAL).
constexpr double kSiderealRateArcsecPerSec = 15.0411;

// Slew speed presets (multiples of sidereal rate).
constexpr int kNumSlewSpeeds = 9;
constexpr double kSlewSpeeds[kNumSlewSpeeds] = {
    1.0, 2.0, 4.0, 8.0, 32.0, 64.0, 128.0, 256.0, 512.0
};

// Maximum move axis rate in degrees per second (512x sidereal).
constexpr double kMaxMoveAxisRateDegPerSec =
    kSlewSpeeds[kNumSlewSpeeds - 1] * kSiderealRateArcsecPerSec / 3600.0;

// Default guide rate: 50% of sidereal, in degrees per second.
constexpr double kDefaultGuideRateDegPerSec = 0.5 * kSiderealRateArcsecPerSec / 3600.0;

// The guide holds the wire for up to duration + 1 s, so no tick publishes meanwhile; a frame up to a poll period old
// at its start must still be under util::kLinkStalenessBound at its end, or a getter would read a lost link.
constexpr int kPulseGuideMaxMs = 25000;
static_assert(std::chrono::milliseconds(kPulseGuideMaxMs + 1000 + 1000) < util::kLinkStalenessBound,
              "a pulse must end inside the link-loss bound");

// Bisque's limits and orders for the telescope command gate (#2258). PulseGuide is capped at 25 s (see pulse_guide());
// MoveAxis moves axes 0 and 1 at a |rate| up to the AxisRates maximum, 512x sidereal; a larger |rate| is InvalidValue
// (ITelescopeV4, #2808), and so is one between two of the nine presets (speed_index(), #3909). The guide rate is 0 to
// 1x sidereal on both axes (open-astro#775). Every family checks the link fault before the parked check
// (check_link_locked()).
constexpr util::TelescopeCommandLimits kCommandLimits = [] {
    util::TelescopeCommandLimits limits;
    limits.pulse_guide_max_ms = kPulseGuideMaxMs;
    limits.pulse_guide_order = util::ParkedFaultOrder::FaultFirst;
    limits.move_axis_axes = 2;
    limits.move_axis_max_rate = kMaxMoveAxisRateDegPerSec;  // what get_axis_rate_range() reports
    // Bisque's stop is |rate| < 1e-9, strictly under: 1e-9 itself is no stop (#2582, #2606).
    limits.move_axis_stop_epsilon = util::kMoveAxisStopBelow1e9;
    limits.move_axis_order = util::ParkedFaultOrder::FaultFirst;
    limits.stop_checks_fault = false;  // #3905: MoveAxis(axis, 0) goes out over a faulted link, as AbortSlew does
    limits.slew_order = util::ParkedFaultOrder::FaultFirst;
    limits.sync_order = util::ParkedFaultOrder::FaultFirst;
    limits.guide_rate_ra_min = 0.0;
    limits.guide_rate_ra_max = kSiderealRateArcsecPerSec / 3600.0;
    limits.guide_rate_dec_min = 0.0;
    limits.guide_rate_dec_max = kSiderealRateArcsecPerSec / 3600.0;
    limits.texts.pulse_direction = "PulseGuide direction or duration is invalid";
    limits.texts.pulse_duration = "PulseGuide duration must be at most 25000 ms";
    limits.texts.guide_rate_range = "Guide rate must be between 0 and 1x sidereal";
    limits.tracking_rate_max = 0;  // TODO: support solar/lunar/custom rates via SetTracking
    limits.texts.tracking_rate = "Only sidereal tracking rate is currently supported";
    return limits;
}();

double preset_deg_per_sec(int index) { return kSlewSpeeds[index] * kSiderealRateArcsecPerSec / 3600.0; }

// How far a MoveAxis rate may be from a preset, in degrees per second: what a client's round trip of the AxisRates
// value through text loses.
constexpr double kMoveAxisRateTolerance = 1e-6;

// The slewspeed index of a MoveAxis rate. AxisRates lists each preset, and TheSkyX turns the axis at no other rate, so
// any other rate is InvalidValue (ITelescopeV4, #3909).
int speed_index(double rate_deg_per_sec) {
    for (int i = 0; i < kNumSlewSpeeds; ++i) {
        if (std::abs(std::abs(rate_deg_per_sec) - preset_deg_per_sec(i)) <= kMoveAxisRateTolerance) return i;
    }
    throw AlpacaException("MoveAxis rate must be 0 or one of the AxisRates values", AlpacaError::InvalidValue);
}

} // namespace

namespace detail {

void validate_move_axis_rate(double rate) {
    // A NaN rate fails the gate's stop test and would reach speed_index().
    util::check_move_axis_arguments(kCommandLimits, /*axis=*/0, rate);
    if (!util::is_move_axis_stop(kCommandLimits, rate)) (void)speed_index(rate);
}

}  // namespace detail

class BisqueTelescopeDriver : public TelescopeDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    BisqueTelescopeDriver(int device_number, const ConnectionInfo& connection_info,
                          std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
                          std::optional<double> site_elevation_m, util::TaskClock& clock)
        : AsyncConnectable("Bisque"),
          clock_(clock),
          device_number_(device_number),
          connection_info_(connection_info),
          site_latitude_(site_latitude_deg),
          site_longitude_(site_longitude_deg),
          site_elevation_m_(site_elevation_m) {
        guide_rate_.ra = kDefaultGuideRateDegPerSec;
        guide_rate_.dec = kDefaultGuideRateDegPerSec;
        seams_.move_axis_cap_spawn.bind(move_axis_cap_);
        seams_.status_poll_spawn.bind(polled_);
        seams_.motion_spawn.bind(motion_op_);
        seams_.pulse_guide_spawn.bind(pulse_guide_op_);
        seams_.slew_stop_spawn.bind(slew_stop_);
    }

    ~BisqueTelescopeDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_) {
            try {
                set_connected(false);
            } catch (...) {
            }
        }
        polled_.stop_and_join();
        pulse_guide_op_.cancel_all_and_join();
        move_axis_cap_.join();
        motion_op_.cancel_all_and_join();
        abort_verify_.cancel_all_and_join();  // #2966
        slew_stop_.cancel_all_and_join();     // #2699
    }

    // ── AlpacaDriver base methods ──

    int get_device_number() const override {
        return device_number_;
    }

    std::string get_name() const override { return "Bisque Paramount"; }

    DeviceType get_device_type() const override {
        return DeviceType::Telescope;
    }

    std::string fallback_unique_id() const override { return "Bisque_" + std::to_string(device_number_); }

    std::string get_description() const override {
        return "Bisque Paramount / TheSkyX Mount Driver";
    }

    std::string get_driver_info() const override {
        return "AlpacaCore Bisque TheSkyX Driver v0.1";
    }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 4; }

    // A lost link (decision 0009) reads as not connected until the client's Connected=true relinks.
    // Reads published_connected_: raised only at the end of a connect, dropped when the session ends or
    // the link is declared lost, so it takes no lock set_connected() holds and stays false while
    // Connecting is true (#910). The blocking-driver list lives in async_connectable.h.
    bool get_connected() const override { return published_connected_.load() && !link_lost(); }

    // Decision 0009 rule 5: the latched fault text, kept after a loss. A hangup loses the link with no fault latched
    // first, so a session the loss ended names the loss until the client's Connect or Disconnect.
    std::string get_link_fault() const override {
        auto fault = polled_.fault();
        if (!fault.empty()) return fault;
        return published_connected_.load() && link_lost() ? "TheSkyX link lost" : std::string();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        std::unique_lock<std::mutex> lock(mutex_);
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down.
        const bool effectively_connected = connected_ && !link_lost();
        if (!connected && record_disconnect_if_connect_in_flight(effectively_connected)) {
            return;
        }
        if (connected && consume_pending_disconnect(effectively_connected)) {
            return;
        }
        if (connected == effectively_connected) {
            if (!connected && connected_) {
                // A disconnect of a lost link: the transport is closed already; drop the rest of the session. A
                // motion the lost link left running is stopped by the next connect (#2410).
                note_relink_stop_if_moving_locked();
                ++session_;
                published_connected_ = false;
                connected_ = false;
                // Cancels a Park poll still running, which then leaves parking_ alone: clear it here, as the other
                // cancel paths do, or the next session refuses every slew as parked (open-astro#2062).
                parking_ = false;
                homing_ = false;  // a FindHome body still running reports nothing (#2809)
                motion_owner_.cancel(util::MotionOwner::kBothAxes);
                ++pulse_request_;
                pulse_generation_.bump();
                pulse_guiding_ = false;
                slewing_cached_ = false;
                slew_hold_.clear();  // decision 0022 rule 2
                reset_snapshot_state_locked();  // clears the loss latch too
                lock.unlock();
                polled_.stop_and_join();
                pulse_guide_op_.cancel_all_and_join();
                move_axis_cap_.join();
                motion_op_.cancel_all_and_join();
                abort_verify_.cancel_all_and_join();  // #2966
                slew_stop_.cancel_all_and_join();     // #2699
                // The lost session may still hold the wrapper: a hangup no tick met, or a loss a getter latched
                // (staleness) with the poll stopped before its on_lost ran. Close it, so another device may connect;
                // a session another device opened since is left alone.
                BisqueProtocolWrapper::instance().disconnect_session(wrapper_session_.load());
            }
            return;
        }

        auto& protocol = BisqueProtocolWrapper::instance();
        if (connected && connected_) {
            // Relink after a lost link: retire the dead session, then connect as a fresh one. Only the client's
            // Connected=true gets here; the driver never reopens on its own (decision 0009 point 4).
            note_relink_stop_if_moving_locked();
            ++session_;
            published_connected_ = false;
            connected_ = false;
            parking_ = false;  // cancels a Park poll still running, as the lost-link disconnect above does
            homing_ = false;   // a FindHome body still running reports nothing (#2809)
            motion_owner_.cancel(util::MotionOwner::kBothAxes);  // (open-astro#2062)
            ++pulse_request_;
            pulse_generation_.bump();
            pulse_guiding_ = false;
            lock.unlock();
            polled_.stop_and_join();
            pulse_guide_op_.cancel_all_and_join();
            move_axis_cap_.join();
            motion_op_.cancel_all_and_join();
            abort_verify_.cancel_all_and_join();  // #2966
            slew_stop_.cancel_all_and_join();     // #2699
            lock.lock();
        }
        if (connected) {
            // The handshake and the first sample run under transition_mutex_ alone: every exchange takes the
            // wrapper's per-link lock, and no getter waits behind the wire (decision 0016).
            lock.unlock();
            (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
            protocol.disconnect_session(wrapper_session_.load());  // this driver's own old session, no other
            if (!protocol.connect(connection_info_, connect_cancel())) {
                if (const std::string cancelled = connect_cancel_message("Bisque mount"); !cancelled.empty()) {
                    throw AlpacaException(cancelled);
                }
                const std::string reason = protocol.last_connect_error();
                throw AlpacaException(!reason.empty() ? reason
                                                      : "Failed to connect to TheSkyX at " + connection_info_.host +
                                                            ":" + std::to_string(connection_info_.tcp_port));
            }
            wrapper_session_.store(protocol.session());  // the session this driver opened and owns
            // A handshake that throws (timeout, send failure, closed socket) must
            // release the shared wrapper too, or every later connect is refused.
            bool handshake_ok = false;
            try {
                handshake_ok = protocol.handshake();
            } catch (...) {
                protocol.disconnect_session(wrapper_session_.load());
                throw;
            }
            if (!handshake_ok) {
                protocol.disconnect_session(wrapper_session_.load());
                throw AlpacaException("TheSkyX handshake failed — is the mount connected in TheSkyX?");
            }
            const AbortVerifyRequest relink_stop = send_relink_stop_if_pending(lock);
            // Check initial park/tracking state.
            bool parked_now = false;
            try {
                parked_now = protocol.is_parked();
            } catch (...) {  // NOLINT(bugprone-empty-catch): no answer reads as not parked
            }

            lock.lock();
            ++session_;
            begin_motion_command_locked();  // a stored motion failure does not outlive its session
            target_ra_set_ = false;
            target_dec_set_ = false;
            parked_ = parked_now;
            at_home_ = false;
            slewing_cached_ = false;
            slew_stop_owed_ = false;
            slew_hold_.clear();
            slew_poll_error_.clear();
            reset_snapshot_state_locked();
            manual_axis_slewing_[0] = false;
            manual_axis_slewing_[1] = false;
            move_axis_cap_.cancel_all();
            pulse_guiding_ = false;
            pulse_guide_error_.clear();
            ++pulse_request_;
            pulse_generation_.bump();
            lock.unlock();  // the poll starts without mutex_ held (AsyncOperation rule 10)

            // The first probe is the seed, so the first property reads are served from memory: a TheSkyX that
            // does not answer the position leaves a frame with nothing known, which the poll fills in.
            seeding_ = true;
            const bool started = polled_.start();
            seeding_ = false;
            lock.lock();
            if (!started) {
                reset_snapshot_state_locked();
                lock.unlock();
                // Decision 0009 rule 2a: TheSkyX closed or reset the connection during the seed, or during the
                // IsParked query the connect swallows; the wrapper released the socket.
                const bool link_gone = !protocol.link_alive(wrapper_session_.load());
                protocol.disconnect_session(wrapper_session_.load());
                if (link_gone) {
                    throw AlpacaException("TheSkyX closed the connection during the connect",
                                          AlpacaError::NotConnected);
                }
                throw AlpacaException("Bisque status poll did not start", AlpacaError::DriverException);
            }
            connected_ = true;
            relink_abort_.stop_sent();
            relink_move_stop_.stop_sent();
            owe_stop_check_locked(relink_stop);  // checked and sent again, as AbortSlew's (#3348, #3701)
            ALPACA_LOG_INFO("Bisque", "Connected to TheSkyX, parked=" + std::string(parked_ ? "true" : "false"));
            published_connected_ = true;  // the connect is complete (#910)
            lock.unlock();
            start_pending_abort_verify();
        } else {
            const bool axis_moving = manual_axis_slewing_[0] || manual_axis_slewing_[1];
            for (int axis = 0; axis < 2; ++axis) owe_unverified_limit_stop_locked(axis);
            note_relink_stop_if_owed_locked();  // the joins below end the check or the stop with no verdict
            ++session_;
            ++pulse_request_;
            pulse_generation_.bump();
            published_connected_ = false;
            connected_ = false;
            target_ra_set_ = false;
            target_dec_set_ = false;
            parked_ = false;
            parking_ = false;
            homing_ = false;  // a FindHome body still running reports nothing (#2809)
            // A Park poll or a FindHome still running must not set parked_ or at_home_ in a later session (#2062).
            motion_owner_.cancel(util::MotionOwner::kBothAxes);
            at_home_ = false;
            slewing_cached_ = false;
            slew_hold_.clear();  // decision 0022 rule 2
            reset_snapshot_state_locked();
            manual_axis_slewing_[0] = false;
            manual_axis_slewing_[1] = false;
            move_axis_cap_.cancel_all();
            pulse_guiding_ = false;
            lock.unlock();
            // #2410: a MoveAxis has no end of its own, so a disconnect stops it before the socket closes. A stop that
            // fails is sent by the next connect. A GOTO is left to TheSkyX, which ends it on its target.
            if (axis_moving) {
                try {
                    protocol.stop_open_loop_motion();
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("Bisque", std::string("Disconnect: stopping MoveAxis failed: ") + e.what());
                    std::lock_guard<std::mutex> relock(mutex_);
                    relink_move_stop_.note_link_lost(true);
                }
            }
            // State is cleared first; the close then takes the wrapper's lock with mutex_ free, so an exchange in
            // flight finishes before the socket closes and no getter waits for it.
            protocol.disconnect_session(wrapper_session_.load());
            polled_.stop_and_join();
            pulse_guide_op_.cancel_all_and_join();
            move_axis_cap_.join();
            motion_op_.cancel_all_and_join();
            abort_verify_.cancel_all_and_join();  // #2966
            slew_stop_.cancel_all_and_join();     // #2699
        }
    }

    std::vector<std::string> get_supported_actions() const override {
        if (!get_connected()) return {};  // listed while connected, like every telescope action
        return {std::string(util::kFindHomeSensorSearchAction), std::string(util::kMotionSafetyAction)};
    }

    std::string action(std::string_view action_name, std::string_view /*action_parameters*/) override {
        if (util::is_findhome_sensor_search_action(action_name)) {
            // FindHome is TheSkyX's own Find Home. On a Paramount that is a homing-sensor search, but the driver
            // cannot tell which mount TheSkyX drives and no Paramount run has verified it, so it reports false.
            if (!get_connected()) throw AlpacaException("Not connected to TheSkyX", AlpacaError::NotConnected);
            const bool sensor_search = false;
            return util::format_findhome_sensor_search(sensor_search, util::kFindHomeExternal, "");
        }
        if (util::is_motion_safety_action(action_name)) {
            // #2819: every Command* is refused (no override exists). SideOfPier is TheSkyX's DoCommand(11), not
            // encoders the driver reads, and the driver neither reads nor verifies TheSkyX's slew limits.
            if (!get_connected()) throw AlpacaException("Not connected to TheSkyX", AlpacaError::NotConnected);
            return util::format_motion_safety(true, util::PierSideSource::HaModel, false);
        }
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }

    bool can_action(std::string_view action_name) const override {
        return get_connected() &&
               (util::is_findhome_sensor_search_action(action_name) || util::is_motion_safety_action(action_name));
    }

    std::string command_blind(std::string_view command, bool /*raw*/) override {
        throw AlpacaException("CommandBlind not supported: " + std::string(command), AlpacaError::MethodNotImplemented);
    }

    bool command_bool(std::string_view command, bool /*raw*/) override {
        throw AlpacaException("CommandBool not supported: " + std::string(command), AlpacaError::MethodNotImplemented);
    }

    std::string command_string(std::string_view command, bool /*raw*/) override {
        throw AlpacaException("CommandString not supported: " + std::string(command),
                              AlpacaError::MethodNotImplemented);
    }

    // ── Telescope properties ──

    AlignmentMode get_alignment_mode() const override {
        return AlignmentMode::GermanPolar;
    }

    double get_altitude() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return served_altaz_locked().first;
    }

    // The optics and SlewSettleTime are the client's values, not the mount's, so a latched fault does not refuse
    // them; while disconnected they are NotConnected like every other member (ASCOM contract precedence). The optics
    // setters are not ASCOM members: the catalog and updatedevice (#2057) inject the configured values with them,
    // connected or not.
    double get_aperture_diameter() const override {
        check_connected_now();
        return aperture_diameter_m_;
    }

    void set_aperture_diameter(double meters) override { aperture_diameter_m_ = meters; }

    double get_aperture_area() const override {
        check_connected_now();
        // Derived from the atomic diameter so a live updatedevice cannot leave a stale area (#2057).
        const double d = aperture_diameter_m_;
        return d > 0.0 ? std::numbers::pi * (d / 2.0) * (d / 2.0) : 0.0;
    }

    bool get_at_home() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        // A failed Park or FindHome (#2809); another motion's failure is Slewing's to raise (#3702).
        if (motion_error_of_ != Motion::Slew) check_motion_error_locked();
        return at_home_;
    }

    bool get_at_park() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        if (motion_error_of_ == Motion::Park) check_motion_error_locked();  // see get_at_home()
        return parked_;
    }

    double get_azimuth() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return served_altaz_locked().second;
    }

    bool get_can_find_home() const override { return true; }
    bool get_can_park() const override { return true; }
    bool get_can_pulse_guide() const override { return true; }

    bool get_is_pulse_guiding() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        if (!pulse_guide_error_.empty()) {
            throw AlpacaException(pulse_guide_error_, AlpacaError::DriverException);
        }
        return pulse_guiding_;
    }

    bool get_can_set_declination_rate() const override { return false; }
    bool get_can_set_guide_rates() const override { return true; }
    bool get_can_set_park() const override { return true; }
    bool get_can_set_pier_side() const override { return false; }
    bool get_can_set_right_ascension_rate() const override { return false; }
    bool get_can_set_tracking() const override { return true; }
    bool get_can_slew_alt_az() const override { return false; }
    bool get_can_slew_alt_az_async() const override { return false; }
    bool get_can_sync_alt_az() const override { return false; }
    bool get_can_slew() const override { return true; }
    bool get_can_slew_async() const override { return true; }
    bool get_can_sync() const override { return true; }
    bool get_can_unpark() const override { return true; }

    double get_declination() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::clamp(served_equatorial_locked().second, -90.0, 90.0);
    }

    double get_declination_rate() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        return 0.0;
    }

    void set_declination_rate(double /*rate*/) override {
        check_connected_now();
        throw AlpacaException("Declination rate not supported", AlpacaError::PropertyNotImplemented);
    }

    bool get_tracking() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto frame = served_frame_locked();
        if (!frame.value.tracking_known) {
            throw AlpacaException("Bisque tracking state is not available: the last read failed",
                                  AlpacaError::DriverException);
        }
        return frame.value.tracking;
    }

    void set_tracking(bool tracking) override {
        std::uint64_t session = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_link_locked();
            session = wrapper_session_.load();
            // ITelescopeV4: Tracking = true is InvalidWhileParked while AtPark is true (#2807); false stays allowed.
            if (tracking && parked_) {
                throw AlpacaException("Tracking is not allowed while parked", AlpacaError::InvalidWhileParked);
            }
        }
        auto& protocol = BisqueProtocolWrapper::instance();
        // ignore_rates=true uses sidereal. The exchange runs without mutex_.
        send_during_home([&] { protocol.set_tracking(tracking, true, 0.0, 0.0, session); });
        // Written through, so the next read sees it before the next poll runs.
        std::lock_guard<std::mutex> lock(mutex_);
        if (tracking) at_home_ = false;  // tracking moves the mount off home (#2461); a FindHome goes on (#4049)
        polled_.write([tracking](PolledFrame& frame) {
            frame.tracking = tracking;
            frame.tracking_known = true;
            frame.tracking_at_rest = true;
        });
    }

    double get_focal_length() const override {
        check_connected_now();
        return focal_length_m_;
    }

    void set_focal_length(double meters) override {
        focal_length_m_ = meters;
    }

    GuideRate get_guide_rate() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        return guide_rate_;
    }

    void set_guide_rate(const GuideRate& rate) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::RightAscension, rate.ra);
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::Declination, rate.dec);
        std::lock_guard<std::mutex> lock(mutex_);
        util::check_guide_rate_state(kCommandLimits, GateChecks{*this, "GuideRate"});
        guide_rate_ = rate;
    }

    // One axis under one lock: the base default reads the pair through the connection-checking getter first, so an
    // out-of-range write on a disconnected mount answered NotConnected (open-astro#1786).
    void set_guide_rate_right_ascension(double value) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::RightAscension, value);
        std::lock_guard<std::mutex> lock(mutex_);
        util::check_guide_rate_state(kCommandLimits, GateChecks{*this, "GuideRateRightAscension"});
        guide_rate_.ra = value;
    }

    void set_guide_rate_declination(double value) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::Declination, value);
        std::lock_guard<std::mutex> lock(mutex_);
        util::check_guide_rate_state(kCommandLimits, GateChecks{*this, "GuideRateDeclination"});
        guide_rate_.dec = value;
    }

    double get_right_ascension() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return served_equatorial_locked().first;
    }

    double get_right_ascension_rate() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        return 0.0;
    }

    void set_right_ascension_rate(double /*rate*/) override {
        check_connected_now();
        throw AlpacaException("RightAscension rate not supported", AlpacaError::PropertyNotImplemented);
    }

    int get_side_of_pier() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto frame = served_frame_locked();
        if (!frame.value.pier_known) {
            throw AlpacaException("Bisque pier side is not available: the last read failed",
                                  AlpacaError::DriverException);
        }
        return frame.value.side_of_pier;
    }

    void set_side_of_pier(int /*side*/) override {
        check_connected_now();
        throw AlpacaException("SetSideOfPier not supported", AlpacaError::PropertyNotImplemented);
    }

    int get_destination_side_of_pier(double ra, double dec) const override {
        util::check_destination_side_of_pier_arguments(ra, dec);
        std::lock_guard<std::mutex> lock(mutex_);
        const double lst_hours = sidereal_hours_locked("DestinationSideOfPier");
        double hour_angle = util::shortest_ra_delta_hours(lst_hours, ra);
        // Positive HA → west of meridian → pier east (0).
        return util::pier_side_for_hour_angle(hour_angle);
    }

    EquatorialSystem get_equatorial_system() const override {
        return EquatorialSystem::Topocentric;
    }

    // The driver applies no refraction correction, so it neither knows nor computes the flag (ITelescopeV4).
    bool get_does_refraction() const override {
        check_connected_now();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    void set_does_refraction(bool) override {
        check_connected_now();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    int get_slew_settle_time() const override {
        check_connected_now();
        return settle_.seconds();
    }

    void set_slew_settle_time(int seconds) override {
        util::check_slew_settle_time(seconds);
        check_connected_now();  // an ASCOM member: InvalidValue first, then NotConnected
        settle_.set(seconds);
    }

    double get_sidereal_time() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return sidereal_hours_locked("SiderealTime");
    }

    double get_site_elevation() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        if (!site_elevation_m_) {
            throw AlpacaException("SiteElevation has not been set", AlpacaError::InvalidOperation);
        }
        return *site_elevation_m_;
    }

    void set_site_elevation(double elevation) override {
        if (!std::isfinite(elevation) || elevation < -300.0 || elevation > 10000.0) {
            throw AlpacaException("SiteElevation must be in range -300 to 10000 meters",
                                  AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        site_elevation_m_ = elevation;
    }

    double get_site_latitude() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        if (!site_latitude_) {
            throw AlpacaException("SiteLatitude has not been set", AlpacaError::InvalidOperation);
        }
        return *site_latitude_;
    }

    void set_site_latitude(double latitude) override {
        util::validate_latitude(latitude);
        std::lock_guard<std::mutex> lock(mutex_);
        site_latitude_ = latitude;
    }

    double get_site_longitude() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        return site_longitude_locked("SiteLongitude");
    }

    void set_site_longitude(double longitude) override {
        util::validate_longitude(longitude);
        std::lock_guard<std::mutex> lock(mutex_);
        site_longitude_ = longitude;
    }

    bool get_slewing() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        // Not served from the frame but from the control path's own state (like AtPark): a slew start, an abort and
        // a completion decide it under mutex_. It never touches the socket.
        return get_slewing_locked();
    }

    double get_target_declination() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        if (!target_dec_set_) {
            throw AlpacaException::asked_too_early("Target declination has not been set");
        }
        return target_dec_degrees_;
    }

    void set_target_declination(double dec) override {
        util::check_target_declination_arguments(dec);
        std::lock_guard<std::mutex> lock(mutex_);
        util::check_target_state(kCommandLimits, GateChecks{*this, "TargetDeclination"});
        target_dec_degrees_ = dec;
        target_dec_set_ = true;
    }

    double get_target_right_ascension() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        if (!target_ra_set_) {
            throw AlpacaException::asked_too_early("Target right ascension has not been set");
        }
        return target_ra_hours_;
    }

    void set_target_right_ascension(double ra) override {
        util::check_target_right_ascension_arguments(ra);
        std::lock_guard<std::mutex> lock(mutex_);
        util::check_target_state(kCommandLimits, GateChecks{*this, "TargetRightAscension"});
        target_ra_hours_ = ra;
        target_ra_set_ = true;
    }

    int get_tracking_rate() const override {
        static_cast<void>(check_link_now());
        return 0; // Sidereal
    }

    void set_tracking_rate(int rate) override {
        util::check_tracking_rate_arguments(kCommandLimits, rate);
        std::lock_guard<std::mutex> lock(mutex_);
        // Sidereal is already the default; a write still needs a live link.
        util::check_tracking_rate_state(kCommandLimits, GateChecks{*this, "TrackingRate"});
    }

    std::vector<int> get_tracking_rates() const override {
        return {0}; // driveSidereal
    }

    std::chrono::system_clock::time_point get_utc_date() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return remote_utc_locked();
    }

    void set_utc_date(std::chrono::system_clock::time_point /*utc*/) override {
        std::lock_guard<std::mutex> lock(mutex_);
        (void)served_frame_locked();
        throw AlpacaException("UTCDate writes are not supported; set the clock on the TheSkyX computer",
                              AlpacaError::PropertyNotImplemented);
    }

    // ── Telescope methods ──

    void find_home() override {
        const AbortVerifyStarter start_stop_check_after{*this};  // see stop_jogs_before_motion()
        util::MotionClaim claim;
        const std::uint64_t session = wrapper_session_.load();  // see check_session_locked()
        {
            // Initiator lock for the gate and the claim, as every motion command: no MoveAxis starts between the jog's
            // stop and the claim, and a command that still waits for TheSkyX may be refused, after which the FindHome
            // it replaced goes on (#4049).
            const std::unique_lock<std::mutex> ilock = lock_initiator();
            std::unique_lock<std::mutex> lock(mutex_);
            check_link_locked();
            check_session_locked(session);
            check_not_parked("FindHome");
            stop_jogs_before_motion(lock);
            clear_motion_outcome_locked();
            if (!homing_locked()) motion_sent_at_.reset();  // else the home that runs is kept if this one is refused
            // Claims both axes before it sets its flags (decision 0006 rule 3): a running Park or FindHome body is
            // superseded and touches no state from here on.
            claim = motion_owner_.claim(util::MotionCommand::Slew);
            leave_home_locked();
            home_claim_ = claim;
            homing_ = true;  // Slewing reads true and PulseGuide is refused until the body ends or a motion retires it
        }
        // ITelescopeV4: FindHome returns at once (#2809). The slot sends FindHome and polls IsSlewComplete in short
        // exchanges, so the status poll keeps publishing for as long as TheSkyX homes; AtHome, Slewing and a kept error
        // (a refused FindHome included) report the outcome.
        start_motion_body(
            claim, [this, claim](util::OperationContext& ctx) { run_home_poll(ctx, claim, /*send=*/true); }, homing_);
    }

    void park() override {
        const PutBackBodyStarter start_put_back_body_after{*this};
        const AbortVerifyStarter start_stop_check_after{*this};  // see stop_jogs_before_motion()
        auto& protocol = BisqueProtocolWrapper::instance();
        util::MotionClaim claim;
        util::MotionTime sent_at;
        bool replaced_motion = false;
        const std::uint64_t session = wrapper_session_.load();  // see check_session_locked()
        {
            // Initiator lock for the gate and the Park send only: a slew either went to the wire before the park
            // or sees parking_ after it (#1838).
            const std::unique_lock<std::mutex> ilock = lock_initiator();
            ReplacedBody replaced;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                check_link_locked();
                check_session_locked(session);
                stop_jogs_before_motion(lock);
                clear_motion_outcome_locked();
                replaced = running_body_locked();
                motion_on_wire_ = true;
                // Before its flag (0006 rule 3): supersedes a running Park or FindHome body.
                claim = motion_owner_.claim(util::MotionCommand::Slew);
                parking_ = true;
                leave_home_locked();  // a park moves the mount off home (#2461)
            }
            try {
                protocol.park(session);
                seams_.motion_answered();
            } catch (...) {
                // A hangup in place of the reply may follow the Park script. The driver does not stop a park it cannot
                // watch: parked is the safe end state, and the reconnect reads IsParked (#3474 review).
                const bool refused = refused_by_theskyx(std::current_exception());
                // One hold: between the two steps Slewing would read false while the first motion goes on (#4049).
                std::lock_guard<std::mutex> lock(mutex_);
                end_parking_locked(claim);
                end_motion_send_locked(/*taken=*/false);
                // With no reply either Park may run, and IsParked reports both.
                if (refused || replaced.parking) put_back_body_locked(replaced, claim);
                throw;
            }
            sent_at = clock_.now();
            replaced_motion = end_replaced_slew(claim, sent_at) || replaced.parking || replaced.homing;
        }
        // ITelescopeV4: Park returns at once (#2809); the slot polls IsParked, and AtPark, Slewing and a kept error
        // report the outcome. The poll runs without initiator_mutex_, so AbortSlew never waits for it.
        bool flag = true;  // start_motion_body()'s: the catch below clears parking_ with the error, in one hold
        try {
            start_motion_body(
                claim, [this, claim, sent_at](util::OperationContext& ctx) { run_park_poll(ctx, claim, sent_at); },
                flag);
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex_);
            // #3921: the motion it replaced no longer holds Slewing true: this error says that the mount still moves.
            if (replaced_motion && motion_owner_.stop_reason(claim) == util::StopReason::None) {
                keep_motion_error_locked(std::string("The driver cannot watch the Park that still runs: ") + e.what(),
                                         Motion::Park);
            }
            end_parking_locked(claim);
            throw;
        }
    }

    void pulse_guide(int direction, int duration) override {
        if (duration < 0) {  // the gate's duration text is the 25 s cap's; a negative one keeps the shared text
            throw AlpacaException(kCommandLimits.texts.pulse_direction, AlpacaError::InvalidValue);
        }
        // Cap (kCommandLimits.pulse_guide_max_ms): DirectGuide is a synchronous MoveTelescope that holds the
        // protocol wrapper (and so the socket) until TheSkyX replies, and
        // AbortSlew cannot interrupt it without interleaving replies on the
        // same socket. Real guiding pulses are milliseconds to a few seconds;
        // 25 s is well above any guide client's longest pulse, bounds how
        // long an AbortSlew or any other command can wait behind a guide, and keeps the frame under the loss bound.
        util::check_pulse_guide_arguments(kCommandLimits, direction, duration);
        std::unique_lock<std::mutex> lock(mutex_);
        util::check_pulse_guide_state(kCommandLimits, PulseGateChecks{{*this, "PulseGuide"}});
        // #2966: until the stop check has verified AbortSlew's stop, a DirectGuide would hold the socket
        // the check reads on, and a re-sent stop would cut the pulse. The check of a MoveAxis stop (#3701) does not
        // refuse the pulse: clients guide right after that stop, so the body waits for the check (below).
        if (abort_verify_owed_ && (abort_verify_owed_->slew || abort_verify_owed_->relink)) {
            throw AlpacaException("PulseGuide is not allowed until the stop check has verified the stop",
                                  AlpacaError::InvalidOperation);
        }
        check_pulse_motion_locked(direction);
        if (duration == 0) {
            return;  // after the state checks (#4113)
        }
        if (pulse_guiding_ && pulse_guide_error_.empty()) {
            throw AlpacaException("TheSkyX DirectGuide is already guiding; wait for IsPulseGuiding=false",
                                  AlpacaError::InvalidOperation);
        }

        // Convert direction + duration to arcsecond displacement.
        // Formula from INDI reference: displacement = guide_rate * TRACKRATE_SIDEREAL * ms / 1000.
        double ra_arcsec = 0.0;
        double dec_arcsec = 0.0;

        // Guide rates stored in degrees/sec. Convert to fraction of sidereal.
        double ra_rate_fraction = guide_rate_.ra / (kSiderealRateArcsecPerSec / 3600.0);
        double dec_rate_fraction = guide_rate_.dec / (kSiderealRateArcsecPerSec / 3600.0);

        // The direction was validated above: 0 North and 1 South move Dec, 2 East and 3 West move RA, North and East
        // the positive way.
        const double sign = (direction == 0 || direction == 2) ? 1.0 : -1.0;
        if (direction < 2) {
            dec_arcsec = sign * dec_rate_fraction * kSiderealRateArcsecPerSec * duration / 1000.0;
        } else {
            ra_arcsec = sign * ra_rate_fraction * kSiderealRateArcsecPerSec * duration / 1000.0;
        }

        pulse_guiding_ = true;
        pulse_guide_error_.clear();
        leave_home_locked();  // a guide pulse moves the mount off home (#2461)
        // The request id is taken under mutex_ with the state it guards; abort,
        // connect and disconnect bump it, so the body compares it under mutex_
        // and a guide they retired neither sends nor records anything.
        const uint64_t request = ++pulse_request_;
        const std::uint64_t session = wrapper_session_.load();
        // MoveTelescope runs at TheSkyX's fixed speed, so its run time only
        // roughly tracks `duration`; never wait less than the configured bound.
        constexpr int kResponseMarginMs = 1000;
        const int duration_bound_ms = duration + kResponseMarginMs;  // no overflow: duration <= pulse_guide_max_ms
        const int guide_timeout_ms = std::max(connection_info_.response_timeout_ms, duration_bound_ms);
        // The slot's start() runs without the driver mutex (a stale body needs
        // it to return). A guide retired meanwhile (AbortSlew, disconnect) is
        // told apart by `request`, not by the slot's generation, which start()
        // bumps again after the retiring call.
        lock.unlock();
        try {
            seams_.motion_start();
            pulse_guide_op_.start([this, request, session, direction, ra_arcsec, dec_arcsec,
                                   guide_timeout_ms](util::OperationContext& ctx) {
                std::string error;
                try {
                    if (!wait_for_stop_check_before_pulse(ctx, request, direction)) return;
                    BisqueProtocolWrapper::instance().guide(ra_arcsec, dec_arcsec, guide_timeout_ms, session);
                } catch (const std::exception& e) {
                    error = std::string("PulseGuide failed: ") + e.what();
                } catch (...) {
                    error = "PulseGuide failed with an unknown TheSkyX error";
                }
                // The request check and the state write share one mutex_ hold.
                std::unique_lock<std::mutex> lock(mutex_);
                if (pulse_body_retired_locked(ctx, request)) return;
                if (!error.empty()) {
                    // pulse_guiding_ stays true; IsPulseGuiding reports the
                    // error until the next PulseGuide, abort or connect.
                    pulse_guide_error_ = std::move(error);
                    return;
                }
                // The pulse moved the mount: read where it ended up. The sample is four TheSkyX exchanges,
                // so it runs without mutex_ (every getter takes it). A write that lands meanwhile (an
                // abort, a slew) is newer than the token and drops the publish.
                const auto token = polled_.begin_poll();
                const bool at_rest = !in_motion_locked();
                lock.unlock();
                const auto measured = measure_frame(at_rest);
                lock.lock();
                if (pulse_body_retired_locked(ctx, request)) return;
                pulse_guiding_ = false;
                publish_measured_locked(token, measured);
            });
        } catch (...) {
            std::lock_guard<std::mutex> relock(mutex_);
            if (request == pulse_request_) {
                pulse_guiding_ = false;
            }
            throw;
        }
    }

    // #2263: a slew or a home owns both axes. The gate refuses a Park (InvalidWhileParked). The slews, parks and homes
    // run in TheSkyX, not in a body here, so the refusal reads their own state, not slew_running(). Under mutex_.
    void check_pulse_motion_locked(int direction) const {
        if (slewing_cached_ || homing_locked() || slew_stop_owed_) {
            throw AlpacaException("PulseGuide is not allowed while a slew, park or home is running",
                                  AlpacaError::InvalidOperation);
        }
        util::refuse_pulse_in_settle_time(settle_.active(clock_.now()));
        if (jog_during_home_ == (direction < 2 ? 1 : 0)) {
            throw AlpacaException("PulseGuide is not allowed on an axis MoveAxis is moving",
                                  AlpacaError::InvalidOperation);
        }
        motion_owner_.check_pulse_axis(direction < 2 ? 1 : 0);  // North/South move Dec, East/West RA
    }

    // The start of a guide body: waits for the check of a MoveAxis stop (#3701) to end, then checks again what may
    // have changed meanwhile, as a stop that did not verify puts the jog back. False when the guide is retired.
    bool wait_for_stop_check_before_pulse(util::OperationContext& ctx, uint64_t request, int direction) {
        for (bool waited = false;; waited = true) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (pulse_body_retired_locked(ctx, request)) return false;
                if (!abort_verify_owed_) {
                    if (waited) {
                        util::check_pulse_guide_state(kCommandLimits, PulseGateChecks{{*this, "PulseGuide"}});
                        check_pulse_motion_locked(direction);
                    }
                    return true;
                }
            }
            static_cast<void>(ctx.wait_for(util::kStopVerifyPollInterval));  // a stop shows as retired above
        }
    }

    // A guide body that AbortSlew, a connect, a disconnect or a newer PulseGuide retired sends and records nothing.
    // Each of those bumps pulse_request_ and sets pulse_guiding_ itself in the same mutex_ hold; a stopped body whose
    // request is still the current one (two start() calls running in the opposite order to their requests) clears
    // it here. Under mutex_.
    bool pulse_body_retired_locked(const util::OperationContext& ctx, uint64_t request) {
        const bool current = request == pulse_request_;
        const bool retired = !connected_ || ctx.stop_reason() != util::StopReason::None || !current;
        if (retired && current) pulse_guiding_ = false;
        return retired;
    }

    void set_park() override {
        const std::uint64_t session = check_link_now();  // see check_session_locked()
        // Held to the end: no motion starts between the check and TheSkyX storing its position.
        const std::unique_lock<std::mutex> ilock = lock_initiator();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_link_locked();
            check_session_locked(session);
            if (motion_owned_locked() || slewing_cached_ ||
                settle_.active(clock_.now())) {  // it would store a passing position (#3921)
                throw AlpacaException("SetPark is not allowed while the mount is moving",
                                      AlpacaError::InvalidOperation);
            }
        }
        auto& protocol = BisqueProtocolWrapper::instance();
        protocol.set_park_position(session);
    }

    void slew_to_coordinates(double ra, double dec) override {
        // #627: argument validation precedes the connection check.
        util::check_equatorial_slew_arguments(ra, dec, "SlewToCoordinates");
        const PutBackBodyStarter start_put_back_body_after{*this};
        // The slew stop this call arms (its deadline, an unconfirmed slew) starts once the locks below are released.
        const SlewStopStarter start_slew_stop_after{*this};
        const AbortVerifyStarter start_stop_check_after{*this};  // see fail_unconfirmed_slew()
        // Initiator lock: the gate, the command and the state write happen in the order of the commands on the
        // wire, so an AbortSlew cannot slip between them. Released before the wait loop.
        const std::uint64_t wire_session = wrapper_session_.load();  // see check_session_locked()
        std::unique_lock<std::mutex> ilock = lock_initiator();
        std::unique_lock<std::mutex> lock(mutex_);
        util::check_equatorial_slew_state(kCommandLimits, SlewGateChecks{{*this, "SlewToCoordinates"}, lock});
        // mutex_ was released for the tracking read: a disconnect or a park may have landed meanwhile (#1838).
        check_link_locked();
        check_session_locked(wire_session);
        check_not_parked("SlewToCoordinates");
        stop_jogs_before_motion(lock);

        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        clear_motion_outcome_locked();

        // Decision 0022 rule 2: Slewing is true from before the command goes out.
        const SlewStart start = begin_slew_locked({ra, dec});
        const uint64_t session = session_;
        lock.unlock();
        send_slew(lock, start, wire_session, ra, dec, "SlewToCoordinates");
        ilock.unlock();
        lock.lock();

        // Wait for completion.
        const SlewWaitGuard waiting(slew_waiters_);
        wait_for_slew_complete(lock, start.claim, session, {ra, dec});
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        // #627: argument validation precedes the connection check.
        util::check_equatorial_slew_arguments(ra, dec, "SlewToCoordinatesAsync");
        const PutBackBodyStarter start_put_back_body_after{*this};
        const SlewStopStarter start_slew_stop_after{*this};  // see slew_to_coordinates()
        const AbortVerifyStarter start_stop_check_after{*this};
        const std::uint64_t session = wrapper_session_.load();        // see check_session_locked()
        const std::unique_lock<std::mutex> ilock = lock_initiator();  // see slew_to_coordinates()
        std::unique_lock<std::mutex> lock(mutex_);
        util::check_equatorial_slew_state(kCommandLimits, SlewGateChecks{{*this, "SlewToCoordinatesAsync"}, lock});
        // See slew_to_coordinates().
        check_link_locked();
        check_session_locked(session);
        check_not_parked("SlewToCoordinatesAsync");
        stop_jogs_before_motion(lock);

        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        clear_motion_outcome_locked();

        const SlewStart start = begin_slew_locked({ra, dec});  // see slew_to_coordinates()
        lock.unlock();
        send_slew(lock, start, session, ra, dec, "SlewToCoordinatesAsync");
    }

    void slew_to_target() override {
        double ra, dec;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_link_locked();  // before the unset target (#2075)
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException::asked_too_early("Target coordinates have not been set");
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        slew_to_coordinates(ra, dec);
    }

    void slew_to_target_async() override {
        double ra, dec;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_link_locked();  // before the unset target (#2075)
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException::asked_too_early("Target coordinates have not been set");
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        slew_to_coordinates_async(ra, dec);
    }

    void sync_to_coordinates(double ra, double dec) override {
        // #627: argument validation precedes the connection check.
        util::check_sync_arguments(ra, dec, "SyncToCoordinates");
        std::uint64_t session = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            util::check_sync_state(kCommandLimits, GateChecks{*this, "SyncToCoordinates"});
            // #4050: refuse Sync while an async slew or its landing gate is still pending, so a Sync just after
            // TheSkyX reports the slew complete cannot trigger a false far-miss failure. The flag alone decides: the
            // hold window can outlast a slew that failed.
            if (slewing_cached_) {
                throw AlpacaException("SyncToCoordinates is not allowed while a slew is in progress",
                                      AlpacaError::InvalidOperation);
            }
            // #2410: TheSkyX keeps its pointing model at power-up, so every Sync is bounded (a handset mount).
            const auto [current_ra, current_dec] = served_equatorial_locked();
            util::check_sync_bound("SyncToCoordinates", {current_ra, current_dec}, {ra, dec},
                                   max_sync_offset_degrees());
            session = wrapper_session_.load();
        }

        auto& protocol = BisqueProtocolWrapper::instance();
        protocol.sync_to_coordinates(ra, dec, session);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            target_ra_hours_ = ra;
            target_dec_degrees_ = dec;
            target_ra_set_ = true;
            target_dec_set_ = true;
        }
        publish_measurement();
    }

    void sync_to_target() override {
        double ra, dec;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_link_locked();  // before the unset target (#2075)
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException::asked_too_early("Target coordinates have not been set");
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        sync_to_coordinates(ra, dec);
    }

    void unpark() override {
        const std::uint64_t wire_session = check_link_now();  // see check_session_locked()
        // Held across the exchanges and the state write, as park() holds it: a Park that comes meanwhile follows it on
        // the wire and in the state (#3907), and a refused command has put the running motion back by now (#4049).
        const std::unique_lock<std::mutex> ilock = lock_initiator();
        uint64_t session = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_link_locked();
            check_session_locked(wire_session);
            session = session_;
        }
        auto& protocol = BisqueProtocolWrapper::instance();
        send_during_home([&] { protocol.unpark(wire_session); });
        // Confirm unpark.
        if (protocol.is_parked()) {
            throw AlpacaException("Failed to unpark mount");
        }
        std::lock_guard<std::mutex> lock(mutex_);
        // A disconnect or connect since: the state is the new session's (decision 0016 rule 6).
        if (session != session_) {
            throw AlpacaException("Not connected to TheSkyX", AlpacaError::NotConnected);
        }
        parked_ = false;
        parking_ = false;  // a park poll still running no longer blocks slews
        // and no longer sets parked_ when the mount reports parked (open-astro#2062). A FindHome goes on (#4049).
        if (!homing_locked()) {
            homing_ = false;
            motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
        }
    }

    bool get_can_move_axis(int axis) const override {
        if (axis < 0 || axis > 2) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return axis == 0 || axis == 1;
    }

    void move_axis(int axis, double rate) override {
        const AbortVerifyStarter start_stop_check_after{*this};  // a stop's check (#3701), once the locks are released
        std::exception_ptr unconfirmed;
        const std::optional<util::MoveAxisCap::Ticket> cap = move_axis_under_initiator(axis, rate, unconfirmed);
        // The initiator lock is released: the cap body's stop takes it (decision 0006 rule 4).
        if (cap) {
            seams_.move_axis_cap_before_start();
            try {
                start_move_axis_cap(axis, *cap);
            } catch (const std::exception&) {
                if (!unconfirmed) throw;  // else the start's own error is thrown
            }
        }
        if (unconfirmed) std::rethrow_exception(unconfirmed);
    }

    // Returns the cap's ticket when the move runs (a non-zero rate), armed when TheSkyX accepted the start. With no
    // usable reply to the start the axis may move all the same (#3905): the stop has been tried, `unconfirmed` holds
    // the error for the client, and the ticket's cap bounds the axis until that stop is verified.
    std::optional<util::MoveAxisCap::Ticket> move_axis_under_initiator(int axis, double rate,
                                                                       std::exception_ptr& unconfirmed) {
        // #627: argument validation precedes the connection check.
        if (axis < 0 || axis > 1) {  // the axis in the text, as get_axis_rate_range() words it
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        util::check_move_axis_arguments(kCommandLimits, axis, rate);
        // The gate's stop test, decided before the locks; the state half runs under mutex_ below.
        const bool stop = util::is_move_axis_stop(kCommandLimits, rate);
        const int speed = stop ? 0 : speed_index(rate);

        const std::uint64_t session = wrapper_session_.load();  // see check_session_locked()
        seams_.before_initiator_lock();
        // A disconnect must see and stop a jog accepted during the exchange. Release both locks before cap startup.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        util::MotionOwner::JogStart jog;  // PulseGuide can run while TheSkyX answers the open-loop start
        AbortVerifyRequest owed;          // what an earlier stop's check has not verified yet (#3701)
        // Set while a FindHome runs: its claim stands until TheSkyX has taken this command (#4049).
        std::optional<util::MotionClaim> during_home;
        const JogDuringHomeGuard clear_jog_during_home{*this};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            util::check_move_axis_state(kCommandLimits, stop, GateChecks{*this, "MoveAxis"});
            if (!stop) check_session_locked(session);
            owed = abort_verify_owed_.value_or(AbortVerifyRequest{});
            clear_motion_outcome_locked();
            // #2263: a move claims its own axis and a stop cancels its own axis, so a FindHome in flight loses it, once
            // TheSkyX has taken the command: a refused one leaves the FindHome alone (#4049). A Park refuses both
            // above, and a slew's Slewing stays the slew's own (slew_claim_) until TheSkyX reports it complete.
            // MoveAxis runs no body, so the claim is not kept.
            if (homing_locked()) {
                during_home = motion_owner_.observe(util::MotionOwner::kBothAxes);
                if (!stop) {
                    jog_during_home_ = axis;
                    motion_on_wire_ = true;
                }
            } else if (stop) {
                motion_owner_.cancel_keep_jogs(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
            } else {
                jog.claim(motion_owner_, axis);
                motion_on_wire_ = true;
            }
        }

        auto& protocol = BisqueProtocolWrapper::instance();

        if (stop) {
            stop_jogs_under_initiator(owed);
            if (during_home) {
                std::lock_guard<std::mutex> lock(mutex_);
                clear_home_error_locked(*during_home);
                motion_owner_.cancel_keep_jogs(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
            }
            return std::nullopt;
        }

        // Map axis + sign to direction.
        // Axis 0 (Primary/RA): positive=East(2), negative=West(3)
        // Axis 1 (Secondary/Dec): positive=North(0), negative=South(1)
        int direction;
        if (axis == 0) {
            direction = rate > 0 ? 2 : 3;  // East or West
        } else {
            direction = rate > 0 ? 0 : 1;  // North or South
        }

        // A hangup in place of the reply may follow the whole jog script, and a jog has no end of its own: the lost
        // link owes the stop, which the next connect sends first (#3474, as send_slew() keeps a slew's).
        const std::uint64_t hangups_before = protocol.hangup_count();
        try {
            send_during_home([&] { protocol.start_open_loop_motion(direction, speed, session); });
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex_);
            end_motion_send_locked(/*taken=*/false);
            if (protocol.hangup_count() != hangups_before) {
                relink_move_stop_.note_link_lost(true);
                throw;
            }
            const auto* alpaca = dynamic_cast<const AlpacaException*>(&e);
            const bool unsent = alpaca != nullptr && alpaca->error_code() == AlpacaError::NotConnected;
            if (is_theskyx_refusal(e) || unsent) throw;  // nothing started, as send_slew() judges it
            unconfirmed = std::current_exception();
        }
        const util::MoveAxisCap::Ticket cap = note_jog_started(axis, jog, during_home, /*taken=*/!unconfirmed);
        if (unconfirmed) {
            ALPACA_LOG_WARN("Bisque", "MoveAxis: TheSkyX did not confirm the start; the driver stops the axes");
            try {
                stop_jogs_under_initiator(owed);
            } catch (const std::exception& e) {
                ALPACA_LOG_ERROR("Bisque", std::string("MoveAxis: the stop of an unconfirmed start failed: ") +
                                               e.what() + "; the axis may still be moving");
            }
        }
        return cap;
    }

    // A FindHome that ended while a MoveAxis waited for the link may have kept an error: the MoveAxis is the newer
    // command and clears it, unless a disconnect ended both (`since` is what it observed at its gate). Under mutex_.
    void clear_home_error_locked(const util::MotionClaim& since) {
        const bool ours = motion_owner_.stop_reason(since) == util::StopReason::None;
        if (ours && !homing_) motion_error_.clear();
    }

    struct JogDuringHomeGuard {  // cleared on every exit; call sites hold no mutex_
        BisqueTelescopeDriver& self;
        ~JogDuringHomeGuard() {
            std::lock_guard<std::mutex> lock(self.mutex_);
            self.jog_during_home_.reset();
        }
    };

    // The jog of `axis` runs, or may run (not `taken`: the caller then stops it, and takes the owed stop check over).
    // With initiator_mutex_ held and mutex_ free.
    util::MoveAxisCap::Ticket note_jog_started(int axis, util::MotionOwner::JogStart& jog,
                                               const std::optional<util::MotionClaim>& during_home, bool taken) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (during_home) {
            clear_home_error_locked(*during_home);
            jog.claim(motion_owner_, axis);
            jog_during_home_.reset();
        }
        if (taken) {
            // A MoveAxis does not end a GOTO, so the Abort() still owed to one stays owed. It does not cut the jog: the
            // check starts again when the jogs end (resume_slew_stop_check_locked(), #4012).
            const auto owed = abort_verify_owed_;
            end_motion_send_locked(/*taken=*/true);
            if (owed && owed->slew) {
                abort_verify_owed_ = owed;
                abort_verify_owed_->axes[0] = abort_verify_owed_->axes[1] = false;
            }
        }
        jog.confirm();
        if (!taken) owe_unverified_limit_stop_locked(axis);  // the jog before may run on, and loses its cap below
        manual_axis_slewing_[axis] = true;
        // Each nonzero MoveAxis renews the cap: the old body sends no stop from here on (decision 0006 rules 3 and
        // 6). Its stop takes initiator_mutex_, which this call holds, and checks its stop reason there. A start that
        // threw never gets here, and leaves the cap that was running.
        const util::MoveAxisCap::Ticket cap = move_axis_cap_.arm(axis, move_axis_time_limit());
        move_axis_cap_tickets_[axis] = cap;  // #3350: what the other axis's cap stop records as it goes out
        leave_home_locked();  // see note_slew_started_locked()
        drop_poll_in_flight_locked();
        return cap;
    }

    std::pair<double, double> get_axis_rate_range(int axis) const override {
        if (axis < 0 || axis > 1) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return {preset_deg_per_sec(0), kMaxMoveAxisRateDegPerSec};
    }

    // One single-rate range for each preset: the rates MoveAxis takes, 0 (a stop) apart (#3909).
    std::vector<std::pair<double, double>> get_axis_rate_ranges(int axis) const override {
        if (axis == 2) return {};
        (void)get_axis_rate_range(axis);
        std::vector<std::pair<double, double>> ranges;
        ranges.reserve(kNumSlewSpeeds);
        for (int i = 0; i < kNumSlewSpeeds; ++i) {
            ranges.emplace_back(preset_deg_per_sec(i), preset_deg_per_sec(i));
        }
        return ranges;
    }

    void abort_slew() override {
        // The stop check (#2966) starts once the locks below are released: declared first, destroyed last.
        const AbortVerifyStarter start_abort_verify_after{*this};
        const PutBackBodyStarter start_put_back_body_after{*this};
        // Initiator lock: the state clear and the command follow any initiator whose command is on the wire.
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        std::unique_lock<std::mutex> lock(mutex_);
        // Only a lost link refuses: a latched fault still lets the stop try, as OnStep and SynScan do (#2102).
        check_connected();
        // ITelescopeV4: InvalidWhileParked while AtPark is true (#2806). A Park still in flight (parking_) is not
        // AtPark, so AbortSlew still cancels it.
        if (parked_) {
            throw AlpacaException("AbortSlew is not allowed while parked", AlpacaError::InvalidWhileParked);
        }
        // #2410: what was moving, so a stop that fails or is not verified keeps reporting it (fail closed). #2966: a
        // stop check of an earlier AbortSlew still running has not verified its stop, so this call takes it over.
        AbortVerifyRequest moving = abort_verify_owed_.value_or(AbortVerifyRequest{});
        moving.relink = false;
        moving.abort = true;
        moving.unanswered = false;
        const bool park_or_home = parking_ || homing_locked();  // its body, which had the time limit, ends below
        moving.slew = moving.slew || slewing_cached_ || park_or_home || slew_stop_owed_;
        moving.axes[0] = moving.axes[0] || manual_axis_slewing_[0];
        moving.axes[1] = moving.axes[1] || manual_axis_slewing_[1];
        const uint64_t session = session_;
        const ReplacedBody replaced = running_body_locked();
        begin_motion_command_locked();
        // Cancels a Park poll (it no longer sets parked_ when the mount reports parked, open-astro#2062) and a
        // FindHome; and no SlewToCoordinates wait owns Slewing any more.
        motion_owner_.cancel(util::MotionOwner::kBothAxes);
        const util::MotionClaim since = motion_owner_.observe(util::MotionOwner::kBothAxes);
        slew_claim_ = {};
        parking_ = false;  // a park poll still running no longer blocks slews
        homing_ = false;   // a FindHome still running no longer reports its outcome
        // Bumping the request id retires a running guide body: under mutex_ it
        // sends and records nothing. It is not cancelled or joined here, because a PulseGuide
        // started while the abort waits on the wrapper owns the slot by then.
        ++pulse_request_;
        pulse_generation_.bump();
        pulse_guide_error_.clear();
        pulse_guiding_ = false;
        slewing_cached_ = false;
        slew_poll_error_.clear();
        slew_hold_.clear();
        for (int axis = 0; axis < 2; ++axis) {
            owe_unverified_limit_stop_locked(axis);
            manual_axis_slewing_[axis] = false;
        }
        // The cap bodies run on until the stop went out and verified: a stop that fails puts the jog back, and the
        // jog keeps its 60 s cap. A body that wakes meanwhile waits on initiator_mutex_ and finds its flag cleared.
        drop_poll_in_flight_locked();
        // The stop is owed from before it goes out: a session that ends during the exchange leaves it to the next
        // connect (note_relink_stop_if_owed_locked(), #4012).
        if (moving.any()) abort_verify_owed_ = moving;
        // Release the driver mutex before the abort: protocol.abort() waits on
        // the wrapper mutex, which a pending pulse guide holds until TheSkyX
        // replies, and getters must not stall behind that wait. The abort is
        // sent only after the guide reply, never on the busy socket.
        lock.unlock();
        seams_.stopping();  // test seam
        auto& protocol = BisqueProtocolWrapper::instance();
        std::exception_ptr error;
        bool aborted = false;
        bool refused = false;
        try {
            protocol.abort();
            aborted = true;
            // TODO: no evidence says whether TheSkyX's Abort() alone ends an open-loop jog, so a jog always gets
            // DoCommand(10) as well. That needs its flag, which an unconfirmed start sets too (#3905).
            if (moving.axes[0] || moving.axes[1]) {
                protocol.stop_open_loop_motion();
            }
        } catch (...) {
            error = std::current_exception();
            refused = refused_by_theskyx(error);
        }
        seams_.stop_sent();
        if (error) {
            lock.lock();
            // The Park or FindHome may go on (#4049). One that had not gone out stays off the wire. Its body holds
            // Slewing and the time limit; the stop check sends Abort() again, which ends it (resend_abort()).
            const bool put_back = !aborted && motion_sent_at_ && put_back_body_locked(replaced, since);
            if (put_back && !refused && homing_) home_doubt_until_ = clock_.now() + kHomeStopGrace;
            // A disconnect or connect since: the state is the new session's (decision 0016 rule 6).
            if (session == session_ && moving.any()) {
                // An owed slew stop (the FindHome was not sent yet) stays: the restore below hands it back.
                if (park_or_home && !put_back && !slew_stop_owed_) {
                    arm_slew_stop_locked(util::park_time_budget(), "The motion ran on after a failed AbortSlew");
                }
                // The mount may still be moving: keep reporting it, raise the failure from Slewing, and let the stop
                // check send the stop again (#3921).
                restore_motion_after_failed_stop_locked(moving.slew && !put_back, moving.axes);
                keep_motion_error_locked("AbortSlew failed: " + exception_text(error));
                owe_failed_stop_check_locked(moving);
            } else if (session == session_) {
                move_axis_cap_.cancel_all();
            }
            std::rethrow_exception(error);
        }
        // #2396 AB-4, #2966: a stop that went out is not a stopped mount. The stop check verifies it on its own slot
        // (run_abort_verify()), started as this call returns, and ends the caps of the jogs it stopped (#3701).
        lock.lock();
        if (session != session_) return;
        owe_stop_check_locked(moving);
        if (!moving.any()) move_axis_cap_.cancel_all();
    }

    void slew_to_alt_az(double /*altitude*/, double /*azimuth*/) override {
        check_connected_now();
        throw AlpacaException("SlewToAltAz not supported", AlpacaError::MethodNotImplemented);
    }

    void slew_to_alt_az_async(double /*altitude*/, double /*azimuth*/) override {
        check_connected_now();
        throw AlpacaException("SlewToAltAzAsync not supported", AlpacaError::MethodNotImplemented);
    }

    void sync_to_alt_az(double /*altitude*/, double /*azimuth*/) override {
        check_connected_now();
        throw AlpacaException("SyncToAltAz not supported", AlpacaError::MethodNotImplemented);
    }

    // Test seams of the status poll (decision 0010): stop or resume its ticks, and run one tick on the calling
    // thread. A paused poll joins its thread, so it leaves no waiter on the task clock either. The pause holds
    // across a reconnect (#2560): the poll thread a later connect starts waits its ticks but probes nothing.
    void set_status_poll_paused_for_testing(bool paused) {
        polled_.pause_for_testing(paused);
        if (paused) {
            polled_.stop_and_join();
        } else {
            polled_.restart_poll_for_testing();
        }
    }

    // One full tick on the calling thread, paused or not, with the loss close that follows it. False when the link
    // is lost.
    bool poll_status_now_for_testing() {
        polled_.poll_now_for_testing();
        return !link_lost();
    }

    void probe_before_publish_for_testing(const std::function<void()>& hook) { probe(hook); }

    // The hook and spawn seams, for seams_for_testing().
    BisqueTelescopeSeams& seams() { return seams_; }

    bool slew_hold_active_for_testing() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return slew_hold_.active(clock_.now());
    }

    bool slew_hold_cleared_for_testing() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return slew_hold_.until() == util::HoldWindow::mono::min();
    }

private:
    // The motion a kept failure belongs to (#3702). An AbortSlew and a MoveAxis count as Slew: only Slewing raises
    // them.
    enum class Motion : std::uint8_t { Slew, Home, Park };

    // What a stop check owns: the session and epoch it was asked in, and what the stop was for, a slew and the jogs
    // (put back if the stop does not verify). It picks the stop sent again: Abort(), DoCommand(10) or both.
    struct AbortVerifyRequest {
        bool slew = false;
        bool axes[2] = {false, false};
        uint64_t session = 0;
        uint64_t epoch = 0;
        bool relink = false;  // the stop is a reconnect's: Slewing reads true until it is verified (#3348)
        bool abort = false;   // the stop is AbortSlew's: Slewing reads true until it is verified (#3907)
        bool unanswered = false;  // the stop failed (#3921): nothing counts as stopped until a resent one is answered

        bool any() const { return slew || axes[0] || axes[1]; }
    };

    // Decision 0009: lost when the poll latched it (a fault past the staleness bound, or the probe's lose_link()), or
    // at once on positive evidence: the wrapper saw TheSkyX close or reset the connection and released the socket.
    // Lock-free.
    bool link_lost() const {
        return polled_.link_lost() || !BisqueProtocolWrapper::instance().link_alive(wrapper_session_.load());
    }

    void check_connected() const {
        if (!connected_ || link_lost()) {
            throw AlpacaException("Not connected to TheSkyX", AlpacaError::NotConnected);
        }
    }

    // A lost link (NotConnected) or a latched fault (DriverException, Connected stays true, decision 0009 point 1).
    void check_link_locked() const {
        check_connected();
        check_no_fault_locked();
    }

    void check_no_fault_locked() const {
        const std::string fault = polled_.fault();
        if (!fault.empty()) {
            throw AlpacaException("Bisque mount communications compromised: " + fault, AlpacaError::DriverException);
        }
    }

    // The command gate's state checks in Bisque's words (#2258): util/telescope_command_gate.h decides the order,
    // these answer each step with the driver's own texts and reads.
    struct GateChecks {
        BisqueTelescopeDriver& driver;
        const char* who = nullptr;

        void check_connected() const { driver.check_connected(); }
        void check_not_parked(bool /*stop*/) const { driver.check_not_parked(who); }
        void check_no_fault() const { driver.check_no_fault_locked(); }
    };
    // PulseGuide's: the served value. What TheSkyX reports as IsTracking during a slew or an open-loop move is not
    // documented, so a value read then is not off (#3909).
    struct PulseGateChecks : GateChecks {
        void check_tracking() const {
            const auto held = driver.polled_.read();
            if (held && held->value.tracking_known && held->value.tracking_at_rest && !held->value.tracking) {
                throw AlpacaException(std::string(who) + " requires Tracking to be true",
                                      AlpacaError::InvalidOperation);
            }
        }
    };
    // A slew's Tracking check asks TheSkyX and releases the held mutex_ `lock` for that read. This type cannot be built
    // without the lock, so a missing lock does not compile (#2415).
    struct SlewGateChecks : GateChecks {
        std::unique_lock<std::mutex>& lock;

        void check_tracking() const { driver.check_tracking_for_slew(lock, who); }
    };

    // For a command that waited for initiator_mutex_ (#4049): `session` is wrapper_session_ as the call began. Its
    // checks read the present session, so one that began in an earlier session is refused here. A stop is not.
    // Under mutex_.
    void check_session_locked(std::uint64_t session) const {
        if (session != wrapper_session_.load()) {
            throw AlpacaException("The TheSkyX session of this command ended before it went out",
                                  AlpacaError::NotConnected);
        }
    }

    // initiator_mutex_ for a client's motion command. Call with no driver lock held.
    std::unique_lock<std::mutex> lock_initiator() {
        seams_.before_initiator_lock();
        return std::unique_lock<std::mutex>(initiator_mutex_);
    }

    // Returns the wrapper session it checked: a command that waits for the link goes out in that one only (#4049).
    std::uint64_t check_link_now() const {
        std::lock_guard<std::mutex> lock(mutex_);
        check_link_locked();
        return wrapper_session_.load();
    }

    void check_connected_now() const {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
    }

    void check_not_parked(const char* operation) const {
        if (parked_ || parking_) {
            throw AlpacaException(std::string(operation) + " is not allowed while parked",
                                  AlpacaError::InvalidWhileParked);
        }
    }

    // ── Snapshot-served state (decision 0010, Bisque adoption) ──────────────

    // The TheSkyX computer's UTC now, from the polled frame. UTCDate, SiderealTime and DestinationSideOfPier share it.
    std::chrono::system_clock::time_point remote_utc_locked() const {
        const auto frame = served_frame_locked();
        if (const auto anchor = frame.value.utc.current(frame.value.utc_sampled_at)) {
            const auto elapsed = clock_.now() - frame.value.utc_sampled_at;
            // Remote input can be near system_clock's limit; UtcOffset assumes ordinary dates.
            if (anchor->time_since_epoch().count() > 0 &&
                elapsed > std::chrono::system_clock::time_point::max() - *anchor) {
                throw AlpacaException("TheSkyX UTCDate exceeds the supported time range", AlpacaError::DriverException);
            }
            return *anchor + std::chrono::duration_cast<std::chrono::system_clock::duration>(elapsed);
        }
        throw AlpacaException(
            frame.value.utc_error.empty() ? "TheSkyX UTCDate has not been established" : frame.value.utc_error,
            frame.value.utc_error_code);
    }

    // The site longitude, or the refusal of the member that needs it while nobody has set one (#3909).
    double site_longitude_locked(const char* who) const {
        if (!site_longitude_) {
            throw AlpacaException(std::string(who) + (std::string_view(who) == "SiteLongitude"
                                                          ? " has not been set"
                                                          : " needs SiteLongitude, which has not been set"),
                                  AlpacaError::InvalidOperation);
        }
        return *site_longitude_;
    }

    double sidereal_hours_locked(const char* who) const {
        const auto utc = remote_utc_locked();  // a lost link or a fault first
        return util::local_sidereal_hours(utc, site_longitude_locked(who));
    }

    // The frame a getter serves, or the refusal that applies: a lost link (NotConnected), a latched fault
    // (DriverException "communications compromised", Connected stays true, decision 0009 point 1).
    // A frame past kSnapshotMaxAge is served as it is: stale is not lost. A connected driver always holds a frame:
    // connected_ is set only once the connect's seed published one, and every reset() runs with connected_ false.
    util::PolledState<PolledFrame>::Reading served_frame_locked() const {
        check_link_locked();
        return polled_.served();
    }

    // {RA hours, Dec degrees}
    std::pair<double, double> served_equatorial_locked() const {
        const auto frame = served_frame_locked();
        if (!frame.value.equatorial_known) {
            throw AlpacaException("Bisque mount position is not available: the last read failed",
                                  AlpacaError::DriverException);
        }
        return {frame.value.ra_hours, frame.value.dec_degrees};
    }

    // {altitude, azimuth}, degrees
    std::pair<double, double> served_altaz_locked() const {
        const auto frame = served_frame_locked();
        if (!frame.value.altaz_known) {
            throw AlpacaException("Bisque mount alt/az is not available: the last read failed",
                                  AlpacaError::DriverException);
        }
        return {frame.value.alt_degrees, frame.value.az_degrees};
    }

    // The age of the state DeviceState serves: how long ago the poll measured it, on the task clock. Takes only the
    // snapshot's own mutex.
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return polled_.age(); }

    // A write that changed what the mount's position means (a slew start, a move): drops the poll in flight,
    // so its older sample cannot overwrite what the control path knows. The next poll publishes.
    void drop_poll_in_flight_locked() const {
        polled_.write([](PolledFrame&) {});
    }

    void reset_snapshot_state_locked() {
        polled_.reset();
        settle_.clear();
        slew_poll_error_.clear();
    }

    // Every motion start clears AtHome, which only FindHome sets (ITelescopeV4, #2461): the four equatorial slews
    // here, and MoveAxis, Park, PulseGuide and Tracking on at their own sites.
    void note_slew_started_locked() {
        // #2719: a frame sampled while an earlier slew moved, or before it came to rest, is not this slew's start.
        const auto held = polled_.read();
        slew_start_ = held && held->value.equatorial_known && !slewing_cached_ && !rest_unpublished_
                          ? std::optional<util::MountPosition>({held->value.ra_hours, held->value.dec_degrees})
                          : std::nullopt;
        rest_unpublished_ = false;
        leave_home_locked();
        slewing_cached_ = true;
        slew_poll_error_.clear();
        slew_hold_.arm(clock_.now(), std::chrono::seconds(8));
        // TheSkyX reports no slew rate, so the budget is the util::kMaxSlewDuration cap.
        const auto budget = util::slew_time_budget(0.0, std::nullopt);
        arm_slew_stop_locked(
            budget, "The slew did not end within " +
                        std::to_string(std::chrono::duration_cast<std::chrono::seconds>(budget).count()) + " s");
        landing_ = util::LandingGate(slew_target_, clock_.now());  // each slew lands on its own target
        slew_started_at_ = clock_.now();
        drop_poll_in_flight_locked();
    }

    // #2719: true while a "complete" read with the mount at `at` may predate the motion (kSlewStartGrace): the
    // mount is off its target and either far from it, still at the slew's start, or at a start nobody knows. "Off its
    // target" is by the angle of the axes: near the pole the RA axis can still have a long way to turn to a target a
    // few arcsec away on the sky (#4147).
    bool complete_predates_motion_locked(const util::MountPosition& at, const util::MountPosition& target) const {
        if (clock_.now() - slew_started_at_ >= kSlewStartGrace) {
            return false;
        }
        if (util::axis_movement_arcsec(at, target) <= util::kStillToleranceArcsec) {
            return false;
        }
        return util::landing_miss_arcsec(at, target) > util::kLandingFarMissArcsec || !slew_start_ ||
               util::axis_movement_arcsec(at, *slew_start_) <= util::kStillToleranceArcsec;
    }

    // The Park or FindHome that runs as a motion command claims its axes (#4049, put_back_body_locked()); at most one
    // flag is set.
    struct ReplacedBody {
        bool parking = false;
        bool homing = false;
    };

    // The slew state a SlewToRaDec replaces (decision 0022 rule 2). The window and Slewing are armed before the
    // command goes out; a command TheSkyX refused started nothing, so undo_failed_slew_locked() puts back what an
    // accepted earlier slew had: its window, its Slewing, its kept poll error, its target with the landing gate, its
    // start, its time limit (#4012) and its slew_claim_, so a SlewToCoordinates still waiting for that slew lowers
    // Slewing when it lands. The owner's own claim cannot be handed back (its generations only grow), which is why
    // slew_claim_ is kept apart from it. The caller holds initiator_mutex_ from the arm to the undo, as every
    // slew_claim_ writer does, so no other slew start or abort lands in between.
    struct SlewStart {
        util::HoldWindow hold;
        bool slewing = false;
        std::string poll_error;
        int poll_error_code = AlpacaError::DriverException;
        util::MotionClaim claim_before;
        util::MotionClaim claim;  // this slew's, once it is armed
        bool stop_owed = false;   // the driver's stop of the motion it replaces has not verified (slew_stop_owed_)
        std::string stop_reason;
        Motion stop_of = Motion::Slew;
        // #4012: the target, landing gate, start and time limit of the slew it replaces.
        util::HoldWindow stop_window;
        bool stop_started = false;
        util::MountPosition target;
        util::LandingGate landing;
        std::optional<util::MountPosition> started_from;
        util::MotionTime started_at;
        bool rest_unpublished = false;
        ReplacedBody replaced;  // the FindHome that ran (#4049)
    };

    // A slew claims both axes (#2263) before it sets its flags (decision 0006 rule 3).
    SlewStart begin_slew_locked(const util::MountPosition& target) {
        return arm_slew_locked({slew_hold_,
                                slewing_cached_,
                                slew_poll_error_,
                                slew_poll_error_code_,
                                slew_claim_,
                                {},
                                slew_stop_owed_,
                                slew_stop_reason_,
                                slew_stop_of_,
                                slew_stop_window_,
                                slew_stop_started_,
                                slew_target_,
                                landing_,
                                slew_start_,
                                slew_started_at_,
                                rest_unpublished_,
                                running_body_locked()},
                               target);
    }

    // `start` holds the state the slew replaces; it is taken by value, so the caller owns its cleanup.
    SlewStart arm_slew_locked(SlewStart start, const util::MountPosition& target) {
        slew_target_ = target;
        motion_on_wire_ = true;
        slew_claim_ = motion_owner_.claim(util::MotionCommand::Slew);
        start.claim = slew_claim_;
        note_slew_started_locked();
        return start;
    }

    // True while `claim` is the slew whose Slewing flag slewing_cached_ is.
    bool owns_slewing_locked(const util::MotionClaim& claim) const {
        return slew_claim_.generation == claim.generation;
    }

    // The stop owed to the motion before it comes back first: a session that ended meanwhile hands it to the next
    // connect. The rest is put back unless a disconnect, a connect or a landing has lowered Slewing since the arm: the
    // state those wrote stands.
    void undo_failed_slew_locked(const SlewStart& start) {
        slew_stop_owed_ = start.stop_owed;
        slew_stop_reason_ = start.stop_reason;
        slew_stop_of_ = start.stop_of;
        end_motion_send_locked(/*taken=*/false);
        put_back_body_locked(start.replaced, start.claim);
        if (!owns_slewing_locked(start.claim) || !slewing_cached_) {
            return;
        }
        slew_hold_ = start.hold;
        slewing_cached_ = start.slewing;
        slew_poll_error_ = start.poll_error;
        slew_poll_error_code_ = start.poll_error_code;
        slew_claim_ = start.claim_before;
        slew_target_ = start.target;
        landing_ = start.landing;
        slew_start_ = start.started_from;
        slew_started_at_ = start.started_at;
        rest_unpublished_ = start.rest_unpublished;
        slew_stop_window_ = start.stop_window;
        slew_stop_started_ = start.stop_started;
        // The arm of the refused slew ended the stop that still verified: it is due again at once.
        if (start.slewing && start.stop_owed) {
            owe_slew_stop_locked(std::chrono::nanoseconds::zero(), slew_stop_reason_, slew_stop_of_);
        }
    }

    // #3921: TheSkyX took a Park or FindHome (`claim`), so the slew it replaced is over: its wait fails, and neither
    // its deadline nor its landing is judged any more. Called after the send, under the initiator_mutex_ hold of that
    // send: a refused command leaves the slew, its bound and the stop it owes a lost link untouched. A slew stop still
    // owed ends too: it would abort the Park or FindHome, which has its own deadline and stop.
    // `sent_at`: when TheSkyX took the command, which its time limit runs from. Returns whether a slew ran.
    bool end_replaced_slew(const util::MotionClaim& claim, util::MotionTime sent_at) {
        std::lock_guard<std::mutex> lock(mutex_);
        relink_move_stop_.stop_sent();                                     // #4029, as in send_slew()
        if (motion_owner_.stop_reason(claim) != util::StopReason::None) {  // a disconnect, during the send
            end_motion_send_locked(/*taken=*/true);
            return false;
        }
        motion_sent_at_ = sent_at;
        slew_claim_ = {};
        slew_hold_.clear();
        slew_poll_error_.clear();
        settle_.clear();  // that slew may have landed during the send
        // Cleared before the send too: only that slew's landing, or the stop its deadline sent, stored one since.
        motion_error_.clear();
        rest_unpublished_ = rest_unpublished_ || slewing_cached_;  // the held frame may show it moving (#2719)
        const bool slew_ran = std::exchange(slewing_cached_, false);
        end_motion_send_locked(/*taken=*/true);
        drop_poll_in_flight_locked();
        return slew_ran;
    }

    // One sample, taken without mutex_ (the protocol wrapper serialises each exchange). The position is
    // mandatory, so a failed read throws and the tick ends there; the other fields keep the last value when
    // their own read fails. An explicit unavailable UTC mode clears its anchor. `previous` is the frame refined.
    PolledFrame sample_frame(const PolledFrame& previous, bool at_rest) const {
        auto& protocol = BisqueProtocolWrapper::instance();
        PolledFrame frame = previous;
        const auto pos = protocol.get_ra_dec();
        frame.ra_hours = pos.ra_hours;
        frame.dec_degrees = pos.dec_degrees;
        frame.equatorial_known = true;
        frame.utc_error.clear();
        try {
            const auto utc = protocol.get_utc_date();
            frame.utc_sampled_at = clock_.now();  // Stamp this reply, not the end of the remaining telemetry queries.
            frame.utc.set(utc, frame.utc_sampled_at);
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::InvalidOperation) {
                frame.utc.clear();
            }
            frame.utc_error = e.what();
            frame.utc_error_code = e.error_code();
        } catch (const std::exception& e) {
            frame.utc_error = e.what();
            frame.utc_error_code = AlpacaError::DriverException;
        }
        try {
            const auto altaz = protocol.get_alt_az();
            frame.alt_degrees = altaz.altitude_degrees;
            frame.az_degrees = altaz.azimuth_degrees;
            frame.altaz_known = true;
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): keeps the last value
        }
        try {
            frame.tracking = protocol.is_tracking();
            frame.tracking_known = true;
            frame.tracking_at_rest = at_rest;
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): keeps the last value
        }
        try {
            // TheSkyX: 1 = west side of pier, else = east.
            // Alpaca: 0 = pierEast (OTA west of pier), 1 = pierWest (OTA east of pier).
            frame.side_of_pier = protocol.get_pier_side() == 1 ? 1 : 0;
            frame.pier_known = true;
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): keeps the last value
        }
        return frame;
    }

    // Where the control path ends or lands a move (sync, slew complete, home, park): reads the mount now and
    // publishes the frame, so a read right after sees the new position, not one from before the move. A failed
    // read leaves the position unknown, which the getters refuse until the next poll answers.
    // Call without mutex_: the token is taken under it, the sample runs without it (every getter takes it), and the
    // publish is under it again. A write since the token (an abort, a slew) drops the publish; a disconnect since
    // drops it too.
    // Returns the position read and its time, for the landing gate; nullopt when the read failed.
    std::optional<util::PositionReading> publish_measurement() const {
        std::unique_lock<std::mutex> lock(mutex_);
        const auto token = polled_.begin_poll();
        const bool at_rest = !in_motion_locked();
        lock.unlock();
        const auto measured = measure_frame(at_rest);
        const auto measured_at = clock_.now();
        lock.lock();
        if (!connected_) {
            return std::nullopt;
        }
        publish_measured_locked(token, measured);
        if (!measured) {
            return std::nullopt;
        }
        return util::PositionReading{{measured->ra_hours, measured->dec_degrees}, measured_at};
    }

    // The sample half of publish_measurement(), callable without mutex_. nullopt: the position read failed.
    std::optional<PolledFrame> measure_frame(bool at_rest) const {
        try {
            return sample_frame(polled_.read().value_or(util::PolledState<PolledFrame>::Reading{}).value, at_rest);
        } catch (const std::exception&) {
            return std::nullopt;
        }
    }

    // The publish half: `token` was taken before the sample, so a write since drops it.
    void publish_measured_locked(const util::PolledState<PolledFrame>::Token& token,
                                 const std::optional<PolledFrame>& measured) const {
        if (measured) {
            polled_.publish(token, *measured);
            drop_poll_in_flight_locked();  // a poll that sampled before this read must not replace it
        } else {
            polled_.write([](PolledFrame& frame) {
                frame.equatorial_known = false;
                frame.altaz_known = false;
            });
        }
    }

    // A motion the driver started and has not seen end, for the Tracking value read meanwhile (tracking_at_rest).
    bool in_motion_locked() const {
        return slewing_cached_ || manual_axis_slewing_[0] || manual_axis_slewing_[1] || parking_ || homing_ ||
               slew_stop_owed_ || abort_verify_owed_.has_value();
    }

    // True when the poll should ask TheSkyX whether an async slew is complete: one is in flight and no control-path
    // wait (SlewToCoordinates) is polling it already. The hold window is not read (decision 0022 rule 3, #2719).
    bool slew_poll_due_locked() const {
        return slewing_cached_ && slew_waiters_ == 0 && !(manual_axis_slewing_[0] || manual_axis_slewing_[1]);
    }

    struct SlewWaitGuard {
        explicit SlewWaitGuard(std::atomic<int>& count) : count_(count) { ++count_; }
        ~SlewWaitGuard() { --count_; }
        SlewWaitGuard(const SlewWaitGuard&) = delete;
        SlewWaitGuard& operator=(const SlewWaitGuard&) = delete;

    private:
        std::atomic<int>& count_;
    };

    // One poll tick for util::PolledState, on the poll thread with no driver lock held. The exchanges run WITHOUT
    // mutex_, so a getter never waits behind a slow link; the result is published under mutex_ in the same hold that
    // applies the slew outcome, and the probe returns nullopt so the module publishes nothing over it. A throw is a
    // failed tick (the module's fault latch and loss verdict).
    std::optional<PolledFrame> probe(const std::function<void()>& before_publish = {}) {
        // #2410, #2699: a slew stop whose window has passed starts first, every tick, whether or not a client polls;
        // not during the connect's seed.
        if (!seeding_.load()) {
            start_armed_slew_stop();
        }
        bool ask_slew = false;
        bool at_rest = false;
        util::PolledState<PolledFrame>::Token token;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_ && !seeding_.load()) {
                return std::nullopt;  // a session that ended under the tick: nothing to measure
            }
            ask_slew = slew_poll_due_locked();
            at_rest = !in_motion_locked();
            // Taken under the same mutex_ hold that decided ask_slew: a write (a retarget, an abort) that lands
            // after this point is newer than the token and drops the publish, and one before it is already in
            // the state slew_poll_due_locked() read.
            token = polled_.begin_poll();
        }
        // The completion flag is read BEFORE the position, so a frame that follows "complete" carries a position
        // measured after the stop.
        bool slew_complete = false;
        std::string slew_error;
        int slew_error_code = AlpacaError::DriverException;
        if (ask_slew) {
            try {
                slew_complete = BisqueProtocolWrapper::instance().is_slew_complete();
            } catch (const AlpacaException& ex) {
                slew_error = ex.what();
                slew_error_code = ex.error_code();
            } catch (const std::exception& ex) {
                slew_error = ex.what();
            }
        }
        const auto held = polled_.read();
        PolledFrame frame;
        try {
            frame = sample_frame(held ? held->value : PolledFrame{}, at_rest || slew_complete);
        } catch (const std::exception&) {
            fail_probe_if_link_gone();
            if (!seeding_.load()) {
                throw;
            }
            // The seed publishes a frame with nothing known even when TheSkyX does not answer the position.
        }
        // The slew-complete read and the optional reads swallow their own failures, so a hangup there returns here.
        fail_probe_if_link_gone();
        if (before_publish) before_publish();
        const util::MountPosition landing_at{frame.ra_hours, frame.dec_degrees};  // before the frame moves
        std::lock_guard<std::mutex> lock(mutex_);
        // A disconnect resets the snapshot under mutex_, so its token rejects this session's in-flight sample.
        // The slew outcome applies only with its frame: a write since the sample (a new slew, an abort) makes
        // the publish fail, and then the answer is about a slew that is no longer the current one.
        if (polled_.publish(token, std::move(frame)) && ask_slew && slewing_cached_) {
            if (!slew_error.empty()) {
                slew_poll_error_ = slew_error;
                slew_poll_error_code_ = slew_error_code;
            } else {
                slew_poll_error_.clear();
                if (slew_stop_owed_) {
                    // Left to run_slew_stop(), also between a stop that failed and the next one: IsSlewComplete reads
                    // true as soon as Abort() is taken, before the position has held still.
                } else if (slew_complete && motion_error_.empty()) {
                    if (!complete_predates_motion_locked(landing_at, slew_target_)) {
                        land_async_slew_locked(landing_at);
                    }
                } else if (slew_complete) {
                    // A slew the driver had to stop (a stored failure) ends where the stop left it: no landing to
                    // check.
                    slewing_cached_ = false;
                }
            }
        }
        return std::nullopt;
    }

    // Decision 0009 rule 2a: the wrapper saw TheSkyX close or reset the connection, in this tick or in an exchange
    // since the last one, and released the socket. The loss is stamped now (first wins) and latched, so the poll ends
    // after this tick and its on_lost() runs once; the frame is not published. During the connect's seed it only fails
    // the probe, so start() fails the Connect rather than publish a frame with nothing known.
    void fail_probe_if_link_gone() {
        if (BisqueProtocolWrapper::instance().link_alive(wrapper_session_.load())) {
            return;
        }
        if (!seeding_.load()) {
            link_lost_at_.note(clock_.now());
            polled_.lose_link();
        }
        throw AlpacaException("TheSkyX link lost during the status poll", AlpacaError::NotConnected);
    }

    // #2410 (#2396 AB-7): an async slew is over only once the landing gate sees the mount still after TheSkyX's
    // slew end. A mount at rest more than kLandingFarMissArcsec from its target did not land: Slewing raises it.
    // Called by the poll under mutex_, with the position sampled after the IsSlewComplete that read true.
    void land_async_slew_locked(const util::MountPosition& at) {
        const auto landing = landing_.feed(util::PositionReading{at, clock_.now()});
        if (landing == util::Landing::Settling) {
            return;
        }
        slewing_cached_ = false;
        slew_hold_.clear();  // landed: decision 0022 rule 2
        if (landing == util::Landing::FarMiss) {
            keep_motion_error_locked(far_miss_text("SlewToCoordinatesAsync", at, slew_target_));
            ALPACA_LOG_WARN("Bisque", motion_error_);
            return;
        }
        settle_.landed(clock_.now());
    }

    static std::string far_miss_text(const char* who, const util::MountPosition& at,
                                     const util::MountPosition& target) {
        return std::string(who) + ": the mount came to rest " +
               std::to_string(static_cast<int>(util::landing_miss_arcsec(at, target))) +
               " arcsec from its target, more than the " +
               std::to_string(static_cast<int>(util::kLandingFarMissArcsec)) + " arcsec a landing allows";
    }

    // #2410: a motion the driver had to stop or could not stop raises until the next motion command or a connect:
    // from Slewing whichever motion it was, from AtPark and AtHome only for `of` a Park or a FindHome (#3702).
    void keep_motion_error_locked(std::string text, Motion of = Motion::Slew) {
        motion_error_ = std::move(text);
        motion_error_of_ = of;
    }

    void check_motion_error_locked() const {
        if (!motion_error_.empty()) {
            throw AlpacaException(motion_error_, AlpacaError::DriverException);
        }
    }

    // Motion of this driver other than a slew, which slewing_cached_ says.
    bool motion_owned_locked() const {
        if (slew_stop_owed_ && !slewing_cached_) return true;  // its Park or FindHome body may be gone (#4012)
        if (parking_ || homing_locked()) return true;  // a Park or FindHome body still running (#2809)
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) return true;
        // A stop of AbortSlew or a reconnect is not a stopped mount until its check has verified it (#3348, #3907). A
        // MoveAxis(axis, 0) of a jog alone is not held: clients guide right after it.
        return abort_verify_owed_ && (abort_verify_owed_->relink || abort_verify_owed_->abort);
    }

    bool get_slewing_locked() const {
        check_motion_error_locked();
        if (motion_owned_locked()) return true;
        // Within the slew-force window, report as slewing without querying.
        if (slewing_cached_ && slew_hold_.active(clock_.now())) {
            return true;
        }
        if (!slewing_cached_) {
            return settle_.active(clock_.now());
        }
        // Past the window the poll asks TheSkyX and clears slewing_cached_ when the slew is complete. A failed
        // completion poll is not evidence that the slew completed: keep reporting in progress and surface the
        // protocol error until a reply clears it.
        if (!slew_poll_error_.empty()) {
            throw AlpacaException(slew_poll_error_, slew_poll_error_code_);
        }
        return true;
    }

    // ITelescopeV4: an equatorial slew with Tracking false is InvalidOperation
    // (open-astro#1274). The gate asks TheSkyX itself (a failed query falls back to the frame's value) and writes the
    // answer through to the snapshot, so the Tracking getter agrees with it at once; it does not read the frame, which
    // can be a poll period old and would refuse a slew right after the client switched Tracking on. A retarget of this
    // driver's own slew still in flight is not refused: the TheSkyX docs do not say what IsTracking reads during a
    // GOTO. Called with `lock` held; it releases it across each exchange and returns with it held again.
    void check_tracking_for_slew(std::unique_lock<std::mutex>& lock, const char* who) {
        if (own_slew_in_flight(lock)) {
            return;
        }
        if (!get_tracking_live(lock)) {
            throw AlpacaException(std::string(who) + " requires Tracking to be true", AlpacaError::InvalidOperation);
        }
    }

    // slewing_cached_ alone is not enough: it stays set until a poll tick or a wait loop sees the slew complete,
    // so ask TheSkyX, inside the hold window too (decision 0022 rule 3, #2719). A failed
    // poll proves nothing either way; the IsTracking read then decides. Lock handling as check_tracking_for_slew().
    bool own_slew_in_flight(std::unique_lock<std::mutex>& lock) {
        if (!slewing_cached_) {
            return false;
        }
        bool complete = false;
        lock.unlock();
        try {
            complete = BisqueProtocolWrapper::instance().is_slew_complete();
        } catch (const std::exception&) {
            lock.lock();
            return false;  // keep slewing_cached_: a failed poll is not completion
        }
        lock.lock();
        check_connected();
        if (!complete) {
            return true;
        }
        // The slew stop has not verified: it alone ends the motion, and a slew this gate refuses must not end it. A
        // slew that goes out takes the mount over (note_slew_started_locked()).
        if (slew_stop_owed_) {
            return false;
        }
        // A "complete" with the served position still at the start may predate the motion (#2719).
        const auto held = polled_.read();
        if (held && held->value.equatorial_known &&
            complete_predates_motion_locked({held->value.ra_hours, held->value.dec_degrees}, slew_target_)) {
            return true;
        }
        // No slew start or abort wrote meanwhile: both callers hold initiator_mutex_, as every slew_claim_ writer does.
        // No measurement here: an initiator is timed against the 1 s target, and a retarget starts a new slew at
        // once. Drop the tick in flight; the next poll publishes the position.
        drop_poll_in_flight_locked();
        slewing_cached_ = false;
        // No frame shows where it came to rest (#2719).
        rest_unpublished_ = true;
        slew_hold_.clear();  // landed: decision 0022 rule 2
        settle_.landed(clock_.now());  // the command that asks may still be refused; an accepted one ends it
        slew_poll_error_.clear();
        return false;
    }

    // A fresh read for the slew gate (a control-path call may talk to TheSkyX, and a Tracking the client just
    // switched on must not be refused on a frame up to a poll period old). Written through, so the getter agrees.
    // Lock handling as check_tracking_for_slew().
    bool get_tracking_live(std::unique_lock<std::mutex>& lock) {
        lock.unlock();
        try {
            const bool tracking = BisqueProtocolWrapper::instance().is_tracking();
            lock.lock();
            polled_.write([tracking, at_rest = !in_motion_locked()](PolledFrame& frame) {
                frame.tracking = tracking;
                frame.tracking_known = true;
                frame.tracking_at_rest = at_rest;
            });
            return tracking;
        } catch (...) {
            if (!lock.owns_lock()) {
                lock.lock();
            }
            // A failed read keeps what the Tracking getter would answer: the frame's last value.
            const auto held = polled_.read();
            return held && held->value.tracking_known && held->value.tracking;
        }
    }

    // Throws unless the blocking slew of `claim` and `session` is still this driver's (#3921): NotConnected once its
    // session ended, a reconnect since included, the failure of an AbortSlew whose stop failed, and InvalidOperation
    // when another slew, a Park, a FindHome or an AbortSlew took it. Called with `lock` (mutex_) held. A slew command
    // still on the wire may hand the claim back (undo_failed_slew_locked()), so a lost claim is judged once
    // initiator_mutex_ is free.
    void check_waiting_slew(std::unique_lock<std::mutex>& lock, const util::MotionClaim& claim, uint64_t session) {
        const auto check_session = [&] {
            check_connected();
            if (session != session_) {
                throw AlpacaException("SlewToCoordinates: the connection it started on has ended",
                                      AlpacaError::NotConnected);
            }
        };
        check_session();
        if (owns_slewing_locked(claim)) return;
        lock.unlock();
        const std::lock_guard<std::mutex> ilock(initiator_mutex_);
        lock.lock();
        check_session();
        if (owns_slewing_locked(claim)) return;
        // The slew may have ended short of its target. Only a slew, Park, FindHome or AbortSlew takes the claim, so a
        // failure of a MoveAxis started during the wait does not fail this slew (#2410).
        if (!motion_error_.empty()) {
            throw AlpacaException(motion_error_, AlpacaError::DriverException);
        }
        throw AlpacaException("SlewToCoordinates was ended by another slew, a Park, a FindHome or an AbortSlew",
                              AlpacaError::InvalidOperation);
    }

    // Called with `lock` held; each exchange runs with it released, so a getter never waits for a poll of TheSkyX.
    // `claim` and `session` are this slew's: the wait ends with an error once either is over (#3921).
    // #2410: once TheSkyX reports the slew complete, the landing gate reads the position every kStillSampleSpacing
    // until the mount is still; a mount at rest far from `target` fails the slew (#2396 AB-7).
    void wait_for_slew_complete(std::unique_lock<std::mutex>& lock, const util::MotionClaim& claim, uint64_t session,
                                util::MountPosition target) {
        // One failed poll is tolerated (a transient TheSkyX hiccup); this many in a
        // row is a persistent fault and is reported as such, not as a 120 s timeout.
        constexpr int kMaxConsecutivePollFailures = 3;
        int consecutive_failures = 0;
        auto start = clock_.now();
        util::LandingGate landing(target, start);  // fed only the reads that follow TheSkyX's slew end
        while (true) {
            check_waiting_slew(lock, claim, session);  // the lock was released since the last look
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(clock_.now() - start).count();
            if (elapsed > kSyncSlewDeadline.count()) {
                stop_timed_out_sync_slew(lock, claim);
            }
            int failure_code = AlpacaError::DriverException;
            std::string failure_what;
            bool complete = false;
            lock.unlock();
            try {
                complete = BisqueProtocolWrapper::instance().is_slew_complete();
                consecutive_failures = 0;
            } catch (const AlpacaException& ex) {
                // A racing disconnect stays NotConnected.
                if (ex.error_code() == AlpacaError::NotConnected) {
                    throw;
                }
                failure_code = ex.error_code();
                failure_what = ex.what();
                ++consecutive_failures;
            } catch (const std::exception& ex) {
                failure_what = ex.what();
                ++consecutive_failures;
            } catch (...) {
                failure_what = "unknown error";
                ++consecutive_failures;
            }
            if (complete) {
                // The position read after the stop is published first; Slewing clears in the next mutex_ hold.
                const auto reading = publish_measurement();
                lock.lock();
                const bool early = reading && complete_predates_motion_locked(reading->position, target);
                lock.unlock();
                if (early) {  // #2719: the mount has not left its start position yet
                    clock_.sleep_for(std::chrono::seconds(1));
                    lock.lock();
                    continue;
                }
                const auto outcome = landing.feed(reading);
                if (outcome == util::Landing::Settling) {
                    clock_.sleep_for(util::kStillSampleSpacing);
                    lock.lock();
                    continue;
                }
                seams_.slew_complete();  // test seam: a retarget lands before the outcome is applied
                lock.lock();
                check_waiting_slew(lock, claim, session);  // before "complete": a retarget or abort owns the flag
                slewing_cached_ = false;
                slew_hold_.clear();  // landed: decision 0022 rule 2
                if (outcome == util::Landing::FarMiss) {
                    keep_motion_error_locked(far_miss_text("SlewToCoordinates", reading->position, target));
                    ALPACA_LOG_WARN("Bisque", motion_error_);
                    drop_poll_in_flight_locked();
                    throw AlpacaException(motion_error_, AlpacaError::DriverException);
                }
                settle_.landed(clock_.now());
                // An AbortSlew, a motion command or a disconnect ends the settle time and so this wait.
                while (settle_.active(clock_.now())) {
                    lock.unlock();
                    clock_.sleep_for(kSettlePoll);
                    lock.lock();
                    check_waiting_slew(lock, claim, session);
                }
                return;
            }
            if (consecutive_failures >= kMaxConsecutivePollFailures) {
                // slewing_cached_ stays set: a failed poll is not evidence of arrival.
                throw AlpacaException("Slew completion poll failed " + std::to_string(consecutive_failures) +
                                          " times in a row: " + failure_what,
                                      failure_code);
            }
            clock_.sleep_for(std::chrono::seconds(1));
            lock.lock();
        }
    }

    // ── Motion safety (#2410, the #2396 pattern) ─────────────────────────────────────────────────────────────

    static std::string exception_text(const std::exception_ptr& error) {
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            return e.what();
        } catch (...) {
            return "unknown error";
        }
    }

    // is_theskyx_refusal() of a caught exception of any type.
    static bool refused_by_theskyx(const std::exception_ptr& error) {
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            return is_theskyx_refusal(e);
        } catch (...) {
            return false;
        }
    }

    // Every motion command and every connect clears a stored motion failure (Slewing raises it until then).
    void begin_motion_command_locked() {
        clear_motion_outcome_locked();
        end_abort_verify_locked();
    }

    // The start of a slew, Park, FindHome or MoveAxis: an older stop stays owed until TheSkyX takes the command
    // (end_motion_send_locked()).
    void clear_motion_outcome_locked() {
        motion_error_.clear();
        settle_.clear();
    }

    // #4012, the one rule for a stop the driver owes, its own (slew_stop_owed_) or a stop check's
    // (abort_verify_owed_): it ends when it verifies or when TheSkyX takes a new motion, and nothing else drops it.
    // Called once for each motion command that went out, when its outcome is known. Not `taken`: what was owed is
    // still owed, by the next connect if the session ended meanwhile. A MoveAxis does not end a slew in flight, so the
    // stop of that slew stays (an AbortSlew's or a reconnect's: note_jog_started()). Under mutex_, in the
    // initiator_mutex_ hold of the send.
    void end_motion_send_locked(bool taken) {
        motion_on_wire_ = false;
        if (taken) {
            end_abort_verify_locked();
            slew_stop_owed_ = slew_stop_owed_ && slewing_cached_;
        } else if (!connected_) {
            note_relink_stop_if_owed_locked();
        }
    }

    // A session that ends on a lost link while the driver had a slew or a MoveAxis running leaves the matching stop
    // for the next connect to send first: Abort() for a slew, DoCommand(10) for a MoveAxis. Under mutex_.
    void note_relink_stop_if_moving_locked() {
        note_relink_stop_if_owed_locked();
        if (slewing_cached_) {
            relink_abort_.note_link_lost(true);
        }
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            relink_move_stop_.note_link_lost(true);
        }
    }

    // #4029, #4408: the time limit of the jog on `axis` has begun a stop that no check has verified, so TheSkyX can
    // ignore the DoCommand(10) that ends the jog now too. That one may get no check (before a slew, Park or FindHome
    // that TheSkyX then refuses, or while a slew runs), or a check that the next MoveAxis ends, so the stop is owed
    // from here on: until a DoCommand(10) verifies or TheSkyX takes a slew, Park or FindHome. Before the jog and its
    // cap end. Under mutex_.
    void owe_unverified_limit_stop_locked(int axis) {
        if (manual_axis_slewing_[axis] && move_axis_cap_.stop_begun(axis)) relink_move_stop_.owe();
    }

    // #2966, #4012: a stop that is not verified leaves a mount that may still move: the driver's own stop of a slew, a
    // Park or a FindHome (slew_stop_owed_), and AbortSlew's or MoveAxis(axis, 0)'s, on the wire or in its check. A lost
    // link and a client disconnect both leave that stop to the next connect (decision 0009). While a motion command is
    // on the wire its outcome decides (end_motion_send_locked()). Under mutex_.
    void note_relink_stop_if_owed_locked() {
        if (motion_on_wire_) return;
        if (slew_stop_owed_) {
            relink_abort_.note_link_lost(true);
        }
        if (!abort_verify_owed_) return;
        if (abort_verify_owed_->slew) {
            relink_abort_.note_link_lost(true);
        }
        if (abort_verify_owed_->axes[0] || abort_verify_owed_->axes[1]) {
            relink_move_stop_.note_link_lost(true);
        }
    }

    // Call with `lock` (mutex_) released, right after the handshake: the stop goes out before any other command.
    // A stop that fails fails the connect, and the record stays for the next one. Returns what went out, for the stop
    // check: the records stay until the connect completes and hands it over (#3348, #3701).
    AbortVerifyRequest send_relink_stop_if_pending(std::unique_lock<std::mutex>& lock) {
        lock.lock();
        if (motion_on_wire_) {
            // A slew or Park the disconnect overtook has its answer and has not applied it: it decides what is owed.
            lock.unlock();
            { const std::lock_guard<std::mutex> ilock(initiator_mutex_); }
            lock.lock();
        }
        const bool abort_pending = relink_abort_.stop_owed();
        const bool move_stop_pending = relink_move_stop_.stop_owed();
        lock.unlock();
        const AbortVerifyRequest sent{
            .slew = abort_pending, .axes = {move_stop_pending, move_stop_pending}, .relink = true};
        if (!sent.any()) {
            return sent;
        }
        auto& protocol = BisqueProtocolWrapper::instance();
        try {
            if (abort_pending) {
                protocol.abort();
            }
            if (move_stop_pending) {
                protocol.stop_open_loop_motion();
            }
        } catch (const std::exception& e) {
            protocol.disconnect_session(wrapper_session_.load());
            throw AlpacaException(
                std::string("The mount was moving when the link to TheSkyX was lost, and the stop sent on connect "
                            "failed: ") +
                    e.what(),
                AlpacaError::DriverException);
        }
        ALPACA_LOG_INFO("Bisque", "Connect: sent the stop that the last session left owed");
        return sent;
    }

    // #3700: TheSkyX starts a slew, Park or FindHome without ending open-loop motion, so a running MoveAxis is stopped
    // first. A stop that fails refuses the command, and the jog keeps its flag and its cap. Call with initiator_mutex_
    // and `lock` (mutex_) held, after the gate; `lock` is released for the exchange.
    void stop_jogs_before_motion(std::unique_lock<std::mutex>& lock) {
        if (!manual_axis_slewing_[0] && !manual_axis_slewing_[1]) {
            return;
        }
        const uint64_t session = session_;
        lock.unlock();
        BisqueProtocolWrapper::instance().stop_open_loop_motion();
        lock.lock();
        if (session != session_) {
            throw AlpacaException("Not connected to TheSkyX", AlpacaError::NotConnected);
        }
        for (int axis = 0; axis < 2; ++axis) {
            owe_unverified_limit_stop_locked(axis);
            end_jog_locked(axis);
        }
        move_axis_cap_.cancel_all();
        resume_slew_stop_check_locked();  // TheSkyX may still refuse the command
        check_link_locked();
    }

    // MoveAxis(axis, 0): DoCommand(10), with initiator_mutex_ held and mutex_ free. It stops both axes, so it ends the
    // jogs of both (#3905): starting the other axis again would command motion that no client asked for just now.
    // `owed` is what an earlier stop's check has not verified yet: a new check takes it over, or runs on. A stop that
    // throws leaves the jogs and their caps.
    void stop_jogs_under_initiator(AbortVerifyRequest owed) {
        try {
            send_during_home([] { BisqueProtocolWrapper::instance().stop_open_loop_motion(); });
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            end_abort_verify_locked();
            const bool other_slew = slewing_cached_ && !owed.slew;  // moves the mount: no check can verify, the cap can
            for (int axis = 0; axis < 2; ++axis) owed.axes[axis] = owed.axes[axis] || manual_axis_slewing_[axis];
            restore_motion_after_failed_stop_locked(owed.slew, owed.axes);
            if (!other_slew) owe_failed_stop_check_locked(owed);
            throw;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        // No jog to stop: the check of the Abort() runs on. A new one would put the next Abort() off at each stop.
        if (owed.slew && !manual_axis_slewing_[0] && !manual_axis_slewing_[1]) return;
        end_abort_verify_locked();
        for (int axis = 0; axis < 2; ++axis) {
            if (!manual_axis_slewing_[axis]) continue;
            owed.axes[axis] = true;
            owe_unverified_limit_stop_locked(axis);
            end_jog_locked(axis);
            move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jogs
        }
        drop_poll_in_flight_locked();
        // #3701: the reply is not a stopped axis, so the stop check verifies it and only then ends the caps. During a
        // slew it cannot: the slew moves the mount, and the landing gate sees it at rest. A slew whose AbortSlew failed
        // is still owed its Abort() (#3921).
        owed.unanswered = owed.unanswered && owed.slew;
        const bool abort_failed = owed.unanswered;
        if (abort_failed || (!slewing_cached_ && (owed.axes[0] || owed.axes[1]))) {
            owe_stop_check_locked(owed);
        } else {
            move_axis_cap_.cancel_all();
        }
    }

    // Puts back what AbortSlew cleared when its stop failed or was not verified. Under mutex_.
    void restore_motion_after_failed_stop_locked(bool slew_active, const bool (&axes_active)[2]) {
        if (slew_active) {
            slewing_cached_ = true;
            // AbortSlew took the mount from the driver's own stop, which had not verified: hand it back.
            if (slew_stop_owed_) {
                owe_slew_stop_locked(kFailedStopRetry, slew_stop_reason_, slew_stop_of_);
            }
        }
        for (int axis = 0; axis < 2; ++axis) {
            if (axes_active[axis]) {
                motion_owner_.set_jogging(axis, true);
                manual_axis_slewing_[axis] = true;  // a cap body still waiting keeps its deadline; none is started here
            }
        }
    }

    // ── The stop check (#2396 AB-4, #2966, #3701) ────────────────────────────────────────────────────────────────
    // The stop of AbortSlew, MoveAxis(axis, 0) and a reconnect is followed on its own slot (abort_verify_) through
    // util::run_verified_stop(). Under mutex_ the command only notes the request; the check starts with no driver lock
    // held (AbortVerifyStarter, decision 0006 rule 4). The next motion command that TheSkyX takes, a connect or a
    // disconnect ends it.

    // Notes the check of a stop that went out, in this session; nothing for a stop of nothing. Under mutex_; the
    // caller's start_pending_abort_verify() starts it.
    void owe_stop_check_locked(AbortVerifyRequest request) {
        if (!request.any()) return;
        request.session = session_;
        request.epoch = abort_verify_epoch_;
        abort_verify_owed_ = request;
        abort_verify_pending_ = request;
    }

    // The jogs that held back the Abort() owed to a slew (note_jog_started()) have ended: its check starts again. Under
    // mutex_, as owe_stop_check_locked().
    void resume_slew_stop_check_locked() {
        if (!abort_verify_owed_ || !abort_verify_owed_->slew) return;
        const AbortVerifyRequest owed = *abort_verify_owed_;
        end_abort_verify_locked();
        owe_stop_check_locked(owed);
    }

    // #3921: the check of a stop that failed sends it again. On a lost link nothing can be sent and no check starts:
    // the stop stays owed, to the next connect (#4012). Under mutex_.
    void owe_failed_stop_check_locked(AbortVerifyRequest request) {
        request.unanswered = true;
        owe_stop_check_locked(request);
        if (link_lost()) abort_verify_pending_.reset();
    }

    // The check ends with the stop unverified: the flags the command cleared come back and Slewing raises `text`, after
    // the failure of the command's own stop if it had one. Under mutex_.
    void fail_stop_check_locked(const AbortVerifyRequest& request, const std::string& text) {
        abort_verify_owed_.reset();
        if (request.axes[0] || request.axes[1]) relink_move_stop_.owe();  // until a later check verifies one (#4029)
        restore_motion_after_failed_stop_locked(request.slew, request.axes);
        const bool stop_failed = request.unanswered && !motion_error_.empty();
        keep_motion_error_locked(stop_failed ? motion_error_ + "; " + text : text);
        ALPACA_LOG_ERROR("Bisque", motion_error_);
        drop_poll_in_flight_locked();
    }

    // A motion command TheSkyX takes, a newer stop and a connect end the check of an older stop: the epoch a body owns
    // moves on, so a body started late, or one cancelled while it waited for a lock, owns nothing. cancel() never
    // blocks, so mutex_ may be held (rule 10).
    void end_abort_verify_locked() {
        abort_verify_pending_.reset();
        abort_verify_owed_.reset();
        ++abort_verify_epoch_;
        abort_verify_.cancel();
    }

    bool newest_locked(const AbortVerifyRequest& request) const {
        return connected_ && session_ == request.session && abort_verify_epoch_ == request.epoch;
    }

    // Call without mutex_ held.
    bool newest(const AbortVerifyRequest& request) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return newest_locked(request);
    }

    // Starts the stop check AbortSlew asked for. Call with no driver lock held. A start the slot refuses is logged:
    // the stop went out, and the check is the safety net on top of it. The caller holds no initiator lock, so a newer
    // stop can start its own check first: abort_verify_start_mutex_ keeps this older start from taking its place
    // (#4057).
    void start_pending_abort_verify() noexcept {
        AbortVerifyRequest request;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!abort_verify_pending_) return;
            request = *abort_verify_pending_;
            abort_verify_pending_.reset();
        }
        try {
            seams_.abort_verify("before_start");
            const std::lock_guard<std::mutex> start_lock(abort_verify_start_mutex_);
            if (!newest(request)) return;  // a newer stop, motion or session owns the mount, and starts its own check
            abort_verify_.start([this, request](util::OperationContext& ctx) { run_abort_verify(ctx, request); });
        } catch (const std::exception& ex) {
            fail_abort_verify_start(request, ex.what());
        } catch (...) {
            fail_abort_verify_start(request, "unknown exception");
        }
    }

    // A check that did not start fails as one that never verifies: the stop is unverified, so the flags AbortSlew
    // cleared come back and Slewing raises it. The check is no longer owed, so PulseGuide is not held (#2966).
    void fail_abort_verify_start(const AbortVerifyRequest& request, const std::string& what) noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!newest_locked(request)) return;
        fail_stop_check_locked(request, "The stop is not verified, the stop check did not start: " + what);
    }

    // Starts the pending stop check when a scope that held the driver locks has ended.
    struct AbortVerifyStarter {
        BisqueTelescopeDriver& driver;
        ~AbortVerifyStarter() { driver.start_pending_abort_verify(); }
    };

    // Abort() again for an AbortSlew that failed, from its stop check or from the slew stop that goes on after it
    // (#4012). Once TheSkyX takes it, a Park or FindHome that went on meanwhile (put_back_body_locked(), #4049) is
    // over. Call with initiator_mutex_ held and mutex_ free.
    void resend_abort() {
        send_during_home([] { BisqueProtocolWrapper::instance().abort(); },
                         [this] {
                             if (!parking_ && !homing_locked()) return;
                             motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
                             parking_ = false;
                             homing_ = false;
                         });
    }

    // The body of the stop check. The command's stop already went out, so the first send_stop is skipped. If that stop
    // failed (`request.unanswered`, #3921), no read verifies until a resent one is answered: a slow jog looks still.
    // The motion flags are still set then, and a verified stop ends them; the command's failure stays stored. Every
    // util::kStopVerifyPollInterval it reads IsSlewComplete and the position; the stop is verified when IsSlewComplete
    // reads true and two position reads util::kStillSampleSpacing apart agree. The stop goes out again when a round
    // ends unverified, util::kStopResendRounds stops in all. A verified stop ends the MoveAxis caps of the jogs it
    // stopped; one that never verifies puts back the motion flags the command cleared (a cap still running stays) and
    // Slewing raises util::kStopNotVerifiedText. Each hook takes mutex_ only to check that the body still owns the
    // stop, and sends nothing once it does not (decision 0006 rule 6); a stop goes out under initiator_mutex_. A body
    // that owns nothing never cancels the slot: cancel() would reach a newer body.
    void run_abort_verify(util::OperationContext& ctx, const AbortVerifyRequest& request) {
        const auto owns_locked = [&] { return newest_locked(request) && ctx.stop_reason() == util::StopReason::None; };
        const auto owns = [&] {
            std::lock_guard<std::mutex> lock(mutex_);
            return owns_locked();
        };
        if (!owns()) return;  // a motion command in the start gap owns the mount
        auto& protocol = BisqueProtocolWrapper::instance();
        bool first_call = true;
        const auto send_stop = [&] {
            if (util::caller_sent_first_stop(first_call, !request.unanswered)) return;
            std::lock_guard<std::mutex> ilock(initiator_mutex_);  // order: initiator_mutex_, the wrapper, mutex_
            if (!owns()) return;
            ALPACA_LOG_WARN("Bisque", "Stop check: the stop is not verified; sending the stop again");
            if (request.slew) resend_abort();
            if (request.axes[0] || request.axes[1]) protocol.stop_open_loop_motion();
        };
        const auto read_status = [&]() -> std::optional<util::MotionStatusReading> {
            seams_.abort_verify("read_status");
            if (!owns()) return std::nullopt;
            const bool moving = !protocol.is_slew_complete();
            return util::MotionStatusReading{moving, clock_.now()};
        };
        const auto read_position = [&]() -> std::optional<util::PositionReading> {
            if (!owns()) return std::nullopt;
            const auto position = protocol.get_ra_dec();
            return util::PositionReading{util::MountPosition{position.ra_hours, position.dec_degrees}, clock_.now()};
        };
        // run_verified_stop calls all three on this operation's stack before it returns.
        const util::StopVerifyHooks hooks{std::cref(send_stop), std::cref(read_status), std::cref(read_position)};
        std::string failure;
        try {
            if (!util::run_verified_stop(ctx, clock_, hooks)) return;  // cancelled: the canceller owns the mount
        } catch (const AlpacaException& e) {
            failure = e.what();
        }
        if (!owns()) return;
        // Not between a motion command and its answer: the flags may be that command's (#4012).
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        if (!owns_locked()) return;
        if (failure.empty()) {
            abort_verify_owed_.reset();
            // Abort() alone ends no jog, and a slow one looks still: only a verified DoCommand(10) ends that record.
            if (request.axes[0] || request.axes[1]) relink_move_stop_.stop_sent();
            if (request.slew) slew_stop_owed_ = false;  // this stop verified in the place of the driver's own
            if (request.unanswered) {  // what the failed stop left set
                if (request.slew) slewing_cached_ = false;
                for (int axis = 0; axis < 2; ++axis) {
                    if (!request.axes[axis] || !manual_axis_slewing_[axis]) continue;
                    end_jog_locked(axis);
                    move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the jog
                }
                drop_poll_in_flight_locked();
            }
            // The stop verified: the jogs it ended need no cap. An axis whose jog flag is set keeps its own.
            for (int axis = 0; axis < 2; ++axis) {
                if (!manual_axis_slewing_[axis]) move_axis_cap_.cancel(axis);
            }
            return;
        }
        if (request.slew && !slew_stop_owed_) {  // three stops did not verify: the slew stop goes on (#4012)
            slew_stop_owed_ = true;
            slew_stop_reason_ = "The stop of the motion did not verify";
            slew_stop_of_ = Motion::Slew;
        }
        fail_stop_check_locked(request, failure);
    }

    // SlewToRaDec with initiator_mutex_ held and `lock` (mutex_) released. A TheSkyX error reply means the slew did
    // not start and is thrown as it is. No reply, or a send that failed, is not "not slewing": TheSkyX may have
    // taken the command, so the driver stops the mount and the slew fails (#2410).
    // `start` is the arm begin_slew_locked() made: a slew that did not start puts it back (undo_failed_slew_locked()).
    // A NotConnected is "nothing was sent" only when no hangup came during the call (the link was gone before it): a
    // hangup during it may follow the whole script, so TheSkyX may be slewing, and the slew keeps Slewing so the next
    // connect sends the stop (#3474). The count never resets, so the poll's on-lost release cannot hide the hangup.
    void send_slew(std::unique_lock<std::mutex>& lock, const SlewStart& start, std::uint64_t session, double ra,
                   double dec, const char* who) {
        auto& protocol = BisqueProtocolWrapper::instance();
        const std::uint64_t hangups_before = protocol.hangup_count();
        try {
            protocol.slew_to_ra_dec(ra, dec, session);
        } catch (const AlpacaException& e) {
            const bool unsent =
                e.error_code() == AlpacaError::NotConnected && protocol.hangup_count() == hangups_before;
            if (is_theskyx_refusal(e) || unsent) {
                seams_.motion_answered();
                lock.lock();
                undo_failed_slew_locked(start);  // nothing was sent, or TheSkyX refused it
                throw;
            }
            fail_unconfirmed_slew(
                lock, who, e.what(),
                e.error_code() == AlpacaError::NotConnected ? AlpacaError::NotConnected : AlpacaError::DriverException);
        } catch (const std::exception& e) {
            fail_unconfirmed_slew(lock, who, e.what());
        }
        lock.lock();
        end_motion_send_locked(/*taken=*/true);
        relink_move_stop_.stop_sent();  // #4029: the slew replaced the jog that an older stop did not end
        lock.unlock();
    }

    // #2699: the slew stop is due at once; it runs on its own slot when the caller's SlewStopStarter ends, and Slewing
    // stays true (from begin_slew_locked(): TheSkyX may be slewing) until it verifies.
    // `code`: NotConnected when the hangup ended the exchange (the stop is then the next connect's, decision 0009).
    [[noreturn]] void fail_unconfirmed_slew(std::unique_lock<std::mutex>& lock, const char* who, const std::string& why,
                                            int code = AlpacaError::DriverException) {
        lock.lock();
        const std::string unconfirmed = std::string(who) + ": TheSkyX did not confirm the slew (" + why + ")";
        owe_slew_stop_locked(std::chrono::nanoseconds::zero(), unconfirmed);
        end_motion_send_locked(/*taken=*/false);
        if (abort_verify_owed_ && connected_ && !link_lost()) {
            // What the older check read may predate this slew. The slew stop sends its Abort(); a jog's stop goes out
            // again and is checked from there.
            AbortVerifyRequest jogs = *abort_verify_owed_;
            jogs.slew = false;
            end_abort_verify_locked();
            owe_failed_stop_check_locked(jogs);
        }
        ALPACA_LOG_WARN("Bisque", unconfirmed + "; the driver stops the mount");
        drop_poll_in_flight_locked();
        throw AlpacaException(unconfirmed, code);
    }

    // The synchronous wait's 120 s deadline. Called with `lock` (mutex_) held; arms the slew stop due at once (it runs
    // on its own slot when the SlewToCoordinates call's SlewStopStarter ends) and throws. A slew start or an abort
    // since the wait began (`claim` no longer owns Slewing) owns the mount now and is left alone.
    [[noreturn]] void stop_timed_out_sync_slew(std::unique_lock<std::mutex>& lock, const util::MotionClaim& claim) {
        const std::string timed_out = "Slew timed out after " + std::to_string(kSyncSlewDeadline.count()) + " seconds";
        lock.unlock();
        std::lock_guard<std::mutex> ilock(initiator_mutex_);  // order: initiator_mutex_, the wrapper, mutex_
        lock.lock();
        if (owns_slewing_locked(claim) && connected_) {
            owe_slew_stop_locked(std::chrono::nanoseconds::zero(), timed_out);
            drop_poll_in_flight_locked();
        }
        throw AlpacaException(timed_out, AlpacaError::DriverException);
    }

    // #2410: a stop that failed after a slew deadline, an unconfirmed slew, a Park timeout or a FindHome timeout is
    // sent again kFailedStopRetry later: the status poll starts the slew stop again then (start_armed_slew_stop()). The
    // mount may be moving, so Slewing keeps reporting it. Under mutex_.
    void retry_failed_slew_stop_locked(const std::string& reason, Motion of) {
        slewing_cached_ = true;
        owe_slew_stop_locked(kFailedStopRetry, reason, of);
    }

    // ── The slew stop (#2410, #2699) ──────────────────────────────────────────────────────────────────────────────
    // A slew start arms slew_stop_window_ with its util::slew_time_budget(); the synchronous deadline and an
    // unconfirmed slew re-arm it due at once, and a stop that failed re-arms it kFailedStopRetry later. Once the window
    // has passed, start_armed_slew_stop() starts the stop on its own slot (slew_stop_): the status poll calls it every
    // tick, whether or not a client polls, and a call that armed a stop due at once calls it when its locks are
    // released (SlewStopStarter, decision 0006 rule 4). The body runs util::enforce_motion_deadline()
    // (stop_at_deadline()); a newer arm or a landing leaves it nothing to stop, and a disconnect joins it.

    // Arms the slew stop: due `after` from now, `reason` kept for Slewing, `of` the motion it stops. Under mutex_.
    void arm_slew_stop_locked(std::chrono::nanoseconds after, std::string reason, Motion of = Motion::Slew) {
        slew_stop_window_.arm(clock_.now(), after);
        slew_stop_reason_ = std::move(reason);
        slew_stop_of_ = of;
        slew_stop_started_ = false;
        slew_stop_owed_ = false;
    }

    // The same for a motion the driver has decided to stop: until a stop verifies, only the stop's body ends it.
    void owe_slew_stop_locked(std::chrono::nanoseconds after, std::string reason, Motion of = Motion::Slew) {
        arm_slew_stop_locked(after, std::move(reason), of);
        slew_stop_owed_ = true;
    }

    // True while the slew stop of `window` still owns the slew: Slewing set, the window not re-armed, the link up and
    // the body not cancelled or superseded. Under mutex_.
    bool slew_stop_owns_locked(const util::HoldWindow& window, const util::OperationContext& ctx) const {
        return slewing_cached_ && !link_lost() && slew_stop_window_.until() == window.until() &&
               ctx.stop_reason() == util::StopReason::None;
    }

    // True when the driver's stop is owed and nobody works on it: the command that ended its Park or FindHome body was
    // refused, or was no motion (Unpark, MoveAxis(axis, 0)). The slew stop then takes it over (#4012). Under mutex_.
    bool slew_stop_left_locked() const {
        const bool checked = abort_verify_owed_ && abort_verify_owed_->slew;
        return slew_stop_owed_ && !checked && !motion_on_wire_ && !slewing_cached_ && !parking_ && !homing_locked();
    }

    // Starts the armed slew stop once its window has passed, once per arm. Call with no driver lock held. A start the
    // slot refuses leaves the slew with no stop, so Abort() goes out once (fail closed) and Slewing raises the refusal.
    void start_armed_slew_stop() noexcept {
        util::HoldWindow window;
        std::string reason;
        Motion of = Motion::Slew;
        uint64_t session = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_ || link_lost()) return;
            if (slew_stop_left_locked()) {
                slewing_cached_ = true;
                owe_slew_stop_locked(std::chrono::nanoseconds::zero(), slew_stop_reason_, slew_stop_of_);
            }
            if (slew_stop_started_ || !slewing_cached_ || slew_stop_window_.until() == util::HoldWindow::mono::min() ||
                slew_stop_window_.active(clock_.now())) {
                return;
            }
            slew_stop_started_ = true;
            slew_stop_owed_ = true;
            window = slew_stop_window_;
            reason = slew_stop_reason_;
            of = slew_stop_of_;
            session = session_;
        }
        try {
            // A disconnect can land between the read above and start(), after its cancel_all_and_join(): the body
            // refuses a session other than the one that armed it (run_slew_stop()), and the next join reaps it.
            slew_stop_.start([this, window, reason, of, session](util::OperationContext& ctx) {
                run_slew_stop(ctx, window, reason, of, session);
            });
        } catch (const std::exception& e) {
            fail_slew_stop_start(window, of, session, e.what());
        }
    }

    void fail_slew_stop_start(const util::HoldWindow& window, Motion of, uint64_t session,
                              const std::string& what) noexcept {
        const auto owns_locked = [&] {
            return connected_ && session == session_ && slewing_cached_ && slew_stop_window_.until() == window.until();
        };
        std::string stop_error;
        try {
            std::lock_guard<std::mutex> ilock(initiator_mutex_);  // order: initiator_mutex_, the wrapper, mutex_
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!owns_locked()) return;
            }
            resend_abort();
        } catch (const std::exception& e) {
            stop_error = e.what();
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (!owns_locked()) return;
        keep_motion_error_locked("The slew stop could not start (" + what + "), so the driver sent Abort() once" +
                                     (stop_error.empty() ? "" : ", which failed: " + stop_error),
                                 of);
        ALPACA_LOG_ERROR("Bisque", motion_error_);
        drop_poll_in_flight_locked();
        if (stop_error.empty()) {
            slew_stop_owed_ = false;  // no body and no other stop follow: the status poll ends the motion
        } else {
            retry_failed_slew_stop_locked(std::string(slew_stop_reason_), of);  // #3921
        }
    }

    // Starts a slew stop due at once when a scope that held the driver locks has ended.
    struct SlewStopStarter {
        BisqueTelescopeDriver& driver;
        ~SlewStopStarter() { driver.start_armed_slew_stop(); }
    };

    // The body: the window has passed, so util::enforce_motion_deadline() runs the verified stop at once, while the
    // body still owns the slew (stop_at_deadline()). A slew still running at its deadline logs at INFO (decision 0007
    // rule 9, as the poll's bound did).
    void run_slew_stop(util::OperationContext& ctx, const util::HoldWindow& window, const std::string& reason,
                       Motion of, uint64_t session) {
        const auto owns_locked = [&] { return slew_stop_owns_locked(window, ctx); };
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Landed, aborted, re-armed, the link lost, or a disconnect since the arm (start_armed_slew_stop()).
            if (!connected_ || session != session_ || !owns_locked()) return;
        }
        stop_at_deadline(ctx, of, owns_locked, reason, [this] { slewing_cached_ = false; }, window, true);
    }

    // A FindHome body runs and still owns its claim. A claim or stop that retired the home (a MoveAxis stop or a
    // MoveAxis among them) ends it here even when no path cleared homing_; a command TheSkyX refused does not end it
    // (put_back_body_locked(), #4049). Call with mutex_ held.
    bool homing_locked() const { return homing_ && motion_owner_.stop_reason(home_claim_) == util::StopReason::None; }

    // A motion start moves the mount off home and retires a FindHome still running (#2461). Call with mutex_ held.
    void leave_home_locked() {
        at_home_ = false;
        homing_ = false;
    }

    // ── A Park or FindHome that goes on (#4049) ───────────────────────────────────────────────────────────────────
    // A motion command claims the axes before it goes out, which retires the body of a Park or FindHome still running.
    // When TheSkyX refuses the command, that motion goes on: put_back_body_locked() puts its flag back under a new
    // claim, and a new body, started once the initiator lock is released (PutBackBodyStarter, decision 0006 rule 4),
    // watches it to its end under its first time limit (motion_sent_at_). MoveAxis claims its axis only once TheSkyX
    // took it, so it has nothing to put back.

    ReplacedBody running_body_locked() const { return {parking_, homing_locked()}; }

    // `since` is the command's own claim (AbortSlew: what it observed after its cancel): a newer command, a stop or a
    // disconnect since owns the state. A motion past its time limit is not put back: the driver was already stopping
    // it, and the slew stop goes on with that (slew_stop_left_locked(), #4012). True when it put one back. Under
    // mutex_, with initiator_mutex_ held.
    bool put_back_body_locked(const ReplacedBody& replaced, const util::MotionClaim& since) {
        if (!(replaced.parking || replaced.homing) || past_time_limit_locked(replaced.parking) ||
            motion_owner_.stop_reason(since) != util::StopReason::None) {
            return false;
        }
        home_claim_ = motion_owner_.claim(util::MotionCommand::Slew);
        parking_ = replaced.parking;
        homing_ = replaced.homing;
        put_back_claim_ = home_claim_;
        return true;
    }

    // The Park or FindHome that TheSkyX took at motion_sent_at_ has used up its time limit. Under mutex_.
    bool past_time_limit_locked(bool park) const {
        const std::chrono::nanoseconds limit = park ? util::park_time_budget() : util::kMaxHomeSearchDuration;
        return motion_sent_at_ && clock_.now() - *motion_sent_at_ >= limit;
    }

    // A put-back Park or FindHome that reached its end is at rest: neither the stop check of the AbortSlew that failed
    // nor the slew stop after it (#4012) sends a further Abort(). Slewing keeps raising that failure. Under mutex_.
    void end_failed_abort_locked() {
        const auto& owed = abort_verify_owed_;
        if (owed && owed->unanswered && owed->slew && !owed->axes[0] && !owed->axes[1]) end_abort_verify_locked();
        slewing_cached_ = false;
        slew_stop_owed_ = false;
    }

    // Starts the body of the motion put_back_body_locked() put back. Call with no driver lock held. A FindHome that
    // had not gone out yet is sent now. A refused start leaves nobody to watch the motion: Slewing raises it.
    void start_put_back_body() noexcept {
        util::MotionClaim claim;
        std::optional<util::MotionTime> sent_at;
        bool park = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!put_back_claim_) return;
            claim = *put_back_claim_;
            put_back_claim_.reset();
            sent_at = motion_sent_at_;
            park = parking_;
        }
        bool flag = true;  // start_motion_body()'s: the catch below clears the member with the error, in one hold
        try {
            if (park) {
                const util::MotionTime start = sent_at.value_or(clock_.now());
                start_motion_body(
                    claim, [this, claim, start](util::OperationContext& ctx) { run_park_poll(ctx, claim, start); },
                    flag);
            } else {
                const bool send = !sent_at.has_value();
                start_motion_body(
                    claim, [this, claim, send](util::OperationContext& ctx) { run_home_poll(ctx, claim, send); }, flag);
            }
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (motion_owner_.stop_reason(claim) != util::StopReason::None) return;
            parking_ = false;
            homing_ = false;
            keep_motion_error_locked(
                std::string("The driver cannot watch the Park or FindHome that still runs: ") + e.what(),
                park ? Motion::Park : Motion::Home);
            ALPACA_LOG_ERROR("Bisque", motion_error_);
        }
    }

    // Starts the put-back body when a scope that held the driver locks has ended.
    struct PutBackBodyStarter {
        BisqueTelescopeDriver& driver;
        ~PutBackBodyStarter() { driver.start_put_back_body(); }
    };

    // Sends a command that may end a FindHome in TheSkyX (kHomeStopGrace). While it is counted, a "complete" read
    // decides nothing (run_home_poll()); until kHomeStopGrace after its reply, one does not prove the mount is at home.
    // A refused command ended nothing. It counts with no FindHome running too: one may go out while it waits for the
    // link. `taken_locked` runs in the mutex_ hold that ends the count, once TheSkyX took the command. Call without
    // mutex_ held.
    void send_during_home(const std::function<void()>& send, const std::function<void()>& taken_locked = {}) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++home_commands_in_flight_;
        }
        const auto settle = [&](bool taken, bool refused) {
            std::lock_guard<std::mutex> lock(mutex_);
            --home_commands_in_flight_;
            if (!refused) home_doubt_until_ = clock_.now() + kHomeStopGrace;
            if (taken && taken_locked) taken_locked();
        };
        try {
            send();
        } catch (...) {
            settle(false, refused_by_theskyx(std::current_exception()));
            throw;
        }
        settle(true, false);
    }

    // Clears parking_ unless a newer Park, an AbortSlew, an Unpark or a disconnect retired `claim` (they own it now).
    // Under mutex_.
    void end_parking_locked(const util::MotionClaim& claim) {
        if (motion_owner_.stop_reason(claim) == util::StopReason::None) parking_ = false;
    }

    // Starts a Park or FindHome body on motion_op_. Call without mutex_ held (AsyncOperation rule 10). A refused start
    // clears `flag` (parking_ or homing_) and rethrows, so it does not stay set with no body to clear it. A `claim`
    // that is retired by now starts nothing: its body would replace the newer owner's (#4049).
    void start_motion_body(const util::MotionClaim& claim, std::function<void(util::OperationContext&)> body,
                           bool& flag) {
        seams_.motion_start();
        std::lock_guard<std::mutex> start_lock(motion_start_mutex_);
        if (motion_owner_.stop_reason(claim) != util::StopReason::None) return;
        try {
            motion_op_.start(std::move(body));
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (motion_owner_.stop_reason(claim) == util::StopReason::None) flag = false;
            throw;
        }
    }

    // The Park body (#2809): polls IsParked once a second up to util::park_time_budget() (#2824) after `start`. A
    // timeout keeps its error in motion_error_ (stop_timed_out_park), which AtPark, AtHome and Slewing raise until the
    // next motion command or a connect. A newer Park or FindHome supersedes it; AbortSlew, Unpark and a disconnect
    // cancel it: a retired body returns at its next poll boundary and writes neither parked_ nor parking_
    // (open-astro#2062, decision 0006 rule 6).
    void run_park_poll(util::OperationContext& ctx, const util::MotionClaim& claim, util::MotionTime start) {
        struct ParkingGuard {  // cleared on every exit
            BisqueTelescopeDriver& self;
            const util::MotionClaim& claim;
            ~ParkingGuard() {
                std::lock_guard<std::mutex> lock(self.mutex_);
                self.end_parking_locked(claim);
            }
        } guard{*this, claim};
        const auto retired = [&] {
            std::lock_guard<std::mutex> lock(mutex_);
            return motion_owner_.stop_reason(claim) != util::StopReason::None;
        };
        auto& protocol = BisqueProtocolWrapper::instance();
        std::string last_error;  // a failed poll retries; the timeout names the last failure
        try {
            while (true) {
                if (retired()) return;
                if (clock_.now() - start >= util::park_time_budget()) {
                    stop_timed_out_park(ctx, claim, last_error);
                    return;
                }
                try {
                    if (protocol.is_parked()) break;
                } catch (const std::exception& e) {
                    last_error = e.what();
                } catch (...) {
                    last_error = "unknown error";
                }
                if (!ctx.wait_for(std::chrono::seconds(1))) return;  // a disconnect
                if (retired()) return;
                // The mount may have been disconnected meanwhile.
                check_connected_now();
            }
        } catch (...) {  // NOLINT(bugprone-empty-catch): a timeout kept its error; a disconnect owns the state
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Retired while its last IsParked was on the wire.
            if (motion_owner_.stop_reason(claim) != util::StopReason::None) return;
            parked_ = true;
            parking_ = false;
            end_failed_abort_locked();
        }
        publish_measurement();
    }

    // The FindHome body (#2809): sends FindHome, then polls IsSlewComplete once a second up to
    // util::kMaxHomeSearchDuration (#2823), whose expiry gets the verified stop (stop_at_deadline()). A refused
    // FindHome, a timeout or a lost link keeps its error in motion_error_, which AtHome, AtPark and Slewing raise until
    // the next motion command or a connect. A retired body (a newer motion, AbortSlew or a disconnect) reports nothing.
    // Not `send`: TheSkyX runs the home already (start_put_back_body()). A FindHome that fails while an earlier one
    // runs leaves that one, which ends at home too, so the body watches it under its first bound (#4049).
    void run_home_poll(util::OperationContext& ctx, const util::MotionClaim& claim, bool send) {
        const auto owns = [&] {  // under mutex_
            return motion_owner_.stop_reason(claim) == util::StopReason::None && homing_;
        };
        const auto fail = [&](const std::string& error) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!owns()) return;
            homing_ = false;
            keep_motion_error_locked(error, Motion::Home);
            ALPACA_LOG_WARN("Bisque", motion_error_);
        };
        auto& protocol = BisqueProtocolWrapper::instance();
        std::string last_error;  // a failed poll retries; the timeout names the last failure
        util::MotionTime start;  // the bound runs from the send's reply
        try {
            if (send) {
                // Under the initiator lock, as Park's send: an AbortSlew or motion command that retired the
                // claim before the body ran keeps the FindHome off the wire, and one that comes after it follows it.
                std::lock_guard<std::mutex> ilock(initiator_mutex_);
                std::uint64_t session = 0;
                util::MotionTime doubt_before;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!owns()) return;
                    session = wrapper_session_.load();
                    // Before the send: a command that gets the link right after it leaves its own doubt.
                    doubt_before = std::exchange(home_doubt_until_, util::MotionTime::min());
                    motion_on_wire_ = true;
                }
                try {
                    protocol.find_home(session);
                    static_cast<void>(end_replaced_slew(claim, clock_.now()));
                } catch (...) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    end_motion_send_locked(/*taken=*/false);
                    // A home the driver was already stopping is left to that stop, as in put_back_body_locked().
                    if (!motion_sent_at_ || past_time_limit_locked(/*park=*/false)) throw;
                    home_doubt_until_ = std::max(home_doubt_until_, doubt_before);
                    ALPACA_LOG_WARN("Bisque", "FindHome failed, and an earlier one still runs: " +
                                                  exception_text(std::current_exception()));
                }
            }
            seams_.home_answered();  // test seam: an AbortSlew lands before the first IsSlewComplete
            {
                std::lock_guard<std::mutex> lock(mutex_);
                start = motion_sent_at_.value_or(clock_.now());
            }
            while (true) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!owns()) return;
                }
                if (clock_.now() - start >= util::kMaxHomeSearchDuration) {  // #2823: the shared home-search bound
                    stop_at_deadline(ctx, Motion::Home, owns,
                                     "FindHome timed out after " +
                                         std::to_string(util::kMaxHomeSearchDuration.count()) + " seconds" +
                                         (last_error.empty() ? "" : "; last IsSlewComplete error: " + last_error),
                                     [&] { homing_ = false; });
                    return;
                }
                try {
                    if (protocol.is_slew_complete()) {
                        // A command whose answer is not in yet may have ended the home, or may be refused: read again.
                        std::lock_guard<std::mutex> lock(mutex_);
                        if (home_commands_in_flight_ == 0) break;
                    } else {
                        std::lock_guard<std::mutex> lock(mutex_);
                        home_moving_at_ = clock_.now();
                    }
                } catch (const std::exception& e) {
                    last_error = e.what();
                } catch (...) {
                    last_error = "unknown error";
                }
                if (!ctx.wait_for(std::chrono::seconds(1))) return;  // a disconnect
                check_connected_now();
            }
        } catch (const std::exception& e) {
            fail(std::string("FindHome failed: ") + e.what());
            return;
        } catch (...) {
            fail("FindHome failed with an unknown error");
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // A MoveAxis, slew or Park claimed the axes while TheSkyX homed, or a stop cancelled the home: the mount
            // is no longer this call's to report home (#2263).
            if (!owns()) return;
            homing_ = false;
            at_home_ = home_moving_at_ >= home_doubt_until_;
            end_failed_abort_locked();
            if (!at_home_) {
                keep_motion_error_locked("FindHome: the mount stopped within " +
                                             std::to_string(kHomeStopGrace.count()) +
                                             " s of another command, so it may not be at home; send FindHome again",
                                         Motion::Home);
                ALPACA_LOG_WARN("Bisque", motion_error_);
            }
        }
        publish_measurement();
    }

    // Park's deadline (#2410, #2824): util::park_time_budget(), then stop_at_deadline(). A newer Park, an AbortSlew,
    // an Unpark or a disconnect (`claim` retired, parking_) owns the mount and is left alone. Call with no driver lock
    // held.
    void stop_timed_out_park(util::OperationContext& ctx, const util::MotionClaim& claim,
                             const std::string& last_error) {
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(util::park_time_budget()).count();
        stop_at_deadline(
            ctx, Motion::Park, [&] { return parking_ && motion_owner_.stop_reason(claim) == util::StopReason::None; },
            "Park timed out after " + std::to_string(seconds) + " seconds" +
                (last_error.empty() ? "" : "; last IsParked error: " + last_error),
            [] {});
    }

    // A Park, FindHome or slew past its deadline (#2824, #2823, #2699): util::enforce_motion_deadline() with Abort()
    // (TheSkyX's Park docs monitor a park with IsSlewComplete) and `deadline` (a Park or FindHome passes none: its body
    // has checked its own deadline, and an unarmed window reads as passed), then `timed_out` is kept for Slewing. A
    // stop that does not verify keeps Slewing true and is armed again kFailedStopRetry later
    // (retry_failed_slew_stop_locked()), which the status poll then starts. `owns_locked` (under mutex_) says the body
    // still owns the motion `of`; `end_locked` clears its flag, under mutex_, once the outcome is kept.
    // `info_on_success`: a stop a client caused logs at INFO (decision 0007 rule 9). Call with no driver lock held.
    void stop_at_deadline(util::OperationContext& ctx, Motion of, const std::function<bool()>& owns_locked,
                          const std::string& timed_out, const std::function<void()>& end_locked,
                          util::HoldWindow deadline = {}, bool info_on_success = false) {
        uint64_t session = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            session = session_;
            // The driver has decided to stop a Park or FindHome (a slew's stop is owed already): a session that ends
            // before the stop verifies leaves it to the next connect (#4012), and an AbortSlew that fails hands it
            // back.
            if (connected_ && !slew_stop_owed_ && owns_locked()) {
                owe_slew_stop_locked(kFailedStopRetry, timed_out, of);
            }
        }
        // A disconnect and reconnect during the stop leave the state to the new session (decision 0016 rule 6).
        const auto owns = [&] { return connected_ && session == session_ && owns_locked(); };
        util::StopVerifyHooks hooks;
        // The slew stop may run beside a Park or FindHome that an AbortSlew did not stop (#4049): its Abort() ends it.
        const bool slew_stop = deadline.until() != util::HoldWindow::mono::min();
        const auto send_stop = [&] {
            std::lock_guard<std::mutex> ilock(initiator_mutex_);  // order: initiator_mutex_, the wrapper, mutex_
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!owns()) return;
            }
            if (slew_stop) {
                resend_abort();
            } else {
                BisqueProtocolWrapper::instance().abort();
            }
        };
        hooks.send_stop = [&send_stop] { send_stop(); };
        hooks.read_status = [this]() -> std::optional<util::MotionStatusReading> {
            const bool moving = !BisqueProtocolWrapper::instance().is_slew_complete();
            return util::MotionStatusReading{moving, clock_.now()};
        };
        hooks.read_position = [this]() -> std::optional<util::PositionReading> {
            const auto position = BisqueProtocolWrapper::instance().get_ra_dec();
            return util::PositionReading{util::MountPosition{position.ra_hours, position.dec_degrees}, clock_.now()};
        };
        std::string stop_failure;
        try {
            // True only while the deadline has not passed, and false when cancelled: nothing to keep either way.
            static_cast<void>(util::enforce_motion_deadline(ctx, clock_, deadline, hooks, timed_out));
            return;
        } catch (const AlpacaException& e) {
            if (e.what() != timed_out) stop_failure = e.what();  // the expired text is the verified stop
        }
        seams_.stop_sent();  // test seam: a disconnect and reconnect land during the stop
        std::lock_guard<std::mutex> lock(mutex_);
        if (!owns()) return;
        end_locked();
        slew_stop_owed_ = false;
        drop_poll_in_flight_locked();
        if (stop_failure.empty()) {
            keep_motion_error_locked(timed_out + "; the driver stopped the mount", of);
            if (info_on_success) {
                ALPACA_LOG_INFO("Bisque", motion_error_);
            } else {
                ALPACA_LOG_WARN("Bisque", motion_error_);
            }
            return;
        }
        keep_motion_error_locked(timed_out + ", and stopping it failed: " + stop_failure, of);
        ALPACA_LOG_ERROR("Bisque", motion_error_);
        retry_failed_slew_stop_locked(timed_out, of);
    }

    // ── The MoveAxis cap (#2410, #2651, #3304) ───────────────────────────────────────────────────────────────────
    // util::MoveAxisCap owns the per-axis slots, the start guard and the deadline run. The driver supplies one start's
    // body: the verified stop's hooks, the outcome it keeps for Slewing and the stop of a refused start (fail closed),
    // which is MoveAxis(axis, 0)'s own.
    void start_move_axis_cap(int axis, const util::MoveAxisCap::Ticket& ticket) {
        // #3350: the other axis's ticket as the body's last stop went out, written by the stop and read by the outcome
        // (both under mutex_, on the body's thread).
        auto other_at_stop = std::make_shared<util::MoveAxisCap::Ticket>();
        util::MoveAxisCap::Body body;
        body.hooks = [this, axis, other_at_stop](util::OperationContext& ctx) {
            return move_axis_cap_hooks(axis, ctx, *other_at_stop);
        };
        body.outcome = std::bind_front(&BisqueTelescopeDriver::keep_move_axis_cap_outcome, this, axis, other_at_stop);
        body.emergency_stop = [this, axis] {
            std::exception_ptr none;  // a stop leaves it empty
            static_cast<void>(move_axis_under_initiator(axis, 0.0, none));
            return true;
        };
        move_axis_cap_.start(ticket, body);
    }

    // True while the cap body of `axis` still owns its move: connected, not cancelled or superseded, the axis still
    // jogging. Caller holds mutex_.
    bool move_axis_cap_owns_locked(int axis, const util::OperationContext& ctx) const {
        return connected_ && ctx.stop_reason() == util::StopReason::None && manual_axis_slewing_[axis];
    }

    // Open-loop motion outlives a slew claim. End only the jog, leaving any newer slew or home in charge.
    void end_jog_locked(int axis) {
        motion_owner_.cancel_jog(axis);
        manual_axis_slewing_[axis] = false;
    }

    // The hooks of one verified stop. The stop is DoCommand(10), which stops both axes; it takes initiator_mutex_,
    // the lock every motion initiator holds across its exchange, then checks its stop reason: a MoveAxis that
    // renewed or stopped the axis cancelled the slot while it held that lock (decision 0006 rule 6). The reads take no
    // driver lock. Both axes are verified together, since both are stopped. Each stop records the other axis's ticket
    // in `other_at_stop` (#3350): no MoveAxis arms between that record and the send, since both hold initiator_mutex_.
    util::StopVerifyHooks move_axis_cap_hooks(int axis, util::OperationContext& ctx,
                                              util::MoveAxisCap::Ticket& other_at_stop) {
        return {
            .send_stop =
                [this, axis, &ctx, &other_at_stop] {
                    std::lock_guard<std::mutex> ilock(initiator_mutex_);
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        if (!move_axis_cap_owns_locked(axis, ctx)) {
                            return;
                        }
                        other_at_stop = move_axis_cap_tickets_[1 - axis];
                    }
                    BisqueProtocolWrapper::instance().stop_open_loop_motion();
                },
            .read_status = [this]() -> std::optional<util::MotionStatusReading> {
                // TODO (rig evidence owed): TheSkyX shows no open-loop motion flag, so IsSlewComplete is read and is
                // taken to read complete during a jog; position stillness decides. If a Paramount reads "not
                // complete" during a jog, the cap stop never verifies.
                const bool moving = !BisqueProtocolWrapper::instance().is_slew_complete();
                return util::MotionStatusReading{moving, clock_.now()};
            },
            .read_position = [this]() -> std::optional<util::PositionReading> {
                const auto position = BisqueProtocolWrapper::instance().get_ra_dec();
                return util::PositionReading{util::MountPosition{position.ra_hours, position.dec_degrees},
                                             clock_.now()};
            },
        };
    }

    // What the cap kept, only while the body still owns its move: the stop verified, so both axes stand still and
    // Slewing raises the text until the next motion command (a client can cause it: INFO, decision 0007 rule 9); or
    // the stop did not verify, so the flags stay and Slewing raises the failure (WARN; a lost link keeps them for the
    // next connect's stop).
    // Lease book (#2856): note_axis_stopped() stays here, under mutex_ beside the flag write, so the book and the jog
    // flags change together.
    void keep_move_axis_cap_outcome(int axis, const std::shared_ptr<const util::MoveAxisCap::Ticket>& other_at_stop,
                                    const util::OperationContext& ctx, util::MoveAxisCap::Outcome outcome,
                                    const std::string& text) {
        const AbortVerifyStarter start_stop_check_after{*this};
        std::lock_guard<std::mutex> lock(mutex_);
        if (link_lost() || !move_axis_cap_owns_locked(axis, ctx)) {
            return;  // a newer command, a stop, AbortSlew or a disconnect owns the axis
        }
        keep_motion_error_locked(util::MoveAxisCap::report(outcome, motion_error_, text));
        drop_poll_in_flight_locked();
        const int other = 1 - axis;
        if (outcome == util::MoveAxisCap::Outcome::StopFailed) {
            ALPACA_LOG_WARN("Bisque", motion_error_);
            // The GOTO of an earlier AbortSlew may be what still moves the mount: its Abort() goes out now, with the
            // jogs' stop, unless the client has started the other axis since (#4012).
            if (abort_verify_owed_ && abort_verify_owed_->slew &&
                (move_axis_cap_.latest(*other_at_stop) || !manual_axis_slewing_[other])) {
                AbortVerifyRequest owed = *abort_verify_owed_;
                for (int i = 0; i < 2; ++i) owed.axes[i] = manual_axis_slewing_[i];
                end_abort_verify_locked();
                owe_failed_stop_check_locked(owed);
            }
            return;
        }
        relink_move_stop_.stop_sent();  // #4029: both axes stand still, so an earlier stop is not owed either
        // DoCommand(10) stops open loop motion on both axes. The other axis's jog ended with it only while the ticket
        // the last stop recorded is still its latest arm (#3350): a MoveAxis that renewed or started it after the stop
        // went out still runs, under its own cap. Then its cap has nothing left to stop.
        end_jog_locked(axis);
        move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jogs
        // A default ticket (the other axis was never armed when the stop went out) has serial 0, never the latest.
        if (move_axis_cap_.latest(*other_at_stop)) {
            end_jog_locked(other);
            move_axis_leases().note_axis_stopped(other);
            move_axis_cap_.cancel(other);
        }
        if (!manual_axis_slewing_[other]) resume_slew_stop_check_locked();
        ALPACA_LOG_INFO("Bisque", motion_error_);
    }

    util::TaskClock& clock_;
    int device_number_;
    ConnectionInfo connection_info_;
    std::mutex transition_mutex_;
    // Serialises the motion initiators (MoveAxis, the slew forms, Park, FindHome) with AbortSlew across gate, exchange
    // and state write. Order: initiator_mutex_, the wrapper's per-link lock, mutex_ (leaf).
    std::mutex initiator_mutex_;
    mutable std::mutex mutex_;
    bool connected_ = false;
    // What get_connected() reads: true only once a connect has fully finished and the link is not
    // lost. Written under mutex_ or transition_mutex_, read with no lock (#910).
    std::atomic<bool> published_connected_{false};

    double target_ra_hours_ = 0.0;
    double target_dec_degrees_ = 0.0;
    // open-astro#346 (the shape #304 fixed on the Sky-Watcher driver): ASCOM
    // treats the two target properties as independent, so each must throw
    // InvalidOperation until that property itself has been written. One shared flag
    // let a write to either unlock both, and a client reading the one it did
    // not set got a default 0 instead of an error. The paths that legitimately
    // define both coordinates at once -- the slew and sync coordinate forms,
    // the position-override and arrival reads, and the connect/disconnect
    // resets -- still set or clear both.
    mutable bool target_ra_set_ = false;
    mutable bool target_dec_set_ = false;

    std::atomic<double> aperture_diameter_m_ = 0.0;
    std::atomic<double> focal_length_m_ = 0.0;

    // Snapshot-served state (decision 0010): `polled_`, declared last. The probe takes mutex_ only around its token
    // and its publish.
    mutable std::string slew_poll_error_;  // last failed IsSlewComplete poll, under mutex_
    int slew_poll_error_code_ = AlpacaError::DriverException;
    std::atomic<int> slew_waiters_{0};  // SlewToCoordinates waits polling by themselves; atomic: a wait that throws
                                        // leaves its guard without mutex_
    // The wrapper session this driver's last connect opened: its verdicts and releases name it, so another Bisque
    // device's session is never read as this one's or released by it (#3474).
    std::atomic<std::uint64_t> wrapper_session_{0};
    std::atomic<bool> seeding_{false};  // the connect's first probe: it publishes a frame even when TheSkyX is silent
    // Test seams, bound in the constructor; empty in production. Declared before the slots it binds, whose bodies the
    // destructor joins before any member dies.
    BisqueTelescopeSeams seams_;

    // The site, each value on its own: nullopt until set or configured. TheSkyX is not asked for it.
    std::optional<double> site_latitude_;
    std::optional<double> site_longitude_;
    std::optional<double> site_elevation_m_;

    mutable bool parked_ = false;
    // Under mutex_ (#2263). A slew, Park or FindHome claims both axes, a MoveAxis its own; AbortSlew, a disconnect
    // and Unpark (unless a FindHome runs, #4049) cancel both, MoveAxis(axis, 0) its own. A Park or FindHome that is no
    // longer None is retired: it writes neither parked_, parking_ nor at_home_ (open-astro#2062). The driver never asks
    // slew_running() and never calls finished(): TheSkyX runs the slews, parks and homes, and the PulseGuide refusal
    // reads slewing_cached_, homing_ and the owner's jog state (#2503). A slew, park or home stops open-loop motion
    // first (#3700). Pulses are not claimed: one DirectGuide holds the socket and nothing can end it early.
    util::MotionOwner motion_owner_;
    bool parking_ = false;     // under mutex_; a Park is sent and its IsParked poll runs; refuses slews like parked_
    mutable bool at_home_ = false;
    mutable bool homing_ = false;   // under mutex_; a FindHome body runs and owns its outcome (homing_locked())
    util::MotionClaim home_claim_;  // under mutex_; the claim of the FindHome homing_ is for
    // #4049, under mutex_: when TheSkyX took the Park or FindHome in flight (empty: the FindHome has not gone out), the
    // claim of a body to start again, the commands send_during_home() has on the wire, until when a "complete" read
    // does not prove the mount is at home, and the last read that said a FindHome still moves (kept across its bodies).
    std::optional<util::MotionTime> motion_sent_at_;
    std::optional<util::MotionClaim> put_back_claim_;
    int home_commands_in_flight_ = 0;
    std::optional<int> jog_during_home_;  // the axis of a MoveAxis on the wire while a FindHome runs: refuses a pulse
    util::MotionTime home_doubt_until_ = util::MotionTime::min();
    util::MotionTime home_moving_at_ = util::MotionTime::min();
    // Orders the claim check and the start of the Park and FindHome bodies. Taken with no driver lock held; it nests
    // the slot's lock only, and mutex_ when a start is refused.
    std::mutex motion_start_mutex_;
    mutable bool slewing_cached_ = false;
    // Under mutex_; the claim of the slew whose flag slewing_cached_ is. Set by a slew start, put back by a refused
    // SlewToRaDec, emptied by AbortSlew; a SlewToCoordinates wait lowers Slewing only while it is its own.
    util::MotionClaim slew_claim_;
    util::HoldWindow slew_hold_;  // under mutex_; Slewing's 8 s hold after a slew command (decision 0022)
    mutable bool manual_axis_slewing_[2] = {false, false};
    // #3350, under mutex_: each axis's latest MoveAxis cap ticket, set by move_axis_under_initiator().
    util::MoveAxisCap::Ticket move_axis_cap_tickets_[2];
    // #2410, under mutex_: when a slew is stopped (run_slew_stop()) or a MoveAxis cap fires
    // (keep_move_axis_cap_outcome()), the failure Slewing raises until the next motion command or a connect, and the
    // stop a lost link leaves for the next connect. The relink records survive a disconnect and a connect that fails.
    std::string motion_error_;
    Motion motion_error_of_ = Motion::Slew;  // what failed (#3702): set with the text, meaningless without one
    // #2699, under mutex_: the slew stop's window and whether its body has started for this arm
    // (arm_slew_stop_locked()).
    util::HoldWindow slew_stop_window_;
    bool slew_stop_started_ = false;
    // Under mutex_: the driver's own stop of the motion Slewing reports (a slew, or a Park or FindHome past its
    // deadline) is due or sent and has not verified. The status poll and the slew gate then leave the end of the motion
    // to the stop's body, whatever IsSlewComplete reads. Its end: end_motion_send_locked().
    bool slew_stop_owed_ = false;
    // Under mutex_: a slew, Park, FindHome or MoveAxis is out and its answer is not applied (end_motion_send_locked()).
    bool motion_on_wire_ = false;
    // #2410, under mutex_: the target of the slew in flight, why its stop is owed (the slew stop names it),
    // and the async slew's landing gate, armed by each slew start and fed after IsSlewComplete reads true.
    util::MountPosition slew_target_{0.0, 0.0};
    std::string slew_stop_reason_;
    Motion slew_stop_of_ = Motion::Slew;  // the motion that stop is for: a Park's or FindHome's retry runs here too
    util::LandingGate landing_{{0.0, 0.0}, util::MotionTime{}};
    // #2719, under mutex_: where and when the slew in flight started (the served position; nullopt when unknown).
    std::optional<util::MountPosition> slew_start_;
    util::MotionTime slew_started_at_{};
    // #2719, under mutex_: own_slew_in_flight() landed a slew no published frame has shown at rest yet. A later
    // frame does not clear it: the next slew start then only treats its start as unknown (the 8 s grace).
    bool rest_unpublished_ = false;
    uint64_t session_ = 0;  // bumped by every connect and disconnect: a stop's late write checks it
    // #2700: the stops a lost link left owed: Abort() for a slew, DoCommand(10) for a MoveAxis. Under mutex_.
    util::RelinkMotionStop relink_abort_;
    util::RelinkMotionStop relink_move_stop_;
    mutable bool pulse_guiding_ = false;
    std::string pulse_guide_error_;
    uint64_t pulse_request_ = 0;
    util::OperationGeneration pulse_generation_;
    util::AsyncOperation pulse_guide_op_{"Bisque pulse guide", pulse_generation_, clock_};
    // Issue #2651, #3304: the MoveAxis cap of each axis. DoCommand(10) stops both axes. Declared after everything the
    // bodies touch.
    util::MoveAxisCap move_axis_cap_{"Bisque", clock_, "the driver stopped both axes"};
    util::OperationGeneration poll_generation_;
    util::OperationGeneration motion_generation_;
    util::AsyncOperation motion_op_{"Bisque park/home", motion_generation_, clock_};  // the Park and FindHome bodies
    // #2966: the AbortSlew stop check (run_abort_verify()). AbortSlew notes its request under mutex_ and the check
    // starts once the locks are released; the next motion TheSkyX takes and a connect move the epoch on and cancel it
    // (end_abort_verify_locked()). Joined with no driver lock held, by every disconnect and relink.
    // start_pending_abort_verify() holds it from the check that its request is the newest across abort_verify_.start(),
    // so an older start never supersedes a newer check (#4057). Taken before mutex_; no check body and no holder of
    // mutex_ takes it.
    std::mutex abort_verify_start_mutex_;
    std::optional<AbortVerifyRequest> abort_verify_pending_;  // under mutex_
    // The stop that is not verified yet: AbortSlew's from before its Abort() goes out (#3907, #4012), then the request
    // of the check that has not ended (pending, running, or held back while a jog runs), so a second AbortSlew takes it
    // over and does not drop an unverified stop. Under mutex_.
    std::optional<AbortVerifyRequest> abort_verify_owed_;
    uint64_t abort_verify_epoch_ = 0;  // under mutex_
    util::OperationGeneration abort_verify_generation_;
    util::AsyncOperation abort_verify_{"Bisque AbortSlew stop check", abort_verify_generation_, clock_};
    // #2699: the slew stop (run_slew_stop()); joined with no driver lock held, by every disconnect and relink.
    util::OperationGeneration slew_stop_generation_;
    util::AsyncOperation slew_stop_{"Bisque slew stop", slew_stop_generation_, clock_};

    util::SlewSettle settle_;  // SlewSettleTime; the window after a landing is under mutex_

    GuideRate guide_rate_{};

    // Decision 0009 rule 3: when the link was lost, on the task clock; consumed by the next Connect. Declared before
    // polled_, whose on_lost() writes it.
    util::LinkLostStamp link_lost_at_;

public:
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

private:
    // Last: destroyed first, so its poll body joins while every member the probe touches is alive. Loss closes the
    // transport on the poll thread (decision 0009 point 4: no autonomous reconnect).
    mutable util::PolledState<PolledFrame> polled_{
        clock_,
        poll_generation_,
        {kStatusPollPeriod, kPositionLinkFailureThreshold, kSnapshotMaxAge, "Bisque mount"},
        [this] { return probe(); },
        [this] {
            link_lost_at_.note(clock_.now());  // once per loss, on the task clock (decision 0009 rule 3)
            BisqueProtocolWrapper::instance().disconnect_session(wrapper_session_.load());
        }};
};

std::unique_ptr<TelescopeDriver> create_bisque_telescope(int device_number, const ConnectionInfo& connection_info,
                                                         util::TaskClock& clock) {
    return create_bisque_telescope_with_site(device_number, connection_info, std::nullopt, std::nullopt, std::nullopt,
                                             clock);
}

std::unique_ptr<TelescopeDriver> create_bisque_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m, util::TaskClock& clock) {
    return std::make_unique<BisqueTelescopeDriver>(device_number, connection_info, site_latitude_deg,
                                                   site_longitude_deg, site_elevation_m, clock);
}

BisqueTelescopeSeams& seams_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<BisqueTelescopeDriver&>(driver).seams();
}

void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused) {
    if (auto* bisque = dynamic_cast<BisqueTelescopeDriver*>(&driver)) {
        bisque->set_status_poll_paused_for_testing(paused);
    }
}

bool poll_status_now_for_testing(TelescopeDriver& driver) {
    auto* bisque = dynamic_cast<BisqueTelescopeDriver*>(&driver);
    return bisque != nullptr && bisque->poll_status_now_for_testing();
}

void probe_before_publish_for_testing(TelescopeDriver& driver, const std::function<void()>& hook) {
    dynamic_cast<BisqueTelescopeDriver&>(driver).probe_before_publish_for_testing(hook);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<BisqueTelescopeDriver&>(driver).consume_link_lost_at_for_testing();
}

bool slew_hold_active_for_testing(TelescopeDriver& driver) {
    auto* bisque = dynamic_cast<BisqueTelescopeDriver*>(&driver);
    return bisque != nullptr && bisque->slew_hold_active_for_testing();
}

bool slew_hold_cleared_for_testing(TelescopeDriver& driver) {
    auto* bisque = dynamic_cast<BisqueTelescopeDriver*>(&driver);
    return bisque != nullptr && bisque->slew_hold_cleared_for_testing();
}

} // namespace alpacacore::vendor::bisque
