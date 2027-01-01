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

#pragma once

#include <alpacacore/alpacadriver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/move_axis_lease.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore {

/**
 * @brief Telescope alignment mode.
 */
enum class AlignmentMode {
    AltAz,
    Polar,
    GermanPolar
};

/**
 * @brief Equatorial coordinate system.
 */
enum class EquatorialSystem {
    Other = 0,
    Topocentric = 1,
    J2000 = 2,
    J2050 = 3,
    B1950 = 4
};

/**
 * @brief Telescope guide rate.
 */
struct GuideRate {
    double ra{};
    double dec{};
};

/**
 * @brief Pure virtual interface for Alpaca Telescope drivers.
 *
 * Follows ASCOM Alpaca Telescope API specification.
 * All telescope drivers must implement this interface.
 */
class TelescopeDriver : public AlpacaDriver {
public:
    virtual ~TelescopeDriver() = default;

    // Platform 7 operational state (ITelescopeV4): built from the individual
    // property getters (omit-on-throw keeps DeviceState consistent with the GET
    // endpoints) plus a TimeStamp. A disconnected driver returns the empty list, with no TimeStamp.
    // Inline so the vtable stays weak and the per-vendor static libraries link
    // without a base-library ordering dependency.
    std::vector<DeviceState> get_device_state() const override final {
        if (!get_connected()) {
            return {};
        }
        // Read once, before the getters: the age of the served state, so the
        // TimeStamp names when it was measured (decision 0010).
        const auto age = device_state_age();
        std::vector<DeviceState> state;
        // One allocation for every field: GCC 14 -O2 reports -Werror=stringop-overflow in std::variant when the
        // vector grows by push_back (the rotator build, #1668; the filter wheel and focuser bases reserve too).
        state.reserve(14);
        auto add = [&state](const char* name, auto getter) {
            try {
                state.push_back({name, DeviceStateValue{getter()}});
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): an unknown member is omitted
                // Not currently known -- or an unwrapped vendor error -- so omit per the DeviceState contract.
            }
        };
        add("Altitude", [this] { return get_altitude(); });
        add("AtHome", [this] { return get_at_home(); });
        add("AtPark", [this] { return get_at_park(); });
        add("Azimuth", [this] { return get_azimuth(); });
        add("Declination", [this] { return get_declination(); });
        add("RightAscension", [this] { return get_right_ascension(); });
        add("SideOfPier", [this] { return static_cast<std::int32_t>(get_side_of_pier()); });
        // Keep coordinate reads together before potentially slow live guide-status queries.
        add("IsPulseGuiding", [this] { return get_is_pulse_guiding(); });
        add("SiderealTime", [this] { return get_sidereal_time(); });
        add("Slewing", [this] { return get_slewing(); });
        add("Tracking", [this] { return get_tracking(); });
        add("UTCDate", [this] { return device_state_timestamp(get_utc_date()); });
        if (!state.empty()) {
            state.push_back(
                {"TimeStamp",
                 age ? device_state_timestamp(std::chrono::system_clock::now() -
                                              std::chrono::duration_cast<std::chrono::system_clock::duration>(*age))
                     : device_state_timestamp()});
        }
        return state;
    }

    // open-astro#547: client-silence motion watchdog. Stops motion the
    // driver started but nobody is watching any more, without ever
    // dropping Connected. Inline for the same link-topology reason as
    // get_device_state() above (AlpacaCore/CMakeLists.txt links every
    // vendor library PRIVATE into the base, never the other way, so an
    // out-of-line base symbol would not resolve for a vendor-only test
    // binary).
    //
    // Arming predicate: Slewing IS the arming predicate, by ASCOM contract,
    // for every vendor -- no per-driver plumbing needed. get_slewing() is
    // true for a goto/park/home/MoveAxis-at-a-rate in progress and false
    // for ordinary sidereal tracking, so a quietly tracking mount is never
    // armed. PulseGuide does not set Slewing either (ITelescopeV4:
    // IsPulseGuiding is the separate property for that), so a guide pulse
    // never arms this watchdog.
    //
    // Client activity: the caller (the HTTP router's single device-dispatch
    // choke point) calls note_client_activity() on every request addressed
    // to this device, including the client's own Slewing polls -- there is
    // no per-endpoint list to keep in sync.
    //
    // The pending flag means a quietly tracking mount costs one atomic
    // compare per check and no mount I/O: get_slewing() (and, if armed,
    // abort_slew()/move_axis()) is only ever called after the interval has
    // already elapsed, once per silence episode.

    /**
     * @brief Record that a client just addressed this device (issue #547).
     *
     * Called from the HTTP router's device-dispatch choke point for every
     * request routed to this telescope, so no per-endpoint plumbing is
     * needed to keep the client-silence watchdog fed.
     */
    void note_client_activity(std::chrono::steady_clock::time_point now) noexcept {
        last_client_activity_.store(now.time_since_epoch().count());
        silence_check_pending_.store(true);
        probe_failure_logged_.store(false);
    }

    /**
     * @brief Mark that a request addressed to this device is being handled
     * right now, for as long as it takes (issue #547 review finding).
     *
     * note_client_activity() only stamps once, at intake, but a
     * call the router dispatches after it can block the HTTP worker for
     * a long time, well past the watchdog interval, while the client is actively
     * waiting on its own response. Pair with end_client_request() around
     * the dispatch (RAII at the call site), so stop_motion_if_client_silent()
     * can tell "nobody has addressed this device" apart from "a request to
     * this device is still in flight".
     */
    void begin_client_request() noexcept { in_flight_requests_.fetch_add(1); }

    /**
     * @brief Pairs with begin_client_request(); see its comment.
     */
    void end_client_request() noexcept { in_flight_requests_.fetch_sub(1); }

    /**
     * @brief The last time recorded by note_client_activity(), if any.
     *
     * Test-only observability seam; production code drives the watchdog
     * through stop_motion_if_client_silent() instead of reading this back.
     */
    std::optional<std::chrono::steady_clock::time_point> last_client_activity() const {
        if (!silence_check_pending_.load() && last_client_activity_.load() == 0) {
            // Never stamped: time_since_epoch() == 0 is indistinguishable
            // from a real stamp at the epoch, but steady_clock's epoch is
            // unspecified and not wall-clock time, so a genuine stamp at
            // exactly zero ticks since process start cannot happen in
            // practice. Treat it as "never stamped".
            return std::nullopt;
        }
        return std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(last_client_activity_.load()));
    }

    /**
     * @brief Stop this telescope's motion if it has been slewing with no
     * client activity for at least @p interval (issue #547).
     *
     * Called periodically (roughly once a second) by the server's existing
     * low-frequency timer thread -- see open-astro#314's rtc_probe_thread_,
     * which this rides rather than spawning a thread per device. Checks
     * cheaply (a couple of atomic loads) on every call and only does mount
     * I/O (get_slewing(), and on expiry abort_slew()/move_axis()) once per
     * silence episode, guarded by silence_check_pending_. A request for
     * this device still in flight (begin_client_request()/
     * end_client_request()) counts as activity for its whole duration, not
     * just at intake, so a slow synchronous call is never treated as
     * silence while the client is actively waiting on its own response.
     *
     * @param now Caller-supplied clock reading (issue #105's injectable-
     *            clock precedent), so tests drive this with synthetic time
     *            points and need no wall-clock sleeps.
     * @param interval The configured silence limit. <= 0 disables the
     *            watchdog entirely (no check, no atomic even touched).
     *            While an axis runs under MoveAxis (move_axis_leases())
     *            the limit is the shorter of this and
     *            util::kMoveAxisSilenceStopInterval (open-astro#2771).
     *            The retry after an AbortSlew that threw keeps the limit
     *            that tripped until a request arrives (#3921).
     * @return true if this call found the mount slewing with no client
     *         activity for at least @p interval and then either AbortSlew
     *         returned, or at least one axis stop was sent and none failed.
     *         false covers every other outcome. An AbortSlew that threw
     *         re-arms the check whatever is returned, as a failed probe
     *         does, and the next tick tries again.
     */
    bool stop_motion_if_client_silent(std::chrono::steady_clock::time_point now,
                                      std::chrono::milliseconds interval) noexcept {
        return stop_motion_if_client_silent_impl(now, interval, []() noexcept {});
    }

protected:
    // Tests use before_clear to place client activity between the elapsed check and the flag clear.
    template <typename BeforeClear>
    bool stop_motion_if_client_silent_impl(std::chrono::steady_clock::time_point now,
                                           std::chrono::milliseconds interval, BeforeClear before_clear) noexcept {
        if (interval <= std::chrono::milliseconds::zero()) {
            return false;
        }
        if (!silence_check_pending_.load()) {
            return false;
        }
        // open-astro#2771: a MoveAxis is a jog the client is watching, so it gets the shorter silence interval; a
        // GoTo keeps the configured one.
        if (move_axis_leases_.move_axis_running()) {
            interval = std::min(interval, std::chrono::milliseconds(util::kMoveAxisSilenceStopInterval));
        }
        // #3921: with no request since the stop whose AbortSlew threw, the retry keeps the interval that tripped. The
        // axis stops may have ended every noted MoveAxis, and the configured interval would then hold the retry back.
        if (last_client_activity_.load() == failed_abort_activity_.load()) {
            interval = std::min(interval, failed_abort_interval_.load());
        }
        if (in_flight_requests_.load() > 0) {
            // A request for this device (one that
            // blocks for a long time) is being handled right now -- that IS
            // client activity for as long as it runs, however long the call
            // takes. note_client_activity() only stamped once, at intake,
            // so without this the interval can elapse while the client is
            // actively on the wire waiting on its own response (review
            // finding for #547: a long synchronous goto was getting
            // aborted out from under the very client that issued it).
            // Refresh the timestamp and leave the pending flag set so the
            // next tick re-checks once the request completes.
            last_client_activity_.store(now.time_since_epoch().count());
            return false;
        }
        const auto last =
            std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(last_client_activity_.load()));
        if (now - last < interval) {
            return false;
        }
        // One probe per silence episode: clear the flag before doing any
        // mount I/O, so a burst of ticks while the check itself is running
        // does not re-enter.
        before_clear();
        silence_check_pending_.store(false);
        // A client that resumed talking (or a request that went in-flight)
        // between the elapsed check above and the clear just now would have
        // its re-arm overwritten by the store above -- re-read both signals
        // and put the flag back if either shows fresher activity than what
        // we based the elapsed-time decision on.
        if (in_flight_requests_.load() > 0 ||
            now - std::chrono::steady_clock::time_point(
                      std::chrono::steady_clock::duration(last_client_activity_.load())) <
                interval) {
            silence_check_pending_.store(true);
            return false;
        }
        bool slewing = false;
        try {
            slewing = get_connected() && get_slewing();
        } catch (const std::exception& ex) {
            // The probe itself failed (e.g. a transient link fault -- see
            // open-astro#521's relink window) rather than finding anything
            // to stop. Re-arm so the NEXT tick retries this device instead
            // of leaving it unwatched until another client request happens
            // to land (which, mid-runaway, may never come).
            silence_check_pending_.store(true);
            // Retry every tick, but log once per silence episode: a
            // connected-but-faulted mount throws on every probe, and one
            // ERROR line per second would flood the log (review of #628).
            if (!probe_failure_logged_.exchange(true)) {
                ALPACA_LOG_ERROR("telescope", "Client-silence motion watchdog probe for " + get_name() + " #" +
                                                  std::to_string(get_device_number()) +
                                                  " failed, will retry: " + std::string(ex.what()));
            }
            return false;
        } catch (...) {
            silence_check_pending_.store(true);
            if (!probe_failure_logged_.exchange(true)) {
                ALPACA_LOG_ERROR("telescope", "Client-silence motion watchdog probe for " + get_name() + " #" +
                                                  std::to_string(get_device_number()) +
                                                  " failed with a non-standard exception, will retry.");
            }
            return false;
        }
        probe_failure_logged_.store(false);
        if (!slewing) {
            return false;
        }
        const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - last);
        const auto limit_s = std::chrono::duration_cast<std::chrono::seconds>(interval);
        ALPACA_LOG_ERROR("telescope", "Client-silence motion watchdog: no request reached " + get_name() + " #" +
                                          std::to_string(get_device_number()) + " for " +
                                          std::to_string(elapsed.count()) + " s (limit " +
                                          std::to_string(limit_s.count()) +
                                          " s) while it was slewing; stopping motion, Connected left true.");
        // Every MoveAxis has ended when AbortSlew returned, or every axis stop
        // did; a GoTo only when AbortSlew returned. One axis stop alone proves
        // nothing: on an axis with no MoveAxis it commands nothing and returns
        // (#3921).
        std::string abort_error;
        bool aborted = false;
        int axes_stopped = 0;
        int axes_failed = 0;
        // open-astro#2922: a MoveAxis noted after this read may have reached the mount after the stop; it keeps its
        // running flag and lease.
        const auto notes_before_stop = move_axis_leases_.notes();
        try {
            abort_slew();
            aborted = true;
        } catch (const std::exception& ex) {
            // Kept for the log, not rethrown: the per-axis stop below is the
            // backstop, and a throwing abort_slew() must not skip it (issue
            // #521 review: a MoveAxis(axis, 0) alone can be a silent no-op on
            // some vendors, which is why BOTH run).
            abort_error = ex.what();
        } catch (...) {
            abort_error = "unknown error";
        }
        for (int axis = 0; axis < 2; ++axis) {
            bool can_move = false;
            try {
                can_move = get_can_move_axis(axis);
            } catch (...) {
                ++axes_failed;
                continue;
            }
            if (!can_move) {
                continue;
            }
            try {
                move_axis(axis, 0.0);
                ++axes_stopped;
            } catch (...) {
                // Swallow rather than let it escape from a background timer
                // thread and terminate the process (driver-lifecycle.instructions.md concurrency
                // checklist: an async tail that can throw must be caught
                // inline).
                ++axes_failed;
            }
        }
        // A GoTo may still run after an AbortSlew that threw, whatever the axis stops answered: the next tick probes
        // again, for the same reason a throwing probe does (red-team finding on #547).
        if (!aborted) {
            failed_abort_interval_.store(interval);
            failed_abort_activity_.store(last.time_since_epoch().count());
            silence_check_pending_.store(true);
        }
        if (!aborted && (axes_failed > 0 || axes_stopped == 0)) {
            ALPACA_LOG_ERROR("telescope",
                             "Client-silence motion watchdog could not stop " + get_name() + " #" +
                                 std::to_string(get_device_number()) +
                                 ": AbortSlew failed and not every axis was stopped, will retry: " + abort_error);
            return false;
        }
        if (!aborted) {
            ALPACA_LOG_WARN("telescope", "Client-silence motion watchdog: AbortSlew failed on " + get_name() + " #" +
                                             std::to_string(get_device_number()) +
                                             ", every axis stop was accepted, will check again: " + abort_error);
        }
        // open-astro#2856: this stop ended every MoveAxis noted before it, as an AbortSlew does, so a later slew no
        // route started gets the configured interval.
        move_axis_leases_.note_motion_ended_through(notes_before_stop);
        return true;
    }

public:
    /**
     * @brief This telescope's per-client MoveAxis lease book (open-astro#2771).
     *
     * The router keeps it: the `moveaxislease` Action sets and reads a client's lease, a MoveAxis the driver
     * accepted is noted against it, and AbortSlew, Park, FindHome, every slew and a disconnect end the MoveAxis
     * entries, as do the stops no route sends (open-astro#2856): the silence watchdog's own stop, a Connect (the
     * router) and a driver's MoveAxis cap, which calls note_axis_stopped() under its state lock. Its mutex is a leaf;
     * no driver lock is ever taken under it.
     */
    util::MoveAxisLeaseBook& move_axis_leases() noexcept { return move_axis_leases_; }
    const util::MoveAxisLeaseBook& move_axis_leases() const noexcept { return move_axis_leases_; }

    /**
     * @brief Stop every axis whose MoveAxis lease ran out by @p now (open-astro#2771).
     *
     * Called by the server's 1 s timer thread, as stop_motion_if_client_silent() is, whether or not the silence
     * watchdog is enabled: the lease is the client's own opt-in. Each expired axis gets one ERROR line naming the
     * device, the axis and the client, then the driver's own axis stop, move_axis(axis, 0). Nothing escapes: a
     * failed stop is logged, and the 60 s MoveAxis cap and the silence watchdog still stand behind it. A
     * disconnected telescope drops its entries and stops nothing.
     * @return the number of axes whose stop returned normally.
     */
    int stop_expired_move_axis_leases(std::chrono::steady_clock::time_point now) noexcept {
        try {
            // get_connecting() first, as the router reads them (alpaca-http-conformance: never get_connected()
            // while a connect task runs).
            if (get_connecting() || !get_connected()) {
                move_axis_leases_.note_motion_ended();
                return 0;
            }
            int stopped = 0;
            for (const auto& expired : move_axis_leases_.take_expired(now)) {
                const std::string what =
                    get_name() + " #" + std::to_string(get_device_number()) + " axis " + std::to_string(expired.axis);
                ALPACA_LOG_ERROR("telescope", "MoveAxis lease expired on " + what + ": client " + expired.client +
                                                  " did not renew its MoveAxis; stopping the axis.");
                try {
                    move_axis(expired.axis, 0.0);
                    ++stopped;
                } catch (const std::exception& ex) {
                    ALPACA_LOG_ERROR("telescope", "MoveAxis lease stop failed on " + what + ": " + ex.what());
                } catch (...) {
                    ALPACA_LOG_ERROR("telescope", "MoveAxis lease stop failed on " + what + ".");
                }
            }
            return stopped;
        } catch (...) {  // NOLINT(bugprone-empty-catch): a timer thread must not throw
            // get_connected(), get_name() or an allocation threw: nothing to stop that this tick can reach.
            return 0;
        }
    }

    /**
     * @brief The host's realtime clock stepped, or became trusted
     * (util::HostClockTrust), while this telescope may be connected
     * (open-astro#2419).
     *
     * A mount that keeps its own clock and set it from the host clock at
     * connect (or left it alone because the host clock was not trusted yet)
     * re-syncs it here. Called by the server's 1 s timer thread (the one that
     * ticks stop_motion_if_client_silent()) with no router or driver lock
     * held, whether or not the device is connected. It must not throw, and
     * must not block: no mount I/O and no join here, or the motion watchdog
     * waits behind it. Start a body on an operation slot instead, and catch
     * what AsyncOperation::start() throws (a disconnect draining the slot, a
     * refused thread); start() itself may wait up to kStaleReapTimeout when
     * earlier bodies are stuck on a blocked link. The default does nothing.
     */
    virtual void on_host_clock_changed(const util::HostClockEvent& event) noexcept { (void)event; }

    // Telescope-specific properties

    /**
     * @brief Get the telescope's alignment mode.
     */
    virtual AlignmentMode get_alignment_mode() const = 0;

    /**
     * @brief Get the telescope's altitude in degrees.
     */
    virtual double get_altitude() const = 0;

    /**
     * @brief Get the telescope's aperture diameter in meters.
     */
    virtual double get_aperture_diameter() const = 0;
    
    /**
     * @brief Set the telescope's aperture diameter in meters.
     */
    virtual void set_aperture_diameter(double meters) = 0;

    /**
     * @brief The device's "Allow raw motion commands" setting (config key allowRawMotionCommands, #2818).
     *
     * Not an ASCOM member and never reachable through Alpaca: the catalog factory injects the saved setting after
     * construction, as it does the optics. While it is off (the default), a forwarding driver refuses every
     * Command* string that is not on its protocol's read-only list (util/raw_command_policy.h). Atomic, so a
     * Command* call reads it with no driver lock.
     */
    void set_allow_raw_motion_commands(bool allow) noexcept { allow_raw_motion_commands_.store(allow); }

    /// See set_allow_raw_motion_commands().
    bool allow_raw_motion_commands() const noexcept { return allow_raw_motion_commands_.load(); }

    /**
     * @brief The device's MoveAxis cap and sync bound (config keys moveAxisTimeLimitSeconds and maxSyncOffsetDegrees,
     * #2642).
     *
     * Not ASCOM members and never reachable through Alpaca: the catalog factory injects the saved settings after
     * construction (catalog/motion_limit_fields.h), checked by util::validate_move_axis_time_limit() and
     * util::validate_max_sync_offset_degrees(). A device with no setting keeps util::kMaxMoveAxisDuration and
     * util::kMaxSyncOffsetDegrees. Atomic, so a driver reads them with no lock.
     */
    void set_move_axis_time_limit(std::chrono::nanoseconds limit) noexcept { move_axis_time_limit_.store(limit); }

    /// See set_move_axis_time_limit().
    std::chrono::nanoseconds move_axis_time_limit() const noexcept { return move_axis_time_limit_.load(); }

    /// See set_move_axis_time_limit().
    void set_max_sync_offset_degrees(double degrees) noexcept { max_sync_offset_degrees_.store(degrees); }

    /// See set_move_axis_time_limit().
    double max_sync_offset_degrees() const noexcept { return max_sync_offset_degrees_.load(); }

    /**
     * @brief Get the telescope's aperture area in square meters.
     */
    virtual double get_aperture_area() const = 0;

    /**
     * @brief Get whether the telescope is at home.
     */
    virtual bool get_at_home() const = 0;

    /**
     * @brief Get whether the telescope is parked.
     */
    virtual bool get_at_park() const = 0;

    /**
     * @brief Get the telescope's azimuth in degrees.
     */
    virtual double get_azimuth() const = 0;

    /**
     * @brief Get whether the telescope can find home.
     */
    virtual bool get_can_find_home() const = 0;

    /**
     * @brief Get whether the telescope can park.
     */
    virtual bool get_can_park() const = 0;

    /**
     * @brief Get whether the telescope can pulse guide.
     */
    virtual bool get_can_pulse_guide() const = 0;

    /**
     * @brief Get whether a pulse guide command is currently active.
     */
    virtual bool get_is_pulse_guiding() const = 0;

    /**
     * @brief Get whether the telescope can set declination rate.
     */
    virtual bool get_can_set_declination_rate() const = 0;

    /**
     * @brief Get whether the telescope can set guide rates.
     */
    virtual bool get_can_set_guide_rates() const = 0;

    /**
     * @brief Get whether the telescope can set park position.
     */
    virtual bool get_can_set_park() const = 0;

    /**
     * @brief Get whether the telescope can set pier side.
     */
    virtual bool get_can_set_pier_side() const = 0;

    /**
     * @brief Get whether the telescope can set right ascension rate.
     */
    virtual bool get_can_set_right_ascension_rate() const = 0;

    /**
     * @brief Get whether the telescope can set tracking.
     */
    virtual bool get_can_set_tracking() const = 0;

    /**
     * @brief Get whether the telescope can slew to Alt/Az coordinates.
     */
    virtual bool get_can_slew_alt_az() const = 0;

    /**
     * @brief Get whether the telescope can slew to Alt/Az coordinates asynchronously.
     */
    virtual bool get_can_slew_alt_az_async() const = 0;

    /**
     * @brief Get whether the telescope can sync to Alt/Az coordinates.
     */
    virtual bool get_can_sync_alt_az() const = 0;

    /**
     * @brief Get whether the telescope can slew.
     */
    virtual bool get_can_slew() const = 0;

    /**
     * @brief Get whether the telescope can slew asynchronously.
     */
    virtual bool get_can_slew_async() const = 0;

    /**
     * @brief Get whether the telescope can sync.
     */
    virtual bool get_can_sync() const = 0;

    /**
     * @brief Get whether the telescope can unpark.
     */
    virtual bool get_can_unpark() const = 0;

    /**
     * @brief Get the telescope's declination in degrees.
     */
    virtual double get_declination() const = 0;

    /**
     * @brief Get the telescope's declination rate in arcseconds per second.
     */
    virtual double get_declination_rate() const = 0;

    /**
     * @brief Set the telescope's declination rate in arcseconds per second.
     */
    virtual void set_declination_rate(double rate) = 0;

    /**
     * @brief Get whether the telescope is tracking.
     */
    virtual bool get_tracking() const = 0;

    /**
     * @brief Set whether the telescope is tracking.
     */
    virtual void set_tracking(bool tracking) = 0;

    /**
     * @brief Get the telescope's focal length in meters.
     */
    virtual double get_focal_length() const = 0;
    
    /**
     * @brief Set the telescope's focal length in meters.
     */
    virtual void set_focal_length(double meters) = 0;

    /**
     * @brief Get the telescope's guide rate.
     */
    virtual GuideRate get_guide_rate() const = 0;

    /**
     * @brief Set the telescope's guide rate.
     */
    virtual void set_guide_rate(const GuideRate& rate) = 0;

    // Coupled-axis mounts can validate and write one property without a getter pre-read. The default reads the pair,
    // changes one axis and writes the pair back under guide_rate_axis_mutex_, so two writes to different axes never
    // put each other's axis back (#2465).
    virtual void set_guide_rate_right_ascension(double value) {
        const std::lock_guard<std::mutex> lock(guide_rate_axis_mutex_);
        auto rate = get_guide_rate();
        rate.ra = value;
        set_guide_rate(rate);
    }
    virtual void set_guide_rate_declination(double value) {
        const std::lock_guard<std::mutex> lock(guide_rate_axis_mutex_);
        auto rate = get_guide_rate();
        rate.dec = value;
        set_guide_rate(rate);
    }

    /**
     * @brief Get the telescope's right ascension in hours.
     */
    virtual double get_right_ascension() const = 0;

    /**
     * @brief Get the telescope's right ascension rate offset in seconds of RA per
     *        sidereal second (NOT arcseconds per second; 1 s of RA = 15 arcsec).
     */
    virtual double get_right_ascension_rate() const = 0;

    /**
     * @brief Set the telescope's right ascension rate offset in seconds of RA per
     *        sidereal second (NOT arcseconds per second; 1 s of RA = 15 arcsec).
     */
    virtual void set_right_ascension_rate(double rate) = 0;

    /**
     * @brief Get the telescope's side of pier.
     */
    virtual int get_side_of_pier() const = 0;

    /**
     * @brief Set the telescope's side of pier.
     */
    virtual void set_side_of_pier(int side) = 0;

    /**
     * @brief Get the destination side of pier for the specified target coordinates.
     */
    virtual int get_destination_side_of_pier(double ra, double dec) const = 0;

    /**
     * @brief Get the equatorial coordinate system.
     */
    virtual EquatorialSystem get_equatorial_system() const = 0;

    /**
     * @brief Get whether atmospheric refraction is applied.
     */
    virtual bool get_does_refraction() const = 0;

    /**
     * @brief Set whether atmospheric refraction is applied.
     */
    virtual void set_does_refraction(bool does_refraction) = 0;

    /**
     * @brief Get the slew settle time in seconds.
     */
    virtual int get_slew_settle_time() const = 0;

    /**
     * @brief Set the slew settle time in seconds.
     */
    virtual void set_slew_settle_time(int seconds) = 0;

    /**
     * @brief Get the telescope's sidereal time in hours.
     */
    virtual double get_sidereal_time() const = 0;

    /**
     * @brief Get the telescope's site elevation in meters.
     */
    virtual double get_site_elevation() const = 0;

    /**
     * @brief Set the telescope's site elevation in meters.
     */
    virtual void set_site_elevation(double elevation) = 0;

    /**
     * @brief Get the telescope's site latitude in degrees.
     */
    virtual double get_site_latitude() const = 0;

    /**
     * @brief Set the telescope's site latitude in degrees.
     */
    virtual void set_site_latitude(double latitude) = 0;

    /**
     * @brief Get the telescope's site longitude in degrees.
     */
    virtual double get_site_longitude() const = 0;

    /**
     * @brief Set the telescope's site longitude in degrees.
     */
    virtual void set_site_longitude(double longitude) = 0;

    /**
     * @brief Get the telescope's slewing state.
     */
    virtual bool get_slewing() const = 0;

    /**
     * @brief Get the telescope's target declination in degrees.
     */
    virtual double get_target_declination() const = 0;

    /**
     * @brief Set the telescope's target declination in degrees.
     */
    virtual void set_target_declination(double dec) = 0;

    /**
     * @brief Get the telescope's target right ascension in hours.
     */
    virtual double get_target_right_ascension() const = 0;

    /**
     * @brief Set the telescope's target right ascension in hours.
     */
    virtual void set_target_right_ascension(double ra) = 0;

    /**
     * @brief Get the telescope's tracking rate.
     */
    virtual int get_tracking_rate() const = 0;

    /**
     * @brief Set the telescope's tracking rate.
     */
    virtual void set_tracking_rate(int rate) = 0;

    /**
     * @brief Get the collection of supported tracking rates (DriveRates).
     * 
     * Returns a vector of integers representing supported DriveRates:
     * 0 = driveSidereal, 1 = driveLunar, 2 = driveSolar, 3 = driveKing
     */
    virtual std::vector<int> get_tracking_rates() const = 0;

    /**
     * @brief Get the telescope's UTC date/time.
     */
    virtual std::chrono::system_clock::time_point get_utc_date() const = 0;

    /**
     * @brief Set the telescope's UTC date/time.
     */
    virtual void set_utc_date(std::chrono::system_clock::time_point utc) = 0;

    // Telescope-specific methods

    /**
     * @brief Move the telescope to the home position.
     */
    virtual void find_home() = 0;

    /**
     * @brief Move the telescope to the park position.
     */
    virtual void park() = 0;

    /**
     * @brief Pulse guide the telescope.
     *
     * @param direction Direction (0=North, 1=South, 2=East, 3=West)
     * @param duration Duration in milliseconds
     */
    virtual void pulse_guide(int direction, int duration) = 0;

    /**
     * @brief Set the telescope's park position.
     */
    virtual void set_park() = 0;

    /**
     * @brief Slew the telescope to the target coordinates.
     */
    virtual void slew_to_coordinates(double ra, double dec) = 0;

    /**
     * @brief Slew the telescope to the target coordinates asynchronously.
     */
    virtual void slew_to_coordinates_async(double ra, double dec) = 0;

    /**
     * @brief Slew the telescope to the target.
     */
    virtual void slew_to_target() = 0;

    /**
     * @brief Slew the telescope to the target asynchronously.
     */
    virtual void slew_to_target_async() = 0;

    /**
     * @brief Sync the telescope to the target coordinates.
     */
    virtual void sync_to_coordinates(double ra, double dec) = 0;

    /**
     * @brief Sync the telescope to the target.
     */
    virtual void sync_to_target() = 0;

    /**
     * @brief Unpark the telescope.
     */
    virtual void unpark() = 0;

    /**
     * @brief Check if the telescope can move the specified axis.
     *
     * @param axis Axis number (0=Primary, 1=Secondary, 2=Tertiary)
     * @return true if the axis can be moved, false otherwise
     */
    virtual bool get_can_move_axis(int axis) const = 0;

    /**
     * @brief Move the specified axis at the given rate.
     *
     * @param axis Axis number (0=Primary, 1=Secondary, 2=Tertiary)
     * @param rate Rate in degrees per second (positive or negative)
     */
    virtual void move_axis(int axis, double rate) = 0;

    /**
     * @brief Get the allowed axis rate range.
     *
     * @param axis Axis number (0=Primary, 1=Secondary, 2=Tertiary)
     * @return Pair of (min_rate, max_rate) in degrees per second.
     */
    virtual std::pair<double, double> get_axis_rate_range(int axis) const = 0;
    /**
     * @brief Get the allowed axis rate ranges.
     *
     * Use multiple ranges to represent discrete speeds.
     *
     * @param axis Axis number (0=Primary, 1=Secondary, 2=Tertiary)
     * @return Vector of (min_rate, max_rate) ranges in degrees per second.
     */
    virtual std::vector<std::pair<double, double>> get_axis_rate_ranges(int axis) const {
        return {get_axis_rate_range(axis)};
    }

    /**
     * @brief Abort any current slew operation.
     */
    virtual void abort_slew() = 0;

    /**
     * @brief Slew the telescope to the given Alt/Az coordinates.
     *
     * @param altitude Altitude in degrees
     * @param azimuth Azimuth in degrees
     */
    virtual void slew_to_alt_az(double altitude, double azimuth) = 0;

    /**
     * @brief Slew the telescope to the given Alt/Az coordinates asynchronously.
     *
     * @param altitude Altitude in degrees
     * @param azimuth Azimuth in degrees
     */
    virtual void slew_to_alt_az_async(double altitude, double azimuth) = 0;

    /**
     * @brief Sync the telescope to the given Alt/Az coordinates.
     *
     * @param altitude Altitude in degrees
     * @param azimuth Azimuth in degrees
     */
    virtual void sync_to_alt_az(double altitude, double azimuth) = 0;

protected:
    /// How old the state get_device_state() serves is, when the driver serves
    /// it from a snapshot (decision 0010): the TimeStamp is then the time the
    /// state was measured. nullopt (the default) stamps the request time. The
    /// age, not a time point, crosses this hook so a driver's steady task
    /// clock is never mixed with wall time.
    virtual std::optional<std::chrono::nanoseconds> device_state_age() const { return std::nullopt; }

private:
    // open-astro#547. Atomics, not a mutex: note_client_activity() is
    // called from HTTP worker threads on the hot path, and
    // stop_motion_if_client_silent() from the server's timer thread; a new
    // lock here would sit outside the documented driver-mutex_ order
    // (driver-lifecycle.instructions.md concurrency checklist). The watchdog atomics use the
    // default sequentially consistent ordering, not relaxed: the timer
    // thread's clear-then-recheck of silence_check_pending_ relies on
    // seeing a request thread's timestamp store no later than its flag
    // store, and relaxed ordering does not promise that on aarch64.
    // 0 means "never stamped" (see last_client_activity()'s comment).
    std::atomic<std::chrono::steady_clock::rep> last_client_activity_{0};
    // Set true by note_client_activity(), cleared by
    // stop_motion_if_client_silent() before it does any mount I/O -- this
    // is what limits a live silence episode to one get_slewing()/
    // abort_slew() probe rather than one per timer tick.
    std::atomic<bool> silence_check_pending_{false};
    // True once this silence episode's probe failure has been logged; reset
    // by note_client_activity() and by any probe that returns normally.
    std::atomic<bool> probe_failure_logged_{false};
    // #3921: the last_client_activity_ stamp of the silence episode in which AbortSlew threw, and the interval that
    // tripped. A newer stamp ends the episode, so nothing clears them; min() is no stamp.
    std::atomic<std::chrono::steady_clock::rep> failed_abort_activity_{
        std::numeric_limits<std::chrono::steady_clock::rep>::min()};
    std::atomic<std::chrono::milliseconds> failed_abort_interval_{std::chrono::milliseconds::zero()};
    // Count of requests for THIS device currently inside dispatch (issue
    // #547 review finding). Incremented/decremented by the router's
    // begin_client_request()/end_client_request() RAII guard around
    // dispatch_device_method(), so a synchronous call that blocks past the
    // watchdog interval is never mistaken for
    // silence while the client is actively waiting on it.
    std::atomic<int> in_flight_requests_{0};
    // open-astro#2771: the per-client MoveAxis leases and which axes run under MoveAxis. Its own leaf mutex, never
    // held across a driver call.
    util::MoveAxisLeaseBook move_axis_leases_;
    // Held across the default per-axis GuideRate setters' get_guide_rate() and set_guide_rate() (#2465). Outermost:
    // taken before any driver lock those calls take, and by nothing else, so it adds no lock-order cycle.
    std::mutex guide_rate_axis_mutex_;
    // #2818: see set_allow_raw_motion_commands(). Off until the catalog factory injects the saved setting.
    std::atomic<bool> allow_raw_motion_commands_{false};
    // #2642: see set_move_axis_time_limit(). The policy defaults until the catalog factory injects the saved settings.
    std::atomic<std::chrono::nanoseconds> move_axis_time_limit_{util::kMaxMoveAxisDuration};
    std::atomic<double> max_sync_offset_degrees_{util::kMaxSyncOffsetDegrees};
};

} // namespace alpacacore
