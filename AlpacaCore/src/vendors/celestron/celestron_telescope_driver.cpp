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
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/gps_status.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/park_slew.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/state_snapshot.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <exception>
#include <functional>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>

namespace alpacacore::vendor::celestron {

namespace {

constexpr double kHoursToDegrees = 15.0;
// A Park that ends farther than this from the saved park position did not arrive (a GOTO the handset acked and never
// ran). An arrival test, not a pointing-accuracy test: it also covers sidereal drift over the settle time. The same
// 600 arcsec as the SynScan landing limit.
constexpr double kParkArrivalToleranceArcsec = 600.0;
// Decision 0010, Celestron adoption. A poll body samples the mount every kStatusPollPeriod (start to start; ticks
// missed behind a slow link are skipped, never made up): the slewing flag and the equatorial pair on every tick, the
// slower-moving fields (alt/az, pier side, tracking mode) on every kSlowPollEvery-th. A full frame is up to five
// handset round trips, so the cadence stays slow enough to leave the line to the control path. Alt/az, pier side and
// tracking mode move only with a motion the driver commands (and the control path publishes a full frame when that
// motion ends) or with a keypad press.
// kSnapshotMaxAge is the FRESHNESS bound: a frame older than it reads `stale` and is still served. It is not the
// bound at which a getter refuses: that is the link-loss policy of decision 0009 (util::kLinkStalenessBound).
constexpr auto kStatusPollPeriod = std::chrono::milliseconds(1000);
constexpr int kSlowPollEvery = 4;
constexpr auto kSnapshotMaxAge = std::chrono::milliseconds(3000);
static_assert(kSnapshotMaxAge >= 2 * kStatusPollPeriod, "two poll periods, or a healthy link reads stale");
static_assert(kSnapshotMaxAge < util::kLinkStalenessBound, "freshness must undercut the link-loss bound");

// One polled frame of operational state (decision 0010). Small and copyable: the snapshot copies it under its mutex.
struct PolledFrame {
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
    bool equatorial_known = false;
    double az_degrees = 0.0;
    double alt_degrees = 0.0;
    bool altaz_known = false;
    bool slewing = false;
    bool slewing_known = false;  // false until a query (or a control-path write) has answered
    int side_of_pier = -1;       // ASCOM value, -1 (pierUnknown) when the handset's state maps to neither side
    bool pier_known = false;     // the handset has answered the pier query at least once
    int tracking_mode = -1;      // handset tracking mode, -1 unknown
};
constexpr int kLinkFailureThreshold = 3;
constexpr auto kSiteInfoRetryDelay = std::chrono::seconds(2);
// The poll's own retry of an unread site. A failed read ends the tick without a sample (one exchange timeout at
// most), and a full tick comes every 4 s, so a 2 s retry would skip the sample of every full tick on a link whose
// location never reads; 30 s leaves one tick in about eight.
constexpr auto kSitePollRetryDelay = std::chrono::seconds(30);
constexpr double kMaxMoveAxisRateDegPerSec = 4.0;
// #2409 (#2396 AB-9): the longest a MoveAxis runs with no new MoveAxis. The status poll stops an axis still moving
// at its deadline (stop_overdue_move_axis()); every MoveAxis with a non-zero rate starts it again.
constexpr auto kMaxMoveAxisDuration = std::chrono::seconds(60);
constexpr double kDefaultGuideRateDegPerSec = 7.5 / 3600.0;
constexpr double kSiderealDegPerSec = 15.0411 / 3600.0;
constexpr auto kPulseGuideCompletionDelay = std::chrono::milliseconds(1000);
constexpr int kMaxPulseGuideMs = 25500;
constexpr auto kPulseGuideHoldGrace = std::chrono::milliseconds(200);
constexpr auto kPulseGuideCorrectionGrace = std::chrono::milliseconds(5000);

double decode_angle(uint32_t raw, int bits) {
    const double denom = bits == 24 ? 16777216.0 : 65536.0;
    double degrees = (static_cast<double>(raw) / denom) * 360.0;
    if (degrees > 180.0) {
        degrees -= 360.0;
    }
    return degrees;
}

uint32_t encode_angle(double degrees, int bits) {
    const double denom = bits == 24 ? 16777216.0 : 65536.0;
    double wrapped = util::wrap_degrees(degrees);
    double fraction = wrapped / 360.0;
    uint32_t raw = static_cast<uint32_t>(std::round(fraction * denom));
    if (raw >= static_cast<uint32_t>(denom)) {
        raw = 0;
    }
    return raw;
}

double decode_ra_hours(uint32_t raw, int bits) {
    const double denom = bits == 24 ? 16777216.0 : 65536.0;
    double hours = (static_cast<double>(raw) / denom) * 24.0;
    if (hours >= 24.0) {
        hours -= 24.0;
    }
    return hours;
}

uint32_t encode_ra_raw(double hours, int bits) { return encode_angle(util::wrap_hours(hours) * kHoursToDegrees, bits); }

struct LocalTimeInfo {
    int offset_minutes = 0;
    bool dst = false;
};

LocalTimeInfo compute_local_timezone_info(std::time_t base_time) {
    LocalTimeInfo info{};
    std::tm local_tm {};
    std::tm utc_tm {};
    // The reentrant forms: a host clock re-sync body and a client UTCDate write can run this at once (#2419).
    localtime_r(&base_time, &local_tm);
    gmtime_r(&base_time, &utc_tm);
    std::time_t local_time = std::mktime(&local_tm);
    std::time_t utc_as_local = std::mktime(&utc_tm);
    double offset_seconds = std::difftime(local_time, utc_as_local);
    info.offset_minutes = static_cast<int>(std::round(offset_seconds / 60.0));
    info.dst = local_tm.tm_isdst > 0;
    return info;
}

} // namespace

class CelestronTelescopeDriver : public TelescopeDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    CelestronTelescopeDriver(int device_number, const ConnectionInfo& connection_info,
                             std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
                             std::optional<double> site_elevation_m, std::optional<bool> sync_time_on_connect,
                             CelestronAlignmentSetting alignment,
                             util::ConnectionResolver<ConnectionInfo> connection_resolver = {},
                             util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("Celestron"),
          device_number_(device_number),
          connection_info_(connection_info),
          connection_resolver_(std::move(connection_resolver)),
          connected_(false),
          target_ra_hours_(0.0),
          target_dec_degrees_(0.0),
          aperture_diameter_m_(0.0),
          focal_length_m_(0.0),
          site_latitude_cached_(0.0),
          site_longitude_cached_(0.0),
          site_info_valid_(false),
          site_elevation_m_(site_elevation_m),
          timezone_offset_minutes_(0),
          timezone_offset_valid_(false),
          dst_observed_(false),
          parked_(false),
          at_home_(false),
          mount_model_id_(-1),
          use_precise_commands_(true),
          pending_site_latitude_(site_latitude_deg),
          pending_site_longitude_(site_longitude_deg),
          pending_site_elevation_(site_elevation_m),
          sync_time_on_connect_(sync_time_on_connect.value_or(false)),
          alignment_setting_(alignment),
          clock_(clock) {
        guide_rate_.ra = kDefaultGuideRateDegPerSec;
        guide_rate_.dec = kDefaultGuideRateDegPerSec;
    }

    ~CelestronTelescopeDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        stop_status_poller();
        // Cancel + join the background slew/pulse task threads before any
        // member they touch is destroyed. Must run WITHOUT mutex_ held (the
        // slew task tail re-acquires mutex_).
        {
            // Under the gate every re-sync starter holds, so a host clock hook that runs now cannot start a body
            // after this join (SynScan joins under transition_mutex_ the same way).
            std::lock_guard<std::mutex> resync_gate(clock_resync_gate_mutex_);
            clock_resync_.cancel_all_and_join();
        }
        cancel_async_tasks();
        if (connected_) {
            // Qualify the call so it binds statically (we want this class's
            // implementation, not virtual dispatch from a destructor), and
            // swallow any throw so it cannot escape the noexcept destructor.
            try {
                CelestronTelescopeDriver::set_connected(false);
            } catch (...) {
                // Best-effort disconnect on destruction; log and continue so
                // nothing escapes the noexcept destructor.
                ALPACA_LOG_WARN("Celestron", "Error disconnecting mount during destruction");
            }
        }
    }

    int get_device_number() const override {
        return device_number_;
    }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);  // the connect publishes the model name under it, at its end
        if (!mount_model_name_.empty()) {
            return "Celestron " + mount_model_name_;
        }
        return "Celestron NexStar Telescope";
    }

    DeviceType get_device_type() const override {
        return DeviceType::Telescope;
    }

    std::string fallback_unique_id() const override { return "Celestron_" + std::to_string(device_number_); }

    std::string get_description() const override {
        return "Celestron NexStar Mount Driver";
    }

    std::string get_driver_info() const override {
        return "AlpacaCore Celestron NexStar Driver v0.1";
    }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Handset firmware captured at connect; surfaced in the web UI only. Guarded
    // by its OWN narrow firmware_mutex_, so a configureddevices poll never
    // blocks on the mount connection.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_cache_.empty()) {
            return std::nullopt;
        }
        return firmware_cache_;
    }

    int get_interface_version() const override { return 4; }

    // Lock-free (decision 0016 rule 3): both flags and the wrapper's loss latch are atomics.
    bool get_connected() const override { return connected_.load() && !link_lost(); }

    // Reads only the published copy under its own narrow mutex, so a configureddevices poll does not wait on the
    // mount connection. A serial link lost at once (decision 0009 rule 5) reports the wrapper's loss reason, which
    // the wrapper keeps until the next Connect; a Disconnect hides it with connected_.
    std::string get_link_fault() const override {
        if (connected_.load()) {
            std::string lost = CelestronProtocolWrapper::instance().link_fault();
            if (!lost.empty()) return lost;
        }
        std::lock_guard<std::mutex> lock(link_fault_mutex_);
        return link_fault_text_;
    }

    void connect() override {
        start_connection_task(true);
    }

    void disconnect() override {
        start_connection_task(false);
    }

    bool get_connecting() const override { return connection_task_active(); }

    void set_connected(bool connected) override {
        // transition_mutex_ spans the whole call and no getter takes it: the connect handshake runs under it and the
        // wrapper's per-link lock, never under mutex_ (decision 0016). Lock order: transition_mutex_,
        // clock_resync_gate_mutex_, initiator_mutex_, the wrapper's lock, mutex_ (leaf).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // open-astro#2419: a host clock change the server's timer saw during this call (on_host_clock_changed()
        // found the gate held) starts its re-sync on the way out, once every other driver lock is released. Declared
        // before the gate, so it runs after the gate is released (and still under transition_mutex_): a change that
        // lands while it acts is seen by its re-check, one after it finds the gate free. A disconnect's exit drops
        // it, so a reconnect inherits none.
        struct PendingResync {
            CelestronTelescopeDriver& self;
            ~PendingResync() { self.finish_pending_clock_resyncs(); }
        } pending_resync{*this};
        std::lock_guard<std::mutex> resync_gate(clock_resync_gate_mutex_);
        // The pending flag is not cleared here: a hook that found this gate held has just set it, and this call's
        // exit consumes it. Every earlier call's exit consumed its own (a disconnect's drops it), so none is stale.
        run_clock_resync_hook(ClockResyncStep::Gated);
        std::unique_lock<std::mutex> ilock(initiator_mutex_, std::defer_lock);
        // Decision 0009 point 4: a lost link is relinked only by the client's Connected=true, which tears the dead
        // session down (slew bodies included) and connects afresh.
        const bool relink = connected && connected_.load() && link_lost();
        if (relink) {
            // #2409 (#2396 AB-9): a motion this driver started may still run on the mount; the reconnect stops it
            // before anything else (connect_session()).
            std::lock_guard<std::mutex> lock(mutex_);
            relink_stop_due_ = driver_motion_active_locked();
        }
        if (!connected || relink) {
            ilock.lock();
            // Cancel + join the status poll and the background slew/pulse task
            // threads BEFORE closing: the task threads take mutex_ and send on the
            // shared wrapper, so leaving them running across the protocol
            // disconnect would race it.
            stop_status_poller();
            cancel_async_tasks();
        }
        auto& protocol = CelestronProtocolWrapper::instance();
        if (relink) {
            clear_session_state();
            protocol.disconnect();
        }
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(connected_.load())) {
            return;
        }
        if (connected == connected_.load()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++motion_generation_;
        }
        if (!connected) {
            // State first, then the close: it waits for an exchange in flight, so none sees a closed link, and
            // no getter waits for it.
            clear_session_state();
            protocol.disconnect();
            return;
        }
        try {
            relink_stop_verify_ = false;
            connect_session(protocol);
            // #3293: an acknowledged relink stop is verified as AbortSlew's is, on its own slot, so Connect does not
            // wait; started before the poll so Slewing never reads false in between. A newer initiator or a
            // Disconnect takes it over through claim_slew_slot_locked() / cancel_async_tasks().
            if (std::exchange(relink_stop_verify_, false)) {
                std::unique_lock<std::mutex> lock(mutex_);
                start_stop_check(lock, motion_generation_, "Reconnect",
                                 "Reconnect: the motion under way when the link was lost was stopped",
                                 "Reconnect: the mount may still be moving after 3 stops");
            }
            // After connected_ (the poll body ends at once on a disconnected driver). #2409: a refused start fails the
            // Connect, since with no poll nothing runs the MoveAxis cap or latches a lost link.
            status_poll_.start([this](util::OperationContext& ctx) { run_status_poller(ctx); });
        } catch (...) {
            // A throw after the open closes it again; clear_session_state() also drops a connected_ set just before
            // a refused poll start.
            try {
                protocol.disconnect();
            } catch (...) {  // NOLINT(bugprone-empty-catch): the connect's own error is the one to report
            }
            abort_verify_.cancel_all_and_join();
            clear_session_state();
            throw;
        }
        relink_stop_due_ = false;  // only a Connect that completes clears a failed relink stop (#2409)
    }

    // "gps_status": whether the mount's GPS module holds a link, with the module's own latitude and longitude
    // (issue #1277). Listed only when the bus probe found the GPS module (has_gps_) at connect.
    static constexpr std::string_view kGpsStatusAction = "gps_status";

    std::vector<std::string> get_supported_actions() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        // Both actions are listed while connected; gps_status only with the GPS module found.
        if (!connected_ || link_lost()) return {};
        if (!has_gps_) return {std::string(util::kFindHomeSensorSearchAction)};
        return {std::string(kGpsStatusAction), std::string(util::kFindHomeSensorSearchAction)};
    }

    std::string action(std::string_view action_name, std::string_view action_parameters) override {
        (void)action_parameters;  // neither action takes any
        if (util::is_findhome_sensor_search_action(action_name)) {
            // From the model and bus probe at connect, no device I/O: FindHome sends MC_LEVEL_START, which drives
            // each axis to its hardware home switch. That is a real sensor search only on the mounts with home
            // switches (CGE Pro 13, CGX 23, CGX-L 24) whose two switch devices also answered the AUX bus probe; a
            // probe answer alone is not enough, since a hand controller may answer for an absent device.
            if (!get_connected()) {
                throw AlpacaException("Not connected to Celestron mount", AlpacaError::NotConnected);
            }
            std::lock_guard<std::mutex> lock(mutex_);
            const bool switch_model = mount_model_id_ == 13 || mount_model_id_ == 23 || mount_model_id_ == 24;
            const bool sensor_search = switch_model && has_ra_switch_ && has_dec_switch_;
            return util::format_findhome_sensor_search(
                sensor_search, sensor_search ? util::kFindHomeSwitchSearch : util::kFindHomeNoSensor,
                mount_model_name_);
        }
        if (!util::is_gps_status_action(action_name)) {
            throw AlpacaException("Action not supported: " + std::string(action_name),
                                  AlpacaError::ActionNotImplemented);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            if (!has_gps_) {
                throw AlpacaException("Action not supported: " + std::string(action_name),
                                      AlpacaError::ActionNotImplemented);
            }
        }
        // The pass-through exchanges run outside mutex_ (the wrapper serialises the wire).
        const auto reading = CelestronProtocolWrapper::instance().get_gps_reading();
        if (!reading.linked) return util::format_gps_status(false, std::nullopt, std::nullopt);
        return util::format_gps_status(true, reading.latitude_degrees, reading.longitude_degrees);
    }

    bool can_action(std::string_view action_name) const override {
        if (util::is_findhome_sensor_search_action(action_name)) return get_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_ && !link_lost() && has_gps_ && util::is_gps_status_action(action_name);
    }

    std::string command_blind(std::string_view command, bool raw) override {
        check_connected();
        auto& protocol = CelestronProtocolWrapper::instance();
        if (raw) {
            protocol.send_command_blind(std::string(command));
        } else {
            protocol.send_command_blind(std::string(command));
        }
        return "";
    }

    bool command_bool(std::string_view command, bool raw) override {
        check_connected();
        auto& protocol = CelestronProtocolWrapper::instance();
        if (raw) {
            std::string response = protocol.send_command(std::string(command));
            return response == "1";
        }
        protocol.send_command_blind(std::string(command));
        return true;
    }

    std::string command_string(std::string_view command, bool raw) override {
        check_connected();
        auto& protocol = CelestronProtocolWrapper::instance();
        if (raw) {
            return protocol.send_command(std::string(command));
        }
        return protocol.send_command(std::string(command));
    }

    AlignmentMode get_alignment_mode() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        return alignment_mode_locked();
    }

    double get_altitude() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        return served_altaz_locked().second;
    }

    double get_aperture_diameter() const override {
        return aperture_diameter_m_;
    }

    void set_aperture_diameter(double meters) override {
        if (meters < 0.0) {
            throw AlpacaException("Aperture diameter must be non-negative", AlpacaError::InvalidValue);
        }
        aperture_diameter_m_ = meters;
    }

    double get_aperture_area() const override {
        // Derived from the atomic diameter so a live updatedevice cannot leave a stale area (#2057).
        const double d = aperture_diameter_m_;
        return d > 0.0 ? std::numbers::pi * (d / 2.0) * (d / 2.0) : 0.0;
    }

    bool get_at_home() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        // AtHome is affected only by FindHome failures. A failed goto or Park
        // still surfaces through Slewing without making this independent flag
        // unreadable.
        if (!last_home_error_.empty()) {
            throw AlpacaException(last_home_error_);
        }
        // The status poll checks a FindHome for completion; the getter serves its result.
        return at_home_;
    }

    bool get_at_park() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        return parked_;
    }

    double get_azimuth() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        return served_altaz_locked().first;
    }

    bool get_can_find_home() const override {
        return true;
    }

    bool get_can_park() const override {
        return true;
    }

    bool get_can_pulse_guide() const override {
        return has_autoguider_port_;
    }

    bool get_is_pulse_guiding() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        if (!has_autoguider_port_) {
            throw AlpacaException("Pulse guiding not supported", AlpacaError::PropertyNotImplemented);
        }
        throw_if_link_faulted();
        const auto now = clock_.now();
        bool active = false;
        for (std::size_t axis = 0; axis < pulse_guide_active_.size(); ++axis) {
            if (pulse_guide_active_[axis] && now >= pulse_guide_end_time_[axis]) {
                pulse_guide_active_[axis] = false;
            }
            active = active || pulse_guide_active_[axis];
        }
        return active;
    }

    bool get_can_set_declination_rate() const override {
        return false;
    }

    bool get_can_set_guide_rates() const override {
        return has_autoguider_port_;
    }

    bool get_can_set_park() const override {
        return true;
    }

    bool get_can_set_pier_side() const override {
        return false;
    }

    bool get_can_set_right_ascension_rate() const override {
        return false;
    }

    bool get_can_set_tracking() const override {
        return true;
    }

    bool get_can_slew_alt_az() const override {
        return false;
    }

    bool get_can_slew_alt_az_async() const override {
        return false;
    }

    bool get_can_sync_alt_az() const override {
        return false;
    }

    bool get_can_slew() const override {
        return true;
    }

    bool get_can_slew_async() const override {
        return true;
    }

    bool get_can_sync() const override {
        return true;
    }

    bool get_can_unpark() const override {
        return true;
    }

    double get_declination() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        if (!position_link_health_.faulted() && target_ra_set_ && target_dec_set_ &&
            clock_.now() < position_override_until_ && !get_slewing_locked()) {
            return std::clamp(target_dec_degrees_, -90.0, 90.0);
        }
        const auto now = clock_.now();
        double dec_value;
        if (!position_link_health_.faulted() && pg_hold_dec_valid_ && now < pg_hold_dec_until_) {
            dec_value = pg_hold_dec_degrees_;
        } else {
            dec_value = served_equatorial_locked().second;
        }
        if (!position_link_health_.faulted() && pg_dec_correction_valid_ && now < pg_dec_correction_until_) {
            dec_value = pg_dec_baseline_degrees_ + pg_dec_expected_delta_degrees_;
            pg_dec_correction_valid_ = false;
        }
        return std::clamp(dec_value, -90.0, 90.0);
    }

    double get_declination_rate() const override {
        check_connected();
        throw_if_link_faulted();
        return 0.0;
    }

    void set_declination_rate(double rate) override {
        (void)rate;
        ensure_connected();
        throw AlpacaException("Declination rate not supported", AlpacaError::PropertyNotImplemented);
    }

    bool get_tracking() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        return get_tracking_locked();
    }

    // The device exchange runs under the wrapper's per-link lock only; mutex_ is taken to read state and again to
    // publish. transition_mutex_ keeps two setters' wire order and published order the same.
    void set_tracking(bool tracking) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        int mode = 0;
        if (tracking) {
            AlignmentMode alignment = AlignmentMode::AltAz;
            bool read_site = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                check_connected();
                check_not_fully_parked_locked("Tracking");
                alignment = alignment_mode_locked();
                read_site = alignment != AlignmentMode::AltAz && !site_info_valid_ && site_info_attempt_due_locked();
            }
            if (read_site) {
                read_site_info_unlocked();
            }
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            if (alignment != AlignmentMode::AltAz && !site_info_valid_) {
                throw AlpacaException("Set SiteLatitude before enabling equatorial tracking", AlpacaError::ValueNotSet);
            }
            mode = tracking_mode_for_alignment_locked(alignment);
            // #3109: a tracking write that reaches the handset before Park's T 0 is overridden by that stop.
            const auto owns = [this] { return connected_ && !parked_ && !(parking_ && park_stopped_tracking_); };
            if (!send_motion_locked(lock, owns,
                                    [mode] { CelestronProtocolWrapper::instance().set_tracking_mode(mode); })) {
                check_connected();
                throw AlpacaException("Tracking is not allowed while parked", AlpacaError::InvalidWhileParked);
            }
            if (connected_) {
                set_tracking_mode_cached_locked(mode);
            }
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
        }
        CelestronProtocolWrapper::instance().set_tracking_mode(mode);
        std::lock_guard<std::mutex> lock(mutex_);
        if (connected_) {
            set_tracking_mode_cached_locked(mode);
        }
    }

    double get_focal_length() const override {
        return focal_length_m_;
    }

    void set_focal_length(double meters) override {
        if (meters < 0.0) {
            throw AlpacaException("Focal length must be non-negative", AlpacaError::InvalidValue);
        }
        focal_length_m_ = meters;
    }

    GuideRate get_guide_rate() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        if (!has_autoguider_port_) {
            throw AlpacaException("Guide rates not supported", AlpacaError::PropertyNotImplemented);
        }
        throw_if_link_faulted();
        return guide_rate_;
    }

    void set_guide_rate(const GuideRate& rate) override {
        if (!std::isfinite(rate.ra) || !std::isfinite(rate.dec)) {
            throw AlpacaException("GuideRate must be a finite number", AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> transition(transition_mutex_);
        check_connected();
        if (!has_autoguider_port_) {
            throw AlpacaException("Guide rates not supported", AlpacaError::PropertyNotImplemented);
        }
        double ra_percent = (rate.ra / kSiderealDegPerSec) * 100.0;
        double dec_percent = (rate.dec / kSiderealDegPerSec) * 100.0;
        auto& protocol = CelestronProtocolWrapper::instance();
        protocol.set_autoguide_rate(0, ra_percent);
        protocol.set_autoguide_rate(1, dec_percent);
        std::lock_guard<std::mutex> lock(mutex_);
        guide_rate_ = rate;
    }

    double get_right_ascension() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        if (!position_link_health_.faulted() && target_ra_set_ && target_dec_set_ &&
            clock_.now() < position_override_until_ && !get_slewing_locked()) {
            return target_ra_hours_;
        }
        const auto now = clock_.now();
        double ra_value;
        if (!position_link_health_.faulted() && pg_hold_ra_valid_ && now < pg_hold_ra_until_) {
            ra_value = pg_hold_ra_hours_;
        } else {
            ra_value = served_equatorial_locked().first;
        }
        if (!position_link_health_.faulted() && pg_ra_correction_valid_ && now < pg_ra_correction_until_) {
            ra_value = std::fmod(pg_ra_baseline_hours_ + pg_ra_expected_delta_hours_, 24.0);
            if (ra_value < 0.0) ra_value += 24.0;
            pg_ra_correction_valid_ = false;
        }
        return ra_value;
    }

    double get_right_ascension_rate() const override {
        check_connected();
        throw_if_link_faulted();
        return 0.0;
    }

    void set_right_ascension_rate(double rate) override {
        (void)rate;
        ensure_connected();
        throw AlpacaException("Right ascension rate not supported", AlpacaError::PropertyNotImplemented);
    }

    int get_side_of_pier() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        if (!hc_available_) {
            return -1;
        }
        const auto frame = served_frame_locked().value;
        if (!frame.pier_known) {
            throw AlpacaException("Celestron mount pier side is not available: the last read failed",
                                  AlpacaError::DriverException);
        }
        return frame.side_of_pier;
    }

    void set_side_of_pier(int side) override {
        (void)side;
        ensure_connected();
        throw AlpacaException("Pier side not supported", AlpacaError::PropertyNotImplemented);
    }

    int get_destination_side_of_pier(double ra, double dec) const override {
        util::validate_ra_dec(ra, dec, "DestinationSideOfPier");
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        if (!site_info_valid_) {
            return -1;
        }
        double lst_hours = util::local_sidereal_hours(sidereal_instant_locked(), site_longitude_cached_);
        double hour_angle = util::shortest_ra_delta_hours(lst_hours, ra);
        return util::pier_side_for_hour_angle(hour_angle);
    }

    EquatorialSystem get_equatorial_system() const override {
        return EquatorialSystem::J2000;
    }

    // The driver applies no refraction correction, so it neither knows nor computes the flag (ITelescopeV4).
    bool get_does_refraction() const override {
        ensure_connected();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    void set_does_refraction(bool) override {
        ensure_connected();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    int get_slew_settle_time() const override {
        return slew_settle_time_seconds_;
    }

    void set_slew_settle_time(int seconds) override {
        if (seconds < 0) {
            throw AlpacaException("Slew settle time must be >= 0 seconds", AlpacaError::InvalidValue);
        }
        slew_settle_time_seconds_ = seconds;
    }

    double get_sidereal_time() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        throw_if_link_faulted();
        return util::local_sidereal_hours(sidereal_instant_locked(), site_longitude_cached_);
    }

    double get_site_elevation() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!site_elevation_m_) {
            throw AlpacaException("SiteElevation has not been set", AlpacaError::InvalidOperation);
        }
        return *site_elevation_m_;
    }

    // #2409 (#2396 AB-10): a site or time write changes the handset's pointing and limit maths, so none goes out while
    // a motion of this driver runs: a GOTO, Park or FindHome the driver started (Slewing as the driver set it) or a
    // MoveAxis. A pulse guide does not count. NotConnected comes first: a lost link clears neither flag (the relink
    // stop reads them), and every member answers NotConnected while lost (decision 0009 rule 3). Takes mutex_ briefly.
    // The caller holds initiator_mutex_ from this check through its write, so no motion starts in between.
    void refuse_while_moving(const char* who) const {
        check_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (slewing_cached_ || manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            throw AlpacaException(std::string(who) + " is not allowed while the mount is moving",
                                  AlpacaError::InvalidOperation);
        }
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
        throw_if_link_faulted();
        if (!site_info_valid_) {
            throw AlpacaException("SiteLatitude not available — location not set on mount",
                                  AlpacaError::ValueNotSet);
        }
        return site_latitude_cached_;
    }

    void set_site_latitude(double latitude) override {
        util::validate_latitude(latitude);
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        refuse_while_moving("SiteLatitude");
        run_clock_resync_hook(ClockResyncStep::ClientWriting);
        LocationInfo info = current_location();
        info.latitude_degrees = latitude;
        CelestronProtocolWrapper::instance().set_location(info);
        std::lock_guard<std::mutex> lock(mutex_);
        site_latitude_cached_ = latitude;
        site_longitude_cached_ = info.longitude_degrees;
        site_info_valid_ = true;
    }

    double get_site_longitude() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        throw_if_link_faulted();
        if (!site_info_valid_) {
            throw AlpacaException("SiteLongitude not available — location not set on mount",
                                  AlpacaError::ValueNotSet);
        }
        return site_longitude_cached_;
    }

    void set_site_longitude(double longitude) override {
        util::validate_longitude(longitude);
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        refuse_while_moving("SiteLongitude");
        run_clock_resync_hook(ClockResyncStep::ClientWriting);
        LocationInfo info = current_location();
        info.longitude_degrees = longitude;
        CelestronProtocolWrapper::instance().set_location(info);
        std::lock_guard<std::mutex> lock(mutex_);
        site_latitude_cached_ = info.latitude_degrees;
        site_longitude_cached_ = longitude;
        site_info_valid_ = true;
    }

    bool get_slewing() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        // open-astro#575: surface a stored async-slew failure as an error
        // instead of a silent false, until AbortSlew or a new slew initiator
        // clears it (see last_slew_error_). It names the failed operation, so it precedes the link fault.
        if (!last_slew_error_.empty()) {
            throw AlpacaException(last_slew_error_);
        }
        throw_if_link_faulted();
        return get_slewing_locked();
    }

    double get_target_declination() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();  // as GetTracking (decision 0009 rule 1)
        if (!target_dec_set_) {
            throw AlpacaException("Target declination has not been set", AlpacaError::ValueNotSet);
        }
        return target_dec_degrees_;
    }

    void set_target_declination(double dec) override {
        util::validate_dec(dec, "TargetDeclination");
        std::lock_guard<std::mutex> lock(mutex_);
        target_dec_degrees_ = dec;
        target_dec_set_ = true;
    }

    double get_target_right_ascension() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();  // as GetTracking (decision 0009 rule 1)
        if (!target_ra_set_) {
            throw AlpacaException("Target right ascension has not been set", AlpacaError::ValueNotSet);
        }
        return target_ra_hours_;
    }

    void set_target_right_ascension(double ra) override {
        util::validate_ra(ra, "TargetRightAscension");
        std::lock_guard<std::mutex> lock(mutex_);
        target_ra_hours_ = ra;
        target_ra_set_ = true;
    }

    int get_tracking_rate() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        return 0;
    }

    void set_tracking_rate(int rate) override {
        (void)rate;
        ensure_connected();
        throw AlpacaException("Tracking rates not supported", AlpacaError::PropertyNotImplemented);
    }

    std::vector<int> get_tracking_rates() const override {
        return {0};
    }

    std::chrono::system_clock::time_point get_utc_date() const override {
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        ensure_utc_cached(lock);
        if (const auto utc = utc_offset_.current(clock_.now())) {
            return *utc;
        }
        throw AlpacaException("The mount clock could not be read", AlpacaError::InvalidOperation);
    }

private:
    // What a UTCDate write sends and what it publishes once the mount has taken it.
    struct TimeWrite {
        TimeInfo info;
        LocalTimeInfo tz;
        std::chrono::system_clock::time_point utc;
        std::chrono::system_clock::duration client_minus_host{};
    };

    static TimeWrite prepare_time_write(std::chrono::system_clock::time_point utc) {
        TimeWrite write;
        write.utc = utc;
        std::time_t utc_time_t = std::chrono::system_clock::to_time_t(utc);
        write.tz = compute_local_timezone_info(utc_time_t);

        std::tm local_tm {};
        localtime_r(&utc_time_t, &local_tm);

        write.info.hour = local_tm.tm_hour;
        write.info.minute = local_tm.tm_min;
        write.info.second = local_tm.tm_sec;
        write.info.month = local_tm.tm_mon + 1;
        write.info.day = local_tm.tm_mday;
        write.info.year = (local_tm.tm_year + 1900) % 100;
        write.info.timezone_offset_minutes = write.tz.offset_minutes;
        write.info.dst_enabled = write.tz.dst;
        write.client_minus_host = utc - std::chrono::system_clock::now();  // before the write (#409)
        return write;
    }

    // A client UTCDate write or a host clock re-sync (#2419), stamped in its own exchange: publishes it unless a
    // write later on the wire has been published already, so UTCDate stays the mount's clock whatever order the
    // two writers publish in. Returns whether it published.
    bool publish_sequenced_time_write_locked(const TimeWrite& write, std::uint64_t sequence) {
        if (sequence <= published_time_sequence_) return false;
        published_time_sequence_ = sequence;
        publish_time_write_locked(write);
        return true;
    }

    void publish_time_write_locked(const TimeWrite& write) {
        timezone_offset_minutes_ = write.tz.offset_minutes;
        timezone_offset_valid_ = true;
        dst_observed_ = write.tz.dst;
        utc_offset_.set(write.utc, clock_.now());
        mount_clock_unreadable_ = false;
        // The mount now runs on the client's clock and so does the cached
        // pointing time; on a disciplined host say so once (open-astro#409).
        alpacacore::util::ClientUtcWarning::warn_once("Celestron", write.client_minus_host,
                                                      client_disagreement_warned_);
    }

    // The mount's clock as one read of it gave it.
    struct MountClock {
        int timezone_offset_minutes = 0;
        bool dst = false;
        std::chrono::system_clock::time_point utc;
    };

    // The mount's clock, or nothing when it does not answer. Touches no driver state: the caller has mutex_ free.
    static std::optional<MountClock> read_mount_clock() {
        try {
            TimeInfo info = CelestronProtocolWrapper::instance().get_time();
            using namespace std::chrono;
            int year = 2000 + info.year;
            sys_days date = sys_days{std::chrono::year{year} / std::chrono::month{static_cast<unsigned>(info.month)} /
                                     std::chrono::day{static_cast<unsigned>(info.day)}};
            auto local_time = date + hours{info.hour} + minutes{info.minute} + seconds{info.second};
            int total_offset = info.timezone_offset_minutes + (info.dst_enabled ? 60 : 0);
            return MountClock{info.timezone_offset_minutes, info.dst_enabled, local_time - minutes{total_offset}};
        } catch (...) {
            return std::nullopt;
        }
    }

    // Seeds the clock from the read. A mount that did not answer leaves it unset and remembers that: the host clock
    // is not the mount's, so UTCDate throws InvalidOperation rather than answer with it, and no getter asks again.
    void publish_mount_clock_locked(const std::optional<MountClock>& mount_clock) const {
        if (!mount_clock) {
            mount_clock_unreadable_ = true;
            return;
        }
        timezone_offset_minutes_ = mount_clock->timezone_offset_minutes;
        timezone_offset_valid_ = true;
        dst_observed_ = mount_clock->dst;
        utc_offset_.set(mount_clock->utc, clock_.now());
    }

    // The mount's clock, read once at connect so no getter reaches the mount for it; a connect-time read that failed
    // is remembered (mount_clock_unreadable_), so the getter throws without I/O. A getter that finds the clock unset
    // for another reason reads it with mutex_ free, and a UTCDate write that landed meanwhile wins.
    void ensure_utc_cached(std::unique_lock<std::mutex>& lock) const {
        if (utc_offset_.valid() || mount_clock_unreadable_) {
            return;
        }
        const auto mount_clock = without_lock(lock, [] { return read_mount_clock(); });
        if (!utc_offset_.valid()) {
            publish_mount_clock_locked(mount_clock);
        }
    }

    // Under mutex_: the instant SiderealTime and the pier-side rules take local sidereal time at. The UTCDate source
    // while it is known, so SiderealTime follows UTCDate (ITelescopeV4) and the hand controller's own clock; the host
    // clock only before it is.
    std::chrono::system_clock::time_point sidereal_instant_locked() const {
        if (const auto utc = utc_offset_.current(clock_.now())) return *utc;
        return std::chrono::system_clock::now();
    }

public:
    void set_utc_date(std::chrono::system_clock::time_point utc) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        check_connected();
        refuse_while_moving("UTCDate");
        const TimeWrite write = prepare_time_write(utc);
        run_clock_resync_hook(ClockResyncStep::ClientWriting);
        // The generation bump and the stamp go in the write's own exchange (#2419): a host clock re-sync decided
        // before this reaches the wire leaves the mount clock to it, and whichever time write is later on the wire
        // is the one UTCDate publishes, whatever order the two publish in.
        std::uint64_t sequence = 0;
        CelestronProtocolWrapper::instance().set_time_if([&]() -> std::optional<TimeInfo> {
            std::lock_guard<std::mutex> lock(mutex_);
            ++utc_write_generation_;
            sequence = ++time_write_sequence_;
            return write.info;
        });
        run_clock_resync_hook(ClockResyncStep::ClientWritten);
        std::lock_guard<std::mutex> lock(mutex_);
        if (connected_) {
            publish_sequenced_time_write_locked(write, sequence);
        }
    }

    // open-astro#2419: the server's timer saw the host clock step or become trusted. With syncTimeOnConnect on, a
    // connected mount gets the host time again, as the connect would have written it, from a body on the clock
    // re-sync slot. The timer thread calls this with no lock held: it does no I/O, joins nothing and never waits for
    // a driver lock. The change is stored as pending BEFORE the gate is tried, so whoever holds the gate (a
    // set_connected() exit pass, or another hook) sees it after it lets go: a change that arrives just as an exit
    // pass releases the gate is never lost (the iOptron, OnStep and SynScan hooks use the same order).
    // AsyncOperation::start() itself can wait up to kStaleReapTimeout (2 s) when three replaced bodies are still
    // running, as on a blocked link (#2432).
    void on_host_clock_changed(const util::HostClockEvent& event) noexcept override {
        try {
            // sync_time_on_connect_ is fixed at construction.
            if (!sync_time_on_connect_ || !util::HostClockTrust::trusted()) return;
            const std::string why = event.kind == util::HostClockEvent::Kind::Stepped
                                        ? "Host clock stepped by " + std::to_string(event.step.count()) + " ms"
                                        : std::string("Host clock became trusted");
            clock_resync_pending_.store(true);
            do {
                std::unique_lock<std::mutex> gate(clock_resync_gate_mutex_, std::try_to_lock);
                if (!gate.owns_lock()) {
                    run_clock_resync_hook(ClockResyncStep::HookBusy);
                    return;  // the holder looks at the flag after it lets go
                }
                // One body covers this change and any left pending before it.
                if (clock_resync_pending_.exchange(false)) start_clock_resync_gate_locked(why);
            } while (clock_resync_pending_.load());
        } catch (...) {  // NOLINT(bugprone-empty-catch): a timer-thread hook must not throw (the string building)
        }
    }

private:
    // Under clock_resync_gate_mutex_ and no other driver lock: starts a re-sync when the mount is connected. A refused
    // start() (a slot still draining, a refused thread) is logged; the next host clock change tries again.
    void start_clock_resync_gate_locked(std::string why) noexcept {
        try {
            if (!connected_.load() || link_lost()) return;
            // The decision: a client UTCDate write from here on wins over this re-sync.
            const std::uint64_t generation = utc_write_generation_.load();
            clock_resync_.start([this, why = std::move(why), generation](util::OperationContext& ctx) {
                run_clock_resync(ctx, why, generation);
                run_clock_resync_hook(ClockResyncStep::Finished);
            });
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("Celestron", std::string("Could not start the mount clock re-sync: ") + e.what());
        } catch (...) {
            ALPACA_LOG_WARN("Celestron", "Could not start the mount clock re-sync");
        }
    }

    // Under the gate: a change on_host_clock_changed() left pending during a set_connected(). A disconnect's exit
    // finds the mount disconnected and drops it.
    void start_pending_clock_resync_gate_locked() noexcept {
        if (!clock_resync_pending_.exchange(false)) return;
        if (!util::HostClockTrust::trusted()) return;
        start_clock_resync_gate_locked("Host clock changed during a connect or disconnect");
    }

    // set_connected()'s exit, after it released the gate, under transition_mutex_. Takes the gate back and acts on
    // a pending change, then checks the flag again with the gate released: a change the hook stored while this held
    // the gate is picked up by the next pass (the hook stores before it tries the gate), and one after the last pass
    // finds the gate free and starts its own body. A gate held elsewhere is a hook that loops on the flag itself.
    void finish_pending_clock_resyncs() noexcept {
        try {
            do {
                std::unique_lock<std::mutex> gate(clock_resync_gate_mutex_, std::try_to_lock);
                if (!gate.owns_lock()) return;
                start_pending_clock_resync_gate_locked();
                run_clock_resync_hook(ClockResyncStep::ExitChecked);
            } while (clock_resync_pending_.load());
        } catch (...) {  // NOLINT(bugprone-empty-catch): a destructor's body (only the test hook can throw)
        }
    }

    // Under mutex_: a motion the driver commanded is under way or on its way to the wire (a GOTO, Park, FindHome,
    // MoveAxis, pulse guide, stop or meridian flip), or the last poll saw the hand controller slewing.
    bool driver_motion_active_locked() const {
        if (parking_ || homing_ || manual_axis_slewing_[0] || manual_axis_slewing_[1] || slewing_cached_ ||
            motion_sends_in_flight_ > 0 || pulse_sends_in_flight_ > 0 || slew_.running() || pulse_ops_[0].running() ||
            pulse_ops_[1].running()) {
            return true;
        }
        const auto now = clock_.now();
        if (now < slew_force_until_) return true;
        for (std::size_t axis = 0; axis < pulse_guide_active_.size(); ++axis) {
            if (pulse_guide_active_[axis] && now < pulse_guide_end_time_[axis]) return true;
        }
        const auto held = snapshot_.read();
        return held && held->value.slewing_known && held->value.slewing;
    }

    // The re-sync body: writes the host time into the mount as the connect does, then publishes it for UTCDate.
    // It never writes the clock of a star-aligned hand controller, since a clock change shifts the alignment's
    // pointing model by the change: `J` goes out first in the time write's own exchange (an aligned answer, or a
    // failed query, sends no `H`), so no client alignment can land between the query and the write. A client
    // UTCDate write and the connect's syncTimeOnConnect write still go to an aligned hand controller.
    // It never writes the clock under a driver motion, since the hand controller aims a GOTO by it. The motion check
    // runs inside the time write's own exchange (set_time_if_alignment_checked(), under the wrapper's per-link lock
    // that every motion command also takes), so no motion can start between the check and the write. A motion under way
    // is WAITED OUT, through ctx (a disconnect ends the wait), for at most kHostClockResyncMotionBound; past it the
    // mount clock is left alone until the next host clock change. A client UTCDate write that reaches the wire after
    // the decision wins: before our write, ours is skipped (utc_write_generation_, bumped in the client's exchange);
    // after it, ours is not published over the client's (the write stamps). A failed write is logged and leaves the
    // mount clock as it was; it latches nothing beyond what the failed exchange itself does.
    void run_clock_resync(util::OperationContext& ctx, const std::string& why, std::uint64_t generation) {
        if (!util::HostClockTrust::trusted()) return;
        run_clock_resync_hook(ClockResyncStep::Decided);

        enum class Outcome : std::uint8_t { Stopped, AlignmentUnknown, Aligned, ClientWrote, Moving, Written };
        const auto give_up_at = clock_.now() + util::kHostClockResyncMotionBound;
        bool wait_logged = false;
        TimeWrite write;
        std::uint64_t sequence = 0;
        std::string alignment_error;
        while (true) {
            Outcome outcome = Outcome::Stopped;
            // A motion already known under mutex_ is waited out without a wire turn, so the wait puts no `J` on the
            // link once a poll; the exchange checks motion again, for one that starts after this look.
            bool known_moving = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_ || link_lost() || ctx.stop_reason() != util::StopReason::None) return;
                known_moving = driver_motion_active_locked();
            }
            if (known_moving) outcome = Outcome::Moving;
            if (!known_moving) run_clock_resync_hook(ClockResyncStep::Exchange);
            try {
                if (!known_moving)
                    CelestronProtocolWrapper::instance().set_time_if_alignment_checked(
                        [&](const CelestronProtocolWrapper::AlignmentAnswer& alignment) -> std::optional<TimeInfo> {
                            std::lock_guard<std::mutex> lock(mutex_);
                            if (!connected_ || link_lost() || ctx.stop_reason() != util::StopReason::None) {
                                outcome = Outcome::Stopped;
                            } else if (utc_write_generation_ != generation) {
                                outcome = Outcome::ClientWrote;
                            } else if (driver_motion_active_locked()) {
                                outcome = Outcome::Moving;
                            } else if (!alignment.answered) {
                                alignment_error = alignment.error;
                                outcome = Outcome::AlignmentUnknown;
                            } else if (alignment.aligned) {
                                outcome = Outcome::Aligned;
                            } else {
                                // Fresh host time, taken under the lock that sends it.
                                write = prepare_time_write(std::chrono::system_clock::now());
                                sequence = ++time_write_sequence_;
                                outcome = Outcome::Written;
                                return write.info;
                            }
                            return std::nullopt;
                        });
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("Celestron", why + "; the mount clock re-sync failed (" + e.what() +
                                                 "), the mount clock is left as it was");
                return;
            }
            if (outcome == Outcome::Written) break;
            if (outcome == Outcome::Stopped) return;
            if (outcome == Outcome::Aligned) {
                ALPACA_LOG_INFO("Celestron", why +
                                                 "; the hand controller is star-aligned, so the mount clock re-sync "
                                                 "leaves its clock alone (a clock change would shift its pointing "
                                                 "model); a client UTCDate write or a reconnect still sets it");
                return;
            }
            if (outcome == Outcome::AlignmentUnknown) {
                std::string message = why;
                message += "; the hand controller's alignment query (J) failed (";
                message += alignment_error;
                message += "), so the mount clock re-sync leaves the mount clock alone";
                ALPACA_LOG_WARN("Celestron", message);
                return;
            }
            if (outcome == Outcome::ClientWrote) {
                ALPACA_LOG_INFO("Celestron", why +
                                                 "; a client UTCDate write came after it, so the mount clock "
                                                 "re-sync leaves the mount clock to the client");
                return;
            }
            if (clock_.now() >= give_up_at) {
                ALPACA_LOG_WARN("Celestron", why + "; the mount was still moving after " +
                                                 std::to_string(util::kHostClockResyncMotionBound.count()) +
                                                 " min, the mount clock is left alone until the next host clock "
                                                 "change");
                return;
            }
            if (!wait_logged) {
                ALPACA_LOG_INFO("Celestron", why +
                                                 "; the mount is moving, the mount clock re-sync waits for the "
                                                 "motion to end");
                wait_logged = true;
            }
            if (!ctx.wait_for(util::kHostClockResyncMotionPoll)) return;
        }
        run_clock_resync_hook(ClockResyncStep::Written);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // The write reached the wire, so the mount now runs on it: publish it even when a newer body superseded
            // this one (that one may wait out a motion or fail), so UTCDate keeps matching the mount's clock. A
            // disconnect or relink joins this body and then clears whatever it published.
            if (!connected_) return;
            // A time write later on the wire than ours that published first keeps its value.
            if (!publish_sequenced_time_write_locked(write, sequence)) return;
        }
        ALPACA_LOG_INFO("Celestron", why + "; the mount clock was set from the host clock");
    }

    void run_clock_resync_hook(ClockResyncStep step) const {
        std::function<void(ClockResyncStep)> hook;
        {
            std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
            hook = clock_resync_hook_;
        }
        if (hook) hook(step);
    }

public:
    void set_clock_resync_hook_for_testing(std::function<void(ClockResyncStep)> hook) {
        std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
        clock_resync_hook_ = std::move(hook);
    }

    void find_home() override {
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            check_not_parked_locked("FindHome");
        }
        join_pulse_bodies();
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        clear_pulse_guiding_locked();
        check_not_parked_locked("FindHome");
        claim_slew_slot_locked();  // supersedes a slew or park body in flight; it is not joined
        const std::uint64_t mine = motion_generation_;

        // MC_LEVEL_START (0x0B) — moves each axis to its hardware home switch.
        // Asynchronous: returns immediately, client polls Slewing/AtHome. The initiator lock held here keeps any
        // other initiator out while mutex_ is free for the exchange.
        try {
            const bool sent = send_motion_locked(
                lock, [this, mine] { return motion_generation_ == mine; },
                [] {
                    auto& protocol = CelestronProtocolWrapper::instance();
                    protocol.level_start(0);
                    protocol.level_start(1);
                });
            if (!sent) {
                return;  // taken over before the command went out: the new owner has the state
            }
        } catch (const std::exception& ex) {
            fail_home(lock, std::string("FindHome dispatch failed: ") + ex.what());
            throw AlpacaException(last_slew_error_);
        } catch (...) {
            fail_home(lock, "FindHome dispatch failed: unknown exception");
            throw AlpacaException(last_slew_error_);
        }

        homing_ = true;
        at_home_ = false;
        set_slewing_locked(true);
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that calls FindHome after a failed GOTO must not be told the OLD
        // goto failed while it's homing.
        clear_motion_errors_locked();
    }

    // Park is an asynchronous initiator (ITelescopeV4; ConformU 4.5 times it
    // against the 1 s STANDARD target): the park slew is dispatched in the
    // slew task thread and this call returns at once. Slewing reports true
    // until the mount reaches the park position and tracking is stopped, at
    // which point AtPark flips true in the same locked step (no window where
    // a poller sees Slewing false with AtPark false). Issue #208.
    void park() override {
        // Serialize against other initiators (SlewToCoordinatesAsync): the
        // check-then-reap-then-spawn sequence must not interleave with
        // another initiator's, or a park could be cancelled and restarted
        // (or a slew could clobber a park) in the gap.
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        {
            // Check BEFORE claiming: claiming the slew slot would end a park in
            // flight (its body clears parking_), so a second Park would
            // restart the slew instead of being the documented no-op.
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            if (parked_ || parking_) {
                return;  // calling Park twice (or while parking) is harmless
            }
        }
        double park_ra = 0.0;
        double park_dec = 0.0;
        // A pulse body is joined first (no mutex_ held: it ends its axis late); a slew or park body in flight is
        // superseded by the claim below, not joined.
        join_pulse_bodies();
        bool displaced = false;
        bool prev_slewing = false;
        bool prev_homing = false;
        bool prev_at_home = false;
        bool prev_manual[2] = {false, false};
        auto prev_override = util::TaskClock::clock::time_point::min();
        uint64_t superseded = 0;
        uint64_t park_generation = 0;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            clear_pulse_guiding_locked();
            if (parked_ || parking_) {
                return;  // ASCOM: Park on a parked (or parking) mount is harmless.
            }
            if (!park_position_set_) {
                std::tie(park_ra_hours_, park_dec_degrees_) = measure_equatorial(lock);
                park_position_set_ = true;
            }
            park_ra = park_ra_hours_;
            park_dec = park_dec_degrees_;
            util::validate_ra_dec(park_ra, park_dec, "Park");
            // Run the slew-safety gate synchronously so an unaligned mount
            // still throws from Park (as the blocking implementation did)
            // rather than silently never reaching AtPark.
            check_slew_safety(lock, "Park");
            check_goto_pier_side(lock, park_ra, park_dec, "Park", /*allow_handset_flip=*/false);
            // Every check that can refuse Park has run: claim the slot, then snapshot what the block below
            // overwrites (for a refused start) and publish.
            superseded = motion_generation_;
            displaced = claim_slew_slot_locked();
            park_generation = motion_generation_;
            // Snapshot what the block below overwrites, for a refused start.
            prev_slewing = slewing_cached_;
            prev_homing = homing_;
            prev_at_home = at_home_;
            prev_manual[0] = manual_axis_slewing_[0];
            prev_manual[1] = manual_axis_slewing_[1];
            prev_override = position_override_until_;
            // Publish the slewing state before the task starts so a poller
            // never sees Slewing false between Park returning and dispatch.
            set_slewing_locked(true);
            slew_force_until_ = clock_.now() + std::chrono::seconds(8);
            position_override_until_ = util::TaskClock::clock::time_point::min();
            manual_axis_slewing_[0] = false;
            manual_axis_slewing_[1] = false;
            homing_ = false;
            at_home_ = false;
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that calls Park after a failed GOTO must not be told the OLD
            // goto failed while it's parking.
            clear_motion_errors_locked();
            parking_ = true;
            park_stopped_tracking_ = false;
        }

        // Every hook runs with mutex_ held and releases it around its own exchange; whatever takes the park over
        // (AbortSlew, Unpark, a disconnect) claims the slot, which bumps motion_generation_, and `superseded` reads
        // that after each hook. A hook that wrote after an exchange tests `still_mine` first.
        const auto still_mine = [this, park_generation](const util::OperationContext& ctx) {
            return body_owns_locked(ctx) && motion_generation_ == park_generation;
        };
        start_slew_body(
            [this, park_ra, park_dec, park_generation, still_mine](util::OperationContext& ctx) {
                std::unique_lock<std::mutex> lock(mutex_);
                util::ParkSlewHooks hooks;
                hooks.still_parking = [this] { return connected_ && parking_; };
                hooks.superseded = [this, park_generation] { return motion_generation_ != park_generation; };
                hooks.abandon = [this, park_generation] {
                    if (motion_generation_ == park_generation) {
                        parking_ = false;
                    }
                };
                hooks.dispatch = [&] {
                    do_slew_to_coordinates(lock, park_ra, park_dec, &ctx, [&] { return still_mine(ctx); });
                };
                hooks.poll_slewing = [&] { return poll_hardware_slewing(lock); };
                hooks.stop_tracking = [&] {
                    const bool sent = send_motion_locked(
                        lock, [&] { return still_mine(ctx); },
                        [] { CelestronProtocolWrapper::instance().set_tracking_mode(0); });
                    if (sent) {
                        set_tracking_mode_cached_locked(0);  // the mount was told, whoever owns the slot now
                        if (still_mine(ctx)) park_stopped_tracking_ = true;
                    }
                };
                hooks.fail = [&](const std::string& message) { fail_park(lock, message, ctx); };
                hooks.verify_at_target = [&]() -> std::string {
                    const auto [ra_hours, dec_degrees] = measure_equatorial(lock);
                    if (!still_mine(ctx)) {
                        return {};  // taken over while the mount was read: complete() returns for the same reason
                    }
                    const double miss_arcsec = util::angular_separation_arcsec(ra_hours * kHoursToDegrees, dec_degrees,
                                                                               park_ra * kHoursToDegrees, park_dec);
                    if (miss_arcsec <= kParkArrivalToleranceArcsec) {
                        return {};
                    }
                    return "Park ended " + std::to_string(static_cast<long>(miss_arcsec)) +
                           " arcsec from the park position (limit " +
                           std::to_string(static_cast<long>(kParkArrivalToleranceArcsec)) +
                           " arcsec): the mount did not reach it";
                };
                hooks.complete = [&] {
                    // The position is read first; AtPark and Slewing then flip in one locked step, beside the
                    // position the mount stopped at.
                    const Measurement landed = measure_full(lock);
                    if (!still_mine(ctx)) {
                        return;  // taken over while the mount was read: the new owner has the state
                    }
                    publish_measurement_locked(landed);
                    set_slewing_locked(false);
                    slew_force_until_ = util::TaskClock::clock::time_point::min();
                    parked_ = true;
                    parking_ = false;
                };
                util::run_park_slew(ctx, lock, clock_, slew_settle_time_seconds_, hooks);
            },
            displaced,
            [&] {
                parking_ = false;
                set_slewing_locked(prev_slewing);
                homing_ = prev_homing;
                at_home_ = prev_at_home;
                manual_axis_slewing_[0] = prev_manual[0];
                manual_axis_slewing_[1] = prev_manual[1];
                position_override_until_ = prev_override;
                slew_force_until_ = util::TaskClock::clock::time_point::min();
                keep_pending_stop_locked(superseded);  // the park goto never went out
            });
    }

    // The stop exchanges: cancel the GOTO, then both axes to rate 0. Each stop is tried on its own so one failure
    // does not skip the others. Returns the first failure's message, or an empty string when every stop was
    // answered (#742). The wrapper's per-link lock serialises them, so the caller has mutex_ free (decision 0016).
    static std::string stop_park_slew_wire() { return util::stop_goto_and_axes(CelestronProtocolWrapper::instance()); }

    void clear_motion_errors_locked() {
        last_slew_error_.clear();
        last_home_error_.clear();
        slew_status_poll_failures_ = 0;
        home_status_poll_failures_ = 0;
    }

    // The stops, through the send gate with mutex_ released; `lock` is held again on return. `owns` says the caller
    // still holds the mount: when it does not, nothing is sent and the result is empty.
    template <typename Owns>
    std::string stop_park_slew(std::unique_lock<std::mutex>& lock, Owns&& owns) const {
        std::string stop_error;
        send_motion_locked(lock, owns, [&] { stop_error = stop_park_slew_wire(); });
        return stop_error;
    }

    // The stops of a failure found by the status poll or the slew-complete wait, which no initiator owns: they go out
    // only while no newer initiator has taken the mount, so a client that saw the failure and sent a new motion
    // never has it cut short by a stale stop. try_lock, never a blocking lock: set_connected joins the poll while it
    // holds initiator_mutex_. A changed generation means a newer motion owns the mount and the stale stop is
    // dropped (Superseded). A busy lock means an initiator is dispatching but may not have taken the mount (a sync,
    // a pulse guide, a motion command that fails validation bump no generation): the stop stays pending (Busy) and
    // the poll retries it. `generation` is the motion generation the failure was found under.
    enum class StopOutcome : std::uint8_t { Sent, Busy, Superseded };
    struct FailureStop {
        StopOutcome outcome = StopOutcome::Superseded;
        std::string error;  // Sent only
    };
    struct PendingStop {
        std::uint64_t generation = 0;
        std::string message;
        bool home = false;
    };

    FailureStop stop_park_slew_unless_superseded(std::uint64_t generation) const {
        run_failure_stop_hook();
        std::unique_lock<std::mutex> ilock(initiator_mutex_, std::try_to_lock);
        if (!ilock.owns_lock()) {
            bool first_deferral = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                first_deferral = !pending_stop_ || pending_stop_->generation != generation;
            }
            if (first_deferral) {  // the poll retries every tick; one line per deferred stop
                ALPACA_LOG_WARN("Celestron",
                                "failure stop deferred: an initiator holds the mount; retried by the poll");
            }
            return {StopOutcome::Busy, {}};
        }
        std::unique_lock<std::mutex> lock(mutex_);
        std::string stop_error;
        const bool sent = send_motion_locked(
            lock, [&] { return motion_generation_ == generation; }, [&] { stop_error = stop_park_slew_wire(); });
        if (!sent) {
            ALPACA_LOG_WARN("Celestron", "failure stop skipped: a new motion command owns the mount");
            return {StopOutcome::Superseded, {}};
        }
        return {StopOutcome::Sent, stop_error};
    }

    // Sends the failure stops with mutex_ free and publishes the outcome: Sent finishes the failure, Busy keeps the
    // stop pending for the next poll tick, Superseded drops it. Busy never writes an older generation over a newer one
    // (generations only go up): a retry that read the stop before an initiator handed it on leaves it handed on.
    void send_failure_stop(std::uint64_t generation, const std::string& message, bool home) const {
        const FailureStop stop = stop_park_slew_unless_superseded(generation);
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop.outcome == StopOutcome::Busy) {
            if (!pending_stop_ || pending_stop_->generation <= generation) {
                pending_stop_ = PendingStop{generation, message, home};
            }
            return;
        }
        if (pending_stop_ && pending_stop_->generation == generation) {
            pending_stop_.reset();
        }
        if (stop.outcome == StopOutcome::Sent && connected_) {
            if (home) {
                finish_home_failure_locked(generation, message, stop.error);
            } else {
                finish_slew_poll_failure_locked(message, stop.error);
            }
        }
    }

    // Poll tick: retries a stop that found an initiator busy. A disconnect drops it here; a newer motion drops it in
    // send_failure_stop, once no initiator is busy, so an initiator that fails before it sends anything can hand it
    // back first (keep_pending_stop_locked).
    void retry_pending_stop() const {
        PendingStop pending;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!pending_stop_) {
                return;
            }
            if (!connected_) {
                pending_stop_.reset();
                return;
            }
            pending = *pending_stop_;
        }
        send_failure_stop(pending.generation, pending.message, pending.home);
    }

    // #2409 (#2396 AB-9): a poll tick stops an axis whose MoveAxis ran kMaxMoveAxisDuration with no new MoveAxis, as
    // MoveAxis(axis, 0) stops it, and keeps the failure for Slewing until the next motion command or a reconnect. A
    // client causes it, so it is logged at INFO (decision 0007 rule 9); a stop that fails is a device failure, logged
    // at ERROR once per overdue MoveAxis, and is tried again on every tick. try_lock, as the failure stops:
    // set_connected joins the poll while it holds initiator_mutex_. A busy lock (an initiator is dispatching) leaves it
    // for the next tick. One axis per tick: a second axis overdue at the same time is stopped on the next tick, about 1
    // s later.
    void stop_overdue_move_axis() const {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_ || !move_axis_overdue_locked().has_value()) return;
        }
        std::unique_lock<std::mutex> ilock(initiator_mutex_, std::try_to_lock);
        if (!ilock.owns_lock()) return;
        std::unique_lock<std::mutex> lock(mutex_);
        if (!connected_) return;
        const std::optional<int> overdue = move_axis_overdue_locked();
        if (!overdue) return;
        const int axis = *overdue;
        const std::uint64_t generation = motion_generation_;
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(kMaxMoveAxisDuration).count();
        const std::string message = "MoveAxis on axis " + std::to_string(axis) + " ran " + std::to_string(seconds) +
                                    " s with no new MoveAxis; the driver stopped it";
        std::string stop_error;
        const bool sent = send_motion_locked(
            lock, [this, generation] { return connected_ && motion_generation_ == generation; },
            [&] {
                try {
                    CelestronProtocolWrapper::instance().move_axis_variable_rate(axis, 0.0);
                } catch (const std::exception& e) {
                    stop_error = e.what();
                }
            });
        if (!sent) return;  // a newer motion command owns the mount
        last_home_error_.clear();
        if (stop_error.empty()) {
            manual_axis_slewing_[axis] = false;
            move_axis_deadline_[axis] = util::TaskClock::clock::time_point::max();
            move_axis_stop_failure_logged_[axis] = false;
            last_slew_error_ = message;
            ALPACA_LOG_INFO("Celestron", message);  // a client can cause it: decision 0007 rule 9
        } else {
            last_slew_error_ = message + "; the stop failed: " + stop_error + "; the mount may still be moving";
            // The poll retries the stop every tick until one lands; a device failure is logged once per overdue
            // MoveAxis, not once a second (a new MoveAxis or a stop that lands re-arms it).
            if (!std::exchange(move_axis_stop_failure_logged_[axis], true)) {
                ALPACA_LOG_ERROR("Celestron", last_slew_error_);  // the stop itself failed: a device failure
            }
        }
    }

    // The first axis whose MoveAxis is past its deadline. Under mutex_.
    std::optional<int> move_axis_overdue_locked() const {
        const auto now = clock_.now();
        for (int axis = 0; axis < 2; ++axis) {
            if (manual_axis_slewing_[axis] && now >= move_axis_deadline_[axis]) return axis;
        }
        return std::nullopt;
    }

    // An initiator that took the mount from generation `superseded` and then failed before it sent anything: a stop
    // still pending under `superseded` stays due under the new generation (only a stop or a motion on the wire, or a
    // disconnect, drops one).
    void keep_pending_stop_locked(std::uint64_t superseded) const {
        if (pending_stop_ && pending_stop_->generation == superseded) {
            pending_stop_->generation = motion_generation_;
        }
    }

    // The failure of a motion body is sticky from the moment it is known, before its stops go out with mutex_ free:
    // a client that polls Slewing in the window reads the failure, not a motion still in progress.
    void begin_motion_failure_locked(const std::string& message) const {
        if (!connected_) {
            return;
        }
        last_home_error_.clear();
        last_slew_error_ = message;
    }

    // False once the body behind `ctx` was superseded or cancelled, or the mount disconnected: the new owner (or the
    // disconnect) owns the state, and a body that lost it touches neither a flag nor an axis (decision 0006 rule 6).
    // Every claimer bumps the slot's generation under mutex_ before it writes, so a body that tests this under
    // mutex_ right before a write cannot write over a newer initiator.
    bool body_owns_locked(const util::OperationContext& ctx) const {
        return connected_ && ctx.stop_reason() == util::StopReason::None;
    }

    // Park task failure path: stop the hardware, then drop the parking state so
    // the caller can retry. A successful stop publishes Slewing=false; a failed
    // stop leaves a persistent Slewing error because the mount may still move.
    void fail_park(std::unique_lock<std::mutex>& lock, const std::string& message, util::OperationContext& ctx) {
        const auto owns = [this, &ctx] { return body_owns_locked(ctx); };
        if (!owns()) {
            ALPACA_LOG_WARN("Celestron", "Park failure dropped, the park was taken over: " + message);
            return;
        }
        begin_motion_failure_locked(message);
        const std::string stop_error = stop_park_slew(lock, owns);
        if (!owns()) {
            return;
        }
        parking_ = false;
        if (stop_error.empty()) {
            set_slewing_locked(false);
        } else {
            last_slew_error_ =
                message + "; stopping after failure failed: " + stop_error + "; the mount may still be moving";
            ALPACA_LOG_ERROR("Celestron",
                             "stop after park failure failed: " + stop_error + "; the mount may still be moving");
        }
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        position_override_until_ = util::TaskClock::clock::time_point::min();
        ALPACA_LOG_WARN("Celestron", message);
    }

    void fail_slew(std::unique_lock<std::mutex>& lock, const std::string& message, util::OperationContext& ctx) {
        const auto owns = [this, &ctx] { return body_owns_locked(ctx); };
        if (!owns()) {
            ALPACA_LOG_WARN("Celestron", "slew failure dropped, the slew was taken over: " + message);
            return;
        }
        begin_motion_failure_locked(message);
        const std::string stop_error = stop_park_slew(lock, owns);
        if (!owns()) {
            return;
        }
        if (stop_error.empty()) {
            set_slewing_locked(false);
        } else {
            last_slew_error_ =
                message + "; stopping after failure failed: " + stop_error + "; the mount may still be moving";
            ALPACA_LOG_ERROR("Celestron",
                             "stop after slew failure failed: " + stop_error + "; the mount may still be moving");
        }
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        position_override_until_ = util::TaskClock::clock::time_point::min();
        drop_poll_in_flight_locked();
        ALPACA_LOG_WARN("Celestron", message);
    }

    // A blocking SlewToCoordinates that failed after its dispatch published Slewing (the pier read or the GOTO threw)
    // or whose wait timed out: as fail_slew() for the async body, the failure is kept for Slewing, the mount is stopped
    // and an answered stop clears Slewing, the force window. A stale slewing_cached_ held every later host clock
    // re-sync for its whole bound (#2419). A newer initiator that took the mount (`owner_generation` moved on) or a
    // disconnect owns the state instead, and nothing is done.
    void fail_blocking_slew_locked(std::unique_lock<std::mutex>& lock, const std::string& message,
                                   std::uint64_t owner_generation) const {
        if (!lock.owns_lock()) lock.lock();
        const auto owns = [this, owner_generation] { return connected_ && motion_generation_ == owner_generation; };
        if (!owns()) {
            ALPACA_LOG_WARN("Celestron", "slew failure dropped, the slew was taken over: " + message);
            return;
        }
        begin_motion_failure_locked(message);
        const std::string stop_error = stop_park_slew(lock, owns);
        if (!owns()) {
            return;
        }
        if (stop_error.empty()) {
            set_slewing_locked(false);
        } else {
            last_slew_error_ =
                message + "; stopping after failure failed: " + stop_error + "; the mount may still be moving";
            ALPACA_LOG_ERROR("Celestron",
                             "stop after slew failure failed: " + stop_error + "; the mount may still be moving");
        }
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        position_override_until_ = util::TaskClock::clock::time_point::min();
        drop_poll_in_flight_locked();
        ALPACA_LOG_WARN("Celestron", message);
    }

    // `generation` is the motion generation the failing read was taken under.
    void fail_slew_poll(std::unique_lock<std::mutex>& lock, const std::string& message,
                        std::uint64_t generation) const {
        begin_motion_failure_locked(message);
        without_lock(lock, [&] { send_failure_stop(generation, message, false); });
    }

    // After the stops of a poll-found slew failure went out (`connected_` already holds).
    void finish_slew_poll_failure_locked(const std::string& message, const std::string& stop_error) const {
        if (stop_error.empty()) {
            set_slewing_locked(false);
        } else {
            last_slew_error_ =
                message + "; stopping after failure failed: " + stop_error + "; the mount may still be moving";
            ALPACA_LOG_ERROR("Celestron", "stop after Slewing poll failure failed: " + stop_error +
                                              "; the mount may still be moving");
        }
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        position_override_until_ = util::TaskClock::clock::time_point::min();
        drop_poll_in_flight_locked();
        ALPACA_LOG_WARN("Celestron", message);
    }

    void fail_home(std::unique_lock<std::mutex>& lock, const std::string& message) const {
        const std::uint64_t generation = motion_generation_;
        begin_home_failure_locked(message);
        finish_home_failure_locked(
            generation, message, stop_park_slew(lock, [this, generation] { return motion_generation_ == generation; }));
    }

    // The two halves of fail_home, for the status poll, which sends the stop between them with mutex_ free
    // (the wrapper's per-link lock serialises it): the error is sticky from the first half on, so a getter in the
    // window reports the failure rather than a finished home.
    void begin_home_failure_locked(const std::string& message) const {
        homing_ = false;
        at_home_ = false;
        last_slew_error_ = message;
        last_home_error_ = message;
        ALPACA_LOG_WARN("Celestron", message);
    }

    // `message` is what begin_home_failure_locked stored and `generation` the motion generation it ran under; a new
    // initiator (it bumps the generation) owns the state now, so only the log carries the stop's outcome then.
    void finish_home_failure_locked(std::uint64_t generation, const std::string& message,
                                    const std::string& stop_error) const {
        if (!stop_error.empty()) {
            ALPACA_LOG_ERROR("Celestron",
                             "stop after FindHome failure failed: " + stop_error + "; the mount may still be moving");
        }
        if (motion_generation_ != generation) {
            return;
        }
        if (stop_error.empty()) {
            set_slewing_locked(false);
        } else {
            last_slew_error_ =
                message + "; stopping after failure failed: " + stop_error + "; the mount may still be moving";
            last_home_error_ = last_slew_error_;
        }
    }

    void pulse_guide(int direction, int duration) override {
        // The MC_AUX_GUIDE duration byte counts 10 ms steps, 255 per command, chained up to 25.5 s.
        if (direction < 0 || direction > 3 || duration < 0 || duration > kMaxPulseGuideMs) {
            throw AlpacaException("PulseGuide direction must be 0-3 and duration 0-25500 ms",
                                  AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        auto& protocol = CelestronProtocolWrapper::instance();

        int axis = -1;
        int velocity = 0;
        bool read_pier = false;
        // Validation only. The pier read, the join and the start below run with mutex_ free (decision 0006).
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            if (!has_autoguider_port_) {
                throw AlpacaException("PulseGuide not supported — no autoguider port detected",
                                      AlpacaError::MethodNotImplemented);
            }
            check_not_parked_locked("PulseGuide");

            switch (direction) {
                case 0:  // North → DEC axis, positive velocity
                    axis = 1;
                    velocity = static_cast<int>(std::round((guide_rate_.dec / kSiderealDegPerSec) * 100.0));
                    break;
                case 1:  // South → DEC axis, negative velocity
                    axis = 1;
                    velocity = -static_cast<int>(std::round((guide_rate_.dec / kSiderealDegPerSec) * 100.0));
                    break;
                case 2:  // East → RA axis, negative velocity (slow tracking = RA increases on sky)
                    axis = 0;
                    velocity = -static_cast<int>(std::round((guide_rate_.ra / kSiderealDegPerSec) * 100.0));
                    break;
                case 3:  // West → RA axis, positive velocity (speed tracking = RA decreases on sky)
                    axis = 0;
                    velocity = static_cast<int>(std::round((guide_rate_.ra / kSiderealDegPerSec) * 100.0));
                    break;
                default:
                    throw AlpacaException("Invalid PulseGuide direction", AlpacaError::InvalidValue);
            }

            if (velocity == 0) {
                velocity = (direction == 1 || direction == 2) ? -1 : 1;
            }

            read_pier = axis == 1 && hc_available_;
        }
        // MC_AUX_GUIDE uses raw motor coordinates: positive rate = South
        // when pierWest (normal), North when pierEast (through-the-pole).
        // Flip DEC sign on the normal (West) side so North means North.
        if (read_pier) {
            char pier = protocol.get_pier_side();
            if (pier == 'W') {
                velocity = -velocity;
            }
        }

        int total_cs = duration / 10;
        int first_chunk_cs = std::min(total_cs, 255);

        // The pulse body never takes mutex_, but joining it waits out the serial transaction it is in: do it
        // with mutex_ free, so no getter stalls for that long.
        pulse_ops_[axis].cancel_all_and_join();

        std::chrono::milliseconds pulse_length{duration};
        util::TaskClock::clock::time_point pulse_start;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            check_not_parked_locked("PulseGuide");

            // Taken after the join: it can last a full transaction timeout, which would leave these stale.
            const bool is_dec_axis = (direction == 0 || direction == 1);
            const double duration_sec = duration / 1000.0;
            const auto now = clock_.now();
            const auto hold_end =
                now + std::chrono::milliseconds(duration) + kPulseGuideCompletionDelay + kPulseGuideHoldGrace;
            const auto correction_end =
                now + std::chrono::milliseconds(duration) + kPulseGuideCompletionDelay + kPulseGuideCorrectionGrace;

            const auto [served_ra, served_dec] = served_equatorial_locked();

            if (is_dec_axis) {
                pg_hold_ra_hours_ = served_ra;
                pg_hold_ra_valid_ = !pulse_guide_active_[0] || now >= pulse_guide_end_time_[0];
                pg_hold_ra_until_ = hold_end;
                pg_hold_dec_valid_ = false;

                double expected_delta = guide_rate_.dec * duration_sec;
                if (direction == 1) expected_delta = -expected_delta;
                pg_dec_baseline_degrees_ = served_dec;
                pg_dec_expected_delta_degrees_ = expected_delta;
                pg_dec_correction_valid_ = true;
                pg_dec_correction_until_ = correction_end;
            } else {
                pg_hold_dec_degrees_ = served_dec;
                pg_hold_dec_valid_ = !pulse_guide_active_[1] || now >= pulse_guide_end_time_[1];
                pg_hold_dec_until_ = hold_end;
                pg_hold_ra_valid_ = false;

                double expected_delta = (guide_rate_.ra * duration_sec) / 15.0;
                if (direction == 3) expected_delta = -expected_delta;
                pg_ra_baseline_hours_ = served_ra;
                pg_ra_expected_delta_hours_ = expected_delta;
                pg_ra_correction_valid_ = true;
                pg_ra_correction_until_ = correction_end;
            }

            pulse_guide_active_[static_cast<std::size_t>(axis)] = false;
            pulse_start = now;
            ++pulse_sends_in_flight_;  // a guide motion for the clock re-sync (#2419) until the flag below is set
        }
        // The guide write goes out with mutex_ free; the initiator lock keeps any other motion out meanwhile.
        try {
            protocol.pulse_guide_axis(axis, velocity, first_chunk_cs);
            run_clock_resync_hook(ClockResyncStep::PulseSent);  // test seam: the pulse is out, not yet published
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            --pulse_sends_in_flight_;
            throw;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            --pulse_sends_in_flight_;
            pulse_guide_active_[static_cast<std::size_t>(axis)] = true;
            pulse_guide_end_time_[static_cast<std::size_t>(axis)] =
                pulse_start + pulse_length + kPulseGuideCompletionDelay;
            drop_poll_in_flight_locked();
        }

        // Chain remaining chunks on the axis's own slot (MC_AUX_GUIDE max =
        // 255cs = 2550ms): one slot per axis, so a pulse on RA never supersedes
        // one on Dec. Cancelled + joined on disconnect and in the destructor.
        // Started with mutex_ free, like the join above.
        int remaining_cs = total_cs - first_chunk_cs;
        if (remaining_cs > 0) {
            try {
                pulse_ops_[axis].start([axis, velocity, remaining_cs, first_chunk_cs](util::OperationContext& ctx) {
                    if (!ctx.wait_for(std::chrono::milliseconds(first_chunk_cs * 10))) {
                        return;
                    }
                    int left = remaining_cs;
                    auto& proto = CelestronProtocolWrapper::instance();
                    while (left > 0) {
                        int chunk = std::min(left, 255);
                        try {
                            proto.pulse_guide_axis(axis, velocity, chunk);
                        } catch (const std::exception& e) {
                            // Each MC_AUX_GUIDE chunk is hardware-timed, so a
                            // failed re-arm just ends the pulse early (no runaway).
                            ALPACA_LOG_WARN("Celestron", std::string("Pulse-guide chunk chain aborted: ") + e.what());
                            break;
                        } catch (...) {
                            ALPACA_LOG_WARN("Celestron", "Pulse-guide chunk chain aborted");
                            break;
                        }
                        left -= chunk;
                        if (left > 0 && !ctx.wait_for(std::chrono::milliseconds(chunk * 10))) {
                            return;
                        }
                    }
                });
            } catch (...) {
                // No chain will end the pulse the first chunk started on this axis, and the mount keeps
                // guiding for the first chunk only: stop the axis as AbortSlew does and drop the pulse state
                // before the refusal reaches the client.
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    const auto axis_index = static_cast<std::size_t>(axis);
                    pulse_guide_active_[axis_index] = false;
                    pulse_guide_end_time_[axis_index] = util::TaskClock::clock::time_point::min();
                }
                if (connected_) {
                    try {
                        protocol.move_axis_fixed_rate(axis, 0);
                    } catch (...) {
                        ALPACA_LOG_ERROR("Celestron", "PulseGuide stop after a refused chain start failed on axis " +
                                                          std::to_string(axis) + "; the axis may still be moving");
                    }
                }
                throw;
            }
        }
    }

    void set_park() override {
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        std::tie(park_ra_hours_, park_dec_degrees_) = measure_equatorial(lock);
        park_position_set_ = true;
    }

    void slew_to_coordinates(double ra, double dec) override {
        std::unique_lock<std::mutex> ilock(initiator_mutex_);
        {
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            check_not_parked_locked("SlewToCoordinates");
            util::validate_ra_dec(ra, dec, "SlewToCoordinates");
            check_slew_safety(lock, "SlewToCoordinates");
            check_tracking_for_slew(lock, "SlewToCoordinates");
        }
        join_pulse_bodies();
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        clear_pulse_guiding_locked();
        check_not_parked_locked("SlewToCoordinates");
        const bool verify_pier = check_goto_pier_side(lock, ra, dec, "SlewToCoordinates", /*allow_handset_flip=*/true);
        claim_slew_slot_locked();  // supersedes a slew or park body in flight; it is not joined
        const uint64_t owner_generation = motion_generation_;
        const auto still_mine = [this, owner_generation] { return motion_generation_ == owner_generation; };
        // The initiator lock stays held through the dispatch, so no other initiator runs while mutex_ is free.
        bool published = false;
        bool dispatched = false;
        try {
            dispatched = do_slew_to_coordinates(lock, ra, dec, nullptr, still_mine, &published);
        } catch (const std::exception& ex) {
            if (published) {
                fail_blocking_slew_locked(lock, std::string("SlewToCoordinates dispatch failed: ") + ex.what(),
                                          owner_generation);
            }
            throw;
        } catch (...) {
            if (published) {
                fail_blocking_slew_locked(lock, "SlewToCoordinates dispatch failed: unknown exception",
                                          owner_generation);
            }
            throw;
        }
        if (!dispatched) {
            throw AlpacaException("Slew superseded by a concurrent motion command", AlpacaError::InvalidOperation);
        }
        ilock.unlock();
        if (!wait_for_slew_complete(lock, owner_generation, ra, dec, verify_pier)) {
            // Another client's AbortSlew / Park / MoveAxis / FindHome / slew took the
            // mount: skip the completion tail so it cannot write T2 over their motion.
            throw AlpacaException("Slew superseded by a concurrent motion command", AlpacaError::InvalidOperation);
        }
        restore_tracking_after_slew(lock, still_mine);
        learn_ra_offset(lock, ra, still_mine);
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        std::lock_guard<std::mutex> ilock(initiator_mutex_);  // see park()
        {
            // Gate BEFORE claiming: claiming the slew slot would end a park in
            // flight (clearing parking_) and let this slew clobber it.
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            check_not_parked_locked("SlewToCoordinatesAsync");
            util::validate_ra_dec(ra, dec, "SlewToCoordinatesAsync");
            check_tracking_for_slew(lock, "SlewToCoordinatesAsync");
        }
        uint32_t ra_raw = 0;
        uint32_t dec_raw = 0;
        bool precise = false;
        bool use_passthrough = false;
        bool verify_pier = false;
        // A pulse body is joined first (no mutex_ held: it ends its axis late). A slew or park body in flight is
        // superseded by the claim below, before the new slew's state is published; it is not joined.
        join_pulse_bodies();
        bool displaced = false;
        bool prev_slewing = false;
        bool prev_at_home = false;
        bool prev_manual[2] = {false, false};
        auto prev_override = util::TaskClock::clock::time_point::min();
        uint64_t superseded = 0;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            clear_pulse_guiding_locked();
            check_not_parked_locked("SlewToCoordinatesAsync");
            util::validate_ra_dec(ra, dec, "SlewToCoordinatesAsync");
            check_slew_safety(lock, "SlewToCoordinatesAsync");

            use_passthrough = !hc_available_;
            int bits = use_passthrough ? 24 : (use_precise_commands_ ? 24 : 16);
            double ra_biased = std::fmod(ra + ra_slew_offset_hours_, 24.0);
            if (ra_biased < 0.0) ra_biased += 24.0;
            ra_raw = encode_ra_raw(ra_biased, bits);
            dec_raw = encode_angle(dec, bits);
            precise = use_precise_commands_;

            // The last read that can refuse the slew: nothing is claimed yet, so a throw leaves the mount as it was.
            verify_pier = check_goto_pier_side(lock, ra, dec, "SlewToCoordinatesAsync", /*allow_handset_flip=*/true);

            {
                char buf[256];
                std::snprintf(buf, sizeof(buf),
                              "slew_to_coordinates_async request ra_h=%.6f dec_deg=%.6f "
                              "ra_biased=%.6f offset=%.1f\" "
                              "ra_raw=0x%06X dec_raw=0x%06X bits=%d path=%s verify_pier=%d",
                              ra, dec, ra_biased, ra_slew_offset_hours_ * 54000.0, ra_raw, dec_raw, bits,
                              use_passthrough ? "MC_PASSTHROUGH" : "HC", verify_pier ? 1 : 0);
                ALPACA_LOG_WARN("Celestron", std::string(buf));
            }

            superseded = motion_generation_;
            displaced = claim_slew_slot_locked();
            slew_aborted_ = false;
            drop_poll_in_flight_locked();
            prev_slewing = slewing_cached_;
            prev_at_home = at_home_;
            prev_manual[0] = manual_axis_slewing_[0];
            prev_manual[1] = manual_axis_slewing_[1];
            prev_override = position_override_until_;
            set_slewing_locked(true);
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that retries a rejected goto must not be told the OLD goto
            // failed.
            clear_motion_errors_locked();
            slew_force_until_ = clock_.now() + std::chrono::seconds(8);
            position_override_until_ = util::TaskClock::clock::time_point::min();
            target_ra_hours_ = ra;
            target_dec_degrees_ = dec;
            target_ra_set_ = true;
            target_dec_set_ = true;
            manual_axis_slewing_[0] = false;
            manual_axis_slewing_[1] = false;
            parked_ = false;
            at_home_ = false;
        }

        double slew_target_ra = ra;
        double slew_target_dec = dec;
        start_slew_body(
            [this, ra_raw, dec_raw, precise, use_passthrough, slew_target_ra, slew_target_dec,
             verify_pier](util::OperationContext& ctx) {
                {
                    // The goto goes out through the send gate with mutex_ free. An initiator that supersedes this body
                    // does not join it: a goto already committed to the wire lands before the newer initiator's own
                    // command, and a body that lost the slot before the gate sends nothing.
                    std::unique_lock<std::mutex> lock(mutex_);
                    if (!body_owns_locked(ctx)) {
                        return;
                    }
                    try {
                        const bool sent = send_motion_locked(
                            lock, [&] { return body_owns_locked(ctx); },
                            [&] {
                                auto& protocol = CelestronProtocolWrapper::instance();
                                if (use_passthrough) {
                                    protocol.mc_goto_fast(0, ra_raw);
                                    protocol.mc_goto_fast(1, dec_raw);
                                } else {
                                    protocol.goto_ra_dec_raw(ra_raw, dec_raw, precise);
                                }
                            });
                        if (!sent) {
                            return;
                        }
                        run_slew_body_hook(lock, ctx);  // test seam: the GOTO is out, the gate is free, mutex_ is free
                        if (!body_owns_locked(ctx)) {
                            return;
                        }
                    } catch (const std::exception& ex) {
                        // open-astro#575: a reap by a newer initiator or AbortSlew is not a
                        // failure -- that operation owns clearing/replacing last_slew_error_.
                        if (ctx.stop_reason() == util::StopReason::None) {
                            fail_slew(lock, std::string("SlewToCoordinatesAsync dispatch failed: ") + ex.what(), ctx);
                        }
                        return;
                    } catch (...) {
                        if (ctx.stop_reason() == util::StopReason::None) {
                            fail_slew(lock, "SlewToCoordinatesAsync dispatch failed: unknown exception", ctx);
                        }
                        return;
                    }
                }
                // Poll for slew completion WITHOUT holding the mutex so that
                // HTTP endpoints (Slewing, RightAscension, etc.) remain responsive.
                auto timeout = std::chrono::seconds(120);
                auto start = clock_.now();
                auto start_grace = std::chrono::seconds(2);
                bool saw_slewing = false;
                int completion_poll_failures = 0;
                auto& protocol = CelestronProtocolWrapper::instance();
                while (true) {
                    if (!ctx.wait_for(std::chrono::milliseconds(250))) {
                        // Cancelled (AbortSlew, disconnect / destruction, or a superseding motion):
                        // exit without touching driver state.
                        return;
                    }
                    bool still_slewing = false;
                    try {
                        if (!use_passthrough) {
                            still_slewing = protocol.is_goto_in_progress();
                        } else {
                            still_slewing = !protocol.is_slew_done(0) || !protocol.is_slew_done(1);
                        }
                    } catch (const std::exception& ex) {
                        if (ctx.stop_reason() == util::StopReason::None) {
                            const int failures = ++completion_poll_failures;
                            if (failures < kLinkFailureThreshold) {
                                ALPACA_LOG_WARN("Celestron",
                                                "Slew completion poll failed (" + std::to_string(failures) + "/" +
                                                    std::to_string(kLinkFailureThreshold) + "): " + ex.what());
                                continue;
                            }
                            std::unique_lock<std::mutex> lock(mutex_);
                            if (connected_ && ctx.stop_reason() == util::StopReason::None) {
                                fail_slew(lock,
                                          "Slew completion polling failed after " + std::to_string(failures) +
                                              " consecutive failures: " + ex.what(),
                                          ctx);
                            }
                        }
                        return;
                    } catch (...) {
                        if (ctx.stop_reason() == util::StopReason::None) {
                            const int failures = ++completion_poll_failures;
                            if (failures < kLinkFailureThreshold) {
                                ALPACA_LOG_WARN("Celestron", "Slew completion poll failed (" +
                                                                 std::to_string(failures) + "/" +
                                                                 std::to_string(kLinkFailureThreshold) +
                                                                 "): " + "unknown exception");
                                continue;
                            }
                            std::unique_lock<std::mutex> lock(mutex_);
                            if (connected_ && ctx.stop_reason() == util::StopReason::None) {
                                fail_slew(lock,
                                          "Slew completion polling failed after " + std::to_string(failures) +
                                              " consecutive failures: unknown exception",
                                          ctx);
                            }
                        }
                        return;
                    }
                    completion_poll_failures = 0;
                    if (still_slewing) {
                        saw_slewing = true;
                    }
                    if (!still_slewing) {
                        if (!saw_slewing && (clock_.now() - start) < start_grace) {
                            continue;
                        }
                        break;
                    }
                    if (clock_.now() - start > timeout) {
                        std::unique_lock<std::mutex> lock(mutex_);
                        if (connected_ && ctx.stop_reason() == util::StopReason::None) {
                            fail_slew(lock, "Slew timed out after 120s", ctx);
                        }
                        return;
                    }
                }
                if (slew_settle_time_seconds_ > 0) {
                    // Settle without holding the mutex (a settle of many seconds
                    // must not block GETs); bail out if cancelled meanwhile.
                    if (!ctx.wait_for(std::chrono::seconds(slew_settle_time_seconds_))) {
                        return;
                    }
                }
                // The whole async tail is guarded: a disconnect racing this thread
                // makes restore_tracking_after_slew_locked()/learn_ra_offset_locked()
                // throw NotConnected, and an exception escaping the thread lambda
                // is std::terminate.
                // Each step that asks the mount releases mutex_, so the body checks it still owns the slot after each.
                try {
                    std::unique_lock<std::mutex> lock(mutex_);
                    if (!connected_ || ctx.stop_reason() != util::StopReason::None) {
                        return;
                    }
                    const auto owns = [this, &ctx] { return body_owns_locked(ctx); };
                    const auto landing = await_landing(lock, slew_target_ra, slew_target_dec, start + timeout, [&] {
                        lock.unlock();
                        const bool woke = ctx.wait_for(util::kStopVerifyPollInterval);
                        lock.lock();
                        return woke && owns();
                    });
                    if (!landing || !owns()) {
                        return;
                    }
                    if (!landing->empty()) {
                        fail_slew(lock, *landing, ctx);
                        return;
                    }
                    restore_tracking_after_slew(lock, owns);
                    if (!owns()) {
                        return;
                    }
                    learn_ra_offset(lock, slew_target_ra, owns);
                    if (!owns()) {
                        return;
                    }
                    const Measurement landed = measure_full(lock);
                    if (!owns()) {
                        return;
                    }
                    if (verify_pier && !has_landing_pier(landed)) {
                        fail_slew(lock, kPierLandingNotVerified, ctx);
                        return;
                    }
                    // Slewing, the flags and the position the mount stopped at flip in one locked step.
                    publish_measurement_locked(landed);
                    set_slewing_locked(false);
                    slew_force_until_ = util::TaskClock::clock::time_point::min();
                } catch (const std::exception& ex) {
                    std::unique_lock<std::mutex> lock(mutex_);
                    if (connected_ && ctx.stop_reason() == util::StopReason::None) {
                        fail_slew(lock, std::string("Slew completion handling failed: ") + ex.what(), ctx);
                    }
                } catch (...) {
                    std::unique_lock<std::mutex> lock(mutex_);
                    if (connected_ && ctx.stop_reason() == util::StopReason::None) {
                        fail_slew(lock, "Slew completion handling failed: unknown exception", ctx);
                    }
                }
            },
            displaced,
            [&] {
                set_slewing_locked(prev_slewing);
                at_home_ = prev_at_home;
                manual_axis_slewing_[0] = prev_manual[0];
                manual_axis_slewing_[1] = prev_manual[1];
                position_override_until_ = prev_override;
                slew_force_until_ = util::TaskClock::clock::time_point::min();
                keep_pending_stop_locked(superseded);  // the goto never went out
            });
    }

    void slew_to_target() override {
        // Its async sibling below has always required the pair; this one did
        // not, so SlewToTarget with nothing set slewed to whatever was in the
        // members -- 0h/0deg on a fresh connect. Found while splitting the
        // flag for open-astro#346: with one flag the omission was invisible,
        // since any target write at all made the check pass.
        double ra, dec;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();  // before the unset target (#2075)
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException("Target coordinates have not been set", AlpacaError::ValueNotSet);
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
            check_connected();  // before the unset target (#2075)
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException("Target coordinates have not been set", AlpacaError::ValueNotSet);
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        slew_to_coordinates_async(ra, dec);
    }

    void sync_to_coordinates(double ra, double dec) override {
        // An initiator like the motion commands: its write and its publish stay one step to them (the sync used
        // to hold mutex_ across the write, which kept them out).
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        check_not_parked_locked("SyncToCoordinates");
        util::validate_ra_dec(ra, dec, "SyncToCoordinates");
        // #2409: a Sync that would move the pointing more than util::kMaxSyncOffsetDegrees from where the mount reports
        // it is refused before anything is sent. Exception (the #2409 Decisions (2026-11-24)): a mount with no
        // reference (no hand controller, so arbitrary motor counts, or a hand controller that reports itself unaligned)
        // cannot slew until a Sync opens check_slew_safety(), so its first Sync of the session sets the reference and
        // is not bounded. A failed alignment query bounds the Sync.
        bool sets_reference = false;
        if (!sync_completed_this_session_) {
            sets_reference = !hc_available_ || without_lock(lock, [] {
                try {
                    return !CelestronProtocolWrapper::instance().is_aligned();
                } catch (const std::exception&) {
                    return false;
                }
            });
            check_connected();
        }
        if (!sets_reference) {
            const auto [current_ra, current_dec] = measure_equatorial(lock);
            check_connected();
            util::check_sync_bound("SyncToCoordinates", {current_ra, current_dec}, {ra, dec},
                                   util::kMaxSyncOffsetDegrees);
        }
        const bool hc = hc_available_;
        const bool precise = use_precise_commands_;
        without_lock(lock, [&] {
            auto& protocol = CelestronProtocolWrapper::instance();
            if (hc) {
                int bits = precise ? 24 : 16;
                uint32_t ra_raw = encode_ra_raw(ra, bits);
                uint32_t dec_raw = encode_angle(dec, bits);
                protocol.sync_ra_dec_raw(ra_raw, dec_raw, precise);
            } else {
                uint32_t ra_raw = encode_ra_raw(ra, 24);
                uint32_t dec_raw = encode_angle(dec, 24);
                protocol.mc_set_position(0, ra_raw);
                protocol.mc_set_position(1, dec_raw);
            }
        });
        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        // The mount now reports the synced position: write it through, and drop the poll in flight.
        snapshot_.write([ra, dec](PolledFrame& frame) {
            frame.ra_hours = ra;
            frame.dec_degrees = dec;
            frame.equatorial_known = true;
        });
        sync_completed_this_session_ = true;
        skip_next_ra_learn_ = true;
        ALPACA_LOG_WARN("Celestron",
                        "SyncToCoordinates completed — slew gate now OPEN for this session, "
                        "RA offset learning suspended for next slew");
    }

    void sync_to_target() override {
        double ra, dec;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();  // before the unset target (#2075)
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException("Target coordinates have not been set", AlpacaError::ValueNotSet);
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        sync_to_coordinates(ra, dec);
    }

    void unpark() override {
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        bool was_parking = false;
        std::string stop_error;
        std::uint64_t mine = 0;
        bool verify_stop = false;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            parked_ = false;
            was_parking = parking_;
            verify_stop = was_parking && motion_to_verify_locked();
            if (was_parking) {
                // Unpark during a park wins the race: drop the parking state and claim the slot, so the park body
                // (which may be inside an exchange) finds itself Superseded and writes nothing. It is not joined: a
                // park GOTO already on the wire lands before the stops below, which pass the same send gate.
                // An Unpark with no park in flight claims nothing: it sends no motion, and a slew body that failed
                // and is inside its stops finishes its own failure.
                parking_ = false;
                claim_slew_slot_locked();
                mine = motion_generation_;
                stop_error = stop_park_slew(lock, [this, mine] { return motion_generation_ == mine; });
            }
        }
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (was_parking) {
                // A failed stop leaves Slewing to report the stored error, since the park slew may still be
                // running.
                if (stop_error.empty()) {
                    set_slewing_locked(false);
                }
                slew_force_until_ = util::TaskClock::clock::time_point::min();
                position_override_until_ = util::TaskClock::clock::time_point::min();
            }
            if (stop_error.empty()) {
                // A deferred failure stop stays pending: only a stop or a motion on the wire, or a disconnect, drops
                // one. An Unpark with no park in flight sends nothing, so the next poll tick still sends it.
                clear_motion_errors_locked();
            } else {
                last_home_error_.clear();
                last_slew_error_ = "Unpark could not stop the park slew: " + stop_error;
            }
            if (verify_stop && stop_error.empty()) {
                start_stop_check(lock, mine, "Unpark");  // the park's stops, verified as AbortSlew's are (#2409)
            }
        }
        if (!stop_error.empty()) {
            throw AlpacaException("Unpark could not stop the park slew: " + stop_error, AlpacaError::DriverException);
        }
    }

    bool get_can_move_axis(int axis) const override {
        if (axis < 0 || axis > 2) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return axis == 0 || axis == 1;
    }

    void move_axis(int axis, double rate) override {
        if (axis != 0 && axis != 1) {
            throw AlpacaException("MoveAxis axis must be 0 or 1", AlpacaError::InvalidValue);
        }
        if (!std::isfinite(rate)) {
            throw AlpacaException("MoveAxis rate must be finite", AlpacaError::InvalidValue);
        }
        if (std::abs(rate) > kMaxMoveAxisRateDegPerSec) {
            throw AlpacaException("MoveAxis rate exceeds supported range", AlpacaError::InvalidValue);
        }
        constexpr double kStopEpsilon = 1e-6;
        const bool moving = std::abs(rate) > kStopEpsilon;
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        // #2458: the mount's GOTO drives both axes, so a stop while a GOTO runs (an async or blocking slew, a FindHome)
        // stops both, as AbortSlew does. A rate 0 on one axis alone would leave the other moving after Slewing reads
        // false. Decided here, before the pulse joins: such a stop joins both pulse chains, as AbortSlew does, so none
        // re-arms a guide pulse after the stops.
        bool stop_goto = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            check_not_parked_locked("MoveAxis");
            stop_goto = !moving && goto_running_locked();
        }
        if (stop_goto) {
            join_pulse_bodies();
        } else {
            pulse_ops_[axis].cancel_all_and_join();
        }
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        check_not_parked_locked("MoveAxis");
        const bool verify_stop = stop_goto && motion_to_verify_locked();
        claim_slew_slot_locked();  // supersedes a slew body in flight; it is not joined
        const std::uint64_t mine = motion_generation_;
        if (stop_goto) {
            const std::string stop_error = stop_park_slew(lock, [this, mine] { return motion_generation_ == mine; });
            if (!stop_error.empty()) {
                last_home_error_.clear();
                last_slew_error_ = "MoveAxis stop failed: " + stop_error;
                // The mount may still be moving: leave Slewing and the slew state as they were.
                throw AlpacaException("MoveAxis stop failed: " + stop_error, AlpacaError::DriverException);
            }
            homing_ = false;
            slew_aborted_ = true;
            manual_axis_slewing_[1 - axis] = false;
            clear_pulse_guiding_locked();
        }

        set_slewing_locked(false);
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        position_override_until_ = util::TaskClock::clock::time_point::min();
        manual_axis_slewing_[axis] = moving;
        move_axis_deadline_[axis] =
            moving ? clock_.now() + kMaxMoveAxisDuration : util::TaskClock::clock::time_point::max();
        move_axis_stop_failure_logged_[axis] = false;
        pulse_guide_active_[static_cast<std::size_t>(axis)] = false;
        pulse_guide_end_time_[static_cast<std::size_t>(axis)] = util::TaskClock::clock::time_point::min();
        if (moving) {
            parked_ = false;
            at_home_ = false;
        }
        if (!stop_goto) {  // the stops above already sent rate 0 to both axes
            send_motion_locked(
                lock, [this, mine] { return motion_generation_ == mine; },
                [&] { CelestronProtocolWrapper::instance().move_axis_variable_rate(axis, moving ? rate : 0.0); });
        }
        clear_motion_errors_locked();
        if (verify_stop) {
            start_stop_check(lock, mine, "MoveAxis");  // the GOTO's stops, verified as AbortSlew's are (#2409)
        }
    }

    std::pair<double, double> get_axis_rate_range(int axis) const override {
        if (axis != 0 && axis != 1) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return {0.0, kMaxMoveAxisRateDegPerSec};
    }

    std::vector<std::pair<double, double>> get_axis_rate_ranges(int axis) const override {
        if (axis == 2) {
            return {};
        }
        if (axis != 0 && axis != 1) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return {{0.0, kMaxMoveAxisRateDegPerSec}};
    }

    void abort_slew() override {
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        std::uint64_t mine = 0;
        bool was_moving = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            check_not_fully_parked_locked("AbortSlew");  // AbortSlew may end a park in flight
            was_moving = motion_to_verify_locked();
            // The claim supersedes the slew or park body, which finds itself Superseded and writes nothing. It is
            // bumped before any stop goes out: a blocking slew that sees the mount stopped must also see that it
            // was superseded, so it cannot run its completion tail before slew_aborted_ is set. The park state
            // ends here, not after the stop: a failed stop must not leave parking_ set, which would refuse every
            // later slew and make every later Park a no-op (the stored error and Slewing report the failure).
            claim_slew_slot_locked();
            parking_ = false;
            mine = motion_generation_;
        }
        // Stop both pulse chains before stopping hardware, so none can re-arm a guide pulse after the stop commands:
        // the joins wait out an exchange a pulse body is in, with mutex_ free. The slew body is not joined; its
        // goto, if already on the wire, lands before the stops (the send gate).
        pulse_ops_[0].cancel_all_and_join();
        pulse_ops_[1].cancel_all_and_join();
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        check_not_fully_parked_locked("AbortSlew");
        // Try every stop on its own, so one lost command cannot skip the others (#781). The send gate orders them
        // behind any motion command in flight.
        const std::string stop_error = stop_park_slew(lock, [this, mine] { return motion_generation_ == mine; });
        if (!stop_error.empty()) {
            last_home_error_.clear();
            last_slew_error_ = "AbortSlew stop failed: " + stop_error;
            // The mount may still be moving: leave Slewing and the slew state as they were.
            throw AlpacaException("AbortSlew stop failed: " + stop_error, AlpacaError::DriverException);
        }
        // AbortSlew clears a stored motion error only after all stop
        // commands are acknowledged.
        clear_motion_errors_locked();
        pulse_guide_active_.fill(false);
        pulse_guide_end_time_.fill(util::TaskClock::clock::time_point::min());
        homing_ = false;
        slew_aborted_ = true;
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        position_override_until_ = util::TaskClock::clock::time_point::min();
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
        // #2409, the shared verified stop: an acknowledged stop is not a stopped mount. When a motion was under way,
        // Slewing stays true while a body on its own slot (abort_verify_, so its start never reaps a slew body's
        // thread) checks the mount stopped, sending the stop again as
        // util::StopVerifier asks; one that never verifies leaves util::kStopNotVerifiedText for Slewing. An idle
        // mount has nothing to verify.
        set_slewing_locked(was_moving);
        if (!was_moving) {
            return;
        }
        start_stop_check(lock, mine, "AbortSlew");
    }

    // #2409: whether a stop sent now stops motion, so it is verified: a MoveAxis, or a GOTO, Park or FindHome in
    // flight. A GOTO whose failure is stored never counts, even while its body is still inside its own failure stop
    // (#575): a refused GOTO never moved the mount, and a failed one is stopped by that body. Under mutex_.
    bool motion_to_verify_locked() const {
        return manual_axis_slewing_[0] || manual_axis_slewing_[1] ||
               (last_slew_error_.empty() && driver_motion_active_locked());
    }

    // #2409: the verified stop after an acknowledged stop (AbortSlew, MoveAxis(axis, 0) during a GOTO, Unpark during a
    // Park), sent by the owner of motion generation `mine`. Under mutex_, released around the start and held again
    // on return: publishes Slewing true and starts verify_abort_stop() on abort_verify_. A refused start (no thread)
    // reports the acknowledged stop as before rather than fail it.
    void start_stop_check(std::unique_lock<std::mutex>& lock, std::uint64_t mine, const char* who,
                          const char* verified_log = nullptr, const char* failed_text = util::kStopNotVerifiedText) {
        set_slewing_locked(true);
        const auto first_stop_sent = clock_.now();
        lock.unlock();
        try {
            abort_verify_.start([this, mine, first_stop_sent, verified_log, failed_text](util::OperationContext& ctx) {
                verify_abort_stop(ctx, mine, first_stop_sent, verified_log, failed_text);
            });
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("Celestron", std::string(who) + ": the stop check did not start: " + e.what());
            lock.lock();
            if (motion_generation_ == mine) set_slewing_locked(false);
            return;
        }
        lock.lock();
    }

    // The body of AbortSlew's verified stop. Reads the mount's motion flag and its position with mutex_ free; a read
    // that fails proves nothing. Writes only while it still owns the mount: a newer initiator or a disconnect owns the
    // state otherwise (decision 0006 rule 6).
    void verify_abort_stop(util::OperationContext& ctx, std::uint64_t mine,
                           util::TaskClock::clock::time_point first_stop_sent, const char* verified_log,
                           const char* failed_text) {
        util::StopVerifier verifier(first_stop_sent);
        const auto owns = [this, &ctx, mine] { return body_owns_locked(ctx) && motion_generation_ == mine; };
        while (ctx.wait_for(util::kStopVerifyPollInterval)) {
            bool hc = false;
            SamplePlan plan;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!owns()) return;
                hc = hc_available_;
                plan = sample_plan_locked(false);
                plan.read_slewing = false;
            }
            std::optional<util::MotionStatusReading> status;
            std::optional<util::PositionReading> position;
            try {
                auto& protocol = CelestronProtocolWrapper::instance();
                // As the slew body polls: the hand controller's GOTO flag, else both motor controllers' slew-done.
                // The flag alone never verifies: the position must also hold still.
                const bool moving =
                    hc ? protocol.is_goto_in_progress() : (!protocol.is_slew_done(0) || !protocol.is_slew_done(1));
                status = util::MotionStatusReading{moving, clock_.now()};
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): an unknown status proves nothing
            }
            try {
                const Sample sample = sample_raw(plan);
                position = util::PositionReading{{sample.ra_hours, sample.dec_degrees}, clock_.now()};
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): a failed read proves nothing
            }
            std::unique_lock<std::mutex> lock(mutex_);
            if (!owns()) return;
            switch (verifier.feed(clock_.now(), status, position)) {
                case util::StopStep::Verified:
                    set_slewing_locked(false);
                    if (verified_log != nullptr) ALPACA_LOG_INFO("Celestron", verified_log);
                    return;
                case util::StopStep::Failed:
                    last_home_error_.clear();
                    last_slew_error_ = failed_text;
                    ALPACA_LOG_ERROR("Celestron", last_slew_error_);
                    return;
                case util::StopStep::Resend: {
                    const std::string stop_error = stop_park_slew(lock, owns);
                    if (!stop_error.empty()) {
                        ALPACA_LOG_WARN("Celestron", "the resent stop failed: " + stop_error);
                    }
                    verifier.stop_resent(clock_.now());
                    break;
                }
                case util::StopStep::Wait:
                    break;
            }
        }
    }

    void slew_to_alt_az(double altitude, double azimuth) override {
        (void)altitude;
        (void)azimuth;
        ensure_connected();
        throw AlpacaException("SlewToAltAz not supported", AlpacaError::MethodNotImplemented);
    }

    void slew_to_alt_az_async(double altitude, double azimuth) override {
        (void)altitude;
        (void)azimuth;
        ensure_connected();
        throw AlpacaException("SlewToAltAzAsync not supported", AlpacaError::MethodNotImplemented);
    }

    void sync_to_alt_az(double altitude, double azimuth) override {
        (void)altitude;
        (void)azimuth;
        ensure_connected();
        throw AlpacaException("SyncToAltAz not supported", AlpacaError::MethodNotImplemented);
    }

private:
    // Runs `fn`, a call into the protocol wrapper, with mutex_ released, and takes mutex_ again before it returns or
    // throws. The wrapper serialises its transactions itself (its per-link lock is the I/O lock), so a caller that
    // held mutex_ across the exchange would make every getter wait for it (decision 0016 rule 1). After it returns
    // the caller re-checks whatever state it depends on.
    template <typename Fn>
    static auto without_lock(std::unique_lock<std::mutex>& lock, Fn&& fn) -> decltype(fn()) {
        struct Relock {
            std::unique_lock<std::mutex>& lock;
            ~Relock() { lock.lock(); }
        } relock{lock};
        lock.unlock();
        return fn();
    }

    // The disconnect's state half, also the first half of a relink: the driver stops answering as connected before
    // the transport closes. The caller closes it afterwards with mutex_ free.
    void clear_session_state() {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;
        {
            std::lock_guard<std::mutex> fwlock(firmware_mutex_);
            firmware_cache_.clear();
        }
        utc_offset_.clear();  // decision 0014: the written UTCDate lives until the next connect or disconnect
        mount_clock_unreadable_ = false;
        target_ra_set_ = false;
        target_dec_set_ = false;
        parked_ = false;
        parking_ = false;
        at_home_ = false;
        homing_ = false;
        pulse_guide_active_.fill(false);
        pulse_guide_end_time_.fill(util::TaskClock::clock::time_point::min());
        set_slewing_locked(false);
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        position_override_until_ = util::TaskClock::clock::time_point::min();
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
        move_axis_deadline_[0] = util::TaskClock::clock::time_point::max();
        move_axis_deadline_[1] = util::TaskClock::clock::time_point::max();
        move_axis_stop_failure_logged_[0] = false;
        move_axis_stop_failure_logged_[1] = false;
        sync_completed_this_session_ = false;
        skip_next_ra_learn_ = false;
        clear_motion_errors_locked();
        position_link_health_.reset();
        publish_link_fault_locked();
        snapshot_.reset();
        link_lost_ = false;
    }

    // The connect, under transition_mutex_ with mutex_ free. Every exchange runs under the wrapper's lock alone;
    // what it learns goes into locals and is published under mutex_ in short steps, and connected_ is set last, so a
    // getter that sees Connected also sees the identity and the first frame (decision 0016 rules 3 and 4).
    void connect_session(CelestronProtocolWrapper& protocol) {
        // An auto-detected mount resolves its port here, not in the factory (#659).
        util::connect_resolved(
            connection_info_, connection_resolved_, connection_resolver_,
            [&protocol](const ConnectionInfo& info) {
                if (!protocol.connect(info)) {
                    // The wrapper's reason (a port another device holds, #1202)
                    // goes to the operator.
                    const std::string reason = protocol.last_connect_error();
                    const std::string message = reason.empty() ? "Failed to connect to Celestron mount"
                                                               : "Failed to connect to Celestron mount: " + reason;
                    // Refused TCP connect, vanished serial node, or a port another connected
                    // device now holds (#1202): stale, re-scan.
                    if (info.type == ConnectionType::Network || util::serial_endpoint_stale(info.port_path)) {
                        throw util::StaleEndpoint(message);
                    }
                    throw AlpacaException(message);
                }
            },
            "Celestron");
        std::string relink_stop_failure;
        if (std::exchange(relink_stop_due_, false)) {
            // Before the poll starts, so nothing else is on the wire: under the relink's initiator_mutex_, or, for a
            // stop kept across a failed open or a Disconnect, with every initiator refused by check_connected().
            const std::string stop_error = stop_park_slew_wire();
            if (stop_error.empty()) {
                // Acknowledged, not yet verified: set_connected() starts the AbortSlew stop check (#3293).
                relink_stop_verify_ = true;
            } else {
                relink_stop_failure =
                    "Reconnect: stopping the motion under way when the link was lost failed: " + stop_error +
                    "; the mount may still be moving";
                ALPACA_LOG_ERROR("Celestron", relink_stop_failure);
                // Still owed: a handshake step after this that throws, or a refused status poll start, closes the
                // port again, and the next Connect that opens it must send the stops. A Connect that completes clears
                // it (set_connected()), and Slewing then raises the failure in that session.
                relink_stop_due_ = true;
            }
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            link_lost_ = false;
            mount_firmware_version_ = "";
            mount_model_id_ = -1;
            mount_model_name_ = "";
            site_info_valid_ = false;
            timezone_offset_valid_ = false;
            target_ra_set_ = false;
            target_dec_set_ = false;
            parked_ = false;
            parking_ = false;
            at_home_ = false;
            homing_ = false;
            pulse_guide_active_.fill(false);
            pulse_guide_end_time_.fill(util::TaskClock::clock::time_point::min());
            snapshot_.reset();
            set_slewing_locked(relink_stop_verify_);  // true until the stop check passes (#3293)
            slew_force_until_ = util::TaskClock::clock::time_point::min();
            position_override_until_ = util::TaskClock::clock::time_point::min();
            utc_offset_.clear();
            mount_clock_unreadable_ = false;
            client_disagreement_warned_ = false;
            position_link_health_.reset();
            publish_link_fault_locked();
            last_site_info_attempt_ = util::TaskClock::clock::time_point::min();
            clear_motion_errors_locked();
            last_slew_error_ = relink_stop_failure;  // Slewing raises a failed reconnect stop
        }

        std::string firmware;
        try {
            firmware = protocol.get_handset_firmware_version();
            // Determine if precise commands are available (v1.6+ for RA/Dec, v2.2+ for Alt/Az)
            // TODO: Parse firmware version to detect v1.6+ support; assume precise for now.
        } catch (...) {
            ALPACA_LOG_WARN("Celestron", "firmware version query failed; assuming precise commands");
        }
        // HC fw "0.0" means the hand controller isn't functional (e.g. WiFi-only connection).
        // In that case, HC-level commands ('E','e','R','r','S','s','L') don't work —
        // use pass-through MC commands instead (MC_GET_POSITION, MC_GOTO_FAST, etc.).
        const bool hc = !firmware.empty() && firmware != "0.0";
        // Publish the firmware to the web-UI getter under its OWN narrow mutex.
        {
            // Gate on the version string directly (not hc_available_) so the
            // UI display isn't coupled to HC-command support: suppress the
            // empty / "0.0" sentinel the same way SynScan suppresses "0.0.0".
            std::lock_guard<std::mutex> fwlock(firmware_mutex_);
            firmware_cache_ = hc ? firmware : std::string();
        }
        ALPACA_LOG_WARN("Celestron", "HC firmware: " + firmware + " — HC " +
                                         (hc ? "available" : "unavailable, using pass-through commands"));
        int model_id = -1;
        std::string model_name;
        try {
            model_id = protocol.get_model_id();
            model_name = protocol.get_model_name();
        } catch (...) {
            ALPACA_LOG_WARN("Celestron", "model query failed; the model stays unknown");
        }

        // Probe the AUX bus to discover connected devices and capabilities.
        bool autoguider_port = false;
        bool ra_switch = false;
        bool dec_switch = false;
        bool gps = false;
        bool focuser = false;
        std::vector<CelestronProtocolWrapper::BusDevice> devices;
        try {
            devices = protocol.probe_bus();
            for (const auto& dev : devices) {
                ALPACA_LOG_INFO("Celestron", "Detected: " + dev.name + " (0x" + ([](int a) {
                                                 char buf[8];
                                                 std::snprintf(buf, sizeof(buf), "%02X", a);
                                                 return std::string(buf);
                                             })(dev.address) +
                                                 ") fw " + dev.firmware_version);
                switch (dev.address) {
                    case CelestronProtocolWrapper::DEV_DEC_AG:
                        autoguider_port = true;
                        break;
                    case CelestronProtocolWrapper::DEV_RA_SW:
                        ra_switch = true;
                        break;
                    case CelestronProtocolWrapper::DEV_DEC_SW:
                        dec_switch = true;
                        break;
                    case CelestronProtocolWrapper::DEV_GPS:
                        gps = true;
                        break;
                    case CelestronProtocolWrapper::DEV_FOCUSER:
                        focuser = true;
                        break;
                    default:
                        break;
                }
            }
        } catch (...) {
            ALPACA_LOG_WARN("Celestron", "Bus probe failed, using default capabilities");
        }

        std::optional<LocationInfo> written_site;
        if (pending_site_latitude_.has_value() && pending_site_longitude_.has_value()) {
            LocationInfo loc;
            loc.latitude_degrees = pending_site_latitude_.value();
            loc.longitude_degrees = pending_site_longitude_.value();
            try {
                protocol.set_location(loc);
                written_site = loc;
            } catch (...) {
                ALPACA_LOG_WARN("Celestron", "site write at connect failed; the mount keeps its own site");
            }
        }
        // Decision 0009 rule 2a: a pulled cable during any exchange so far (each failure is swallowed) released the
        // port. The Connect fails; the caller's catch closes and clears the session.
        const auto fail_if_link_released = [&protocol] {
            if (!protocol.link_alive()) {
                throw AlpacaException("Failed to connect to Celestron mount: " + protocol.link_fault(),
                                      AlpacaError::NotConnected);
            }
        };
        std::optional<TimeWrite> time_write;
        // open-astro#2419: the host clock goes into the mount only once it is trusted (NTP-synchronised, or set or
        // confirmed by a client or a Sync Time, or seen to step). A Pi with no RTC boots on its last-shutdown time,
        // which the hand controller would then point by. The site write above does not depend on it, and the mount's
        // own clock is read below instead, as with syncTimeOnConnect off.
        if (sync_time_on_connect_ && !util::HostClockTrust::trusted()) {
            ALPACA_LOG_WARN("Celestron",
                            "Host clock is not trusted (not NTP-synchronised, not set or confirmed by a client); "
                            "leaving the mount clock alone until the host clock is set or a client writes UTCDate");
        } else if (sync_time_on_connect_) {
            fail_if_link_released();  // set_time() on a released port would throw a plain DriverException
            time_write = prepare_time_write(std::chrono::system_clock::now());
            protocol.set_time(time_write->info);
        }
        SamplePlan plan;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            mount_firmware_version_ = firmware;
            hc_available_ = hc;
            mount_model_id_ = model_id;
            if (model_id != ra_offset_model_id_) {
                ra_offset_model_id_ = model_id;
                switch (model_id) {
                    case 23:  // CGX
                        ra_slew_offset_hours_ = 25.0 / 54000.0;
                        break;
                    case 24:  // CGX-L
                        ra_slew_offset_hours_ = 27.0 / 54000.0;
                        break;
                    default:
                        ra_slew_offset_hours_ = 0.0;
                }
                ra_offset_samples_ = 0;
            }
            mount_model_name_ = model_name;
            has_autoguider_port_ = autoguider_port;
            has_ra_switch_ = ra_switch;
            has_dec_switch_ = dec_switch;
            has_gps_ = gps;
            has_focuser_ = focuser;
            detected_devices_ = devices;
            if (written_site) {
                site_latitude_cached_ = written_site->latitude_degrees;
                site_longitude_cached_ = written_site->longitude_degrees;
                site_info_valid_ = true;
            }
            if (pending_site_elevation_.has_value()) {
                site_elevation_m_ = pending_site_elevation_.value();
            }
            if (time_write) {
                publish_time_write_locked(*time_write);
            }
            plan = sample_plan_locked(true);
        }
        // Seed the snapshot so the first property reads are served from memory, status flags included, and
        // read the clock once, so no getter reaches the mount (ConformU holds the first reads to its
        // fast-response target).
        const auto token = snapshot_.begin_poll();
        const PolledFrame seed = seed_frame(plan);
        std::optional<MountClock> mount_clock;
        if (!time_write) {
            mount_clock = read_mount_clock();
        }
        std::optional<LocationInfo> read_site;
        try {
            read_site = protocol.get_location();
        } catch (...) {
            ALPACA_LOG_WARN("Celestron", "site read at connect failed; the site stays unread");
        }
        fail_if_link_released();
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_.publish(token, seed);
        if (!time_write) {
            publish_mount_clock_locked(mount_clock);
        }
        if (read_site) {
            site_latitude_cached_ = read_site->latitude_degrees;
            site_longitude_cached_ = read_site->longitude_degrees;
            site_info_valid_ = true;
        }
        // Last step: any throw above keeps a failed relink stop owed for the next Connect. set_connected() clears it
        // once the status poll has started too; this session reports a failed relink stop through Slewing.
        connected_ = true;
    }

    void check_connected() const {
        if (!connected_ || link_lost()) {
            throw AlpacaException("Not connected to Celestron mount", AlpacaError::NotConnected);
        }
    }

    // Decision 0009: lost when a fault stood past the staleness bound (link_lost_, set by the poll), or at once on
    // positive evidence: the wrapper saw the serial port gone and released it. Lock-free.
    bool link_lost() const { return link_lost_.load() || !CelestronProtocolWrapper::instance().link_alive(); }

    // NotConnected before a NotImplemented answer (ASCOM contract precedence).
    void ensure_connected() const {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
    }

    // ── Background bodies (async slew / park, pulse-guide chunk chain) ──
    // Each runs on a util::AsyncOperation slot (decision 0006): never
    // detached, cancelled and joined in the destructor and on disconnect so a
    // wakeup can never touch a destroyed or disconnected driver.

    // Cancel and join every slot. Must be called WITHOUT mutex_ held (the slew body re-acquires mutex_ before
    // finishing). Only the lifecycle paths call it (disconnect, relink, the destructor): a motion initiator claims
    // the slew slot instead (claim_slew_slot_locked()) and never waits for the body it replaces (decision 0006,
    // "Claim").
    void cancel_async_tasks() {
        clock_resync_.cancel_all_and_join();
        abort_verify_.cancel_all_and_join();
        slew_.cancel_all_and_join();
        join_pulse_bodies();
    }

    // A pulse body stops its axis late, so an initiator ends it by cancelling and joining its slot with no driver
    // mutex held (decision 0006, "Pulse and rate-check slots"). The pulse body never takes mutex_ and waits for at
    // most the exchange it is in. Only the slew slot is never joined by an initiator.
    void join_pulse_bodies() {
        pulse_ops_[0].cancel_all_and_join();
        pulse_ops_[1].cancel_all_and_join();
    }

    // Caller holds mutex_, after every check that can refuse the initiator and before it writes its own flags. The
    // body in flight becomes Superseded: it re-checks that under mutex_ after each wire exchange and then touches
    // neither a flag nor the axes. A bump alone wakes no waiter, so the cancel() wakes a body parked in its slot
    // wait (Superseded still wins over Cancelled), and the notify wakes a body or initiator waiting in the send gate.
    // The body is not joined (it may be inside an exchange). Returns whether a body was in flight: only then is there
    // a motion nobody will stop if the start is refused.
    bool claim_slew_slot_locked() {
        const bool displaced = slew_.running();
        slew_generation_.bump();
        slew_.cancel();
        abort_verify_.cancel();  // an AbortSlew stop check in flight: the new owner has the mount
        ++motion_generation_;
        send_cv_.notify_all();
        return displaced;
    }

    // The send gate: at most one motion command is committed to the wire at a time, so an old goto that is on its
    // way lands before any later stop or goto, and a command whose sender lost the mount in the meantime is never
    // sent. This is what the join of the old slew body used to give. Call with `lock` held; it is released around
    // `fn` (the exchanges, decision 0016 rule 1) and held again on return or throw. `owns` is tested under mutex_ in
    // the same step that takes the gate, so there is no gap between the check and the send. Returns false, with `fn`
    // not run, when `owns` is false. The gate is held for one command group only, never across a wait or a read.
    template <typename Owns, typename Fn>
    bool send_motion_locked(std::unique_lock<std::mutex>& lock, Owns&& owns, Fn&& fn) const {
        send_cv_.wait(lock, [&] { return !owns() || motion_sends_in_flight_ == 0; });
        if (!owns()) {
            return false;
        }
        ++motion_sends_in_flight_;
        struct EndSend {
            std::unique_lock<std::mutex>& lock;
            unsigned& in_flight;
            std::condition_variable& cv;
            ~EndSend() {
                lock.lock();
                --in_flight;
                cv.notify_all();
            }
        } end_send{lock, motion_sends_in_flight_, send_cv_};
        lock.unlock();
        fn();
        return true;
    }

    // Call without mutex_ held. Starts `body` on the slew slot. The initiator claimed the slot
    // (claim_slew_slot_locked()) and published its flags before this; when the slot refuses (no thread),
    // `rollback_locked` undoes the flags, hands back a pending failure stop (keep_pending_stop_locked) and the
    // exception goes to the caller. `displaced` says the claim superseded a body in flight: its motion may still be
    // running with nobody left to stop it, so the mount is stopped and the AbortSlew state published (decision 0006,
    // "Thread refusal"). A refusal that replaced nothing sends no stop.
    template <typename Rollback>
    void start_slew_body(std::function<void(util::OperationContext&)> body, bool displaced,
                         Rollback&& rollback_locked) {
        try {
            slew_.start(std::move(body));
        } catch (...) {
            std::unique_lock<std::mutex> lock(mutex_);
            rollback_locked();
            if (displaced && connected_) {
                stop_after_refused_start(lock);
            }
            throw;
        }
    }

    // AbortSlew's stop and published state, for a refused start whose claim superseded a body in flight. A failed
    // stop leaves Slewing as it was: the mount may still be moving.
    void stop_after_refused_start(std::unique_lock<std::mutex>& lock) {
        const std::uint64_t mine = motion_generation_;  // initiator_mutex_ is held: no other claimer ran
        const std::string stop_error = stop_park_slew(lock, [this, mine] { return motion_generation_ == mine; });
        if (stop_error.empty()) {
            set_slewing_locked(false);
        } else {
            ALPACA_LOG_ERROR("Celestron",
                             "stop after refused slew start failed: " + stop_error + "; the mount may still be moving");
        }
        homing_ = false;
        parking_ = false;
        slew_aborted_ = true;
        ++motion_generation_;
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        position_override_until_ = util::TaskClock::clock::time_point::min();
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
    }

public:
    void set_slew_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        slew_.set_spawn_for_testing(std::move(spawn));
    }
    void set_status_poll_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        status_poll_.set_spawn_for_testing(std::move(spawn));
    }

    void set_pulse_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        pulse_ops_[0].set_spawn_for_testing(spawn);
        pulse_ops_[1].set_spawn_for_testing(std::move(spawn));
    }

private:
    void clear_pulse_guiding_locked() {
        pulse_guide_active_.fill(false);
        pulse_guide_end_time_.fill(util::TaskClock::clock::time_point::min());
    }

    // Under mutex_: a GOTO the driver sent may still be driving both axes (#2458): the async slew or Park body runs,
    // a FindHome runs, or Slewing was published true by a slew (a blocking one waits with no body) and has not landed.
    // A MoveAxis publishes Slewing false, so a jog alone never counts.
    bool goto_running_locked() const { return slew_.running() || homing_ || slewing_cached_; }

    // A park in flight (parking_) gates the same members as a completed park:
    // otherwise a slew/MoveAxis/sync issued right after the async Park would
    // silently clobber it (and MoveAxis would jog an axis mid-GOTO). Only
    // AbortSlew and Unpark are allowed through, and both cancel the park.
    void check_not_parked_locked(const char* operation) const {
        if (parked_ || parking_) {
            throw AlpacaException(std::string(operation) + " is not allowed while " + (parked_ ? "parked" : "parking"),
                                  AlpacaError::InvalidWhileParked);
        }
    }

    void check_not_fully_parked_locked(const char* operation) const {
        if (parked_) {
            throw AlpacaException(std::string(operation) + " is not allowed while parked",
                                  AlpacaError::InvalidWhileParked);
        }
    }

    // ── Snapshot-served state (decision 0010, Celestron adoption) ──────────────

    struct SamplePlan {
        bool hc = true;            // the hand controller answers the HC commands
        bool precise = true;       // precise (24-bit) HC commands
        bool read_slewing = true;  // false while the control path owns the Slewing value
        bool hc_slewing = true;    // Slewing from the HC goto flag; false: the two MC axis flags
        bool full = false;         // alt/az, pier side and tracking mode too
    };

    // One mount sample, taken without mutex_ (the protocol wrapper serialises each exchange).
    struct Sample {
        std::optional<bool> slewing;
        double ra_hours = 0.0;
        double dec_degrees = 0.0;
        std::optional<std::pair<double, double>> altaz;  // {azimuth, altitude}
        std::optional<int> pier;                         // ASCOM value
        std::optional<int> tracking_mode;
    };

    // Throws what the protocol throws for the slewing flag or the equatorial pair; the slow fields keep their last
    // value when the mount does not answer them.
    Sample sample_raw(const SamplePlan& plan) const {
        auto& protocol = CelestronProtocolWrapper::instance();
        Sample sample;
        if (plan.read_slewing) {
            if (plan.hc_slewing) {
                sample.slewing = protocol.is_goto_in_progress();
            } else {
                const bool ra_done = protocol.is_slew_done(0);
                const bool dec_done = protocol.is_slew_done(1);
                sample.slewing = !ra_done || !dec_done;
            }
        }
        if (plan.hc) {
            const int bits = plan.precise ? 24 : 16;
            const auto raw = protocol.get_ra_dec_raw(plan.precise);
            sample.ra_hours = decode_ra_hours(raw.first, bits);
            sample.dec_degrees = decode_angle(raw.second, bits);
        } else {
            const uint32_t ra_raw = protocol.get_mc_position(0);
            const uint32_t dec_raw = protocol.get_mc_position(1);
            sample.ra_hours = decode_ra_hours(ra_raw, 24);
            sample.dec_degrees = decode_angle(dec_raw, 24);
        }
        if (plan.full) {
            // The slow fields stop at the first failure: on a dead link each would wait out its own response
            // timeout, and a Disconnect waiting on this tick would pass the ~5 s client budget.
            bool slow_ok = true;
            try {
                const int bits = plan.precise ? 24 : 16;
                const auto raw = protocol.get_alt_az_raw(plan.precise);
                double azimuth = decode_angle(raw.first, bits);
                double altitude = decode_angle(raw.second, bits);
                // The handset encodes a full turn. Reflect over the zenith or nadir and rotate azimuth
                // half a turn to preserve the direction within the ASCOM altitude range (#3228).
                if (std::abs(altitude) > 90.0) {
                    altitude = std::copysign(180.0 - std::abs(altitude), altitude);
                    azimuth += 180.0;
                }
                sample.altaz = {util::wrap_degrees(azimuth), altitude};
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): keeps the last value
                slow_ok = false;
            }
            if (plan.hc && slow_ok) {
                try {
                    const char side = protocol.get_pier_side();
                    sample.pier = side == 'W' ? 0 : (side == 'E' ? 1 : -1);  // ASCOM: 0 = pierEast, 1 = pierWest
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): keeps the last value
                    slow_ok = false;
                }
            }
            if (slow_ok) {
                try {
                    sample.tracking_mode = protocol.get_tracking_mode();
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): keeps the last value
                }
            }
        }
        return sample;
    }

    // The frame a sample makes, over the previous one (a field the sample lacks keeps its value).
    static PolledFrame decode_sample(const Sample& sample, const PolledFrame& previous) {
        PolledFrame frame = previous;
        if (sample.slewing) {
            frame.slewing = *sample.slewing;
            frame.slewing_known = true;
        }
        frame.ra_hours = sample.ra_hours;
        frame.dec_degrees = sample.dec_degrees;
        frame.equatorial_known = true;
        if (sample.altaz) {
            frame.az_degrees = sample.altaz->first;
            frame.alt_degrees = sample.altaz->second;
            frame.altaz_known = true;
        }
        if (sample.pier) {
            frame.side_of_pier = *sample.pier;  // -1 (pierUnknown) is an answer too
            frame.pier_known = true;
        }
        if (sample.tracking_mode) {
            frame.tracking_mode = *sample.tracking_mode;
        }
        return frame;
    }

    SamplePlan sample_plan_locked(bool full) const {
        SamplePlan plan;
        plan.hc = hc_available_;
        plan.precise = use_precise_commands_;
        plan.hc_slewing = hc_available_;
        plan.full = full;
        return plan;
    }

    // The frame a getter serves, or the refusal that applies: a lost link (NotConnected), a latched fault
    // (DriverException "communications compromised", Connected stays true, decision 0009 point 1), no frame yet.
    // A frame past kSnapshotMaxAge is served as it is: stale is not lost.
    util::StateSnapshot<PolledFrame>::Reading served_frame_locked() const {
        check_connected();
        if (position_link_health_.faulted()) {
            throw_position_link_fault_locked();
        }
        auto reading = snapshot_.read();
        if (!reading) {
            throw AlpacaException(
                "Celestron mount state is not available yet: the first status poll has not been answered",
                AlpacaError::DriverException);
        }
        return *reading;
    }

    // {RA hours, Dec degrees}
    std::pair<double, double> served_equatorial_locked() const {
        const auto frame = served_frame_locked();
        if (!frame.value.equatorial_known) {
            throw AlpacaException("Celestron mount position is not available: the last read failed",
                                  AlpacaError::DriverException);
        }
        return {frame.value.ra_hours, frame.value.dec_degrees};
    }

    // {azimuth, altitude}
    std::pair<double, double> served_altaz_locked() const {
        const auto frame = served_frame_locked();
        if (!frame.value.altaz_known) {
            throw AlpacaException("Celestron mount alt/az is not available: the last read failed",
                                  AlpacaError::DriverException);
        }
        return {frame.value.az_degrees, frame.value.alt_degrees};
    }

    // The handset tracking mode, as the poll last read it; the getter refuses when no poll has answered the query.
    int tracking_mode_locked() const {
        const auto frame = served_frame_locked();
        if (frame.value.tracking_mode >= 0) {
            return frame.value.tracking_mode;
        }
        throw AlpacaException("Celestron mount tracking state is not available: the last read failed",
                              AlpacaError::DriverException);
    }

    // The control path (a slew's Tracking gate, the tracking restore): the snapshot's mode, or one read of the mount
    // with mutex_ free when no poll has answered the tracking query yet.
    int tracking_mode_for_control(std::unique_lock<std::mutex>& lock) const {
        const auto frame = served_frame_locked();
        if (frame.value.tracking_mode >= 0) {
            return frame.value.tracking_mode;
        }
        const int mode = without_lock(lock, [] { return CelestronProtocolWrapper::instance().get_tracking_mode(); });
        snapshot_.write([mode](PolledFrame& held) { held.tracking_mode = mode; });
        return mode;
    }

    // The age of the state DeviceState serves: how long ago the poll measured it, on the task clock. Takes only the
    // snapshot's own mutex.
    std::optional<std::chrono::nanoseconds> device_state_age() const override {
        const auto reading = snapshot_.read();
        if (!reading) {
            return std::nullopt;
        }
        return clock_.now() - reading->measured_at;
    }

    // A write that changed what the mount's position means (a slew start, a pulse, a sync): drops the poll in
    // flight so its older sample cannot overwrite what the control path knows. The next poll publishes.
    void drop_poll_in_flight_locked() const {
        snapshot_.write([](PolledFrame&) {});
    }

    // The tracking mode the control path just commanded, written through so the next read sees it before the
    // next poll runs.
    void set_tracking_mode_cached_locked(int mode) const {
        snapshot_.write([mode](PolledFrame& frame) { frame.tracking_mode = mode; });
    }

    // The slewing value the control path just decided (a slew started or ended, an abort), written through.
    void set_slewing_locked(bool slewing) const {
        slewing_cached_ = slewing;
        snapshot_.write([slewing](PolledFrame& frame) {
            frame.slewing = slewing;
            frame.slewing_known = true;
        });
    }

    // A re-read of the mount's slewing flag (the slew-complete and Park loops). Writes only a change: every write
    // drops the poll tick in flight, so a same-value write on each re-read would drop nearly every tick of a GOTO
    // and freeze the position.
    void note_slewing_read_locked(bool slewing) const {
        const auto held = snapshot_.read();
        if (held && held->value.slewing_known && held->value.slewing == slewing) {
            slewing_cached_ = slewing;
            return;
        }
        set_slewing_locked(slewing);
    }

    // One read of the mount for the control path at the end of a motion (slew landed, park complete, home done), taken
    // with mutex_ free. The snapshot token is taken before the read, so a write that lands meanwhile drops the frame.
    struct Measurement {
        util::StateSnapshot<PolledFrame>::Token token{};
        std::optional<Sample> sample;
        std::string error;  // what the read threw, when `sample` is empty
    };

    static constexpr const char* kPierLandingNotVerified =
        "NexStar handset GoTo ended without a verified landing pier side";

    static bool has_landing_pier(const Measurement& landed) {
        return landed.sample && (landed.sample->pier == 0 || landed.sample->pier == 1);
    }

    // No driver state touched: `plan` is read under mutex_ by the caller.
    Measurement take_measurement(SamplePlan plan) const {
        plan.read_slewing = false;
        Measurement measurement;
        measurement.token = snapshot_.begin_poll();
        try {
            measurement.sample = sample_raw(plan);
        } catch (const std::exception& e) {
            measurement.error = e.what();
        }
        return measurement;
    }

    Measurement measure_full(std::unique_lock<std::mutex>& lock) const {
        const SamplePlan plan = sample_plan_locked(true);
        return without_lock(lock, [&] { return take_measurement(plan); });
    }

    // Publishes a measurement under mutex_: reads the mount now and publishes a full frame, so Slewing false is
    // never served beside a mid-motion position. The caller flips Slewing and its other flags in the same locked
    // step. A failed read leaves the position unknown, which the getters refuse until the next poll answers.
    void publish_measurement_locked(const Measurement& measurement) const {
        if (!measurement.sample) {
            snapshot_.write([](PolledFrame& frame) {
                frame.equatorial_known = false;
                frame.altaz_known = false;
            });
            note_position_failure_locked(std::runtime_error(measurement.error));
            return;
        }
        const auto previous = snapshot_.read();
        snapshot_.publish(measurement.token,
                          decode_sample(*measurement.sample, previous ? previous->value : PolledFrame{}));
        drop_poll_in_flight_locked();  // a poll that sampled before this read must not replace it
        note_position_reply_locked();
    }

    void publish_measurement(std::unique_lock<std::mutex>& lock) const {
        publish_measurement_locked(measure_full(lock));
    }

    // The first frame, read at the end of a connect with mutex_ free, so the getters have an answer the moment Connect
    // returns. Retry the Slewing read once before falling back to a position-only sample (#3230).
    // The seed's failures do not feed position_link_health_: the status poll that follows judges the link.
    PolledFrame seed_frame(SamplePlan plan) const {
        PolledFrame frame;
        for (const bool read_slewing : {true, true, false}) {
            plan.read_slewing = read_slewing;
            try {
                frame = decode_sample(sample_raw(plan), frame);
                break;
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): retries the seed within a fixed budget
            }
        }
        return frame;
    }

    // Control path: one direct read of the equatorial pair, for an operation that needs the mount's position now
    // (SetPark, Park without a park position, the RA offset learning). {RA hours, Dec degrees}. The read runs with
    // mutex_ free.
    std::pair<double, double> measure_equatorial(std::unique_lock<std::mutex>& lock) const {
        SamplePlan plan = sample_plan_locked(false);
        plan.read_slewing = false;
        try {
            const auto sample = without_lock(lock, [&] { return sample_raw(plan); });
            note_position_reply_locked();
            return {sample.ra_hours, sample.dec_degrees};
        } catch (const std::exception& e) {
            note_position_failure_locked(e);
            if (position_link_health_.faulted()) {
                throw_position_link_fault_locked();
            }
            throw;
        }
    }

    // Decision 0009 point 2(b): a fault that has stood past the bound is a LOST link. Connected reads false, the
    // getters and setters throw NotConnected, DeviceState is empty, the transport is closed; only the client's
    // Connected=true relinks. Caller holds mutex_ and closes the transport itself once it has released it. True when
    // the link was just declared lost.
    bool declare_link_lost_if_stale_locked() {
        if (!position_link_health_.fault_stale(clock_.now())) {
            return false;
        }
        ALPACA_LOG_ERROR(
            "Celestron",
            "Link to the mount lost after " +
                std::to_string(std::chrono::duration_cast<std::chrono::seconds>(util::kLinkStalenessBound).count()) +
                " s without a reply; reconnect to resume (" + position_link_health_.fault() + ")");
        link_lost_ = true;
        return true;
    }

    // True when the unread site (a connect that could not reach it) is due another attempt of the poll
    // (kSitePollRetryDelay). Like the sample, its exchange runs without mutex_.
    bool site_read_due_locked() {
        const auto now = clock_.now();
        if (last_site_info_attempt_ != util::TaskClock::clock::time_point::min() &&
            (now - last_site_info_attempt_) < kSitePollRetryDelay) {
            return false;
        }
        last_site_info_attempt_ = now;
        return true;
    }

    // One poll tick. The site read and the sample exchanges run WITHOUT mutex_, so a getter never waits behind a
    // slow link and the snapshot mutex is never held across I/O; the frame is decoded and published under mutex_.
    // So do a FindHome in flight's completion check and the stops of its third failure (decision 0016 rule 1).
    // Returns false when the connection is gone or lost and the poll body should end. `ctx` is null for the test seam's
    // direct tick, which also ignores the pause.
    bool poll_status_once(util::OperationContext* ctx, int tick) {
        const auto stopped = [ctx] { return ctx != nullptr && ctx->stop_reason() != util::StopReason::None; };
        // Held for the whole tick of the poll body, so pausing it can wait out a tick already in flight.
        std::unique_lock<std::mutex> tick_lock(status_poll_tick_mutex_, std::defer_lock);
        if (ctx != nullptr) {
            tick_lock.lock();
        }
        if (ctx != nullptr && status_poll_paused_for_testing_.load()) {
            return true;
        }
        SamplePlan plan;
        bool read_site = false;
        bool check_home = false;
        std::uint64_t home_generation = 0;
        SamplePlan home_plan;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // The raw link_lost_ here and at the pre-sample check: a later link_lost() check in this tick ends the poll
            // after a wrapper loss, and the calls between fail at once on the closed wrapper with no device I/O.
            if (!connected_ || link_lost_.load() || stopped()) {
                return false;
            }
            check_home = homing_;
            home_generation = motion_generation_;
            home_plan = sample_plan_locked(true);
        }
        retry_pending_stop();
        stop_overdue_move_axis();
        if (check_home) {
            // A FindHome in flight is completed here, not by a getter. The exchanges (the completion check, the
            // position read when it is done, and the stops of a third failure) run with mutex_ free; the result is
            // published under it only if the same FindHome is still on.
            const HomeProbe probe = probe_homing_complete();
            std::optional<Measurement> landed;
            if (probe.done) {
                landed = take_measurement(home_plan);
            }
            std::string failure;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_ || link_lost() || stopped()) {
                    return false;
                }
                if (homing_ && motion_generation_ == home_generation) {
                    failure = apply_home_probe_locked(probe, landed);
                    if (!failure.empty()) {
                        begin_home_failure_locked(failure);
                    }
                }
            }
            if (!failure.empty()) {
                // The three stop exchanges go out only while no newer initiator owns the mount.
                send_failure_stop(home_generation, failure, true);
            }
            std::lock_guard<std::mutex> lock(mutex_);
            if (home_status_poll_failures_ != 0) {
                return true;  // it timed out: no second timeout in this tick (Disconnect waits for the tick)
            }
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Raw link_lost_ on purpose, see the first check of this tick.
            if (!connected_ || link_lost_.load() || stopped()) {
                return false;
            }
            plan = sample_plan_locked(tick % kSlowPollEvery == 0);
            // The control path owns the Slewing value while it moves the mount itself.
            plan.read_slewing = !(parking_ || slew_.running() || homing_ || manual_axis_slewing_[0] ||
                                  manual_axis_slewing_[1] || clock_.now() < slew_force_until_);
            read_site = !site_info_valid_ && plan.full && site_read_due_locked();
        }
        if (read_site) {
            std::optional<LocationInfo> site;
            try {
                site = CelestronProtocolWrapper::instance().get_location();
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): retried after kSiteInfoRetryDelay
            }
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_ || link_lost() || stopped()) {
                return false;
            }
            if (!site) {
                return true;  // it timed out: no second timeout in this tick; the next tick samples
            }
            // A client's SiteLatitude/SiteLongitude write that landed during the read wins over the older value.
            if (!site_info_valid_) {
                site_latitude_cached_ = site->latitude_degrees;
                site_longitude_cached_ = site->longitude_degrees;
                site_info_valid_ = true;
            }
        }
        const auto token = snapshot_.begin_poll();
        Sample sample;
        try {
            sample = sample_raw(plan);
        } catch (const std::exception& e) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_ || link_lost() || stopped()) {
                    return false;  // a pulled cable ends the poll in this tick, not by the staleness bound
                }
                note_position_failure_locked(e);
                if (!declare_link_lost_if_stale_locked()) {
                    return true;
                }
            }
            // The link is lost: close the transport with mutex_ free (it waits for an exchange in flight).
            CelestronProtocolWrapper::instance().disconnect();
            return false;
        }
        run_status_poll_after_sample_hook();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_ || link_lost() || stopped()) {
            return false;  // a hangup a slow field swallowed in the sample is still a lost link: nothing is published
        }
        const auto previous = snapshot_.read();
        snapshot_.publish(token, decode_sample(sample, previous ? previous->value : PolledFrame{}));
        note_position_reply_locked();  // a dropped frame (a write landed since the sample) was still a reply
        return true;
    }

    void run_slewing_read_hook() const {
        std::function<void()> hook;
        {
            std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
            hook = slewing_read_hook_;
        }
        if (hook) {
            hook();
        }
    }

    void run_failure_stop_hook() const {
        std::function<void()> hook;
        {
            std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
            hook = failure_stop_hook_;
        }
        if (hook) {
            hook();
        }
    }

    // The two slew test seams release mutex_ only when a hook is set, so a production run is unchanged.
    void run_slew_dispatch_hook(std::unique_lock<std::mutex>& lock) const {
        std::function<void()> hook;
        {
            std::lock_guard<std::mutex> hook_lock(status_poll_hook_mutex_);
            hook = slew_dispatch_hook_;
        }
        if (hook) {
            without_lock(lock, hook);
        }
    }

    void run_slew_body_hook(std::unique_lock<std::mutex>& lock, const util::OperationContext& ctx) const {
        SlewBodyHook hook;
        {
            std::lock_guard<std::mutex> hook_lock(status_poll_hook_mutex_);
            hook = slew_body_hook_;
        }
        if (hook) {
            without_lock(lock, [&] { hook([&ctx] { return ctx.stop_reason(); }); });
        }
    }

    void run_status_poll_after_sample_hook() {
        std::function<void()> hook;
        {
            std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
            hook = status_poll_after_sample_hook_;
        }
        if (hook) {
            hook();
        }
    }

    void run_status_poller(util::OperationContext& ctx) {
        for (int tick = 0;; ++tick) {
            const auto started = clock_.now();
            if (!poll_status_once(&ctx, tick)) {
                return;
            }
            // Start to start: wait for the next tick, skipping any a slow poll ran over (no catch-up).
            const auto spent = clock_.now() - started;
            const auto ticks = spent / kStatusPollPeriod + 1;
            if (!ctx.wait_for(ticks * kStatusPollPeriod - spent)) {
                return;
            }
        }
    }

    // Call without mutex_ held: the poll body takes mutex_.
    void stop_status_poller() { status_poll_.cancel_all_and_join(); }

public:
    // Returns once no poll-body tick is in flight, so a case that pauses the poll then counts mount transactions
    // without a tick started before the pause adding to them. The pause survives a relink: set_connected(true) does
    // not clear it, so a case that reconnects unpauses before it expects the body to tick.
    void set_status_poll_paused_for_testing(bool paused) {
        status_poll_paused_for_testing_ = paused;
        std::lock_guard<std::mutex> drain(status_poll_tick_mutex_);
    }

    bool poll_status_now_for_testing() { return poll_status_once(nullptr, 0); }

    void set_slewing_read_hook_for_testing(std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
        slewing_read_hook_ = std::move(hook);
    }

    void set_failure_stop_hook_for_testing(std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
        failure_stop_hook_ = std::move(hook);
    }

    void set_slew_dispatch_hook_for_testing(std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
        slew_dispatch_hook_ = std::move(hook);
    }

    void set_slew_body_hook_for_testing(SlewBodyHook hook) {
        std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
        slew_body_hook_ = std::move(hook);
    }

    void set_status_poll_after_sample_hook_for_testing(std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(status_poll_hook_mutex_);
        status_poll_after_sample_hook_ = std::move(hook);
    }

private:
    void note_position_reply_locked() const {
        if (position_link_health_.on_reply()) {
            ALPACA_LOG_INFO("Celestron", "Position link recovered; mount readback is available again");
        }
        publish_link_fault_locked();
    }

    // Copies the latched fault text to the narrow-mutex copy get_link_fault() reads.
    // Call under mutex_ after every change to position_link_health_.
    void publish_link_fault_locked() const {
        std::lock_guard<std::mutex> lock(link_fault_mutex_);
        link_fault_text_ = position_link_health_.fault();
    }

    void note_position_failure_locked(const std::exception& e) const {
        if (auto fault = position_link_health_.note_failure(e.what(), kLinkFailureThreshold, clock_.now())) {
            ALPACA_LOG_ERROR("Celestron", "Position link faulted: " + *fault);
        } else {
            ALPACA_LOG_WARN("Celestron", "Position read failed (" +
                                             std::to_string(position_link_health_.consecutive_failures()) +
                                             " consecutive failures): " + e.what());
        }
        publish_link_fault_locked();
    }

    [[noreturn]] void throw_position_link_fault_locked() const {
        throw AlpacaException("Celestron mount communications compromised: " + position_link_health_.fault(),
                              AlpacaError::DriverException);
    }

    // Rate getters must not queue behind the coarse state lock's device exchanges.
    void throw_if_link_faulted() const {
        std::lock_guard<std::mutex> lock(link_fault_mutex_);
        if (!link_fault_text_.empty()) {
            throw AlpacaException("Celestron mount communications compromised: " + link_fault_text_,
                                  AlpacaError::DriverException);
        }
    }

    // What the control path alone decides about Slewing, or nothing when the mount's own flag decides.
    std::optional<bool> slewing_from_control_path_locked() const {
        if (!last_slew_error_.empty()) {
            throw AlpacaException(last_slew_error_);
        }
        // A park in flight reports Slewing until the park task flips AtPark
        // (same locked step) — never Slewing false with AtPark false.
        if (parking_) {
            return true;
        }
        // A moving MoveAxis supersedes a slew body without joining it: while that body winds down, its
        // slewing_cached_ (false) must not hide the axis that now moves (#2431).
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            return true;
        }
        // The async body owns its completion polling; a getter serves its
        // published state instead of competing for a second wire read.
        if (slew_.running() || abort_verify_.running()) {  // abort_verify_: Slewing holds until the stop verifies
            return slewing_cached_;
        }
        if (clock_.now() < slew_force_until_ || homing_) {
            return true;  // homing: the status poll checks for completion
        }
        return std::nullopt;
    }

    // The getter: serves the snapshot, never asks the mount.
    bool get_slewing_locked() const {
        if (const auto decided = slewing_from_control_path_locked()) {
            return *decided;
        }
        const auto reading = served_frame_locked();
        if (!reading.value.slewing_known) {
            // The connect-time query failed; no guess is served until a poll (or the control path) answers.
            throw AlpacaException("Celestron mount state is not available yet: the slewing flag has not been answered",
                                  AlpacaError::DriverException);
        }
        return reading.value.slewing;
    }

    // The control path (the slew-complete loops): asks the mount, with mutex_ free for the exchange.
    bool get_slewing_fresh(std::unique_lock<std::mutex>& lock) const {
        if (const auto decided = slewing_from_control_path_locked()) {
            return *decided;
        }
        return poll_hardware_slewing(lock);
    }

    bool poll_hardware_slewing(std::unique_lock<std::mutex>& lock) const {
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            return true;
        }
        if (clock_.now() < slew_force_until_) {
            return true;
        }
        if (homing_) {
            // The status poll completes a FindHome with mutex_ free; this caller asks no exchange.
            if (!last_slew_error_.empty()) {
                throw AlpacaException(last_slew_error_);
            }
            return true;  // still homing = still slewing
        }
        bool was_slewing = slewing_cached_;
        const bool hc_slewing = hc_available_;
        std::optional<Measurement> landed;
        bool hardware_slewing = false;
        // The read runs with mutex_ free: a newer motion command (AbortSlew, MoveAxis, Park, a new slew) may take the
        // mount meanwhile, and its state is then not this read's to change.
        const std::uint64_t generation = motion_generation_;
        try {
            const SamplePlan landed_plan = sample_plan_locked(true);
            std::tie(hardware_slewing, landed) = without_lock(lock, [&] {
                auto& protocol = CelestronProtocolWrapper::instance();
                bool slewing = false;
                if (hc_slewing) {
                    slewing = protocol.is_goto_in_progress();
                } else {
                    bool ra_done = protocol.is_slew_done(0);
                    bool dec_done = protocol.is_slew_done(1);
                    slewing = !ra_done || !dec_done;
                }
                // A slew that just ended is read for its position at once, in the same pass.
                std::optional<Measurement> measurement;
                if (was_slewing && !slewing) {
                    measurement = take_measurement(landed_plan);
                }
                run_slewing_read_hook();  // test seam: a newer motion command lands before the read is applied
                return std::make_tuple(slewing, measurement);
            });
            if (motion_generation_ != generation) {
                return slewing_cached_;  // superseded: the newer motion owns the published state
            }
            note_slewing_read_locked(hardware_slewing);
            slew_status_poll_failures_ = 0;
        } catch (const std::exception& ex) {
            if (motion_generation_ != generation) {
                return slewing_cached_;
            }
            const int failures = ++slew_status_poll_failures_;
            if (failures < kLinkFailureThreshold) {
                ALPACA_LOG_WARN("Celestron", "Slew status poll failed (" + std::to_string(failures) + "/" +
                                                 std::to_string(kLinkFailureThreshold) + "): " + ex.what());
                return slewing_cached_;
            }
            const std::string message = "Slew completion polling failed after " + std::to_string(failures) +
                                        " consecutive failures: " + ex.what();
            if (parking_) throw AlpacaException(message, AlpacaError::DriverException);
            if (slewing_cached_) fail_slew_poll(lock, message, generation);
            throw AlpacaException(last_slew_error_.empty() ? message : last_slew_error_, AlpacaError::DriverException);
        } catch (...) {
            if (motion_generation_ != generation) {
                return slewing_cached_;
            }
            const int failures = ++slew_status_poll_failures_;
            if (failures < kLinkFailureThreshold) {
                ALPACA_LOG_WARN("Celestron", "Slew status poll failed (" + std::to_string(failures) + "/" +
                                                 std::to_string(kLinkFailureThreshold) + "): unknown exception");
                return slewing_cached_;
            }
            const std::string message = "Slew completion polling failed after " + std::to_string(failures) +
                                        " consecutive failures: unknown exception";
            if (parking_) throw AlpacaException(message, AlpacaError::DriverException);
            if (slewing_cached_) fail_slew_poll(lock, message, generation);
            throw AlpacaException(last_slew_error_.empty() ? message : last_slew_error_, AlpacaError::DriverException);
        }
        if (was_slewing && !slewing_cached_) {
            if (landed) {
                publish_measurement_locked(*landed);
            }
        }
        return slewing_cached_;
    }

    // The FindHome completion exchanges, with no driver state touched: the status poll runs them with mutex_ free.
    struct HomeProbe {
        bool done = false;
        std::optional<std::string> error;  // the exchange failed: what it threw
    };

    static HomeProbe probe_homing_complete() {
        try {
            auto& protocol = CelestronProtocolWrapper::instance();
            const bool ra_done = protocol.is_level_done(0);
            const bool dec_done = protocol.is_level_done(1);
            return {ra_done && dec_done, std::nullopt};
        } catch (const std::exception& ex) {
            return {false, std::string(ex.what())};
        } catch (...) {
            return {false, std::string("unknown exception")};
        }
    }

    // Applies a probe under mutex_. Returns the failure message when this was the third failed check (the caller then
    // stops the mount and finishes the failure), else empty.
    std::string apply_home_probe_locked(const HomeProbe& probe, const std::optional<Measurement>& landed) const {
        if (!probe.error) {
            home_status_poll_failures_ = 0;
            if (probe.done) {
                // The position the mount stopped at, then the flags, in one locked step.
                if (landed) {
                    publish_measurement_locked(*landed);
                }
                homing_ = false;
                at_home_ = true;
                set_slewing_locked(false);
            }
            return {};
        }
        const int failures = ++home_status_poll_failures_;
        if (failures < kLinkFailureThreshold) {
            ALPACA_LOG_WARN("Celestron", "FindHome status poll failed (" + std::to_string(failures) + "/" +
                                             std::to_string(kLinkFailureThreshold) + "): " + *probe.error);
            return {};
        }
        return "FindHome completion polling failed after " + std::to_string(failures) +
               " consecutive failures: " + *probe.error;
    }

    // ITelescopeV4: an equatorial slew with Tracking false is InvalidOperation
    // (open-astro#1274). Read as the Tracking getter reads it, except that the control path asks the mount once
    // (with mutex_ free) when no poll has answered the tracking query yet.
    void check_tracking_for_slew(std::unique_lock<std::mutex>& lock, const char* who) const {
        if (tracking_mode_for_control(lock) == 0) {
            throw AlpacaException(std::string(who) + " requires Tracking to be true", AlpacaError::InvalidOperation);
        }
    }

    // The Tracking getter reads the snapshot only.
    bool get_tracking_locked() const { return tracking_mode_locked() != 0; }

    AlignmentMode alignment_mode_locked() const {
        switch (mount_model_id_) {
            case 5:   // CGE
            case 6:   // Advanced GT
            case 13:  // CGE Pro
            case 14:  // CGEM DX
            case 20:  // Advanced VX
            case 23:  // CGX
            case 24:  // CGX-L
                return AlignmentMode::GermanPolar;
            case 1:   // NexStar GPS
            case 3:   // NexStar i-Series
            case 4:   // NexStar i-Series SE
            case 7:   // SLT
            case 9:   // CPC
            case 10:  // NexStar GT
            case 11:  // NexStar 4/5 SE
            case 12:  // NexStar 6/8 SE
            case 15:  // LCM
            case 16:  // Sky Prodigy
            case 17:  // CPC Deluxe
            case 18:  // GT 16
            case 19:  // StarSeeker
            case 21:  // Cosmos
            case 22:  // NexStar Evolution
            case 25:  // Astro Fi
                // Nominally Alt-Az, but a fork can sit on a wedge; the handset
                // does not say, so the device config's alignmentMode can (#860).
                return alignment_setting_ == CelestronAlignmentSetting::Equatorial ? AlignmentMode::Polar
                                                                                   : AlignmentMode::AltAz;
            default:
                throw AlpacaException(
                    "Celestron cannot determine AlignmentMode for mount model ID " + std::to_string(mount_model_id_),
                    AlpacaError::DriverException);
        }
    }

    int tracking_mode_for_alignment_locked(AlignmentMode alignment) const {
        if (alignment == AlignmentMode::AltAz) {
            return 1;
        }
        const bool south = site_latitude_cached_ < 0.0;
        if (mount_model_id_ == 5 || mount_model_id_ == 6) {
            // CGE / Advanced GT HC firmware 3.01-3.04 uses 1=EQ north and
            // 2=EQ south; later firmware uses the standard 2/3 assignments.
            if (mount_firmware_version_.empty() || mount_firmware_version_ == "0.0") {
                throw AlpacaException("Celestron handset firmware is unavailable; cannot select EQ tracking mode",
                                      AlpacaError::DriverException);
            }
            const std::string_view firmware = mount_firmware_version_;
            const auto separator = firmware.find('.');
            if (separator == std::string_view::npos) {
                throw AlpacaException("Cannot parse Celestron handset firmware; cannot select EQ tracking mode",
                                      AlpacaError::DriverException);
            }
            int major = 0;
            int minor = 0;
            const auto major_text = firmware.substr(0, separator);
            const auto minor_text = firmware.substr(separator + 1);
            const auto major_result = std::from_chars(major_text.data(), major_text.data() + major_text.size(), major);
            const auto minor_result = std::from_chars(minor_text.data(), minor_text.data() + minor_text.size(), minor);
            if (major_result.ec != std::errc{} || major_result.ptr != major_text.data() + major_text.size() ||
                minor_result.ec != std::errc{} || minor_result.ptr != minor_text.data() + minor_text.size()) {
                throw AlpacaException("Cannot parse Celestron handset firmware; cannot select EQ tracking mode",
                                      AlpacaError::DriverException);
            }
            if (major == 3 && minor >= 1 && minor <= 4) {
                return south ? 2 : 1;
            }
        }
        return south ? 3 : 2;
    }

    // True when a control-path site read is due (connected, and past kSiteInfoRetryDelay since the last try); stamps
    // the try.
    bool site_info_attempt_due_locked() const {
        if (!connected_) {
            return false;
        }
        auto now = clock_.now();
        if (!site_info_valid_ && last_site_info_attempt_ != util::TaskClock::clock::time_point::min() &&
            (now - last_site_info_attempt_) < kSiteInfoRetryDelay) {
            return false;
        }
        last_site_info_attempt_ = now;
        return true;
    }

    // The site read for a caller with mutex_ free: the exchange runs unlocked, the result is published under it,
    // and a client's SiteLatitude/SiteLongitude write that landed meanwhile wins.
    void read_site_info_unlocked() {
        std::optional<LocationInfo> info;
        try {
            info = CelestronProtocolWrapper::instance().get_location();
        } catch (...) {  // NOLINT(bugprone-empty-catch): the caller reports the missing site
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (connected_ && info && !site_info_valid_) {
            site_latitude_cached_ = info->latitude_degrees;
            site_longitude_cached_ = info->longitude_degrees;
            site_info_valid_ = true;
        }
    }

    // The control path's site read (a flip decision needs the longitude): one attempt per kSiteInfoRetryDelay, with
    // mutex_ free for the exchange; a client's SiteLatitude/SiteLongitude write that landed meanwhile wins.
    void ensure_site_info_cached(std::unique_lock<std::mutex>& lock) const {
        if (!site_info_attempt_due_locked()) {
            return;
        }
        const auto info = without_lock(lock, [] {
            try {
                return std::optional<LocationInfo>(CelestronProtocolWrapper::instance().get_location());
            } catch (...) {
                return std::optional<LocationInfo>();
            }
        });
        if (info && !site_info_valid_) {
            site_latitude_cached_ = info->latitude_degrees;
            site_longitude_cached_ = info->longitude_degrees;
            site_info_valid_ = true;
        }
    }

    // The site the mount holds, for a setter that rewrites one half of it: the cache, else a read with mutex_ free.
    // Throws NotConnected first.
    LocationInfo current_location() const {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            if (site_info_valid_) {
                LocationInfo info;
                info.latitude_degrees = site_latitude_cached_;
                info.longitude_degrees = site_longitude_cached_;
                return info;
            }
        }
        return CelestronProtocolWrapper::instance().get_location();
    }

    // Centralized pier-safety gate used by both sync and async slew paths.
    // Called with mutex_ held; the alignment query runs with it free. Throws if the slew must be refused.
    void check_slew_safety(std::unique_lock<std::mutex>& lock, const char* context) const {
        bool aligned = false;
        std::string aligned_detail;
        try {
            aligned = without_lock(lock, [] { return CelestronProtocolWrapper::instance().is_aligned(); });
            aligned_detail = aligned ? "J=truthy" : "J=false";
        } catch (const std::exception& e) {
            aligned_detail = std::string("J-query-failed: ") + e.what();
        }
        {
            char buf[192];
            std::snprintf(buf, sizeof(buf),
                          "slew-safety check (%s): %s, sync_completed_this_session=%d",
                          context, aligned_detail.c_str(),
                          sync_completed_this_session_ ? 1 : 0);
            ALPACA_LOG_WARN("Celestron", std::string(buf));
        }

        if (!sync_completed_this_session_ && !aligned) {
            const char* msg =
                "REFUSED slew: mount is not aligned and no Sync has been performed "
                "in this driver session. Complete HC alignment (Last Alignment) or "
                "perform a SyncToCoordinates on a known target before slewing.";
            ALPACA_LOG_WARN("Celestron", std::string(msg));
            throw AlpacaException(msg, AlpacaError::InvalidOperation);
        }
    }

    // After a slew completes, re-apply sidereal tracking on axis 0. Observed
    // on CGX-L fw 7.18: axis 0 stays at rate=0 after goto completion and the
    // HC doesn't resume tracking automatically, so subsequent pulse-guide
    // tests run against a stopped RA motor and report spurious east drift.
    // The tracking write goes through the send gate, so a slew that lost the mount before the gate sends no `T`. The
    // cache follows a committed send: the mount was told, whoever owns the slot by now.
    void restore_tracking_after_slew(std::unique_lock<std::mutex>& lock, const std::function<bool()>& owns) {
        int mode = tracking_mode_for_control(lock);
        if (mode == 0) {
            return;
        }
        if (mode < 0) {
            mode = 2;  // EQ-North default
        }
        if (send_motion_locked(lock, owns, [mode] { CelestronProtocolWrapper::instance().set_tracking_mode(mode); })) {
            set_tracking_mode_cached_locked(mode);
        }
    }

    // `owns` is tested before the read and again before the measurement is committed: a measurement taken by a slew
    // that lost the mount meanwhile is dropped (decision 0006 rule 6).
    void learn_ra_offset(std::unique_lock<std::mutex>& lock, double target_ra, const std::function<bool()>& owns) {
        if (!owns()) {
            return;
        }
        if (slew_aborted_) {
            ALPACA_LOG_WARN("Celestron", "RA offset learning skipped (slew was aborted)");
            return;
        }
        if (skip_next_ra_learn_) {
            skip_next_ra_learn_ = false;
            ALPACA_LOG_WARN("Celestron", "RA offset learning skipped (first slew after SyncToCoordinates)");
            return;
        }
        const double measured_ra = measure_equatorial(lock).first;
        if (!owns()) {
            return;  // the read ran with mutex_ free; a claim that landed meanwhile owns the mount and the offset
        }

        double error = util::shortest_ra_delta_hours(target_ra, measured_ra);
        constexpr double kMaxResidualHours = 30.0 / 54000.0; // 30 arcsec
        if (std::abs(error) > kMaxResidualHours) {
            char buf[160];
            std::snprintf(buf, sizeof(buf),
                          "RA offset learning: outlier rejected residual=%.1f\" (limit ±30\")",
                          error * 54000.0);
            ALPACA_LOG_WARN("Celestron", std::string(buf));
            return;
        }
        constexpr double kAlpha = 0.5;
        constexpr double kMaxOffset = 0.002; // ±108 arcsec max
        ra_slew_offset_hours_ = std::clamp(
            ra_slew_offset_hours_ + kAlpha * error, -kMaxOffset, kMaxOffset);
        ra_offset_samples_++;
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "RA offset learning: residual=%.1f\" offset=%.1f\" samples=%d",
                      error * 54000.0, ra_slew_offset_hours_ * 54000.0,
                      ra_offset_samples_);
        ALPACA_LOG_WARN("Celestron", std::string(buf));
    }

    // Returns true when the handset may choose a different pier side and the landing must confirm its actual side.
    bool check_goto_pier_side(std::unique_lock<std::mutex>& lock, double ra, double dec, const char* member,
                              bool allow_handset_flip) {
        if (!hc_available_) return false;
        if (!site_info_valid_) {
            ensure_site_info_cached(lock);
            check_connected();
            // cppcheck-suppress identicalInnerCondition
            if (!site_info_valid_) return false;
        }
        const char hw_side = without_lock(lock, [] { return CelestronProtocolWrapper::instance().get_pier_side(); });
        check_connected();
        const int current = hw_side == 'W' ? 0 : (hw_side == 'E' ? 1 : -1);
        if (current < 0) return false;

        const double lst = util::local_sidereal_hours(sidereal_instant_locked(), site_longitude_cached_);
        const double hour_angle = util::shortest_ra_delta_hours(lst, ra);
        const int destination = util::pier_side_for_hour_angle(hour_angle);
        if (destination == current) return false;
        // The CGX handset handled both directions on the northern rig (#3231). CGX and CGX-L use the handset's
        // normal GoTo and limits. Park and other models retain the guard against a forced motor flip.
        const bool cgx_family = mount_model_id_ == 23 || mount_model_id_ == 24;
        if (!allow_handset_flip || !cgx_family || site_latitude_cached_ <= 0.0) {
            throw AlpacaException(
                std::string(member) + ": NexStar forced meridian flip through motor pass-through is not allowed",
                AlpacaError::InvalidOperation);
        }
        constexpr double kDegreesToRadians = std::numbers::pi / 180.0;
        const double latitude = site_latitude_cached_ * kDegreesToRadians;
        const double declination = dec * kDegreesToRadians;
        const double ha = hour_angle * util::kPointingHoursToDegrees * kDegreesToRadians;
        const double sin_altitude =
            std::sin(latitude) * std::sin(declination) + std::cos(latitude) * std::cos(declination) * std::cos(ha);
        if (sin_altitude < 0.0) {
            throw AlpacaException("NexStar handset GoTo refused: cross-pier target is below the horizon",
                                  AlpacaError::InvalidValue);
        }
        return true;
    }

    // The blocking slew's and the park's dispatch. The blocking slew's caller holds the initiator lock. The park
    // body runs on the slot thread without it; that is safe because every initiator that replaces motion claims the
    // slot first (claim_slew_slot_locked()), so a park body that was taken over finds `still_mine` false after each
    // exchange and writes nothing, and its goto passes the send gate only while it still owns the mount.
    // `still_mine` is tested under mutex_ in code order: after the J read, after the pier read, at the gate, and after
    // the goto. Returns false, writing nothing further, when it was false: the slew was taken over. The publish
    // block sits between the two reads, so the first test is what keeps a claim that landed during the J read from
    // having its Slewing and its stored error overwritten.
    // `published`, when given, is set once Slewing and the force window are published: a throw after that leaves them
    // for the caller to roll back (the blocking slew's fail_blocking_slew_locked(); the Park body's fail hook).
    bool do_slew_to_coordinates(std::unique_lock<std::mutex>& lock, double ra, double dec,
                                const util::OperationContext* body_ctx, const std::function<bool()>& still_mine,
                                bool* published = nullptr) {
        util::validate_ra_dec(ra, dec, "SlewToCoordinates");
        check_slew_safety(lock, "SlewToCoordinates");
        if (!still_mine()) {
            return false;
        }
        slew_aborted_ = false;

        double ra_biased = std::fmod(ra + ra_slew_offset_hours_, 24.0);
        if (ra_biased < 0.0) ra_biased += 24.0;

        const int bits = hc_available_ ? (use_precise_commands_ ? 24 : 16) : 24;
        const uint32_t ra_raw_target = encode_ra_raw(ra_biased, bits);
        const uint32_t dec_raw_target = encode_angle(dec, bits);

        {
            char buf[256];
            std::snprintf(buf, sizeof(buf),
                          "do_slew_to_coordinates request ra_h=%.6f dec_deg=%.6f "
                          "ra_biased=%.6f offset=%.1f\" "
                          "ra_raw=0x%06X dec_raw=0x%06X bits=%d path=%s hc=%d precise=%d",
                          ra, dec, ra_biased, ra_slew_offset_hours_ * 54000.0,
                          ra_raw_target, dec_raw_target, bits,
                          hc_available_ ? "HC" : "MC_PASSTHROUGH",
                          hc_available_ ? 1 : 0,
                          use_precise_commands_ ? 1 : 0);
            ALPACA_LOG_WARN("Celestron", std::string(buf));
        }

        drop_poll_in_flight_locked();
        set_slewing_locked(true);
        if (published != nullptr) *published = true;
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that retries a rejected goto (even via the blocking SlewToCoordinates)
        // must not be told the OLD goto failed.
        clear_motion_errors_locked();
        slew_force_until_ = clock_.now() + std::chrono::seconds(8);
        position_override_until_ = util::TaskClock::clock::time_point::min();

        if (body_ctx != nullptr) {
            check_goto_pier_side(lock, ra, dec, "Park", /*allow_handset_flip=*/false);
            if (!still_mine()) {
                return false;
            }
        }

        const bool hc = hc_available_;
        const bool precise = use_precise_commands_;
        run_slew_dispatch_hook(lock);  // test seam: an initiator lands between the flip decision and the GOTO
        const bool sent = send_motion_locked(lock, still_mine, [&] {
            auto& protocol = CelestronProtocolWrapper::instance();
            if (hc) {
                protocol.goto_ra_dec_raw(ra_raw_target, dec_raw_target, precise);
            } else {
                protocol.mc_goto_fast(0, ra_raw_target);
                protocol.mc_goto_fast(1, dec_raw_target);
            }
        });
        if (!sent) {
            return false;
        }
        if (body_ctx != nullptr) {
            run_slew_body_hook(lock, *body_ctx);  // test seam: the GOTO is out, mutex_ is free (Park body only)
        }
        if (!still_mine()) {
            return false;
        }
        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
        parked_ = false;
        at_home_ = false;
        homing_ = false;
        return true;
    }

    // #2409, the shared landing gate (util::LandingGate): after the mount reports a GOTO done, its position is read
    // every `wait` (util::kStopVerifyPollInterval, mutex_ released by `wait`, false to give up) until two reads show it
    // still; one that came to rest more than util::kLandingFarMissArcsec from the target on either axis did not land
    // (refused, stopped at a limit, never run). Returns the failure, empty when it landed, nullopt when `wait` gave up.
    // A mount still moving at `give_up_at` fails too. A failed read throws, as the caller's other completion reads do.
    std::optional<std::string> await_landing(std::unique_lock<std::mutex>& lock, double target_ra, double target_dec,
                                             util::TaskClock::clock::time_point give_up_at,
                                             const std::function<bool()>& wait) const {
        const util::MountPosition target{target_ra, target_dec};
        util::LandingGate gate(target, clock_.now());
        while (true) {
            const auto [ra, dec] = measure_equatorial(lock);
            const util::PositionReading reading{{ra, dec}, clock_.now()};
            switch (gate.feed(reading)) {
                case util::Landing::Landed:
                    return std::string();
                case util::Landing::FarMiss:
                    return "Slew ended " +
                           std::to_string(static_cast<long>(util::axis_miss_arcsec(reading.position, target))) +
                           " arcsec from the target (limit " +
                           std::to_string(static_cast<long>(util::kLandingFarMissArcsec)) +
                           " arcsec): the mount did not reach it";
                case util::Landing::Settling:
                    break;
            }
            if (clock_.now() >= give_up_at) {
                return std::string("Slew did not come to rest within 120s");
            }
            if (!wait()) {
                return std::nullopt;
            }
        }
    }

    // Poll for slew completion, RELEASING the driver mutex around every sleep
    // so a sync slew/park doesn't block all GETs and disconnect for up to
    // 120 s (Bisque's unlock/sleep/relock loop is the reference pattern).
    // `lock` must be held on entry; it is held again on return/throw. The
    // connection state is re-checked after each relock.
    // Returns false when a concurrent motion command bumped motion_generation_
    // past `owner_generation` while the lock was released (the slew was superseded).
    bool wait_for_slew_complete(std::unique_lock<std::mutex>& lock, uint64_t owner_generation, double target_ra,
                                double target_dec, bool verify_pier) const {
        const auto timeout = std::chrono::seconds(120);
        auto start = clock_.now();
        const auto start_grace = std::chrono::seconds(2);
        bool saw_slewing = false;
        auto sleep_unlocked = [&](std::chrono::milliseconds d) {
            lock.unlock();
            clock_.sleep_for(d);
            lock.lock();
            // The mount may have been disconnected while the lock was released.
            check_connected();
        };
        while (true) {
            if (motion_generation_ != owner_generation) {
                return false;
            }
            bool slewing = get_slewing_fresh(lock);
            // cppcheck-suppress identicalConditionAfterEarlyExit
            if (motion_generation_ != owner_generation) {
                return false;  // the read released mutex_: a concurrent motion command took the mount meanwhile
            }
            if (slewing) {
                saw_slewing = true;
            }
            if (!slewing) {
                if (!saw_slewing && (clock_.now() - start) < start_grace) {
                    sleep_unlocked(std::chrono::milliseconds(200));
                    continue;
                }
                break;
            }
            if (clock_.now() - start > timeout) {
                fail_blocking_slew_locked(lock, "Slew timed out after 120s", owner_generation);
                throw AlpacaException("Slew timed out");
            }
            sleep_unlocked(std::chrono::milliseconds(250));
        }
        std::optional<std::string> landing;
        try {
            landing = await_landing(lock, target_ra, target_dec, start + timeout, [&] {
                sleep_unlocked(std::chrono::duration_cast<std::chrono::milliseconds>(util::kStopVerifyPollInterval));
                return motion_generation_ == owner_generation;
            });
        } catch (const AlpacaException& ex) {
            if (ex.error_code() == AlpacaError::NotConnected) throw;
            landing = std::string("Slew completion handling failed: ") + ex.what();
        } catch (const std::exception& ex) {
            landing = std::string("Slew completion handling failed: ") + ex.what();
        }
        if (!landing || motion_generation_ != owner_generation) {
            return false;
        }
        if (!landing->empty()) {
            fail_blocking_slew_locked(lock, *landing, owner_generation);
            throw AlpacaException(*landing, AlpacaError::DriverException);
        }
        // The position is read first; Slewing then flips beside it in one locked step.
        const Measurement landed = measure_full(lock);
        if (motion_generation_ != owner_generation) {
            return false;
        }
        if (verify_pier && !has_landing_pier(landed)) {
            fail_blocking_slew_locked(lock, kPierLandingNotVerified, owner_generation);
            throw AlpacaException(kPierLandingNotVerified, AlpacaError::DriverException);
        }
        publish_measurement_locked(landed);
        set_slewing_locked(false);
        slew_force_until_ = util::TaskClock::clock::time_point::min();
        if (slew_settle_time_seconds_ > 0) {
            sleep_unlocked(std::chrono::seconds(slew_settle_time_seconds_));
        }
        return motion_generation_ == owner_generation;
    }

    int device_number_;
    ConnectionInfo connection_info_;
    // Set by the auto-detect factory; empty for an explicit port or host.
    // connection_resolved_ is true once a connect has run the resolver, so a
    // later connect retries that endpoint before scanning again (#659).
    util::ConnectionResolver<ConnectionInfo> connection_resolver_;
    bool connection_resolved_ = false;
    mutable std::mutex mutex_;
    bool client_disagreement_warned_ = false;  // open-astro#409, re-armed on connect
    std::atomic<bool> connected_{false};       // set last by a connect, first by a disconnect; lock-free for Connected

    double target_ra_hours_;
    double target_dec_degrees_;
    std::atomic<double> aperture_diameter_m_;
    std::atomic<double> focal_length_m_;
    mutable util::PolledLinkHealth position_link_health_;
    mutable std::mutex link_fault_mutex_;
    mutable std::string link_fault_text_;

    mutable double site_latitude_cached_;
    mutable double site_longitude_cached_;
    mutable bool site_info_valid_;
    mutable util::TaskClock::clock::time_point last_site_info_attempt_;
    std::optional<double> site_elevation_m_;  // nullopt until set or configured
    mutable int timezone_offset_minutes_;
    mutable bool timezone_offset_valid_;
    mutable bool dst_observed_;
    // The client's UTCDate (or the mount/host seed) and the task-clock time since (decision 0014); guarded by mutex_.
    mutable util::UtcOffset utc_offset_;
    mutable bool mount_clock_unreadable_ = false;  // the connect-time clock read failed; guarded by mutex_
    // open-astro#346 (the shape #304 fixed on the Sky-Watcher driver): ASCOM
    // treats the two target properties as independent, so each must throw
    // ValueNotSet until that property itself has been written. One shared flag
    // let a write to either unlock both, and a client reading the one it did
    // not set got a default 0 instead of an error. The paths that legitimately
    // define both coordinates at once -- the slew and sync coordinate forms,
    // the position-override and arrival reads, and the connect/disconnect
    // resets -- still set or clear both.
    mutable bool target_ra_set_ = false;
    mutable bool target_dec_set_ = false;
    mutable bool parked_;
    mutable bool at_home_;
    mutable bool homing_ = false;
    mutable bool slewing_cached_ = false;
    // open-astro#575: an async slew that fails AFTER slew_to_coordinates_async()
    // returned used to be logged and forgotten, leaving Slewing read FALSE --
    // indistinguishable from a landed goto. Set (under mutex_) by the slew
    // task's catch block on a REAL failure (never on the task's own
    // supersession or cancellation -- a newer initiator or AbortSlew took
    // the mount), cleared by the next motion initiator, a successful AbortSlew, and connect/disconnect.
    // A failed AbortSlew replaces it with the failed-stop reason. Consulted by
    // get_slewing() before the cached bool.
    mutable std::string last_slew_error_;
    mutable std::string last_home_error_;  // FindHome's completion error, not every motion error.
    mutable int slew_status_poll_failures_ = 0;
    mutable int home_status_poll_failures_ = 0;
    mutable util::TaskClock::clock::time_point slew_force_until_;
    mutable util::TaskClock::clock::time_point position_override_until_;
    mutable bool manual_axis_slewing_[2] = {false, false};
    // #2409: when each axis's MoveAxis reaches kMaxMoveAxisDuration, on the task clock. Under mutex_.
    mutable util::TaskClock::clock::time_point move_axis_deadline_[2] = {util::TaskClock::clock::time_point::max(),
                                                                         util::TaskClock::clock::time_point::max()};
    // #2409: whether the cap stop's failure was logged for this overdue MoveAxis (logged once, not every poll tick).
    // Under mutex_.
    mutable bool move_axis_stop_failure_logged_[2] = {false, false};
    // #2409: a relink found driver motion under way when the link was lost; the next connect_session() that opens the
    // port sends the stops before anything else. Kept across a failed open and a Disconnect, since the mount may still
    // be moving then too, and re-armed when the stop fails, so a handshake step that then fails keeps it for the
    // next Connect; only a Connect that completes clears it. Under transition_mutex_.
    bool relink_stop_due_ = false;
    // #3293: this connect's relink stop was acknowledged and is still to be verified. Under transition_mutex_.
    bool relink_stop_verify_ = false;
    std::string mount_firmware_version_;
    // Web-UI firmware copy, guarded by its own narrow mutex (not mutex_) so the
    // get_device_firmware() poll never blocks on the coarse connect lock.
    mutable std::mutex firmware_mutex_;
    std::string firmware_cache_;
    bool hc_available_ = true;
    int mount_model_id_;
    std::string mount_model_name_;
    bool use_precise_commands_;
    int slew_settle_time_seconds_ = 0;

    std::optional<double> pending_site_latitude_;
    std::optional<double> pending_site_longitude_;
    std::optional<double> pending_site_elevation_;
    bool sync_time_on_connect_;
    const CelestronAlignmentSetting alignment_setting_;  // fork geometry from the device config (#860)
    GuideRate guide_rate_{};
    mutable std::array<bool, 2> pulse_guide_active_{false, false};
    mutable std::array<util::TaskClock::clock::time_point, 2> pulse_guide_end_time_{
        util::TaskClock::clock::time_point::min(), util::TaskClock::clock::time_point::min()};
    // open-astro#326: atomic, not a plain bool. set_connected() writes this
    // during the AUX-bus probe while get_can_pulse_guide(),
    // get_can_set_guide_rates(), get_guide_rate()/set_guide_rate() and
    // pulse_guide() all read it WITHOUT taking mutex_ -- a genuine data race
    // that ThreadSanitizer reports, found when the [stress] migration made the
    // Celestron operate callback reach pulse_guide() for the first time (until
    // then the callback aborted at the first throw and never got past
    // get_tracking()).
    //
    // Atomic rather than moving the reads under mutex_ deliberately: these are
    // capability getters a polling client calls, so they stay lock-free -- the
    // issue #130 shape (alpaca-http-conformance.instructions.md states the rule
    // for get_connected()).
    std::atomic<bool> has_autoguider_port_{false};

    mutable double pg_hold_ra_hours_ = 0.0;
    mutable bool pg_hold_ra_valid_ = false;
    mutable util::TaskClock::clock::time_point pg_hold_ra_until_;
    mutable double pg_hold_dec_degrees_ = 0.0;
    mutable bool pg_hold_dec_valid_ = false;
    mutable util::TaskClock::clock::time_point pg_hold_dec_until_;

    mutable double pg_ra_baseline_hours_ = 0.0;
    mutable double pg_ra_expected_delta_hours_ = 0.0;
    mutable bool pg_ra_correction_valid_ = false;
    mutable util::TaskClock::clock::time_point pg_ra_correction_until_;
    mutable double pg_dec_baseline_degrees_ = 0.0;
    mutable double pg_dec_expected_delta_degrees_ = 0.0;
    mutable bool pg_dec_correction_valid_ = false;
    mutable util::TaskClock::clock::time_point pg_dec_correction_until_;
    mutable bool sync_completed_this_session_ = false;
    bool has_ra_switch_ = false;
    bool has_dec_switch_ = false;
    bool has_gps_ = false;
    bool has_focuser_ = false;
    std::vector<CelestronProtocolWrapper::BusDevice> detected_devices_;
    bool park_position_set_ = false;
    mutable bool parking_ = false;  // park task in flight (Slewing true, AtPark false)
    bool park_stopped_tracking_ = false;  // the current Park sent its tracking stop (#3109)
    double park_ra_hours_ = 0.0;
    double park_dec_degrees_ = 0.0;
    double ra_slew_offset_hours_ = 0.0;
    int ra_offset_model_id_ = -1;
    int ra_offset_samples_ = 0;
    bool slew_aborted_ = false;
    // Bumped under mutex_ by every motion initiator; a sync slew waiting with the lock
    // released compares it to learn it was superseded (Sky-Watcher shape, #832).
    uint64_t motion_generation_ = 0;
    // The send gate (send_motion_locked()): how many motion command groups are on the wire, and the wait for one to
    // end. Both guarded by mutex_.
    mutable unsigned motion_sends_in_flight_ = 0;
    mutable std::condition_variable send_cv_;
    mutable std::optional<PendingStop> pending_stop_;  // a failure stop that found an initiator busy; mutex_
    bool skip_next_ra_learn_ = false;

    // Serializes motion handoffs: sync/async slews, park, FindHome, PulseGuide,
    // MoveAxis, AbortSlew, Unpark, and disconnect. Never taken under mutex_; a
    // blocking slew releases it before waiting for motion completion.
    mutable std::mutex initiator_mutex_;
    // Serialises the connect, the disconnect and the setters that write the mount (tracking, guide rate, site, UTC)
    // end to end: wire write, then publish. No getter takes it. Lock order (decision 0016): transition_mutex_,
    // initiator_mutex_, the wrapper's per-link lock, mutex_ (leaf), then the AsyncOperation slot and StateSnapshot
    // mutexes. Never taken under mutex_ or by a slew or pulse body.
    std::mutex transition_mutex_;
    // Declared last, initialised last; must outlive the driver (decision 0005).
    util::TaskClock& clock_;
    // Declared after clock_ (the slots take it) and last, so they are destroyed
    // (and join) before any member their bodies touch. The slew slot carries
    // slew, Park and the completion tails; each axis has its own pulse slot and
    // generation, so a pulse on one axis never supersedes the other's.
    util::OperationGeneration slew_generation_;
    util::AsyncOperation slew_{"Celestron slew", slew_generation_, clock_};
    util::OperationGeneration pulse_generation_[2];
    util::AsyncOperation pulse_ops_[2] = {{"Celestron pulse guide (RA)", pulse_generation_[0], clock_},
                                          {"Celestron pulse guide (Dec)", pulse_generation_[1], clock_}};
    // Decision 0010: the polled frame, read by the getters and DeviceState, and the poll body that fills it. The
    // snapshot is declared before the slot, so the slot (whose body publishes into it) is destroyed first.
    mutable util::StateSnapshot<PolledFrame> snapshot_{clock_, kSnapshotMaxAge};
    util::OperationGeneration poll_generation_;
    util::AsyncOperation status_poll_{"Celestron status poll", poll_generation_, clock_};
    // Decision 0009 rule 2b: set under mutex_ by the poll body, cleared by a connect. Rule 2a (a pulled cable) is the
    // wrapper's link_alive(); link_lost() reads both.
    std::atomic<bool> link_lost_{false};
    std::atomic<bool> status_poll_paused_for_testing_{false};
    std::mutex status_poll_tick_mutex_;  // held across one poll-body tick
    mutable std::mutex status_poll_hook_mutex_;
    std::function<void()> status_poll_after_sample_hook_;
    std::function<void()> slewing_read_hook_;   // guarded by status_poll_hook_mutex_
    std::function<void()> failure_stop_hook_;   // guarded by status_poll_hook_mutex_
    std::function<void()> slew_dispatch_hook_;  // guarded by status_poll_hook_mutex_
    SlewBodyHook slew_body_hook_;               // guarded by status_poll_hook_mutex_
    std::function<void(ClockResyncStep)> clock_resync_hook_;  // guarded by status_poll_hook_mutex_
    // open-astro#2419, the host clock re-sync. Bumped under mutex_ by each client UTCDate write inside its own
    // exchange; a re-sync that sees it change since its decision does not write. Atomic so the hook reads it without
    // a lock.
    std::atomic<std::uint64_t> utc_write_generation_{0};
    // Each client UTCDate write and re-sync write takes the next stamp in its own exchange; the last one published
    // (both under mutex_). Only a later stamp publishes, so UTCDate follows the wire order.
    std::uint64_t time_write_sequence_ = 0;
    std::uint64_t published_time_sequence_ = 0;
    // The first pulse-guide write on its way to the wire (mutex_): pulse_guide_active_ is set only after it.
    unsigned pulse_sends_in_flight_ = 0;
    // Held across the whole set_connected() and by on_host_clock_changed() (try_lock only) across its check and
    // start(), so a re-sync starts only in a settled connected session and none starts behind a disconnect's join.
    // Lock order: transition_mutex_, this, initiator_mutex_. No body takes it.
    std::mutex clock_resync_gate_mutex_;
    std::atomic<bool> clock_resync_pending_{false};  // a change seen while set_connected() held the gate
    // Declared last, so it is destroyed (and joins) first: its body touches the members above.
    util::OperationGeneration clock_resync_generation_;
    util::AsyncOperation clock_resync_{"Celestron clock re-sync", clock_resync_generation_, clock_};
    // #2409: AbortSlew's verified stop (verify_abort_stop()). Its own slot, so its start() never reaps a slew body's
    // thread; any claim of the slew slot cancels it. Declared last, so it is destroyed (and joins) first.
    util::OperationGeneration abort_verify_generation_;
    util::AsyncOperation abort_verify_{"Celestron AbortSlew stop check", abort_verify_generation_, clock_};
};

std::unique_ptr<TelescopeDriver> create_celestron_telescope(
    int device_number,
    const ConnectionInfo& connection_info) {
    return create_celestron_telescope_with_site(device_number, connection_info,
                                                std::nullopt, std::nullopt,
                                                std::nullopt, std::nullopt);
}

std::unique_ptr<TelescopeDriver> create_celestron_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, CelestronAlignmentSetting alignment, util::TaskClock& clock) {
    return std::make_unique<CelestronTelescopeDriver>(device_number, connection_info, site_latitude_deg,
                                                      site_longitude_deg, site_elevation_m, sync_time_on_connect,
                                                      alignment, util::ConnectionResolver<ConnectionInfo>{}, clock);
}

void set_slew_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_slew_spawn_for_testing(std::move(spawn));
    }
}

void set_status_poll_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_status_poll_spawn_for_testing(std::move(spawn));
    }
}

void set_pulse_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_pulse_spawn_for_testing(std::move(spawn));
    }
}

void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_status_poll_paused_for_testing(paused);
    }
}

bool poll_status_now_for_testing(TelescopeDriver& driver) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        return celestron->poll_status_now_for_testing();
    }
    return false;
}

void set_status_poll_after_sample_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_status_poll_after_sample_hook_for_testing(std::move(hook));
    }
}

void set_slewing_read_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_slewing_read_hook_for_testing(std::move(hook));
    }
}

void set_failure_stop_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_failure_stop_hook_for_testing(std::move(hook));
    }
}

void set_slew_body_hook_for_testing(TelescopeDriver& driver, SlewBodyHook hook) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_slew_body_hook_for_testing(std::move(hook));
    }
}

void set_clock_resync_hook_for_testing(TelescopeDriver& driver, std::function<void(ClockResyncStep)> hook) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_clock_resync_hook_for_testing(std::move(hook));
    }
}

void set_slew_dispatch_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook) {
    if (auto* celestron = dynamic_cast<CelestronTelescopeDriver*>(&driver)) {
        celestron->set_slew_dispatch_hook_for_testing(std::move(hook));
    }
}

std::unique_ptr<TelescopeDriver> create_celestron_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
    std::optional<double> site_elevation_m, std::optional<bool> sync_time_on_connect,
    CelestronAlignmentSetting alignment, util::TaskClock& clock) {
    if (!connection_resolver) {
        throw AlpacaException("Celestron telescope: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<CelestronTelescopeDriver>(device_number, ConnectionInfo{}, site_latitude_deg,
                                                      site_longitude_deg, site_elevation_m, sync_time_on_connect,
                                                      alignment, std::move(connection_resolver), clock);
}

ConnectionInfo resolve_celestron_serial_auto(int mount_index) {
    auto ports = enumerate_celestron_ports();
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("Celestron NexStar mount"));
    }
    if (mount_index < 0 || mount_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("Mount index " + std::to_string(mount_index) +
                              " out of range (found " + std::to_string(ports.size()) + " mount(s))");
    }

    const auto& port = ports[static_cast<std::size_t>(mount_index)];
    ALPACA_LOG_INFO("Celestron", "Auto-detected mount on " + port.port_path +
                    " (HC fw " + port.firmware_version + ")");

    ConnectionInfo conn;
    conn.type = ConnectionType::Serial;
    conn.port_path = port.port_path;
    return conn;
}

std::unique_ptr<TelescopeDriver> create_celestron_telescope_auto(
    int device_number, int mount_index, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, CelestronAlignmentSetting alignment, util::TaskClock& clock) {
    // The serial scan runs at connect time (#659), not here.
    return create_celestron_telescope_deferred(
        device_number, [mount_index] { return resolve_celestron_serial_auto(mount_index); }, site_latitude_deg,
        site_longitude_deg, site_elevation_m, sync_time_on_connect, alignment, clock);
}

} // namespace alpacacore::vendor::celestron
