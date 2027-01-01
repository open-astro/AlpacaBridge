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
#include <alpacacore/util/command_unanswered.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/gps_status.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/host_clock_write_gate.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_owner.h>
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/util/move_axis_cap.h>
#include <alpacacore/util/park_slew.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/raw_command_policy.h>
#include <alpacacore/util/slew_settle.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/telescope_command_gate.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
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
// #4186: the default park position of an equatorial mount, in degrees of Dec. It stops short of the pole because a
// SynScan handset drove the Dec axis away from the pole on a GoTo to it (#4173). No NexStar hardware was checked.
constexpr double kDefaultParkDecDegrees = 89.5;
// Decision 0010, Celestron adoption. util::PolledState polls the mount every kStatusPollPeriod (start to start; ticks
// missed behind a slow link are skipped, never made up): the slewing flag and the equatorial pair on every tick, the
// slower-moving fields (alt/az, pier side, tracking mode) on every kSlowPollEvery-th. A full frame is up to five
// handset round trips, so the cadence stays slow enough to leave the line to the control path. Alt/az, pier side and
// tracking mode move only with a motion the driver commands (and the control path writes a full frame through when
// that motion ends) or with a keypad press. The module holds the fault latch (kLinkFailureThreshold failed ticks) and
// the link-loss rule of decision 0009 (util::kLinkStalenessBound of fault, or of a frame no tick refreshed).
// kSnapshotMaxAge is the FRESHNESS bound: a frame older than it reads `stale` and is still served. It is not the
// bound at which a getter refuses: that is the link-loss policy of decision 0009 (util::kLinkStalenessBound).
constexpr auto kStatusPollPeriod = std::chrono::milliseconds(1000);
constexpr int kSlowPollEvery = 4;
constexpr auto kSnapshotMaxAge = std::chrono::milliseconds(3000);
static_assert(kSnapshotMaxAge >= 2 * kStatusPollPeriod, "two poll periods, or a healthy link reads stale");
static_assert(kSnapshotMaxAge < util::kLinkStalenessBound, "freshness must undercut the link-loss bound");

// One polled frame of operational state (decision 0010). Small and copyable: the module copies it under its mutex.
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
// The poll's own retry of an unread site. A failed read fails the tick without a sample (one exchange timeout at
// most), and a full tick comes every 4 s, so a 2 s retry would skip the sample of every full tick on a link whose
// location never reads; 30 s leaves one tick in about eight.
constexpr auto kSitePollRetryDelay = std::chrono::seconds(30);
constexpr double kMaxMoveAxisRateDegPerSec = 4.0;
// The landing gate's 120 s deadline (await_landing()): its stop is verified, as the slew wait's 120 s stop is (#2699).
constexpr std::string_view kSlewNoRestText = "Slew did not come to rest within 120s";
constexpr double kDefaultGuideRateDegPerSec = 7.5 / 3600.0;
constexpr double kSiderealDegPerSec = 15.0411 / 3600.0;
constexpr auto kPulseGuideCompletionDelay = std::chrono::milliseconds(1000);
constexpr int kMaxPulseGuideMs = 25500;
// NexStar's limits for the telescope command gate (#2258); the motion commands run no latched-fault check.
constexpr util::TelescopeCommandLimits kCommandLimits = [] {
    util::TelescopeCommandLimits limits;
    limits.clock_range = util::MountClockRange::Local2000To2099;
    limits.pulse_guide_max_ms = kMaxPulseGuideMs;
    limits.pulse_guide_order = util::ParkedFaultOrder::NoFaultCheck;
    limits.move_axis_axes = 2;
    limits.move_axis_max_rate = kMaxMoveAxisRateDegPerSec;
    limits.move_axis_stop_epsilon = 1e-6;
    limits.move_axis_order = util::ParkedFaultOrder::NoFaultCheck;
    limits.slew_order = util::ParkedFaultOrder::NoFaultCheck;
    limits.sync_order = util::ParkedFaultOrder::NoFaultCheck;
    limits.texts.pulse_direction = "PulseGuide direction must be 0-3 and duration 0-25500 ms";
    limits.texts.pulse_duration = limits.texts.pulse_direction;
    limits.texts.move_axis_axis = "MoveAxis axis must be 0 or 1";
    return limits;
}();
// #2263: a PulseGuide while a slew, Park or FindHome runs (util::MotionOwner's refusal text). It says why the refusal
// can outlast the motion: Slewing stays true while a stop failed or is pending, because the mount may still be moving.
constexpr const char* kPulseRefusedText =
    "PulseGuide is not allowed while a slew, park or home is running; a failed stop keeps Slewing true, and with it "
    "this refusal, until the mount is stopped";
// #3904: what a silent hand controller's replies to the MoveAxis stop may add to a Disconnect.
constexpr auto kDisconnectStopBudget = std::chrono::milliseconds(1000);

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

// Every caller passes a raw value of @p bits bits (a parsed reply or MC_GET_POSITION), so it is below 24 h.
double decode_ra_hours(uint32_t raw, int bits) {
    const double denom = bits == 24 ? 16777216.0 : 65536.0;
    return (static_cast<double>(raw) / denom) * 24.0;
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
        seams_.slew_spawn.bind(slew_);
        seams_.status_poll_spawn.bind(polled_);
        seams_.clock_resync_spawn.bind(clock_resync_);
        seams_.stop_verify_spawn.bind(abort_verify_);
        seams_.pulse_spawn.bind_sink([this](const util::TestSpawn::Spawn& spawn) {
            for (auto& slot : pulse_ops_) slot.set_spawn_for_testing(spawn);
        });
        seams_.move_axis_cap_spawn.bind(move_axis_cap_);
    }

    ~CelestronTelescopeDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        stop_status_poller();
        // No clock notification may start a new body between the last join and withdrawing Connected.
        // The slot bodies may take mutex_ while exiting, so join them with the state lock free.
        std::lock_guard<std::mutex> resync_gate(clock_resync_gate_mutex_);
        cancel_async_tasks();
        if (connected_) stop_jogs_before_close();
        if (connected_.exchange(false)) {
            wrapper_.disconnect();  // noexcept
        }
    }

    int get_device_number() const override {
        return device_number_;
    }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);  // the connect publishes the model name under it, at its end
        if (!mount_model_name_.empty()) {
            return util::branded_name("Celestron", mount_model_name_);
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
            std::string lost = wrapper_.link_fault();
            if (!lost.empty()) return lost;
        }
        return polled_.fault();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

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
        seams_.clock_resync(ClockResyncStep::Gated);
        std::unique_lock<std::mutex> ilock(initiator_mutex_, std::defer_lock);
        // Decision 0009 point 4: a lost link is relinked only by the client's Connected=true, which tears the dead
        // session down (slew bodies included) and connects afresh.
        const bool over_lost_link = connected_.load() && link_lost();
        const bool relink = connected && over_lost_link;
        if (over_lost_link) {
            // #2409 (#2396 AB-9): a motion this driver started may still run on the mount; the reconnect stops it
            // before anything else (connect_session()). Recorded before the teardown clears the motion state, on a
            // Connect or a Disconnect over the lost link (#3738). A Disconnect over a live link records only a MoveAxis
            // stop the mount did not answer (stop_jogs_before_close(), #3904): a GOTO the client left running goes on.
            std::lock_guard<std::mutex> lock(mutex_);
            // #4068: the check of that stop also starts the tracking that an earlier stop still owes.
            relink_stop_.note_link_lost(driver_motion_active_locked() || tracking_restore_due_);
        }
        if (!connected || relink) {
            ilock.lock();
            // Cancel + join the status poll and the background slew/pulse task
            // threads BEFORE closing: the task threads take mutex_ and send on the
            // wrapper, so leaving them running across the protocol
            // disconnect would race it.
            stop_status_poller();
            cancel_async_tasks();
        }
        auto& protocol = wrapper_;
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
        if (!connected) stop_jogs_before_close();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            motion_owner_.cancel(util::MotionOwner::kBothAxes);
        }
        if (!connected) {
            // State first, then the close: it waits for an exchange in flight, so none sees a closed link, and
            // no getter waits for it.
            clear_session_state();
            protocol.disconnect();
            return;
        }
        (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
        try {
            connect_session(protocol);
            // connect_session() starts the poll (polled_.start()): #2409, a refused start fails the Connect, since
            // with no poll nothing runs the MoveAxis cap or latches a lost link.
        } catch (...) {
            // Keep the opening error. The driver and its transport are both down before the caller sees it.
            clear_session_state();
            protocol.disconnect();
            throw;
        }
    }

    // "gps_status": whether the mount's GPS module holds a link, with the module's own latitude and longitude
    // (issue #1277). Listed only when the bus probe found the GPS module (has_gps_) at connect.
    static constexpr std::string_view kGpsStatusAction = "gps_status";

    std::vector<std::string> get_supported_actions() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        // Every action is listed while connected; gps_status only with the GPS module found.
        if (!connected_ || link_lost()) return {};
        std::vector<std::string> actions;
        if (has_gps_) actions.emplace_back(kGpsStatusAction);
        actions.emplace_back(util::kFindHomeSensorSearchAction);
        actions.emplace_back(util::kMotionSafetyAction);
        return actions;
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
        if (util::is_motion_safety_action(action_name)) {
            // #2819: SideOfPier is the hand controller's `p` pointing state, not encoders the driver reads, and the
            // driver neither reads nor verifies the hand controller's limits (the forced flip bypasses them, #2767).
            if (!get_connected()) {
                throw AlpacaException("Not connected to Celestron mount", AlpacaError::NotConnected);
            }
            return util::format_motion_safety(!allow_raw_motion_commands(), util::PierSideSource::HaModel, false);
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
        const auto reading = wrapper_.get_gps_reading();
        if (!reading.linked) return util::format_gps_status(false, std::nullopt, std::nullopt);
        return util::format_gps_status(true, reading.latitude_degrees, reading.longitude_degrees);
    }

    bool can_action(std::string_view action_name) const override {
        if (util::is_findhome_sensor_search_action(action_name) || util::is_motion_safety_action(action_name)) {
            return get_connected();
        }
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_ && !link_lost() && has_gps_ && util::is_gps_status_action(action_name);
    }

    // The raw pass-through commands send only a read on the NexStar allow-list, or any string while the device's
    // "Allow raw motion commands" setting is on (#2818); the policy check comes after the connection check and
    // before any I/O, whatever `raw` says.
    std::string command_blind(std::string_view command, bool raw) override {
        (void)raw;
        check_connected();
        const std::string wire = util::checked_raw_command(util::RawCommandProtocol::NexStar, util::kCommandBlindMember,
                                                           command, allow_raw_motion_commands());
        if (util::allowed_raw_read(util::RawCommandProtocol::NexStar, wire)) {
            // A read has a reply. Sent blind, a reply later than the drain would answer the next exchange (#2858),
            // so it goes out as an exchange and the reply is dropped.
            (void)wrapper_.send_command(wire);
        } else {
            wrapper_.send_command_blind(wire);
        }
        return "";
    }

    // CommandBool reads its reply whatever `raw` says (#2858).
    bool command_bool(std::string_view command, bool raw) override {
        (void)raw;
        check_connected();
        const std::string wire = util::checked_raw_command(util::RawCommandProtocol::NexStar, util::kCommandBoolMember,
                                                           command, allow_raw_motion_commands());
        return wrapper_.send_command(wire) == "1";
    }

    std::string command_string(std::string_view command, bool raw) override {
        (void)raw;
        check_connected();
        const std::string wire = util::checked_raw_command(
            util::RawCommandProtocol::NexStar, util::kCommandStringMember, command, allow_raw_motion_commands());
        return wrapper_.send_command(wire);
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

    // The optics and SlewSettleTime are the client's values, not the mount's: lock-free, no fault refusal, but
    // NotConnected while disconnected or lost like every other member (ASCOM contract precedence). The optics setters
    // are not ASCOM members: the catalog and updatedevice (#2057) inject the configured values with them, connected
    // or not.
    double get_aperture_diameter() const override {
        check_connected();
        return aperture_diameter_m_;
    }

    void set_aperture_diameter(double meters) override {
        if (meters < 0.0) {
            throw AlpacaException("Aperture diameter must be non-negative", AlpacaError::InvalidValue);
        }
        aperture_diameter_m_ = meters;
    }

    double get_aperture_area() const override {
        check_connected();
        // Derived from the atomic diameter so a live updatedevice cannot leave a stale area (#2057).
        const double d = aperture_diameter_m_;
        return d > 0.0 ? std::numbers::pi * (d / 2.0) * (d / 2.0) : 0.0;
    }

    bool get_at_home() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        // Once the link answers, AtHome raises only a FindHome failure. Slewing also reports GOTO and Park failures.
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
        if (!last_pulse_error_.empty()) throw AlpacaException(last_pulse_error_, AlpacaError::DriverException);
        return pulse_active_locked();
    }

    bool pulse_active_locked() const {
        const auto now = clock_.now();
        return pulse_hold_[0].active(now) || pulse_hold_[1].active(now);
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
        const auto now = clock_.now();
        double dec_value;
        if (!link_faulted() && pg_hold_[1].active(now)) {
            dec_value = pg_hold_dec_degrees_;
        } else {
            dec_value = served_equatorial_locked().second;
        }
        if (!link_faulted() && pg_correction_[1].active(now)) {
            dec_value = pg_dec_baseline_degrees_ + pg_dec_expected_delta_degrees_;
            pg_correction_[1].clear();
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
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        if (tracking) {
            // ITelescopeV4: tracking on is refused while parked; tracking off stays allowed.
            check_not_fully_parked_locked("Tracking");
            const AlignmentMode alignment = alignment_mode_locked();
            if (alignment != AlignmentMode::AltAz) {
                const bool have_site = ensure_site_info_cached(lock);
                check_connected();  // fetching an uncached site released mutex_
                if (!have_site) {
                    throw AlpacaException("Set SiteLatitude before enabling equatorial tracking",
                                          AlpacaError::InvalidOperation);
                }
            }
            mode = tracking_mode_for_alignment_locked(alignment);
            at_home_ = false;  // #3921: before the write, which may reach the mount even when its answer is lost
        }
        // #3109: the write goes through the send gate, which tests `owns` under mutex_ in the same step that
        // commits the write. A Park that already sent its tracking stop (or published AtPark) refuses a nonzero mode,
        // so none lands after Park's T 0; a write that goes out first is overridden by that T 0.
        // #3921: Tracking off takes the gate too, and the cache follows before mutex_ is next free, so a slew's
        // tracking restore either went out before this write or finds the mode changed and sends nothing.
        const auto owns = [this, tracking] {
            return connected_ && (!tracking || (!parked_ && !(parking_ && park_stopped_tracking_)));
        };
        if (!send_motion_locked(lock, owns, [this, mode] { wrapper_.set_tracking_mode(mode); })) {
            check_connected();
            throw AlpacaException("Tracking is not allowed while parked", AlpacaError::InvalidWhileParked);
        }
        if (connected_) {
            set_tracking_mode_cached_locked(mode);
            park_stopped_mode_ = 0;  // the client's request is newer than the mode a Park ended
            aborted_park_mode_ = 0;
        }
    }

    double get_focal_length() const override {
        check_connected();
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
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::RightAscension, rate.ra);
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::Declination, rate.dec);
        std::lock_guard<std::mutex> transition(transition_mutex_);
        check_connected();
        if (!has_autoguider_port_) {
            throw AlpacaException("Guide rates not supported", AlpacaError::PropertyNotImplemented);
        }
        // #2257: a negative rate is refused, not sent. Disconnected or with no port, the answer stays as above.
        if (rate.ra < 0.0 || rate.dec < 0.0) {
            throw AlpacaException("GuideRate must not be negative", AlpacaError::InvalidValue);
        }
        double ra_percent = (rate.ra / kSiderealDegPerSec) * 100.0;
        double dec_percent = (rate.dec / kSiderealDegPerSec) * 100.0;
        auto& protocol = wrapper_;
        protocol.set_autoguide_rate(0, ra_percent);
        protocol.set_autoguide_rate(1, dec_percent);
        std::lock_guard<std::mutex> lock(mutex_);
        guide_rate_ = rate;
    }
    // #2379: the base setters read GuideRate first, which answers NotConnected before the finite check.
    void set_guide_rate_right_ascension(double value) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::RightAscension, value);
        TelescopeDriver::set_guide_rate_right_ascension(value);
    }
    void set_guide_rate_declination(double value) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::Declination, value);
        TelescopeDriver::set_guide_rate_declination(value);
    }

    double get_right_ascension() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        const auto now = clock_.now();
        double ra_value;
        if (!link_faulted() && pg_hold_[0].active(now)) {
            ra_value = pg_hold_ra_hours_;
        } else {
            ra_value = served_equatorial_locked().first;
        }
        if (!link_faulted() && pg_correction_[0].active(now)) {
            ra_value = std::fmod(pg_ra_baseline_hours_ + pg_ra_expected_delta_hours_, 24.0);
            if (ra_value < 0.0) ra_value += 24.0;
            pg_correction_[0].clear();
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
        util::check_destination_side_of_pier_arguments(ra, dec);
        std::lock_guard<std::mutex> lock(mutex_);
        util::check_destination_side_of_pier_state(kCommandLimits, GateChecks{*this, "DestinationSideOfPier"});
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
        check_connected();
        return slew_settle_time_seconds_.load();
    }

    void set_slew_settle_time(int seconds) override {
        util::check_slew_settle_time(seconds);
        check_connected();  // an ASCOM member: InvalidValue first, then NotConnected
        slew_settle_time_seconds_.store(seconds);
    }

    double get_sidereal_time() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        const auto now = sidereal_instant_locked();
        if (!site_info_valid_) {  // never longitude 0, nor the last session's (#3909)
            throw AlpacaException("SiderealTime needs the site, which the mount has not reported and nobody has set",
                                  AlpacaError::InvalidOperation);
        }
        return util::local_sidereal_hours(now, site_longitude_cached_);
    }

    double get_site_elevation() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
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
        check_connected();
        throw_if_link_faulted();
        if (!site_info_valid_) {
            throw AlpacaException("SiteLatitude not available — location not set on mount",
                                  AlpacaError::InvalidOperation);
        }
        return site_latitude_cached_;
    }

    void set_site_latitude(double latitude) override {
        util::validate_latitude(latitude);
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        refuse_while_moving("SiteLatitude");
        seams_.clock_resync(ClockResyncStep::ClientWriting);
        LocationInfo info = current_location();
        info.latitude_degrees = latitude;
        wrapper_.set_location(info);
        std::lock_guard<std::mutex> lock(mutex_);
        site_latitude_cached_ = latitude;
        site_longitude_cached_ = info.longitude_degrees;
        site_info_valid_ = true;
    }

    double get_site_longitude() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        if (!site_info_valid_) {
            throw AlpacaException("SiteLongitude not available — location not set on mount",
                                  AlpacaError::InvalidOperation);
        }
        return site_longitude_cached_;
    }

    void set_site_longitude(double longitude) override {
        util::validate_longitude(longitude);
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        refuse_while_moving("SiteLongitude");
        seams_.clock_resync(ClockResyncStep::ClientWriting);
        LocationInfo info = current_location();
        info.longitude_degrees = longitude;
        wrapper_.set_location(info);
        std::lock_guard<std::mutex> lock(mutex_);
        site_latitude_cached_ = info.latitude_degrees;
        site_longitude_cached_ = longitude;
        site_info_valid_ = true;
    }

    bool get_slewing() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        // The link fault first (decision 0009 rule 1). A stored failure is kept and raised once the link answers
        // (#4146).
        throw_if_link_faulted();
        // open-astro#575: surface a stored async-slew failure as an error
        // instead of a silent false, until AbortSlew or a new slew initiator
        // clears it (see last_slew_error_).
        if (!last_slew_error_.empty()) {
            throw AlpacaException(last_slew_error_);
        }
        return get_slewing_locked();
    }

    double get_target_declination() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();  // as GetTracking (decision 0009 rule 1)
        if (!target_dec_set_) {
            throw AlpacaException::asked_too_early("Target declination has not been set");
        }
        return target_dec_degrees_;
    }

    void set_target_declination(double dec) override {
        util::check_target_declination_arguments(dec);
        std::lock_guard<std::mutex> lock(mutex_);
        target_dec_degrees_ = dec;
        target_dec_set_ = true;
    }

    double get_target_right_ascension() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();  // as GetTracking (decision 0009 rule 1)
        if (!target_ra_set_) {
            throw AlpacaException::asked_too_early("Target right ascension has not been set");
        }
        return target_ra_hours_;
    }

    void set_target_right_ascension(double ra) override {
        util::check_target_right_ascension_arguments(ra);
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
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected();
        throw_if_link_faulted();
        // Connect seeds the offset or leaves it unset before publishing Connected under this mutex.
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
    std::optional<MountClock> read_mount_clock() {
        try {
            TimeInfo info = wrapper_.get_time();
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

    // Connect reads the clock once. An unanswered read leaves UTCDate unavailable until a client or host writes it.
    void publish_mount_clock_locked(const std::optional<MountClock>& mount_clock) const {
        if (!mount_clock) return;
        timezone_offset_minutes_ = mount_clock->timezone_offset_minutes;
        timezone_offset_valid_ = true;
        dst_observed_ = mount_clock->dst;
        utc_offset_.set(mount_clock->utc, clock_.now());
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
        util::check_utc_date_arguments(kCommandLimits, utc);
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> initiator(initiator_mutex_);
        check_connected();
        refuse_while_moving("UTCDate");
        const TimeWrite write = prepare_time_write(utc);
        seams_.clock_resync(ClockResyncStep::ClientWriting);
        // The generation bump and the stamp go in the write's own exchange (#2419): a host clock re-sync decided
        // before this reaches the wire leaves the mount clock to it, and whichever time write is later on the wire
        // is the one UTCDate publishes, whatever order the two publish in.
        std::uint64_t sequence = 0;
        wrapper_.set_time_if([&]() -> std::optional<TimeInfo> {
            std::lock_guard<std::mutex> lock(mutex_);
            ++utc_write_generation_;
            sequence = ++time_write_sequence_;
            return write.info;
        });
        seams_.clock_resync(ClockResyncStep::ClientWritten);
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
            const std::string why = util::HostClockWriteGate::describe(event);
            host_clock_gate_.owe(event);
            do {
                std::unique_lock<std::mutex> gate(clock_resync_gate_mutex_, std::try_to_lock);
                if (!gate.owns_lock()) {
                    seams_.clock_resync(ClockResyncStep::HookBusy);
                    return;  // the holder looks at the flag after it lets go
                }
                // One body covers this change and any left pending before it.
                if (host_clock_gate_.take_owed()) start_clock_resync_gate_locked(why);
            } while (host_clock_gate_.owed());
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
                seams_.clock_resync(ClockResyncStep::Finished);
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
        if (!host_clock_gate_.take_owed()) return;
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
                seams_.clock_resync(ClockResyncStep::ExitChecked);
            } while (host_clock_gate_.owed());
        } catch (...) {  // NOLINT(bugprone-empty-catch): a destructor's body (only the test hook can throw)
        }
    }

    // Under mutex_: a motion the driver commanded is under way or on its way to the wire (a GOTO, Park, FindHome,
    // MoveAxis, pulse guide, stop, or a blocking SlewToCoordinates until it returns), or the last
    // poll saw the hand controller slewing.
    bool driver_motion_active_locked() const {
        if (parking_ || homing_ || manual_axis_slewing_[0] || manual_axis_slewing_[1] || slewing_cached_ ||
            blocking_slew_.has_value() || motion_sends_in_flight_ > 0 || slew_.running() || pulse_ops_[0].running() ||
            pulse_ops_[1].running()) {
            return true;
        }
        const auto now = clock_.now();
        if (slew_hold_.active(now) || pulse_hold_[0].active(now) || pulse_hold_[1].active(now)) return true;
        const auto held = polled_.read();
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
        seams_.clock_resync(ClockResyncStep::Decided);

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
            if (!known_moving) seams_.clock_resync(ClockResyncStep::Exchange);
            try {
                if (!known_moving)
                    wrapper_.set_time_if_alignment_checked(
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
        seams_.clock_resync(ClockResyncStep::Written);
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

public:
    void find_home() override {
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        check_not_parked_locked("FindHome");
        claim_slew_locked();  // supersedes a slew, park or pulse body in flight; none is joined

        // MC_LEVEL_START (0x0B) — moves each axis to its hardware home switch.
        // Asynchronous: returns immediately, client polls Slewing/AtHome. The initiator lock held here keeps any
        // other initiator out while mutex_ is free for the exchange.
        try {
            send_over_jogs_locked(
                lock, /*home=*/true, [] { return true; },
                [this] {
                    auto& protocol = wrapper_;
                    protocol.level_start(0);
                    protocol.level_start(1);
                });
        } catch (const std::exception& ex) {
            fail_home(lock, std::string("FindHome dispatch failed: ") + ex.what());
            throw AlpacaException(last_slew_error_);
        }

        homing_ = true;
        at_home_ = false;
        home_started_at_ = clock_.now();  // #2823: the home-search bound runs from the command
        set_slewing_locked(true);
        // homing_ reports Slewing from here on (starting_ did while MC_LEVEL_START was on the wire), so the hold of a
        // GOTO this call took over ends here: a home that lands inside that hold reads false at once (decision 0022
        // rule 2). Not at the claim: the hold covers the wait for the send gate and the stops.
        slew_hold_.clear();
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
        double park_ra = 0.0;
        double park_dec = 0.0;
        bool park_altaz = false;  // the target is Az 0, Alt 0, which the sky moves away from (#4114)
        // A slew, park or pulse body in flight is superseded by the claim below, not joined (decision 0006 rule 3).
        bool displaced = false;
        bool prev_slewing = false;
        bool prev_homing = false;
        bool prev_at_home = false;
        util::MotionClaim superseded;
        util::MotionClaim park_claim;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            // Claiming the slot would cancel the current Park. A repeated request leaves it alone.
            if (parked_ || parking_) {
                return;  // ASCOM: Park on a parked (or parking) mount is harmless.
            }
            if (park_position_set_) {
                park_ra = park_ra_hours_;
                park_dec = park_dec_degrees_;
            } else {
                std::tie(park_ra, park_dec, park_altaz) = default_park_target(lock);
            }
            util::validate_ra_dec(park_ra, park_dec, "Park");
            // Run the slew-safety gate synchronously so an unaligned mount
            // still throws from Park (as the blocking implementation did)
            // rather than silently never reaching AtPark.
            check_slew_safety(lock, "Park");
            check_goto_pier_side(lock, park_ra, park_dec, "Park", /*allow_handset_flip=*/false);
            // Every check that can refuse Park has run: claim the slot, then snapshot what the block below
            // overwrites (for a refused start) and publish.
            superseded = live_slew_claim_locked();
            prev_homing = homing_;  // the claim ends it
            displaced = claim_slew_locked();
            park_claim = slew_claim_;
            // Snapshot what the block below overwrites, for a refused start.
            prev_slewing = slewing_cached_;
            prev_at_home = at_home_;
            // Publish the slewing state before the task starts so a poller
            // never sees Slewing false between Park returning and dispatch.
            set_slewing_locked(true);
            slew_hold_.arm(clock_.now(), std::chrono::seconds(8));
            at_home_ = false;
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that calls Park after a failed GOTO must not be told the OLD
            // goto failed while it's parking.
            clear_motion_errors_locked();
            parking_ = true;
            park_stopped_tracking_ = false;
            park_stopped_mode_ = 0;
        }

        // Every hook runs with mutex_ held and releases it around its own exchange; whatever takes the park over
        // (AbortSlew, Unpark, a disconnect) cancels or takes the park's claim, and `superseded` reads that after each
        // hook. A hook that wrote after an exchange tests `still_mine` first.
        const auto still_mine = [this, park_claim](const util::OperationContext& ctx) {
            return body_owns_locked(ctx) && !lost_locked(park_claim);
        };
        start_slew_body(
            [this, park_ra, park_dec, park_altaz, park_claim, still_mine](util::OperationContext& ctx) mutable {
                std::unique_lock<std::mutex> lock(mutex_);
                util::ParkSlewHooks hooks;
                hooks.still_parking = [this] { return connected_ && parking_; };
                hooks.superseded = [this, park_claim] { return lost_locked(park_claim); };
                const auto abandon = [this, park_claim] {
                    if (!lost_locked(park_claim)) {
                        parking_ = false;
                    }
                };
                const auto dispatch = [&] {
                    // Park has returned since its own check, so the alignment is asked again. A park taken over during
                    // that read writes nothing: the dispatch publishes Slewing and clears the stored errors.
                    check_slew_safety(lock, "Park");
                    if (!still_mine(ctx)) {
                        return;
                    }
                    do_slew_to_coordinates(lock, park_ra, park_dec, &ctx, [&] { return still_mine(ctx); });
                };
                hooks.poll_slewing = [&] { return poll_hardware_slewing(lock, park_claim); };
                const auto stop_tracking = [&] {
                    const auto owns = [&] {
                        if (!still_mine(ctx)) return false;
                        // Kept before the stop goes out: an AbortSlew can come before the reply (#4068). The second
                        // stop, after the settle time, finds tracking off and keeps the mode of the first (#4114).
                        const auto held = polled_.read();
                        if (held && held->value.tracking_mode > 0) park_stopped_mode_ = held->value.tracking_mode;
                        return true;
                    };
                    if (send_motion_locked(lock, owns, [this] { wrapper_.set_tracking_mode(0); })) {
                        set_tracking_mode_cached_locked(0);  // the mount was told, whoever owns the slot now
                        park_stopped_tracking_ = true;       // #3109: set_tracking(true) refuses from here on
                    }
                    run_slew_body_hook(lock, ctx, SlewBodyStep::ParkTrackingStopped);
                };
                hooks.fail = [&](const std::string& message) { fail_park(lock, message, ctx); };
                const auto fail_at_deadline = [&](const std::string& message) {
                    fail_park(lock, message, ctx, /*verify_stop=*/true);
                };
                // #4114: the mount reached the RA and Dec of the GOTO, so the time of the slew is the reason of the
                // miss. The repeat GOTO goes to the RA of Az 0, Alt 0 at the arrival and is short.
                bool reached_goto = false;
                const auto verify_at_target = [&]() -> std::string {
                    const auto [ra_hours, dec_degrees] = measure_equatorial(lock);
                    if (!still_mine(ctx)) {
                        return {};  // taken over while the mount was read: complete() returns for the same reason
                    }
                    const auto miss_from_target = [&, ra = ra_hours, dec = dec_degrees] {
                        return util::angular_separation_arcsec(ra * kHoursToDegrees, dec, park_ra * kHoursToDegrees,
                                                               park_dec);
                    };
                    if (park_altaz) {
                        reached_goto = miss_from_target() <= util::kLandingFarMissArcsec;
                        std::tie(park_ra, park_dec) = altaz_park_target_locked();
                    }
                    const double miss_arcsec = miss_from_target();
                    if (miss_arcsec <= util::kLandingFarMissArcsec) {
                        return {};
                    }
                    return "Park ended " + std::to_string(static_cast<long>(miss_arcsec)) +
                           " arcsec from the park position (limit " +
                           std::to_string(static_cast<long>(util::kLandingFarMissArcsec)) +
                           " arcsec): the mount did not reach it";
                };
                // These hooks live through the synchronous park flow. A reference fits std::function in place.
                hooks.abandon = std::ref(abandon);
                hooks.dispatch = std::ref(dispatch);
                hooks.stop_tracking = std::ref(stop_tracking);
                hooks.fail_at_deadline = std::ref(fail_at_deadline);
                hooks.verify_at_target = std::ref(verify_at_target);
                hooks.stop_tracking_on_arrival = park_altaz;
                hooks.repeat_on_miss = park_altaz;
                hooks.repeat_allowed = [&reached_goto] { return reached_goto; };
                const auto publish_landing = [&] {
                    const Measurement landed = measure_full(lock);
                    if (!still_mine(ctx)) return false;
                    publish_measurement_locked(landed);
                    return true;
                };
                // Position and both completion flags are published under one lock.
                hooks.complete = [this, &publish_landing] {
                    if (!publish_landing()) return;
                    goto_axes_ = 0;
                    end_tracking_restore_locked();  // a parked mount does not track
                    set_slewing_locked(false);
                    slew_hold_.clear();
                    parked_ = true;
                    parking_ = false;
                };
                util::run_park_slew(ctx, lock, clock_, slew_settle_time_seconds_.load(), hooks);
            },
            displaced,
            [&] {
                parking_ = false;
                set_slewing_locked(prev_slewing);
                homing_ = prev_homing;
                at_home_ = prev_at_home;
                slew_hold_.clear();
                keep_pending_stop_locked(superseded);  // the park goto never went out
            });
    }

    // The stop exchanges: cancel the GOTO, then both axes to rate 0. Each stop is tried on its own so one failure
    // does not skip the others. Returns the first failure's message, or an empty string when every stop was
    // answered (#742). The wrapper's per-link lock serialises them, so the caller has mutex_ free (decision 0016). An
    // answered stop does not end goto_axes_: only a read of the mount says that it obeyed. The stop of a home search is
    // therefore owed from here until a check verifies it (#4029): a Disconnect or a newer command can keep the sender
    // from starting that check. The outcome of this stop replaces that of a stop that is owed already. Call it in the
    // send gate (or a Connect), so no newer motion went out before this lock.
    std::string stop_park_slew_wire() const {
        std::string stop_error = util::stop_goto_and_axes(wrapper_);
        const std::lock_guard<std::mutex> state(mutex_);
        if (stop_error.empty()) unstopped_axes_ = 0;
        if (home_search_left_locked() || relink_stop_.stop_owed()) owe_stop_locked(stop_error);
        return stop_error;
    }

    // relink_stop_, for a stop that went out unless `stop_error` says why it did not (#4029).
    void owe_stop_locked(const std::string& stop_error) const {
        relink_stop_.owe(stop_error.empty() ? std::optional(clock_.now()) : std::nullopt);
    }

    // #4014: a home search may still drive an axis, and only a stop check tells whether it ended.
    bool home_search_left_locked() const { return goto_axes_ != 0 && goto_is_home_; }

    // #4068: no later stop starts tracking again, and none gives back the mode of an older Park.
    void end_tracking_restore_locked() const {
        tracking_restore_due_ = false;
        aborted_park_mode_ = 0;
    }

    void clear_motion_errors_locked() {
        last_slew_error_.clear();
        last_home_error_.clear();
        slew_status_poll_failures_ = 0;
        home_status_poll_failures_ = 0;
    }

    // The stops, through the send gate with mutex_ released; `lock` is held again on return. `owns` says the caller
    // still holds the mount: when it does not, nothing is sent and the result is empty.
    template <typename Owns>
    std::string stop_park_slew(std::unique_lock<std::mutex>& lock, Owns&& owns, std::string stop_error = {}) const {
        send_motion_locked(lock, owns, [&] { stop_error = stop_park_slew_wire(); });
        return stop_error;
    }

    // The stops of a failure found by the status poll or the slew-complete wait, which no initiator owns: they go out
    // only while no newer initiator has taken the mount, so a client that saw the failure and sent a new motion
    // never has it cut short by a stale stop. try_lock, never a blocking lock: set_connected joins the poll while it
    // holds initiator_mutex_. A changed generation means a newer motion owns the mount and the stale stop is
    // dropped (Superseded). A busy lock means an initiator is dispatching but may not have taken the mount (a sync,
    // a refused pulse guide, a motion command that fails validation claim nothing): the stop stays pending (Busy) and
    // the poll retries it. `claim` is the motion claim the failure was found under.
    enum class StopOutcome : std::uint8_t { Sent, Busy, Superseded };
    struct FailureStop {
        StopOutcome outcome = StopOutcome::Superseded;
        std::string error;  // Sent only
    };
    struct PendingStop {
        util::MotionClaim claim;
        std::string message;
        bool home = false;
    };

    FailureStop stop_park_slew_unless_superseded(const util::MotionClaim& claim) const {
        seams_.failure_stop(FailureStopStep::BeforeSend);
        std::unique_lock<std::mutex> ilock(initiator_mutex_, std::try_to_lock);
        if (!ilock.owns_lock()) {
            bool first_deferral = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                first_deferral = !pending_stop_ || !same_claim(pending_stop_->claim, claim);
            }
            if (first_deferral) {  // the poll retries every tick; one line per deferred stop
                ALPACA_LOG_WARN("Celestron",
                                "failure stop deferred: an initiator holds the mount; retried by the poll");
            }
            return {StopOutcome::Busy, {}};
        }
        std::unique_lock<std::mutex> lock(mutex_);
        std::string stop_error;
        const bool sent =
            send_motion_locked(lock, [&] { return !lost_locked(claim); }, [&] { stop_error = stop_park_slew_wire(); });
        if (!sent) {
            ALPACA_LOG_WARN("Celestron", "failure stop skipped: a new motion command owns the mount");
            return {StopOutcome::Superseded, {}};
        }
        return {StopOutcome::Sent, stop_error};
    }

    // Sends the failure stops with mutex_ free and publishes the outcome: Sent finishes the failure, Busy keeps the
    // stop pending for the next poll tick, Superseded drops it. Busy never writes over a stop handed on to a claim
    // that still holds the mount: a retry that read the stop before an initiator handed it on leaves it handed on.
    // A stop that failed is sent again by the stop check, as a failed AbortSlew's is (start_stop_check()).
    void send_failure_stop(const util::MotionClaim& claim, const std::string& message, bool home) {
        const FailureStop stop = stop_park_slew_unless_superseded(claim);
        seams_.failure_stop(FailureStopStep::BeforePublish);
        std::unique_lock<std::mutex> lock(mutex_);
        if (!connected_) return;
        if (stop.outcome == StopOutcome::Busy) {
            if (!pending_stop_ || same_claim(pending_stop_->claim, claim) || lost_locked(pending_stop_->claim)) {
                pending_stop_ = PendingStop{claim, message, home};
            }
            return;
        }
        if (pending_stop_ && same_claim(pending_stop_->claim, claim)) {
            pending_stop_.reset();
        }
        if (stop.outcome == StopOutcome::Sent) {
            if (home) {
                finish_home_failure_locked(claim, message, stop.error);
            } else if (!lost_locked(claim)) {
                // The stop released the initiator lock. A newer command owns its Slewing flag and failure.
                finish_slew_poll_failure_locked(message, stop.error);
            }
            if (!lost_locked(claim)) start_stop_check(lock, home ? "FindHome" : "SlewToCoordinates", stop.error);
        }
    }

    // Poll tick: retries a stop that found an initiator busy. Disconnect clears it with the session; a newer motion
    // drops it in send_failure_stop, once no initiator is busy, so an initiator that fails before it sends anything can
    // hand it back first (keep_pending_stop_locked).
    void retry_pending_stop() {
        PendingStop pending;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!pending_stop_) {
                return;
            }
            pending = *pending_stop_;
        }
        send_failure_stop(pending.claim, pending.message, pending.home);
    }

    // ── The MoveAxis cap (#2409, #2651, #3304) ───────────────────────────────────────────────────────────────────
    // util::MoveAxisCap owns the per-axis slots, the start guard and the deadline run. The driver supplies one start's
    // body, which carries the MoveAxis's claim: the body owns the move only while the axis still jogs under that claim
    // (a renewal replaces it; a confirmed stop ends the jog, that of a slew, Park or FindHome included), and its stop
    // goes through the send gate (send_motion_locked()), so a command that landed first is never followed by it. The
    // stop takes no initiator_mutex_: set_connected() joins the bodies while it holds that lock.
    // Starts the cap body of `ticket`. Call with mutex_ released; the MoveAxis still holds initiator_mutex_.
    void start_move_axis_cap(const util::MoveAxisCap::Ticket& ticket, const util::MotionClaim& claim) {
        const int axis = ticket.axis;
        util::MoveAxisCap::Body body;
        body.hooks = [this, axis, claim](util::OperationContext& ctx) { return move_axis_cap_hooks(axis, claim, ctx); };
        body.outcome = std::bind_front(&CelestronTelescopeDriver::keep_move_axis_cap_outcome, this, axis, claim);
        body.emergency_stop = [this, axis, claim] { return stop_refused_cap(axis, claim); };
        move_axis_cap_.start(ticket, body);
    }

    // The stop of a move whose cap the slot refused (fail closed): the axis's rate 0 through the send gate, only while
    // the MoveAxis still owns the axis, so it never follows a newer command on the wire. The caller's initiator_mutex_
    // keeps every newer command out meanwhile; the claim checks the gate as well. A stop that throws leaves Slewing
    // true and throws.
    bool stop_refused_cap(int axis, const util::MotionClaim& claim) {
        std::unique_lock<std::mutex> lock(mutex_);
        const std::uint8_t axes = cap_stop_axes_locked(axis);
        const bool sent = send_motion_locked(
            lock, [this, &claim] { return connected_ && !lost_locked(claim); }, [&] { send_cap_stop(axis, axes); });
        if (sent) {
            owe_second_limit_stop_locked(axis);          // first: gcc -O3 warns after the book's range check (0 to 2)
            move_axis_leases().note_axis_stopped(axis);  // #2856: a renewal, whose MoveAxis the book still holds
            manual_axis_slewing_[axis] = false;
            motion_owner_.cancel(axes);
            start_stop_check(lock, "MoveAxis", {});
        }
        return sent;
    }

    // #3306: the axes a cap stop of `axis` stops: both while a GOTO or FindHome that the jog took one axis from still
    // drives the other, as a MoveAxis stop then does, else its own. #4068: both too for the last of two jogs that took
    // over a GOTO, which the hand controller may still run, unless that would cut a pulse on the other axis: the check
    // that follows stops what still moves after the pulse. #3921: and while the other axis may still run from a stop
    // that the mount never answered, also under a pulse, which does not end that motion. Under mutex_.
    std::uint8_t cap_stop_axes_locked(int axis) const {
        return may_run_unstopped_locked(1 - axis) || (tracking_restore_due_ && !jogs_or_pulses_locked(1 - axis))
                   ? util::MotionOwner::kBothAxes
                   : util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis);
    }

    // #3921: `axis` may run on from a stop that the mount never answered (unstopped_axes_). Under mutex_.
    bool may_run_unstopped_locked(int axis) const {
        return (unstopped_axes_ & util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis)) != 0;
    }

    bool jogs_or_pulses_locked(int axis) const {
        return manual_axis_slewing_[axis] || pulse_hold_[static_cast<std::size_t>(axis)].active(clock_.now());
    }

    // With mutex_ free, inside the send gate. A both-axes stop is the GOTO cancel and both rates 0, as AbortSlew's.
    void send_cap_stop(int axis, std::uint8_t axes) {
        if (axes == util::MotionOwner::kBothAxes) {
            const std::string error = stop_park_slew_wire();
            if (!error.empty()) throw AlpacaException(error, AlpacaError::DriverException);
            return;
        }
        wrapper_.move_axis_variable_rate(axis, 0.0);
    }

    // True while the cap body of `axis` still owns its move: connected, not cancelled or superseded, no newer MoveAxis
    // on the axis and the axis still jogs. Caller holds mutex_.
    // #3905, #4014: a stop, slew, Park or FindHome takes the axis before its stop goes out, so that does not end the
    // cap. A stop the mount answered clears the jog flag and cancels the body, and one that failed does neither.
    bool move_axis_cap_owns_locked(int axis, const util::MotionClaim& claim, const util::OperationContext& ctx) const {
        return connected_ && ctx.stop_reason() == util::StopReason::None && same_claim(move_axis_claim_[axis], claim) &&
               manual_axis_slewing_[axis];
    }

    // The hooks of one axis's verified stop. Each runs with no driver lock held between exchanges (decision 0016).
    // The stop is the axis's rate 0 through the send gate, which checks ownership in the step that takes the gate. The
    // verification reads that axis alone: the hand controller's GOTO flag is the whole mount's and reads false during a
    // jog (and is not read at all while the other axis jogs or pulses), and the position is the axis's own coordinate
    // (azimuth and altitude on an alt-az mount, RA and Dec otherwise) with the other field pinned. While a GOTO or
    // FindHome still drives the other axis, the stop is for both, and so is the verification (#4014).
    util::StopVerifyHooks move_axis_cap_hooks(int axis, const util::MotionClaim& claim,
                                              const util::OperationContext& ctx) {
        const auto send_stop = [this, axis, claim, &ctx] {
            std::unique_lock<std::mutex> lock(mutex_);
            const auto owns = [&] { return move_axis_cap_owns_locked(axis, claim, ctx); };
            if (!owns()) return;
            const std::uint8_t axes = cap_stop_axes_locked(axis);
            send_motion_locked(lock, owns, [&] { send_cap_stop(axis, axes); });
        };
        const auto read_status = [this, axis]() -> std::optional<util::MotionStatusReading> {
            bool hc = false;
            bool both = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_) return std::nullopt;
                if (jogs_or_pulses_locked(1 - axis)) {
                    return util::MotionStatusReading{false, clock_.now()};  // the other axis's motion is not this one's
                }
                hc = hc_available_;
                both = goto_axes_ != 0;
            }
            auto& protocol = wrapper_;
            // As AbortSlew's verification reads it: the hand controller's GOTO flag, else the slew-done of each axis
            // that the stop is for.
            const bool moving = hc ? protocol.is_goto_in_progress()
                                   : !protocol.is_slew_done(axis) || (both && !protocol.is_slew_done(1 - axis));
            return util::MotionStatusReading{moving, clock_.now()};
        };
        const auto read_position = [this, axis]() -> std::optional<util::PositionReading> {
            bool hc = false;
            bool precise = false;
            bool alt_az = false;
            bool both = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_) return std::nullopt;
                hc = hc_available_;
                precise = use_precise_commands_;
                both = goto_axes_ != 0;
                try {
                    alt_az = alignment_mode_locked() == AlignmentMode::AltAz;
                } catch (const AlpacaException&) {  // NOLINT(bugprone-empty-catch): an unknown model reads RA/Dec
                }
            }
            auto& protocol = wrapper_;
            const int bits = precise ? 24 : 16;
            // The axis's coordinate: axis 0 reports it as hours (the field axis_movement_arcsec scales back by 15).
            double first = 0.0;
            double second = 0.0;
            if (!hc) {
                first = decode_ra_hours(protocol.get_mc_position(0), 24);
                second = decode_angle(protocol.get_mc_position(1), 24);
            } else if (alt_az) {
                // TODO: near the zenith the azimuth of a tracking alt-az mount moves faster than StillnessCheck's
                // tolerance, so an axis-0 cap stop can read as not verified; the check needs a tracking-rate allowance.
                const auto raw = protocol.get_alt_az_raw(precise);
                first = util::wrap_degrees(decode_angle(raw.first, bits)) / 15.0;
                second = decode_angle(raw.second, bits);
            } else {
                const auto raw = protocol.get_ra_dec_raw(precise);
                first = decode_ra_hours(raw.first, bits);
                second = decode_angle(raw.second, bits);
            }
            const util::MountPosition position{axis == 0 || both ? first : 0.0, axis == 1 || both ? second : 0.0};
            return util::PositionReading{position, clock_.now()};
        };
        return {send_stop, read_status, read_position};
    }

    // What the cap kept, only while the body still owns its move: the stop verified, so the axis stands still and
    // Slewing raises the text (a client can cause it: INFO, decision 0007 rule 9); or the stop did not verify, so the
    // flag stays and Slewing raises the failure while the axis may still move (WARN).
    // Lease book (#2856): note_axis_stopped() stays here, under mutex_ beside the flag write.
    void keep_move_axis_cap_outcome(int axis, const util::MotionClaim& claim, const util::OperationContext& ctx,
                                    util::MoveAxisCap::Outcome outcome, const std::string& text) {
        seams_.failure_stop(FailureStopStep::AxisCapPublish);
        std::unique_lock<std::mutex> lock(mutex_);
        if (!move_axis_cap_owns_locked(axis, claim, ctx)) {
            return;  // a newer command, a stop, AbortSlew or a disconnect owns the axis
        }
        // #4014: a slew, Park or FindHome that waits to stop this jog owns both axes and the error text. One that was
        // refused, stopped or superseded since reports nothing, so the cap does.
        const bool replaced = motion_owner_.slew_owns_axes();
        if (!replaced) {
            last_home_error_.clear();
            last_slew_error_ = util::MoveAxisCap::report(outcome, last_slew_error_, text);
        }
        if (outcome == util::MoveAxisCap::Outcome::StopFailed) {
            ALPACA_LOG_WARN("Celestron", text);
            return;
        }
        move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jog
        if (!replaced) motion_owner_.cancel(cap_stop_axes_locked(axis));
        if (goto_axes_ != 0) relink_stop_.stop_sent();
        goto_axes_ = 0;  // the stop was for its axes too, and they were read as still
        end_jog_locked(axis);
        // #3921: the cancel above also ended the check of an AbortSlew whose stops failed, which held Slewing.
        if (!replaced && slewing_cached_ && !manual_axis_slewing_[1 - axis]) set_slewing_locked(false);
        ALPACA_LOG_INFO("Celestron", text);
        if (!replaced) start_stop_check(lock, "MoveAxis", {});  // it starts tracking again after a GOTO (#4068)
    }

    // An initiator that took the mount from claim `superseded` (live_slew_claim_locked() before its claim) and then
    // failed before it sent anything: a stop still pending under `superseded` stays due under the new claim (only a
    // stop or a motion on the wire, or a disconnect, drops one).
    void keep_pending_stop_locked(const util::MotionClaim& superseded) const {
        if (pending_stop_ && same_claim(pending_stop_->claim, superseded)) {
            pending_stop_->claim = slew_claim_;
        }
    }

    // The failure of a motion body is sticky from the moment it is known, before its stops go out with mutex_ free:
    // a client that polls Slewing in the window reads the failure, not a motion still in progress.
    void begin_motion_failure_locked(const std::string& message) const {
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
    // `verify_stop` (the park deadline, #2824): an answered stop is checked by the shared verified stop
    // (start_stop_check()), so Slewing stays true until the mount is still, and kStopNotVerifiedText is added to
    // the failure if it never is.
    void fail_park(std::unique_lock<std::mutex>& lock, const std::string& message, util::OperationContext& ctx,
                   bool verify_stop = false) {
        const auto owns = [this, &ctx] { return body_owns_locked(ctx); };
        if (!owns()) {
            ALPACA_LOG_WARN("Celestron", "Park failure dropped, the park was taken over: " + message);
            return;
        }
        begin_motion_failure_locked(message);
        const std::string stop_error = stop_park_slew(lock, owns);
        if (!owns()) {
            // #4029: a Disconnect ended this body before the check of its stop could start.
            if (verify_stop || !stop_error.empty()) owe_stop_locked(stop_error);
            return;
        }
        parking_ = false;
        if (stop_error.empty()) {
            set_slewing_locked(false);
            end_stopped_motion_locked();  // a jog too, when the Park failed before its GOTO (#4014)
        } else {
            last_slew_error_ =
                message + "; stopping after failure failed: " + stop_error + "; the mount may still be moving";
            ALPACA_LOG_ERROR("Celestron",
                             "stop after park failure failed: " + stop_error + "; the mount may still be moving");
        }
        slew_hold_.clear();
        ALPACA_LOG_WARN("Celestron", message);
        start_stop_check(lock, "Park", stop_error, verify_stop);
    }

    // Blocking and asynchronous slews use the same stop and error publication. The caller supplies its claim
    // check because a blocking owner and an AsyncOperation body hold different ownership tokens.
    void stop_failed_slew(std::unique_lock<std::mutex>& lock, const std::string& message,
                          const std::function<bool()>& owns, bool verify_stop, const char* member) {
        if (!owns()) return;  // the superseding command owns the error as well as the axes
        begin_motion_failure_locked(message);
        const std::string stop_error = stop_park_slew(lock, owns);
        if (!owns()) {
            // #4029: a Disconnect ended this body before the check of its stop could start.
            if (verify_stop || !stop_error.empty()) owe_stop_locked(stop_error);
            return;
        }
        if (stop_error.empty()) {
            if (!verify_stop) set_slewing_locked(false);
            end_stopped_motion_locked();  // a jog too, when the slew failed before its GOTO (#4014)
        } else {
            last_slew_error_ =
                message + "; stopping after failure failed: " + stop_error + "; the mount may still be moving";
            ALPACA_LOG_ERROR("Celestron",
                             "stop after slew failure failed: " + stop_error + "; the mount may still be moving");
        }
        slew_hold_.clear();
        drop_poll_in_flight_locked();
        ALPACA_LOG_WARN("Celestron", message);
        start_stop_check(lock, member, stop_error, verify_stop);
    }

    void fail_slew(std::unique_lock<std::mutex>& lock, const std::string& message, util::OperationContext& ctx,
                   bool verify_stop = false) {
        stop_failed_slew(
            lock, message, [this, &ctx] { return body_owns_locked(ctx); }, verify_stop, "SlewToCoordinatesAsync");
    }

    void fail_blocking_slew_locked(std::unique_lock<std::mutex>& lock, const std::string& message,
                                   const util::MotionClaim& mine, bool verify_stop) {
        if (!lock.owns_lock()) lock.lock();
        stop_failed_slew(
            lock, message, [this, &mine] { return connected_ && !lost_locked(mine); }, verify_stop,
            "SlewToCoordinates");
    }

    // The blocking SlewToCoordinates' GOTO send threw: an HC R/r, or either MC_GOTO_FAST of a pass-through pair (the
    // first answered or not). The command may have reached the mount with its reply lost, so the mount is stopped as
    // fail_slew() stops it for the async body, with mutex_ free for the stops, before the error goes to the client.
    // An answered stop ends Slewing and the hold (decision 0022 rule 2), and with them the MoveAxis this slew took
    // over: a jog ends only once its own stop is answered, so it is cleared here as AbortSlew clears it after its
    // answered stops. A stop that fails keeps Slewing true and
    // stores the failure, because the mount may still be moving. The blocking caller retains
    // initiator_mutex_ across both the dispatch and the cleanup, so another initiator cannot take the axes here.
    void stop_after_failed_goto_locked(std::unique_lock<std::mutex>& lock, const std::string& message) {
        const std::string stop_error = stop_park_slew(lock, [] { return true; });
        if (stop_error.empty()) {
            end_stopped_motion_locked();
            set_slewing_locked(false);
        } else {
            last_home_error_.clear();
            last_slew_error_ =
                message + "; stopping after failure failed: " + stop_error + "; the mount may still be moving";
            ALPACA_LOG_ERROR("Celestron",
                             "stop after GOTO failure failed: " + stop_error + "; the mount may still be moving");
        }
        slew_hold_.clear();
        drop_poll_in_flight_locked();
        ALPACA_LOG_WARN("Celestron", message);
        start_stop_check(lock, "SlewToCoordinates", stop_error);
    }

    // `claim` is the motion claim the failing read was taken under.
    void fail_slew_poll(std::unique_lock<std::mutex>& lock, const std::string& message,
                        const util::MotionClaim& claim) {
        begin_motion_failure_locked(message);
        without_lock(lock, [&] { send_failure_stop(claim, message, false); });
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
        slew_hold_.clear();
        drop_poll_in_flight_locked();
        ALPACA_LOG_WARN("Celestron", message);
    }

    // The FindHome dispatch failure: the hold of a GOTO that FindHome took over ends with it (decision 0022 rule 2).
    void fail_home(std::unique_lock<std::mutex>& lock, const std::string& message) {
        const util::MotionClaim claim = slew_claim_;  // the FindHome's own
        slew_hold_.clear();
        begin_home_failure_locked(message);
        const std::string stop_error = stop_park_slew(lock, [this, &claim] { return !lost_locked(claim); });
        finish_home_failure_locked(claim, message, stop_error);
        if (lost_locked(claim)) return;
        if (stop_error.empty()) end_stopped_motion_locked();
        start_stop_check(lock, "FindHome", stop_error);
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

    // `message` is what begin_home_failure_locked stored and `claim` the motion claim it ran under; once a newer
    // command took or cancelled it, that command owns the state, so only the log carries the stop's outcome then.
    void finish_home_failure_locked(const util::MotionClaim& claim, const std::string& message,
                                    const std::string& stop_error) const {
        if (!stop_error.empty()) {
            ALPACA_LOG_ERROR("Celestron",
                             "stop after FindHome failure failed: " + stop_error + "; the mount may still be moving");
        }
        if (lost_locked(claim)) {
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
        util::check_pulse_guide_arguments(kCommandLimits, direction, duration);
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        auto& protocol = wrapper_;

        int axis = -1;
        int velocity = 0;
        bool read_pier = false;
        // Validation only. The pier read, the guide write and the start below run with mutex_ free (decision 0006).
        {
            std::lock_guard<std::mutex> lock(mutex_);
            util::check_pulse_guide_state(kCommandLimits, PulseGateChecks{{*this, "PulseGuide", true}});
            // #2263: refused while a slew, Park or FindHome runs, before the pier read; the claim below asks again.
            if (motion_owner_.slew_running()) {
                throw AlpacaException(kPulseRefusedText, AlpacaError::InvalidOperation);
            }

            // 0 North and 1 South move Dec (axis 1), 2 East and 3 West move RA (axis 0). North and West are positive
            // (East slows tracking, so RA increases on the sky); a rate that rounds to 0 still moves one step.
            axis = direction <= 1 ? 1 : 0;
            motion_owner_.check_pulse_axis(axis);  // refuse before the pier read, while the initiator lock holds
            const int sign = (direction == 0 || direction == 3) ? 1 : -1;
            const double rate = axis == 1 ? guide_rate_.dec : guide_rate_.ra;
            velocity = sign * static_cast<int>(std::round((rate / kSiderealDegPerSec) * 100.0));
            if (velocity == 0) {
                velocity = sign;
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

        const int total_cs = duration / 10;
        const int first_chunk_cs = std::min(total_cs, 255);

        std::chrono::milliseconds pulse_length{duration};
        const std::size_t axis_index = axis == 1 ? 1 : 0;  // axis is 0 or 1; spelled out for cppcheck
        const std::size_t other_index = 1 - axis_index;
        // This axis's position hold, armed by a pulse on the other axis that may still be running: the arm below
        // clears it, and a guide write that fails puts it back (that pulse still owns it).
        util::HoldWindow prev_axis_position_hold;
        std::unique_lock<std::mutex> lock(mutex_);
        util::check_pulse_guide_state(kCommandLimits, PulseGateChecks{{*this, "PulseGuide"}});
        // #3306: refused on the axis a GOTO or FindHome still drives after a jog took the other one from it.
        // #4014, #4068: on both axes while the check of a stopped GOTO or home search runs. The pulse's claim would end
        // that check, which alone ends the record of a search and starts tracking again. #3921: also while the check of
        // a stop that failed runs, whose resends it would end with the motion running on. Asked in the step that
        // claims: the check can start during the pier read. And on an axis that such a stop left beside a MoveAxis
        // (unstopped_axes_), which ended that check.
        const bool slew_stop_check =
            (tracking_restore_due_ || !last_slew_error_.empty()) && stop_check_ && !lost_locked(*stop_check_);
        const std::uint8_t may_run = goto_axes_ | unstopped_axes_;
        if (slew_stop_check || (may_run & util::MotionOwner::axes_of(util::MotionCommand::PulseGuide, axis)) != 0) {
            throw AlpacaException(kPulseRefusedText, AlpacaError::InvalidOperation);
        }
        // The pulse takes this axis (#2263): an older pulse on it is superseded and woken, never joined (decision 0006
        // rule 3), and sends nothing more, since its body checks its claim under mutex_ before every chunk. The other
        // axis's pulse keeps running. Refused here, changing nothing, while a slew, Park or FindHome runs.
        const util::MotionClaim claim = motion_owner_.claim(util::MotionCommand::PulseGuide, axis, kPulseRefusedText);
        pulse_ops_[axis_index].cancel();
        send_cv_.notify_all();
        prev_axis_position_hold = pg_hold_[axis_index];
        last_pulse_error_.clear();
        {
            // Taken after the pier read: it can last a full transaction timeout, which would leave these stale.
            const bool is_dec_axis = (direction == 0 || direction == 1);
            const double duration_sec = duration / 1000.0;
            const auto now = clock_.now();
            const auto hold = pulse_length + kPulseGuideCompletionDelay + kPulseGuideHoldGrace;
            const auto correction = pulse_length + kPulseGuideCompletionDelay + kPulseGuideCorrectionGrace;

            const auto [served_ra, served_dec] = served_equatorial_locked();

            // Both coordinates have the same cross-axis hold policy. A pulse running on the other axis moves it.
            if (pulse_hold_[other_index].active(now)) {
                pg_hold_[other_index].clear();
            } else {
                pg_hold_[other_index].arm(now, hold);
            }
            pg_hold_[axis_index].clear();
            if (is_dec_axis) {
                pg_hold_ra_hours_ = served_ra;
                double expected_delta = guide_rate_.dec * duration_sec;
                if (direction == 1) expected_delta = -expected_delta;
                pg_dec_baseline_degrees_ = served_dec;
                pg_dec_expected_delta_degrees_ = expected_delta;
                pg_correction_[1].arm(now, correction);
            } else {
                pg_hold_dec_degrees_ = served_dec;
                double expected_delta = (guide_rate_.ra * duration_sec) / 15.0;
                if (direction == 3) expected_delta = -expected_delta;
                pg_ra_baseline_hours_ = served_ra;
                pg_ra_expected_delta_hours_ = expected_delta;
                pg_correction_[0].arm(now, correction);
            }

            // Armed before the guide write goes out (decision 0022 rule 2), so IsPulseGuiding reads true from the
            // moment the command can reach the mount. The cross-axis holds above read the other axis's window only.
            pulse_hold_[axis_index].arm(now, pulse_length + kPulseGuideCompletionDelay);
            if (first_chunk_cs > 0) {
                at_home_ = false;  // #3921: a guide write whose answer is lost may move the mount too
            }
        }
        // The pulse never started as far as the driver knows: every window it armed closes before the error
        // reaches the client (decision 0022 rule 2), so the next pulse on the other axis takes its cross-axis hold as
        // before, and RA and Dec serve neither a correction nor a hold for a pulse that never ran. The hold on this
        // axis goes back to the other axis's pulse that armed it, unless a disconnect cleared it. Call with mutex_.
        const auto disarm_locked = [&] {
            pulse_hold_[axis_index].clear();
            pg_correction_[axis_index].clear();
            pg_hold_[other_index].clear();
            if (connected_) {
                pg_hold_[axis_index] = prev_axis_position_hold;
            }
        };
        // The guide write goes out through the send gate with mutex_ free: a chunk of the older pulse already on the
        // wire lands first, and the initiator lock keeps any other initiator out meanwhile.
        try {
            send_motion_locked(
                lock, [] { return true; },
                [&] {
                    protocol.pulse_guide_axis(axis, velocity, first_chunk_cs);
                    seams_.clock_resync(ClockResyncStep::PulseSent);  // test seam: the pulse is out, mutex_ free
                });
        } catch (...) {
            disarm_locked();  // the gate holds mutex_ again here
            throw;
        }
        drop_poll_in_flight_locked();
        lock.unlock();

        // Chain remaining chunks on the axis's own slot (MC_AUX_GUIDE max =
        // 255cs = 2550ms): one slot per axis, so a pulse on RA never supersedes
        // one on Dec. Cancelled + joined on disconnect and in the destructor.
        // Started with mutex_ free. Each chunk goes through the send gate only while this pulse still holds its axis.
        int remaining_cs = total_cs - first_chunk_cs;
        if (remaining_cs > 0) {
            try {
                pulse_ops_[axis].start([this, axis, velocity, remaining_cs, first_chunk_cs,
                                        claim](util::OperationContext& ctx) {
                    if (!ctx.wait_for(std::chrono::milliseconds(first_chunk_cs * 10))) {
                        return;
                    }
                    int left = remaining_cs;
                    while (left > 0) {
                        const int chunk = std::min(left, 255);
                        try {
                            seams_.pulse_chunk();  // test seam: a newer command can land before the chunk's gate
                            std::unique_lock<std::mutex> chunk_lock(mutex_);
                            const bool sent = send_motion_locked(
                                chunk_lock, [&] { return pulse_owns_locked(ctx, claim); },
                                [&] { wrapper_.pulse_guide_axis(axis, velocity, chunk); });
                            if (!sent) {
                                return;  // superseded or cancelled: the newer command owns this axis
                            }
                        } catch (const std::exception& e) {
                            fail_pulse(ctx, claim, axis, std::string("Pulse-guide chunk chain aborted: ") + e.what());
                            return;
                        } catch (...) {
                            fail_pulse(ctx, claim, axis, "Pulse-guide chunk chain aborted");
                            return;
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
                // before the refusal reaches the client. The correction predicted the whole pulse and the
                // cross-axis hold was for its length, so both close too (decision 0022 rule 2).
                // The windows close and the connection is read under mutex_; the stop then goes through the send
                // gate with mutex_ free, like every other motion write. initiator_mutex_ keeps every other claimer
                // out, so the gate needs no claim. A start() refused because a stale chain body would not return within
                // its 2 s room (a pulse burst on a hung link) takes this path too: the pulse ends at its first chunk.
                std::unique_lock<std::mutex> guard(mutex_);
                pulse_hold_[axis_index].clear();
                pg_correction_[axis_index].clear();
                pg_hold_[other_index].clear();
                try {
                    send_motion_locked(
                        guard, [this] { return connected_.load(); }, [&] { protocol.move_axis_fixed_rate(axis, 0); });
                } catch (...) {
                    ALPACA_LOG_ERROR("Celestron", "PulseGuide stop after a refused chain start failed on axis " +
                                                      std::to_string(axis) + "; the axis may still be moving");
                }
                throw;
            }
        }
    }

    void set_park() override {
        std::lock_guard<std::mutex> initiator(initiator_mutex_);  // no motion starts before the position is stored
        refuse_while_moving("SetPark");
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        if (get_slewing_locked()) {  // also a GOTO this session did not start, and the settle time (#3921)
            throw AlpacaException("SetPark is not allowed while the mount is slewing", AlpacaError::InvalidOperation);
        }
        std::tie(park_ra_hours_, park_dec_degrees_) = measure_equatorial(lock);
        park_position_set_ = true;
    }

    void slew_to_coordinates(double ra, double dec) override {
        util::check_equatorial_slew_arguments(ra, dec, "SlewToCoordinates");  // #2257: the argument check runs first
        std::unique_lock<std::mutex> ilock(initiator_mutex_);
        {
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            check_not_parked_locked("SlewToCoordinates");
            check_slew_safety(lock, "SlewToCoordinates");
            check_tracking_for_slew(lock, "SlewToCoordinates");
        }
        std::unique_lock<std::mutex> lock(mutex_);
        check_connected();
        check_not_parked_locked("SlewToCoordinates");
        // The flip decision's pier read can throw: it runs before the claim, as the async slew's does, so a failed read
        // leaves a running PulseGuide (and the rest of the mount) as it was. initiator_mutex_ keeps every claimer out
        // while mutex_ is free for the read and through the dispatch.
        const bool verify_pier = check_goto_pier_side(lock, ra, dec, "SlewToCoordinates", /*allow_handset_flip=*/true);
        check_not_parked_locked("SlewToCoordinates");
        claim_slew_locked();  // supersedes a slew, park or pulse body in flight; none is joined
        const util::MotionClaim mine = slew_claim_;
        const auto still_mine = [this, mine] { return !lost_locked(mine); };
        // #2263: the call owns the mount until it returns, and Slewing stays true (get_slewing_locked()). The motion
        // owner hears finished() only here, on every exit, so a PulseGuide during the landing read, the tracking
        // restore and the settle is refused instead of superseding the slew (set_slewing_flag_locked()).
        blocking_slew_ = mine;
        // Every unlocked wire read, write and sleep has its own relock guard, so this runs with mutex_ held
        // on success and exception alike. The claim and lock both outlive this cleanup.
        struct EndBlockingSlew {
            CelestronTelescopeDriver& driver;
            const util::MotionClaim& mine;
            ~EndBlockingSlew() {
                if (driver.blocking_slew_ && same_claim(*driver.blocking_slew_, mine)) {
                    driver.blocking_slew_.reset();
                }
                if (!driver.slewing_cached_) {
                    driver.motion_owner_.finished(mine);  // a timed-out slew still slewing keeps refusing, as before
                }
            }
        } end_blocking_slew{*this, mine};
        // The initiator lock stays held through the dispatch, so no other initiator runs while mutex_ is free.
        do_slew_to_coordinates(lock, ra, dec, nullptr, still_mine);
        ilock.unlock();
        if (!wait_for_slew_complete(lock, mine, ra, dec, verify_pier)) {
            // Another client's AbortSlew / Park / MoveAxis / FindHome / slew took the
            // mount: skip the completion tail so it cannot write T2 over their motion.
            throw AlpacaException("Slew superseded by a concurrent motion command", AlpacaError::InvalidOperation);
        }
        restore_tracking_after_slew(lock, still_mine);
        learn_ra_offset(lock, ra, still_mine);
        // The settle time is last, so the mount tracks through it (#4015).
        const auto sleep_unlocked = [&](std::chrono::milliseconds step) {
            without_lock(lock, [&] { clock_.sleep_for(step); });
            check_connected();
        };
        util::wait_out_slew_settle(clock_, std::chrono::seconds(slew_settle_time_seconds_.load()), sleep_unlocked,
                                   [&] { return lost_locked(mine); });
        if (lost_locked(mine)) {
            throw AlpacaException("Slew superseded by a concurrent motion command", AlpacaError::InvalidOperation);
        }
        end_tracking_restore_locked();
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        util::check_equatorial_slew_arguments(ra, dec, "SlewToCoordinatesAsync");  // #2257: arguments first
        std::lock_guard<std::mutex> ilock(initiator_mutex_);  // see park()
        {
            // Gate BEFORE claiming: claiming the slew slot would end a park in
            // flight (clearing parking_) and let this slew clobber it.
            std::unique_lock<std::mutex> lock(mutex_);
            util::check_equatorial_slew_state(kCommandLimits, SlewGateChecks{{*this, "SlewToCoordinatesAsync"}, lock});
        }
        uint32_t ra_raw = 0;
        uint32_t dec_raw = 0;
        bool precise = false;
        bool use_passthrough = false;
        // A slew, park or pulse body in flight is superseded by the claim below, before the new slew's state is
        // published; none is joined (decision 0006 rule 3).
        bool displaced = false;
        bool prev_slewing = false;
        bool prev_homing = false;
        bool prev_at_home = false;
        util::MotionClaim superseded;
        bool verify_pier = false;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            check_connected();
            check_not_parked_locked("SlewToCoordinatesAsync");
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
                              use_passthrough ? "MC_PASSTHROUGH" : "HC", verify_pier);
                ALPACA_LOG_WARN("Celestron", std::string(buf));
            }

            superseded = live_slew_claim_locked();
            prev_homing = homing_;  // the claim ends it
            displaced = claim_slew_locked();
            drop_poll_in_flight_locked();
            prev_slewing = slewing_cached_;
            prev_at_home = at_home_;
            set_slewing_locked(true);
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that retries a rejected goto must not be told the OLD goto
            // failed.
            clear_motion_errors_locked();
            slew_hold_.arm(clock_.now(), std::chrono::seconds(8));
            target_ra_hours_ = ra;
            target_dec_degrees_ = dec;
            target_ra_set_ = true;
            target_dec_set_ = true;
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
                    try {
                        const bool sent = send_over_jogs_locked(
                            lock, /*home=*/false, [&] { return body_owns_locked(ctx); },
                            [&] {
                                auto& protocol = wrapper_;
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
                        fail_slew(lock, std::string("SlewToCoordinatesAsync dispatch failed: ") + ex.what(), ctx);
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
                auto& protocol = wrapper_;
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
                        fail_slew(lock, "Slew timed out after 120s", ctx, /*verify_stop=*/true);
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
                    run_slew_body_hook(lock, ctx, SlewBodyStep::BeforeLanding);
                    if (!body_owns_locked(ctx)) {
                        return;
                    }
                    const auto owns = [this, &ctx] { return body_owns_locked(ctx); };
                    const auto landing = await_landing(lock, slew_target_ra, slew_target_dec, start + timeout, [&] {
                        lock.unlock();
                        const bool woke = ctx.wait_for(util::kStopVerifyPollInterval);
                        lock.lock();
                        return woke && owns();
                    });
                    run_slew_body_hook(lock, ctx, SlewBodyStep::Landed);
                    if (!landing || !owns()) {
                        return;
                    }
                    if (!landing->empty()) {
                        fail_slew(lock, *landing, ctx, /*verify_stop=*/*landing == kSlewNoRestText);
                        return;
                    }
                    restore_tracking_after_slew(lock, owns);
                    run_slew_body_hook(lock, ctx, SlewBodyStep::TrackingRestored);
                    if (!owns()) {
                        return;
                    }
                    learn_ra_offset(lock, slew_target_ra, owns);
                    if (!owns()) {
                        return;
                    }
                    const Measurement landed = measure_full(lock);
                    run_slew_body_hook(lock, ctx, SlewBodyStep::Measured);
                    if (!owns()) {
                        return;
                    }
                    if (verify_pier && !has_landing_pier(landed)) {
                        fail_slew(lock, kPierLandingNotVerified, ctx);
                        return;
                    }
                    publish_measurement_locked(landed);
                    goto_axes_ = 0;
                    // The settle time is last, so the mount tracks through it and it is no part of the 120 s limit
                    // (#4015). With none, Slewing flips beside the position in one locked step.
                    if (const std::chrono::seconds settle{slew_settle_time_seconds_.load()}; settle.count() > 0) {
                        lock.unlock();
                        static_cast<void>(ctx.wait_for(settle));
                        lock.lock();
                        if (!owns()) {
                            return;
                        }
                    }
                    end_tracking_restore_locked();
                    set_slewing_locked(false);
                    slew_hold_.clear();
                } catch (const std::exception& ex) {
                    std::unique_lock<std::mutex> lock(mutex_);
                    fail_slew(lock, std::string("Slew completion handling failed: ") + ex.what(), ctx);
                }
            },
            displaced,
            [&] {
                set_slewing_locked(prev_slewing);
                homing_ = prev_homing;
                at_home_ = prev_at_home;
                slew_hold_.clear();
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
            check_connected();  // before the unset target (#2075)
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException::asked_too_early("Target coordinates have not been set");
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        slew_to_coordinates_async(ra, dec);
    }

    void sync_to_coordinates(double ra, double dec) override {
        util::check_sync_arguments(ra, dec, "SyncToCoordinates");  // #2287: the argument check runs first
        // An initiator like the motion commands: its write and its publish stay one step to them (the sync used
        // to hold mutex_ across the write, which kept them out).
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        std::unique_lock<std::mutex> lock(mutex_);
        util::check_sync_state(kCommandLimits, GateChecks{*this, "SyncToCoordinates"});
        // #4050: refuse Sync while a slew or its landing check owns the mount, so a Sync just after the mount
        // arrives cannot shift the position out from under await_landing() and trigger a false far-miss failure. The
        // slot alone would refuse a client that waited for Slewing: it ends a moment after the flag. The flag alone
        // would refuse a Sync during a FindHome, which has no landing check.
        if ((slewing_cached_ && slew_.running()) || (blocking_slew_ && !lost_locked(*blocking_slew_))) {
            throw AlpacaException("SyncToCoordinates is not allowed while a slew is in progress",
                                  AlpacaError::InvalidOperation);
        }
        // #2409: a Sync that would move the pointing more than max_sync_offset_degrees() from where the mount reports
        // it is refused before anything is sent. Exception (the #2409 Decisions (2026-11-24)): a mount with no
        // reference (no hand controller, so arbitrary motor counts, or a hand controller that reports itself unaligned)
        // cannot slew until a Sync opens check_slew_safety(), so its first Sync of the session sets the reference and
        // is not bounded. A failed alignment query bounds the Sync.
        bool sets_reference = false;
        if (!sync_completed_this_session_) {
            sets_reference = !hc_available_ || without_lock(lock, [this] {
                try {
                    return !wrapper_.is_aligned();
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
                                   max_sync_offset_degrees());
        }
        const bool hc = hc_available_;
        const bool precise = use_precise_commands_;
        without_lock(lock, [&] {
            auto& protocol = wrapper_;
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
        polled_.write([ra, dec](PolledFrame& frame) {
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
                throw AlpacaException::asked_too_early("Target coordinates have not been set");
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
                // A stop, so it cancels both axes and claims none (#2263); the initiator lock it holds keeps every
                // other command out until its stops are sent.
                parking_ = false;
                claim_slew_slot_locked();
                motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
                stop_error = stop_park_slew(lock, [] { return true; });
            }
        }
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (was_parking) {
                // A failed stop leaves Slewing to report the stored error, since the park slew may still be
                // running.
                if (stop_error.empty()) {
                    set_slewing_locked(false);
                    end_stopped_motion_locked();  // a jog too, when the Park had not sent its GOTO (#4014)
                }
                slew_hold_.clear();
            }
            if (stop_error.empty()) {
                // A deferred failure stop stays pending: only a stop or a motion on the wire, or a disconnect, drops
                // one. An Unpark with no park in flight sends nothing, so the next poll tick still sends it.
                clear_motion_errors_locked();
            } else {
                last_home_error_.clear();
                last_slew_error_ = "Unpark could not stop the park slew: " + stop_error;
            }
            // Verified as AbortSlew's stops are (#2409). With no stop sent there is nothing to check: the check of a
            // home search would stop it (#4014).
            if (was_parking) start_stop_check(lock, "Unpark", stop_error, verify_stop);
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
        util::check_move_axis_arguments(kCommandLimits, axis, rate);
        const bool moving = !util::is_move_axis_stop(kCommandLimits, rate);
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            util::check_move_axis_state(kCommandLimits, /*stop=*/!moving, GateChecks{*this, "MoveAxis"});
        }
        if (!moving) {
            // MoveAxis(axis, 0) is a stop path: it cancels and joins the pulse on its axis, with mutex_ free (decision
            // 0006 rule 3). A moving MoveAxis supersedes it below instead.
            pulse_ops_[axis].cancel_all_and_join();
        }
        std::unique_lock<std::mutex> lock(mutex_);
        util::check_move_axis_state(kCommandLimits, /*stop=*/!moving, GateChecks{*this, "MoveAxis"});
        // MoveAxis ends a pulse on this axis (superseded below or joined above): the pulse's window, its correction and
        // its hold on the other axis close (decision 0022 rule 2). #3905: before a stop goes out, because the pulse is
        // over whether or not the mount answers the stop.
        pulse_hold_[static_cast<std::size_t>(axis)].clear();
        pg_correction_[static_cast<std::size_t>(axis)].clear();
        pg_hold_[static_cast<std::size_t>(1 - axis)].clear();
        // #2458: the mount's GOTO drives both axes, so a stop during a slew or FindHome stops both, as AbortSlew does.
        // A rate 0 on one axis alone would leave the other moving after Slewing reads false.
        // #3306: so does a stop while a GOTO or FindHome that a jog took one axis from still drives the other.
        // #3921: so does one after a stop of both axes that got no answer. It ends the check that would have sent that
        // stop again; once the check gave up, a jog or a pulse of the other axis runs on, unless that axis may still
        // run from such a stop: a pulse does not end that motion.
        const bool unstopped =
            may_run_unstopped_locked(1 - axis) ||
            (relink_stop_.stop_unanswered() && (abort_verify_.running() || !jogs_or_pulses_locked(1 - axis)));
        const bool stop_goto = !moving && (motion_owner_.slew_running() || goto_axes_ != 0 || unstopped);
        const bool verify_stop = stop_goto && motion_to_verify_locked();
        // Supersedes a slew body in flight; it is not joined. A stop of one axis claims below, once it was answered.
        if (moving || stop_goto) claim_slew_slot_locked();
        // #2263: a moving MoveAxis takes its own axis, superseding the slew, Park or FindHome (they own both axes) and
        // the pulse on this axis; that pulse body is woken, not joined, and sends this axis nothing more (it checks its
        // claim under mutex_ before every chunk). A pulse on the other axis keeps running. A stop claims nothing and
        // cancels its axis. Axis 2 never gets here: the argument check refuses it.
        util::MotionOwner::JogStart jog;
        util::MotionClaim mine;
        if (moving) {
            mine = jog.claim(motion_owner_, axis);
            move_axis_claim_[axis] = mine;  // #2409: the cap's stop acts only while this MoveAxis owns the axis
            pulse_ops_[axis].cancel();
            // #3306: the rate frame reaches this axis's motor only. A GOTO or home search drives the other one on.
            const std::uint8_t other = util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, 1 - axis);
            goto_axes_ &= other;
            // #3921: the claim above ended the check that would have sent the unanswered stops again. The other axis
            // may run on from them, unless its own MoveAxis runs, whose cap ends it. A renewal finds nothing new.
            unstopped_axes_ &= other;
            if (relink_stop_.stop_unanswered() && !manual_axis_slewing_[0] && !manual_axis_slewing_[1]) {
                unstopped_axes_ = other;
            }
            // #3905: the jog took the home search over, so nothing completes it. goto_axes_ knows of its other axis,
            // which moves no longer than the jog: every stop of the jog stops both.
            homing_ = false;
        } else if (stop_goto) {
            motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
            // The initiator lock keeps every other command out until the stops are sent, so the gate needs no claim.
            const std::string stop_error = stop_park_slew(lock, [] { return true; });
            if (!stop_error.empty()) {
                last_home_error_.clear();
                last_slew_error_ = "MoveAxis stop failed: " + stop_error;
                // The mount may still be moving: Slewing raises the failure while the check sends the stops again.
                start_stop_check(lock, "MoveAxis", stop_error);
                throw AlpacaException("MoveAxis stop failed: " + stop_error, AlpacaError::DriverException);
            }
            homing_ = false;
            move_axis_leases().note_axis_stopped(1 - axis);  // #2856: the route notes the client's axis only
            end_jog_locked(0);
            end_jog_locked(1);
        } else {
            // #3905: the jog and its cap end only once the mount answered. The initiator lock keeps every other
            // command out, and the cap's own stop waits its turn in the send gate and finds the jog gone. #4068: the
            // check of an earlier stop, which may owe tracking, runs on too when this stop fails.
            try {
                send_motion_locked(
                    lock, [] { return true; }, [this, axis] { wrapper_.move_axis_variable_rate(axis, 0.0); });
            } catch (const std::exception& ex) {
                last_home_error_.clear();
                last_slew_error_ = std::string("MoveAxis stop failed: ") + ex.what();
                throw;
            }
            owe_second_limit_stop_locked(axis);
            claim_slew_slot_locked();
            motion_owner_.cancel(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
            unstopped_axes_ &= util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, 1 - axis);
        }

        set_slewing_locked(false);
        slew_hold_.clear();
        // #4029: a renewal that the mount does not answer gives the jog a new cap, but verifies no stop of the old one.
        limit_stop_unverified_[axis] = limit_stop_unverified_locked(axis);
        manual_axis_slewing_[axis] = moving;
        // A renewal or a stop ends the cap of the move it replaces (decision 0006 rules 3 and 6): its stop checks the
        // claim just taken (or the jog flag just cleared) in the send gate, so a body that woke at its deadline while
        // this command was on the wire finds itself cancelled. A rate command that throws (a timeout) may still have
        // reached the mount, so a moving MoveAxis arms its cap before the send.
        util::MoveAxisCap::Ticket cap;
        if (moving) {
            cap = move_axis_cap_.arm(axis, move_axis_time_limit());
        } else {
            move_axis_cap_.cancel(axis);
        }
        if (moving) {
            // A moving axis also ends the hold a pulse on the other axis put on it, which no longer describes where it
            // points.
            pg_hold_[static_cast<std::size_t>(axis)].clear();
            parked_ = false;
            at_home_ = false;
        }
        if (moving) {  // a stop is on the wire already
            try {
                const bool sent = send_motion_locked(
                    lock, [this, &mine] { return !lost_locked(mine); },
                    [&] { wrapper_.move_axis_variable_rate(axis, rate); });
                if (sent) {
                    jog.confirm();
                    limit_stop_unverified_[axis] = false;
                }
            } catch (const std::exception&) {
                // A rate command that threw (a timeout) may still have reached the mount, and Slewing stays true: the
                // jog keeps its 60 s cap. A cap that cannot start leaves the original error to throw.
                jog.confirm();
                lock.unlock();  // the start runs with no driver mutex (decision 0006 rule 4)
                try {
                    start_move_axis_cap(cap, mine);
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the send's error is thrown
                }
                throw;
            }
        }
        clear_motion_errors_locked();
        if (!moving) start_stop_check(lock, "MoveAxis", {}, verify_stop);  // as AbortSlew's stops are (#2409)
        if (moving) {
            // With no driver mutex (decision 0006 rule 4) and initiator_mutex_ still held: a newer MoveAxis starts its
            // cap only after this one, and a refused start's stop goes out before any newer command. It stops the axis
            // and throws.
            lock.unlock();
            start_move_axis_cap(cap, mine);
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
        bool was_moving = false;
        bool may_move = false;
        bool owes_stop = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            check_connected();
            check_not_fully_parked_locked("AbortSlew");  // AbortSlew may end a park in flight
            was_moving = motion_to_verify_locked();
            owes_stop = stop_to_owe_locked();
            // Wider than was_moving: this claim ends the check of an earlier stop that failed (its error is stored).
            // #4068: so does tracking that is still owed, which Slewing does not show.
            may_move = driver_motion_active_locked() || tracking_restore_due_;
            // The claim supersedes the slew or park body, which finds itself Superseded and writes nothing. It is
            // bumped before any stop goes out: a blocking slew that sees the mount stopped must also see that it
            // was superseded, so it cannot run its completion tail. The park state
            // ends here, not after the stop: a failed stop must not leave parking_ set, which would refuse every
            // later slew and make every later Park a no-op (the stored error and Slewing report the failure).
            // A stop, so it cancels both axes and claims none (#2263); the initiator lock it holds keeps every other
            // command out until its stops are sent.
            claim_slew_slot_locked();
            motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
            if (parking_ && park_stopped_mode_ > 0) aborted_park_mode_ = park_stopped_mode_;
            parking_ = false;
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
        const std::string stop_error = stop_park_slew(lock, [] { return true; });
        if (!stop_error.empty()) {
            last_home_error_.clear();
            last_slew_error_ = "AbortSlew stop failed: " + stop_error;
            // The mount may still be moving, and the claim above ended the body and the bound that would stop it: leave
            // the slew state as it was and let the check send the stops again (#3921).
            if (may_move) start_stop_check(lock, "AbortSlew", stop_error);
            throw AlpacaException("AbortSlew stop failed: " + stop_error, AlpacaError::DriverException);
        }
        // AbortSlew clears a stored motion error only after all stop
        // commands are acknowledged.
        clear_motion_errors_locked();
        end_stopped_motion_locked();
        // #2409, the shared verified stop: an acknowledged stop is not a stopped mount. When a motion was under way,
        // Slewing stays true while a body on its own slot (abort_verify_, so its start never reaps a slew body's
        // thread) checks the mount stopped, sending the stop again as
        // util::StopVerifier asks; one that never verifies leaves util::kStopNotVerifiedText for Slewing. An idle
        // mount has nothing to verify.
        set_slewing_locked(was_moving);
        start_stop_check(lock, "AbortSlew", {}, was_moving, owes_stop);
    }

    // Ends every motion the stops on both axes were sent for, but for the Slewing flag. The lease book is told
    // under mutex_ beside the jog flags (#2856), or an expired lease would send a stop that clears a stored failure.
    void end_stopped_motion_locked() {
        for (const int axis : {0, 1}) {
            owe_second_limit_stop_locked(axis);  // #4396: no check at some callers; first, or gcc -O3 warns (0 to 2)
            if (manual_axis_slewing_[axis]) move_axis_leases().note_axis_stopped(axis);
        }
        clear_pulse_guiding_locked();
        homing_ = false;
        slew_hold_.clear();
        end_jog_locked(0);
        end_jog_locked(1);
    }

    // #2409: whether a stop sent now stops motion, so it is verified: a MoveAxis, or a GOTO, Park or FindHome in
    // flight. A GOTO whose failure is stored never counts, even while its body is still inside its own failure stop
    // (#575): a refused GOTO never moved the mount, and a failed one is stopped by that body. An owed stop always
    // counts (#4029). Under mutex_.
    bool motion_to_verify_locked() const {
        return manual_axis_slewing_[0] || manual_axis_slewing_[1] || relink_stop_.stop_owed() ||
               (last_slew_error_.empty() && driver_motion_active_locked());
    }

    // #4122: whether the next Connect must send the stop of an AbortSlew again when this session ends before the check
    // has verified it: any motion but a guide pulse, which is short and ends by itself, so that later stop could only
    // end a slew that another client started since. A command on the wire needs no test of its own: the initiator lock
    // is held, so it is a pulse's or belongs to a motion named here. While the check of a stop that is not owed runs,
    // Slewing is true for that check, not for a motion. Under mutex_.
    bool stop_to_owe_locked() const {
        if (relink_stop_.stop_owed() || manual_axis_slewing_[0] || manual_axis_slewing_[1] || parking_ || homing_ ||
            blocking_slew_.has_value() || slew_.running() || slew_hold_.active(clock_.now()) || tracking_restore_due_) {
            return true;
        }
        if (abort_verify_.running()) return false;
        const auto held = polled_.read();
        return slewing_cached_ || (held && held->value.slewing_known && held->value.slewing);
    }

    // #2409, #3921: the check that follows a caller's stop, answered or failed. Under mutex_, released around the start
    // and held again on return: publishes Slewing true and starts verify_abort_stop() on abort_verify_. Call it only
    // when a stop was sent, or when the motion has no owner: the check stops what it finds moving. The check watches
    // the motion owner's axes from now (observe(), after the caller's stop cancelled them): a newer motion command
    // claims them, a newer stop or a disconnect cancels them, and either ends the check. A refused worker leaves the
    // stop unverified. Retain both the initiating failure and the reason the stop could not be checked. `stop_error`
    // (#3921): why the caller's stop failed; its failure is stored. The check then sends the stops again and keeps that
    // failure whatever it finds; it ends the motion state only once a stop was answered and the mount is still. Until
    // then the stop is owed (relink_stop_, #4029), also on a lost link, where nothing can be sent. An answered
    // stop is checked only when `verify_answered`, or when a home search may still drive an axis (#4014): the end of a
    // home search that was stopped can be read by this check only (goto_axes_). #4068: also when the last stop of a
    // GOTO owes the mount its tracking, which waits for a mount at rest; Slewing then stays as it is and the stop is
    // not owed, since that GOTO was refused, or has failed or been taken over, and its stop was answered. A body or the
    // poll calls it with no initiator lock, so a client's stop can start its own check first: stop_check_start_mutex_
    // keeps this older start from taking its place. #4122: an answered stop that ended only a guide pulse is checked,
    // but not owed (`owed` false).
    void start_stop_check(std::unique_lock<std::mutex>& lock, const char* who, const std::string& stop_error,
                          bool verify_answered = false, bool owed = true) {
        const bool stop_answered = stop_error.empty();
        if (!stop_answered || verify_answered || home_search_left_locked()) {
            set_slewing_locked(true);
            if (owed || !stop_answered || home_search_left_locked()) owe_stop_locked(stop_error);
        } else if (!tracking_restore_due_ || manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            return;
        }
        if (!stop_answered && link_lost()) return;
        const util::MotionClaim watch = motion_owner_.observe(util::MotionOwner::kBothAxes);
        stop_check_ = watch;
        try {
            without_lock(lock, [&] {
                seams_.failure_stop(FailureStopStep::BeforeCheck);
                const std::lock_guard<std::mutex> start_lock(stop_check_start_mutex_);
                if (!holds(watch)) {  // a newer stop or command owns the mount, and starts any check it needs
                    const std::lock_guard<std::mutex> state(mutex_);
                    if (stop_check_ && same_claim(*stop_check_, watch)) stop_check_.reset();
                    return;
                }
                abort_verify_.start([this, watch, stop_answered](util::OperationContext& ctx) {
                    verify_abort_stop(ctx, watch, stop_answered);
                });
            });
        } catch (const std::exception& e) {
            const std::string failure =
                std::string(who) + ": the stop check did not start, so the stop is not verified: " + e.what();
            ALPACA_LOG_ERROR("Celestron", failure);
            if (!lost_locked(watch)) {
                stop_check_.reset();
                add_stop_check_error_locked(failure);
            }
        }
    }

    // Keeps the reason of a failed stop check behind the failure that is stored (a FindHome failure is AtHome's too),
    // and says so when the mount may be left without the tracking that the client wants (#4068). It can also track: its
    // GOTO kept tracking on, or only the reply to the tracking command was lost.
    void add_stop_check_error_locked(const std::string& text) {
        if (!last_slew_error_.empty()) last_slew_error_ += "; ";
        last_slew_error_ += text;
        const auto frame = polled_.read();
        const bool tracking_off = frame && frame->value.tracking_mode == 0 && aborted_park_mode_ == 0;
        if (tracking_restore_due_ && !tracking_off) last_slew_error_ += "; tracking may be off";
        if (!last_home_error_.empty()) last_home_error_ = last_slew_error_;
    }

    // The body of AbortSlew's verified stop, on util::run_verified_stop() (#2966). The caller already sent the stops,
    // so the first send_stop is skipped. Every hook checks under mutex_ that the body still owns the mount (a newer
    // initiator, a stop or a disconnect owns it otherwise, decision 0006 rule 6), then reads or sends with mutex_
    // free (decision 0016); a body that owns nothing reads nothing, sends nothing and writes nothing, and never
    // cancels the slot, which may hold a newer check.
    // `stop_answered`: whether the caller's stop was. Until one is, no read can verify: a slow jog looks still.
    void verify_abort_stop(util::OperationContext& ctx, const util::MotionClaim& watch, const bool stop_answered) {
        const auto owns = [this, &ctx, &watch] { return body_owns_locked(ctx) && !lost_locked(watch); };
        // #4068: a pulse that ran beside the last jog ends first. A stop sent again would cut it.
        const auto pulsing = [this] {
            const std::lock_guard<std::mutex> lock(mutex_);
            return pulse_active_locked();
        };
        while (stop_answered && pulsing()) {
            if (!ctx.wait_for(util::kStopVerifyPollInterval)) return;
        }
        bool first_call = true;
        util::StopVerifyHooks hooks;
        const auto send_stop = [&] {
            if (util::caller_sent_first_stop(first_call, stop_answered)) return;
            std::unique_lock<std::mutex> lock(mutex_);
            if (!owns()) return;
            const std::string stop_error = stop_park_slew(lock, owns);
            if (!stop_error.empty()) {
                ALPACA_LOG_WARN("Celestron", "AbortSlew: the resent stop failed: " + stop_error);
                throw AlpacaException(stop_error, AlpacaError::DriverException);  // no read verifies on it (#3905)
            }
        };
        hooks.send_stop = std::ref(send_stop);
        // Named, not inline: GCC's gcov reports the inline lambda's opening line as never run.
        const auto read_status = [&]() -> std::optional<util::MotionStatusReading> {
            bool hc = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!owns()) return std::nullopt;
                hc = hc_available_;
            }
            auto& protocol = wrapper_;
            // As the slew body polls: the hand controller's GOTO flag, else both motor controllers' slew-done.
            // The flag alone never verifies: the position must also hold still.
            const bool moving =
                hc ? protocol.is_goto_in_progress() : (!protocol.is_slew_done(0) || !protocol.is_slew_done(1));
            return util::MotionStatusReading{moving, clock_.now()};
        };
        hooks.read_status = std::ref(read_status);
        hooks.read_position = [&]() -> std::optional<util::PositionReading> {
            SamplePlan plan;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!owns()) return std::nullopt;
                plan = sample_plan_locked(false);
                plan.read_slewing = false;
            }
            const Sample sample = sample_raw(plan);
            return util::PositionReading{{sample.ra_hours, sample.dec_degrees}, clock_.now()};
        };
        try {
            if (!util::run_verified_stop(ctx, clock_, hooks)) return;  // cancelled or superseded: the new owner's
            std::unique_lock<std::mutex> lock(mutex_);
            if (!owns()) return;
            // #4068: a mount whose GOTO stops tracking stands still from here on. Its stop never starts it again.
            std::string not_tracking;
            if (tracking_restore_due_) {
                if (aborted_park_mode_ > 0) set_tracking_mode_cached_locked(aborted_park_mode_);
                try {
                    restore_tracking_after_slew(lock, owns);
                } catch (const std::exception& ex) {
                    not_tracking = std::string("the mount stopped, but the tracking command failed: ") + ex.what();
                }
                if (!owns()) return;
                if (not_tracking.empty()) end_tracking_restore_locked();  // else the next stop tries again
            }
            if (!not_tracking.empty()) {
                add_stop_check_error_locked(not_tracking);
                ALPACA_LOG_ERROR("Celestron", last_slew_error_);
            }
            if (!stop_answered) end_stopped_motion_locked();  // what the failed stop left set
            stop_check_.reset();
            goto_axes_ = 0;
            relink_stop_.stop_sent();
            set_slewing_locked(false);
        } catch (const AlpacaException& ex) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!owns()) return;
            stop_check_.reset();
            // #4122: a stop that no check could verify is owed, also when it was sent for a guide pulse.
            if (!relink_stop_.stop_owed()) relink_stop_.owe(clock_.now());
            const std::string reason = ex.what();
            // The shared text names AbortSlew, which no client sent when another failure is stored.
            add_stop_check_error_locked(last_slew_error_.empty() ? reason
                                                                 : "the check of the stop failed (" + reason + ")");
            ALPACA_LOG_ERROR("Celestron", last_slew_error_);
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

    // #4029: the time limit of the jog on `axis` has begun a stop that no check has verified. Under mutex_.
    bool limit_stop_unverified_locked(int axis) const {
        return manual_axis_slewing_[axis] && (limit_stop_unverified_[axis] || move_axis_cap_.stop_begun(axis));
    }

    // #4396: a stop that no check follows went out for the jog on `axis`, which ends now. A mount that ignored the stop
    // of the time limit can ignore this one too, so it is owed (relink_stop_). Before the jog and its cap end; mutex_.
    void owe_second_limit_stop_locked(int axis) const {
        if (limit_stop_unverified_locked(axis) && !relink_stop_.stop_unanswered()) relink_stop_.owe(clock_.now());
    }

    // #3904: a MoveAxis has no end of its own, so a Disconnect and the destructor stop it before the close, with the
    // rate 0 of each jogging axis: a GOTO runs on. With mutex_ free, after the bodies are joined and every initiator is
    // kept out. A stop the mount did not answer within kDisconnectStopBudget is owed by the next Connect.
    void stop_jogs_before_close() {
        bool ra = false;
        bool dec = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ra = manual_axis_slewing_[0];
            dec = manual_axis_slewing_[1];
            // #4029: the stop of the time limit is not verified yet, or a failure stop still waits for its turn.
            if (limit_stop_unverified_locked(0) || limit_stop_unverified_locked(1) ||
                (pending_stop_ && !lost_locked(pending_stop_->claim))) {
                relink_stop_.owe();
            }
        }
        if (!ra && !dec) return;
        try {
            wrapper_.stop_axes_before_close(ra, dec, kDisconnectStopBudget);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("Celestron", std::string("Disconnect: stopping MoveAxis failed: ") + e.what());
            std::lock_guard<std::mutex> lock(mutex_);
            relink_stop_.owe();
        }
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
        target_ra_set_ = false;
        target_dec_set_ = false;
        parked_ = false;
        parking_ = false;
        at_home_ = false;
        homing_ = false;
        clear_pulse_guiding_locked();
        set_slewing_locked(false);
        slew_hold_.clear();
        // #3921: relink_stop_ carries an unanswered stop over to the next session.
        unstopped_axes_ = 0;
        if (!relink_stop_.stop_owed()) {  // else the check of the reconnect's stop ends them
            goto_axes_ = 0;
            end_tracking_restore_locked();
        }
        end_jog_locked(0);
        end_jog_locked(1);
        sync_completed_this_session_ = false;
        skip_next_ra_learn_ = false;
        pending_stop_.reset();
        clear_motion_errors_locked();
        polled_.reset();
    }

    // The connect, under transition_mutex_ with mutex_ free. Every exchange runs under the wrapper's lock alone;
    // what it learns goes into locals and is published under mutex_ in short steps, and connected_ is set last, so a
    // getter that sees Connected also sees the identity and the first frame (decision 0016 rules 3 and 4).
    void connect_session(CelestronProtocolWrapper& protocol) {
        // An auto-detected mount resolves its port here, not in the factory (#659).
        util::connect_resolved(
            connection_info_, connection_resolved_, connection_resolver_,
            [this, &protocol](const ConnectionInfo& info) {
                if (!protocol.connect(info, connect_cancel())) {
                    if (const std::string cancelled = connect_cancel_message("Celestron mount"); !cancelled.empty()) {
                        throw AlpacaException(cancelled);
                    }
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
        bool relink_stop_sent = false;
        if (relink_stop_.stop_owed()) {
            // Before the poll starts, so nothing else is on the wire: under the relink's initiator_mutex_, or, for a
            // stop kept across a failed open or a Disconnect, with every initiator refused by check_connected().
            const std::string stop_error = stop_park_slew_wire();
            if (stop_error.empty()) {
                // Acknowledged, not yet verified: the AbortSlew stop check follows it once the connect completes, and
                // the stop stays owed until then (#3293).
                relink_stop_sent = true;
                ALPACA_LOG_INFO("Celestron", "Reconnect: sent the stops that the last session left owed");
            } else {
                relink_stop_failure = "Reconnect: the stops that the last session left owed failed: " + stop_error +
                                      "; the mount may still be moving";
                ALPACA_LOG_ERROR("Celestron", relink_stop_failure);
                // Still owed: only a verified stop clears it (#3072 review), so the next Connect that opens the
                // port sends the stops again, whether this Connect completes or a later handshake step fails it. A
                // Connect that completes raises the failure through Slewing in that session, whose stop check sends
                // the stops again (#3921).
            }
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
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
            clear_pulse_guiding_locked();
            last_pulse_error_.clear();
            polled_.reset();
            set_slewing_locked(false);
            slew_hold_.clear();
            utc_offset_.clear();
            client_disagreement_warned_ = false;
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
        // probe_bus() never throws: a device that fails its GET_VER is left out.
        const std::vector<CelestronProtocolWrapper::BusDevice> devices = protocol.probe_bus();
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
        // Untrusted, the gate logs the skip (#2480).
        host_clock_gate_.begin_connect();
        if (sync_time_on_connect_ && host_clock_gate_.may_write()) {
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
            if (ra_offset_model_id_ != model_id) {
                ra_offset_model_id_ = model_id;
                // The initial leads were measured on the NexStar hand-controller path.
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
        // Seed the frame so the first property reads are served from memory, status flags included, and
        // read the clock once, so no getter reaches the mount (ConformU holds the first reads to its
        // fast-response target).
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
        // The module's first probe publishes the seed, and its poll starts: with no driver lock held (AsyncOperation
        // rule 10), before connected_ is set, so a getter that sees Connected also sees the first frame.
        seed_ = seed;
        seeding_ = true;
        const bool started = polled_.start();
        seeding_ = false;
        if (!started) {
            throw AlpacaException("Celestron status poll did not start", AlpacaError::DriverException);
        }
        std::unique_lock<std::mutex> lock(mutex_);
        if (!time_write) {
            publish_mount_clock_locked(mount_clock);
        }
        if (read_site) {
            site_latitude_cached_ = read_site->latitude_degrees;
            site_longitude_cached_ = read_site->longitude_degrees;
            site_info_valid_ = true;
        }
        // Last step: any throw above keeps the relink stop owed for the next Connect, and only the check started below
        // ends it. This session reports a failed relink stop through Slewing.
        connected_ = true;
        start_stop_check(lock, "Reconnect", relink_stop_failure, relink_stop_sent);
    }

    void check_connected() const {
        if (!connected_ || link_lost()) {
            throw AlpacaException("Not connected to Celestron mount", AlpacaError::NotConnected);
        }
    }

    // Decision 0009: lost when the module latched the loss (a fault stood past the staleness bound, or the probe saw
    // the port gone), or at once on positive evidence: the wrapper saw the serial port gone and released it. Lock-free.
    bool link_lost() const { return polled_.link_lost() || !wrapper_.link_alive(); }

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
        slew_.cancel();                        // before the joins, so it unwinds while they wait
        seams_.slew_cancelled.run_noexcept();  // test seam: also runs in the destructor
        clock_resync_.cancel_all_and_join();
        abort_verify_.cancel_all_and_join();
        slew_.cancel_all_and_join();
        join_pulse_bodies();
        move_axis_cap_.join();
    }

    // The stop paths (AbortSlew, disconnect, relink, the destructor) end both pulse bodies by cancelling and joining
    // their slots with no driver mutex held (decision 0006, "Pulse and rate-check slots"): a body takes mutex_ only
    // to pass the send gate, and waits for at most the exchange it is in. A motion command never joins one: it
    // supersedes it through the motion owner (#2263, rule 3).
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
    // The motion owner's side of the claim is the caller's: a slew, Park or FindHome takes both axes
    // (claim_slew_locked()), a moving MoveAxis its own axis, and a stop cancels.
    bool claim_slew_slot_locked() {
        const bool displaced = slew_.running();
        slew_generation_.bump();
        slew_.cancel();
        abort_verify_.cancel();  // an AbortSlew stop check in flight: the new owner has the mount
        send_cv_.notify_all();
        return displaced;
    }

    // The jog of `axis` and its cap end only once a stop is confirmed or the session is over (#3905). Under mutex_.
    void end_jog_locked(int axis) {
        motion_owner_.set_jogging(axis, false);
        manual_axis_slewing_[axis] = false;
        move_axis_cap_.cancel(axis);
    }

    // A slew, Park or FindHome: claims the slew slot and both axes (#2263), which supersedes both pulses as well.
    // Their bodies are woken, never joined (decision 0006 rule 3); each checks its claim under mutex_ before a chunk.
    // The pulse windows close in this same locked step, not before the initiator's own checks: a command those checks
    // refuse changes nothing, as a refused start() does (decision 0006 rule 2), so its pulse keeps running and
    // IsPulseGuiding stays true. A check after the claim (the Park body's alignment and pier reads) still ends the
    // pulse when it throws, as it did before #2263. A FindHome in flight ends here too; a refused start() puts it back.
    bool claim_slew_locked() {
        const bool displaced = claim_slew_slot_locked();
        slew_claim_ = motion_owner_.claim_slew_keep_jogs();  // a jog runs on until send_over_jogs_locked() stops it
        homing_ = false;  // #4068: else the status poll completes the replaced FindHome under this claim
        pulse_ops_[0].cancel();
        pulse_ops_[1].cancel();
        clear_pulse_guiding_locked();
        return displaced;
    }

    // The newest slew, Park or FindHome claim while it still holds the mount, else an empty claim (which matches no
    // pending stop): what an initiator hands a pending failure stop on from (keep_pending_stop_locked()).
    util::MotionClaim live_slew_claim_locked() const {
        return lost_locked(slew_claim_) ? util::MotionClaim{} : slew_claim_;
    }

    // True once a newer command took one of the claim's axes or a stop reached one (util::MotionOwner).
    bool lost_locked(const util::MotionClaim& claim) const {
        return motion_owner_.stop_reason(claim) != util::StopReason::None;
    }

    // Call without mutex_ held.
    bool holds(const util::MotionClaim& claim) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return !lost_locked(claim);
    }

    static bool same_claim(const util::MotionClaim& a, const util::MotionClaim& b) {
        return a.axes == b.axes && a.generation == b.generation && a.cancels == b.cancels;
    }

    // A pulse chain body may send its next chunk: the driver is connected, its slot did not cancel it and no newer
    // command took its axis.
    bool pulse_owns_locked(const util::OperationContext& ctx, const util::MotionClaim& claim) const {
        return connected_ && ctx.stop_reason() == util::StopReason::None && !lost_locked(claim);
    }

    // The send gate: at most one motion command is committed to the wire at a time, so an old goto that is on its
    // way lands before any later stop or goto, and a command whose sender lost the mount in the meantime is never
    // sent. This is what the join of the old slew body used to give. Call with `lock` held; it is released around
    // `fn` (the exchanges, decision 0016 rule 1) and held again on return or throw. `owns` is tested under mutex_ in
    // the same step that takes the gate, so there is no gap between the check and the send. Returns false, with `fn`
    // not run, when `owns` is false. The gate is held for one command group only, never across a wait or a read.
    // A pulse chunk (and a pulse's first write) queues behind a stop or GOTO exchange already on the wire, which can
    // last a full transaction timeout on a slow link: the chunk is late, never lost, and it is sent only if its claim
    // still holds once the gate frees (accepted; a hardware-timed chunk that goes out late just ends the pulse late).
    template <typename Owns, typename Fn>
    bool send_motion_locked(std::unique_lock<std::mutex>& lock, Owns&& owns, Fn&& fn) const {
        if (motion_sends_in_flight_ != 0) seams_.send_queued();  // test seam: mutex_ held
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

    // The first command of a slew, Park or FindHome (`home`), through the send gate. #3905, #4014: a refused or lost
    // command ends no jog, so the jogs it replaces are stopped first, in the same step. Throws when a stop was not
    // answered. Returns whether `fn` ran: not for a sender that lost the mount before the command or during the stops.
    template <typename Owns, typename Fn>
    bool send_over_jogs_locked(std::unique_lock<std::mutex>& lock, bool home, Owns&& owns, Fn&& fn) {
        if (!owns()) return false;
        // The jogs end before the command is answered, and FindHome publishes nothing until then.
        struct Starting {
            CelestronTelescopeDriver& driver;
            util::MotionClaim mine;
            ~Starting() {  // mutex_ is held again; a newer command can wait here with its own claim
                if (driver.starting_ && same_claim(*driver.starting_, mine)) driver.starting_.reset();
            }
        } starting{*this, slew_claim_};
        starting_ = slew_claim_;
        std::array<std::optional<util::MotionClaim>, 2> jogs;
        bool sent = false;
        send_motion_locked(
            lock,
            [&] {
                for (const int axis : {0, 1}) {
                    jogs[axis].reset();
                    if (manual_axis_slewing_[axis]) jogs[axis] = move_axis_claim_[axis];
                }
                return owns();
            },
            [&] {
                const bool limit_stop_ignored = (jogs[0] || jogs[1]) && stop_replaced_jogs(jogs);
                {
                    const std::lock_guard<std::mutex> state(mutex_);
                    if (!owns()) return;
                    goto_axes_ = util::MotionOwner::kBothAxes;  // before the reply, which can be lost
                    unstopped_axes_ = 0;                        // goto_axes_ stands for both axes from here on
                    goto_is_home_ = home;
                    tracking_restore_due_ = true;
                }
                try {
                    util::send_new_motion(fn, [this] {
                        const std::lock_guard<std::mutex> state(mutex_);
                        if (!link_lost()) relink_stop_.stop_sent();  // a lost link owes a stop for this motion too
                    });
                } catch (const util::CommandUnanswered&) {
                    // #4396: nothing says that the mount took it, so the axis that ignored its time limit may run on.
                    const std::lock_guard<std::mutex> state(mutex_);
                    if (limit_stop_ignored && !relink_stop_.stop_owed()) relink_stop_.owe(clock_.now());
                    throw;
                }
                sent = true;
            });
        return sent;
    }

    // With mutex_ free, inside the send gate. A newer MoveAxis waits behind the gate, so its jog is not one of these.
    // Returns whether one of the jogs had a time limit whose stop is not verified (#4396).
    bool stop_replaced_jogs(const std::array<std::optional<util::MotionClaim>, 2>& jogs) {
        const std::string stop_error = stop_park_slew_wire();
        if (!stop_error.empty()) {
            throw AlpacaException("the running MoveAxis could not be stopped: " + stop_error,
                                  AlpacaError::DriverException);
        }
        bool limit_stop_ignored = false;
        const std::lock_guard<std::mutex> state(mutex_);
        for (const int axis : {0, 1}) {
            const std::optional<util::MotionClaim>& jog = jogs[axis];
            if (!jog || !same_claim(*jog, move_axis_claim_[axis])) continue;
            limit_stop_ignored = limit_stop_ignored || limit_stop_unverified_locked(axis);
            owe_second_limit_stop_locked(axis);  // until the mount takes the new motion
            end_jog_locked(axis);
        }
        return limit_stop_ignored;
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
            } else if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
                // #4014: the claim would hold on where Slewing stays true (an AbortSlew that failed), and its owner is
                // gone. The jog runs on, and only its cap can report its end.
                motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
            } else if (tracking_restore_due_ && !homing_) {
                // #4014: the claim ended the check of an earlier stop, or a blocking slew, so nothing else would find
                // the end of that motion, or start tracking again (#4068).
                start_stop_check(lock, "Refused start", {}, /*verify_answered=*/true);
            }
            throw;
        }
    }

    // AbortSlew's stop and published state, for a refused start whose claim superseded a body in flight. After
    // a failed stop Slewing reads true while the check sends the stops again: the mount may still be moving.
    void stop_after_refused_start(std::unique_lock<std::mutex>& lock) {
        // initiator_mutex_ is held: no other command can claim or cancel before these stops are sent.
        const std::string stop_error = stop_park_slew(lock, [] { return true; });
        if (stop_error.empty()) {
            set_slewing_locked(false);
            end_stopped_motion_locked();
        } else {  // a jog may still run: it keeps its flag and its cap (#4014)
            ALPACA_LOG_ERROR("Celestron",
                             "stop after refused slew start failed: " + stop_error + "; the mount may still be moving");
        }
        parking_ = false;
        motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
        start_stop_check(lock, "Refused start", stop_error);
    }

    // Ends every pulse's state: the IsPulseGuiding windows and the position holds and corrections they armed
    // (decision 0022 rule 2). AbortSlew, connect, disconnect and claim_slew_locked() (the slews, Park, FindHome) call
    // it.
    void clear_pulse_guiding_locked() {
        for (auto& window : pulse_hold_) {
            window.clear();
        }
        for (auto& window : pg_hold_) {
            window.clear();
        }
        for (auto& window : pg_correction_) {
            window.clear();
        }
    }

    // A later chunk of a pulse did not go out (#3907). Each MC_AUX_GUIDE chunk is hardware-timed, so the mount stops by
    // itself, short of the pulse: IsPulseGuiding raises `error` until the next PulseGuide or a connect, and RA and Dec
    // serve the measured position again, not the one the whole pulse would have reached. A newer command that took the
    // axis owns that state. Call without mutex_.
    void fail_pulse(const util::OperationContext& ctx, const util::MotionClaim& claim, int axis,
                    const std::string& error) {
        ALPACA_LOG_WARN("Celestron", error);
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pulse_owns_locked(ctx, claim)) return;
        const std::size_t axis_index = axis == 1 ? 1 : 0;
        pulse_hold_[axis_index].clear();
        pg_correction_[axis_index].clear();
        pg_hold_[1 - axis_index].clear();
        last_pulse_error_ = error;
    }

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
        auto& protocol = wrapper_;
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
                // Not counted toward link health: it runs only after the alt-az read (and
                // the pier read) above answered on this tick, so a dead link has already
                // failed one of those. Count it if the slow fields are reordered so it runs first.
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

    // Connect publishes Connected only after polled_.start() has a seed frame. Disconnect clears Connected under
    // this mutex before resetting the frame. The module checks link loss and fault when it delivers the snapshot.
    util::PolledState<PolledFrame>::Reading served_frame_locked() const {
        check_connected();
        return polled_.served();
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
        const int mode = without_lock(lock, [this] { return wrapper_.get_tracking_mode(); });
        polled_.write([mode](PolledFrame& held) { held.tracking_mode = mode; });
        return mode;
    }

    // The age of the state DeviceState serves: how long ago the poll measured it, on the task clock. Takes only the
    // snapshot's own mutex.
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return polled_.age(); }

    // A write that changed what the mount's position means (a slew start, a pulse, a sync): drops the poll in
    // flight so its older sample cannot overwrite what the control path knows. The next poll publishes.
    void drop_poll_in_flight_locked() const {
        polled_.write([](PolledFrame&) {});
    }

    // The tracking mode the control path just commanded, written through so the next read sees it before the
    // next poll runs.
    void set_tracking_mode_cached_locked(int mode) const {
        polled_.write([mode](PolledFrame& frame) { frame.tracking_mode = mode; });
    }

    // The slewing value the control path just decided (a slew started or ended, an abort), written through.
    void set_slewing_locked(bool slewing) const {
        set_slewing_flag_locked(slewing);
        polled_.write([slewing](PolledFrame& frame) {
            frame.slewing = slewing;
            frame.slewing_known = true;
        });
    }

    // A re-read of the mount's slewing flag (the slew-complete and Park loops). Writes only a change: every write
    // drops the poll tick in flight, so a same-value write on each re-read would drop nearly every tick of a GOTO
    // and freeze the position.
    void note_slewing_read_locked(bool slewing) const {
        const auto held = polled_.read();
        if (held && held->value.slewing_known && held->value.slewing == slewing) {
            set_slewing_flag_locked(slewing);
            return;
        }
        set_slewing_locked(slewing);
    }

    // The control path's Slewing flag. Once it reads false the newest slew, Park or FindHome is over for the motion
    // owner, and a PulseGuide is accepted again (#2263); a blocking SlewToCoordinates is over only when it returns.
    // Only the command that owns the mount writes it (decision 0006 rule 6), so the claim it ends is that command's. A
    // failed or deferred stop keeps the flag true, and with it the refusal: the mount may still be moving.
    void set_slewing_flag_locked(bool slewing) const {
        slewing_cached_ = slewing;
        if (!slewing && !(blocking_slew_ && same_claim(*blocking_slew_, slew_claim_))) {
            motion_owner_.finished(slew_claim_);
        }
    }

    // One read of the mount for the control path at the end of a motion (slew landed, park complete, home done), taken
    // with mutex_ free.
    struct Measurement {
        std::optional<Sample> sample;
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
        try {
            measurement.sample = sample_raw(plan);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): an empty sample is what the caller sees
        }
        return measurement;
    }

    Measurement measure_full(std::unique_lock<std::mutex>& lock) const {
        const SamplePlan plan = sample_plan_locked(true);
        return without_lock(lock, [&] { return take_measurement(plan); });
    }

    // Writes a measurement through under mutex_: the control path read the mount now and writes a full frame, so
    // Slewing false is never served beside a mid-motion position. The caller flips Slewing and its other flags in the
    // same locked step. A failed read leaves the position unknown, which the getters refuse until the next poll
    // answers.
    void publish_measurement_locked(const Measurement& measurement) const {
        if (!measurement.sample) {
            polled_.write([](PolledFrame& frame) {
                frame.equatorial_known = false;
                frame.altaz_known = false;
            });
            // Fixed text: the exchange error can carry handset reply bytes (CWE-117). The poll judges the link.
            ALPACA_LOG_WARN("Celestron",
                            "Position read failed at the end of a motion; position unknown until the next poll");
            return;
        }
        // A write, not a publish: a control-path read is not a poll's measurement, so the frame keeps its age, and
        // the write drops a poll that sampled before this read (decision 0010 rule 3).
        polled_.write([&sample = *measurement.sample](PolledFrame& held) { held = decode_sample(sample, held); });
    }

    void publish_measurement(std::unique_lock<std::mutex>& lock) const {
        publish_measurement_locked(measure_full(lock));
    }

    // The first frame, read at the end of a connect with mutex_ free and published as the module's first probe, so the
    // getters have an answer the moment Connect returns. Retry the full sample once so a transient missed Slewing
    // reply does not leave it unknown after Connect (#3230). If the retry fails, still try to seed position.
    // The seed's failures feed no fault latch: the status poll that follows judges the link.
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
            return {sample.ra_hours, sample.dec_degrees};
        } catch (const std::exception&) {
            if (link_faulted()) {
                throw_position_link_fault_locked();
            }
            throw;
        }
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

    // One poll tick for util::PolledState, on the poll thread with no driver lock held. The site read and the sample
    // exchanges run WITHOUT mutex_, so a getter never waits behind a slow link and the module's mutexes are never held
    // across I/O; the frame is decoded here and the module publishes it. So do a FindHome in flight's completion check
    // and the stops of its third failure (decision 0016 rule 1). A throw is a failed tick (the module's fault latch and
    // loss verdict): the sample's, and a site-read timeout's (the tick ends there, one timeout at most, and the link
    // did not answer). nullopt: nothing to publish, because the session ended under the tick. A FindHome completion
    // check that got no answer or a bad reply throws too: it is the FindHome's own failure (its counter) and a
    // failed probe (the module's).
    std::optional<PolledFrame> probe() {
        if (seeding_.load()) {
            return seed_;
        }
        seams_.status_poll_before_tick();  // test seam: no lock held, the pause check below follows it
        // Held for the whole tick, so pausing the poll can wait out a tick already in flight.
        std::lock_guard<std::mutex> tick_lock(status_poll_tick_mutex_);
        // The module checks its own pause flag before probe() runs, so a pause set after that check would still let
        // this tick through. Test seam: a paused driver ticks only for poll_status_now_for_testing's thread. Nothing
        // measured counts as a good probe, which a paused poll body tolerates.
        if (poll_paused_.load() && direct_tick_thread_.load() != std::this_thread::get_id()) {
            return std::nullopt;
        }
        try {
            return probe_tick();
        } catch (...) {
            // Positive evidence (decision 0009 rule 2a): the wrapper saw the serial port gone, in this tick or in an
            // earlier exchange. The loss latches at once, so the poll ends after this tick.
            if (!wrapper_.link_alive()) {
                polled_.lose_link();
            }
            throw;
        }
    }

    // The poll's on_lost(), once per loss: the stamp (decision 0009 rule 3, the task clock) and the transport release.
    void release_lost_link() {
        link_lost_at_.note(clock_.now());
        wrapper_.disconnect();
    }

public:
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

private:
    // True when the session ended under the tick (nothing to measure). A port the wrapper released throws instead, so
    // probe()'s catch latches the loss in this tick, not on the next one.
    bool session_gone_locked() const {
        if (!connected_) {
            return true;
        }
        if (link_lost()) {
            throw AlpacaException("Celestron mount link lost during the poll", AlpacaError::NotConnected);
        }
        return false;
    }

    // #3306: asks the motor of the axis a GOTO or FindHome still drives after a jog took the other one whether that
    // motion is done (MC_SLEW_DONE, or MC_LEVEL_DONE for FindHome), with mutex_ free; a done axis ends the refusal. A
    // failed read keeps it: the next tick asks again. While a slew, Park or FindHome runs, its own landing ends it. A
    // GOTO in the send gate may not have reached the motor yet, so its answer would be about the motion before.
    void probe_leftover_axis() {
        util::MotionClaim watch;
        bool home = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (goto_axes_ == 0 || motion_owner_.slew_running() || motion_sends_in_flight_ != 0) return;
            watch = motion_owner_.observe(goto_axes_);
            home = goto_is_home_;
        }
        bool done = true;
        try {
            auto& protocol = wrapper_;
            for (const int axis : {0, 1}) {
                if ((watch.axes & util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis)) == 0) continue;
                done = done && (home ? protocol.is_level_done(axis) : protocol.is_slew_done(axis));
            }
        } catch (const std::exception&) {
            done = false;  // still driven until a read says done
        }
        seams_.leftover_axis_read();
        std::lock_guard<std::mutex> lock(mutex_);
        if (done && !lost_locked(watch)) goto_axes_ = 0;
    }

    std::optional<PolledFrame> probe_tick() {
        const int tick = probe_tick_++;
        SamplePlan plan;
        bool read_site = false;
        bool check_home = false;
        util::MotionClaim home_claim;
        SamplePlan home_plan;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (session_gone_locked()) {
                return std::nullopt;
            }
            check_home = homing_;
            home_claim = slew_claim_;  // while homing_, the FindHome's own or that of a start which was refused
            home_plan = sample_plan_locked(true);
        }
        retry_pending_stop();
        if (check_home) {
            // A FindHome in flight is completed here, not by a getter. The exchanges (the completion check, the
            // position read when it is done, and the stops of a third failure) run with mutex_ free; the result is
            // published under it only if the same FindHome is still on.
            const HomeProbe home = probe_homing_complete();
            std::optional<Measurement> landed;
            if (home.done) {
                landed = take_measurement(home_plan);
            }
            std::string failure;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (session_gone_locked()) {
                    return std::nullopt;
                }
                if (homing_ && !lost_locked(home_claim)) {
                    failure = apply_home_probe_locked(home, landed);
                    // #2823: a home still running at util::kMaxHomeSearchDuration fails, and its stop is verified.
                    if (failure.empty() && homing_ && clock_.now() - home_started_at_ >= util::kMaxHomeSearchDuration) {
                        failure = "FindHome did not end within " +
                                  std::to_string(util::kMaxHomeSearchDuration.count()) + " s; the driver stopped it";
                    }
                    if (!failure.empty()) {
                        begin_home_failure_locked(failure);
                    }
                }
            }
            if (!failure.empty()) {
                // The three stop exchanges go out only while no newer initiator owns the mount.
                send_failure_stop(home_claim, failure, true);
            }
            if (home.error) {
                // A check that got no answer or a bad reply is a failed probe (decision 0010 rule 7: nullopt means
                // the device answered): the FindHome's counter above has judged it, and the module counts it too.
                // No second timeout in this tick (Disconnect waits for the tick) and no sample.
                // A claim superseded meanwhile makes this throw harmless: the frame is the mount's, the stops were
                // skipped.
                throw AlpacaException("Celestron FindHome completion check failed (no answer or a bad reply)",
                                      AlpacaError::DriverException);
            }
        }
        probe_leftover_axis();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (session_gone_locked()) {
                return std::nullopt;
            }
            plan = sample_plan_locked(tick % kSlowPollEvery == 0);
            // The control path owns the Slewing value while it moves the mount itself.
            plan.read_slewing = !(parking_ || slew_.running() || homing_ || manual_axis_slewing_[0] ||
                                  manual_axis_slewing_[1] || slew_hold_.active(clock_.now()));
            read_site = !site_info_valid_ && plan.full && site_read_due_locked();
        }
        seams_.status_poll_after_plan();  // test seam: the tick has its plan, mutex_ is free
        if (read_site) {
            std::optional<LocationInfo> site;
            try {
                site = wrapper_.get_location();
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the null site below fails the tick
            }
            std::lock_guard<std::mutex> lock(mutex_);
            if (session_gone_locked()) {
                return std::nullopt;
            }
            if (!site) {
                // It timed out: no second timeout in this tick, retried after kSitePollRetryDelay.
                throw AlpacaException("Celestron site read failed", AlpacaError::DriverException);
            }
            // A client's SiteLatitude/SiteLongitude write that landed during the read wins over the older value.
            if (!site_info_valid_) {
                site_latitude_cached_ = site->latitude_degrees;
                site_longitude_cached_ = site->longitude_degrees;
                site_info_valid_ = true;
            }
        }
        const auto began = clock_.now();
        const Sample sample = sample_raw(plan);
        seams_.status_poll_after_sample();
        std::lock_guard<std::mutex> lock(mutex_);
        if (session_gone_locked()) {  // a hangup a slow field swallowed in the sample is still a lost link
            return std::nullopt;
        }
        // Slewing is read only while the driver runs no motion.
        if (const auto& slewing = sample.slewing) {
            relink_stop_.note_poll(*slewing, {sample.ra_hours, sample.dec_degrees}, began);
        }
        const auto previous = polled_.read();
        return decode_sample(sample, previous ? previous->value : PolledFrame{});
    }

    // Test seam: mutex_ is released only when the hook names a function for this step, so a production run is
    // unchanged.
    void run_slew_body_hook(std::unique_lock<std::mutex>& lock, const util::OperationContext& ctx,
                            SlewBodyStep step = SlewBodyStep::Dispatched) const {
        if (const SlewBodyHook hook = seams_.slew_body(step)) {
            without_lock(lock, [&] { hook([&ctx] { return ctx.stop_reason(); }); });
        }
    }

    // Call without mutex_ held: the probe takes mutex_.
    void stop_status_poller() { polled_.stop_and_join(); }

public:
    // Returns once no poll-body tick is in flight, and a tick that starts after it measures nothing (probe() reads
    // poll_paused_ under the tick mutex), so a case that pauses the poll then counts mount transactions without a
    // tick started before the pause adding to them. The pause survives a relink: set_connected(true) does not clear
    // it, so a case that reconnects unpauses before it expects the body to tick.
    void set_status_poll_paused_for_testing(bool paused) {
        poll_paused_.store(paused);
        polled_.pause_for_testing(paused);
        std::lock_guard<std::mutex> drain(status_poll_tick_mutex_);
    }

    // One full tick on the calling thread, paused or not, with the loss close that follows it. False when the link is
    // lost.
    bool poll_status_now_for_testing() {
        probe_tick_ = 0;
        direct_tick_thread_.store(std::this_thread::get_id());
        polled_.poll_now_for_testing();
        direct_tick_thread_.store(std::thread::id());
        return !link_lost();
    }

    // The hook and spawn seams, for nexstar_seams_for_testing().
    CelestronTelescopeSeams& seams() { return seams_; }

private:
    bool link_faulted() const { return !polled_.fault().empty(); }

    [[noreturn]] void throw_position_link_fault_locked() const {
        throw AlpacaException("Celestron mount communications compromised: " + polled_.fault(),
                              AlpacaError::DriverException);
    }

    // Rate getters must not queue behind the coarse state lock's device exchanges.
    void throw_if_link_faulted() const {
        if (link_faulted()) {
            throw_position_link_fault_locked();
        }
    }

    // The getter serves in-flight command state or the polled snapshot under mutex_.
    bool get_slewing_locked() const {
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
        // A blocking slew is a slew until its call returns, the settle time included. An AbortSlew, a motion command, a
        // connect or a disconnect takes the claim and so ends it.
        if ((blocking_slew_ && !lost_locked(*blocking_slew_)) || (starting_ && !lost_locked(*starting_))) {
            return true;
        }
        // The async body owns its completion polling; a getter serves its
        // published state instead of competing for a second wire read.
        if (slew_.running() || abort_verify_.running()) {  // abort_verify_: Slewing holds until the stop verifies
            return slewing_cached_;
        }
        if (slew_hold_.active(clock_.now()) || homing_) {
            return true;  // homing: the status poll checks for completion
        }
        const auto reading = served_frame_locked();
        if (!reading.value.slewing_known) {
            // The connect-time query failed; no guess is served until a poll (or the control path) answers.
            throw AlpacaException("Celestron mount state is not available yet: the slewing flag has not been answered",
                                  AlpacaError::DriverException);
        }
        return reading.value.slewing;
    }

    // `claim` is the slew or Park this read serves: the blocking slew's wait passes its own, the Park hook its own, so
    // the read knows it owns the mount from what it was given, not from a comment. It is compared with the owner after
    // the read (lost_locked()), which stays lost for good after any later claim or cancel: never call this from the
    // status poll with a stale claim, or slewing_cached_ freezes.
    bool poll_hardware_slewing(std::unique_lock<std::mutex>& lock, const util::MotionClaim& claim) {
        // The claim and the GOTO dispatch cleared the home and manual-axis flags. Only a newer claim can set them
        // again. Check that claim before touching the wire; the caller drops any superseded result.
        if (lost_locked(claim)) return slewing_cached_;
        bool was_slewing = slewing_cached_;
        const bool hc_slewing = hc_available_;
        std::optional<Measurement> landed;
        bool hardware_slewing = false;
        // The read runs with mutex_ free: a newer motion command (AbortSlew, MoveAxis, Park, a new slew) may take the
        // mount meanwhile, and its state is then not this read's to change.
        const util::MotionClaim& generation = claim;
        try {
            const SamplePlan landed_plan = sample_plan_locked(true);
            std::tie(hardware_slewing, landed) = without_lock(lock, [&] {
                auto& protocol = wrapper_;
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
                // Test seam: a newer motion command lands before the read is applied.
                seams_.slewing_read(SlewingReadStep::Status);
                return std::make_tuple(slewing, measurement);
            });
            if (lost_locked(generation)) {
                return slewing_cached_;  // superseded: the newer motion owns the published state
            }
            note_slewing_read_locked(hardware_slewing);
            slew_status_poll_failures_ = 0;
        } catch (const std::exception& ex) {
            if (lost_locked(generation)) {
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

    HomeProbe probe_homing_complete() {
        try {
            auto& protocol = wrapper_;
            const bool ra_done = protocol.is_level_done(0);
            const bool dec_done = protocol.is_level_done(1);
            return {ra_done && dec_done, std::nullopt};
        } catch (const std::exception& ex) {
            return {false, std::string(ex.what())};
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
                goto_axes_ = 0;
                end_tracking_restore_locked();  // a mount that tracks leaves its home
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

    // The gate's state checks in NexStar's words (#2258). `guide_port`: PulseGuide's port check after the connection.
    struct GateChecks {
        const CelestronTelescopeDriver& driver;
        const char* who = nullptr;
        bool guide_port = false;

        void check_connected() const {
            driver.check_connected();
            if (guide_port && !driver.has_autoguider_port_) {
                throw AlpacaException("PulseGuide not supported — no autoguider port detected",
                                      AlpacaError::MethodNotImplemented);
            }
        }
        void check_not_parked(bool /*stop*/) const { driver.check_not_parked_locked(who); }
        void check_no_fault() const { driver.throw_if_link_faulted(); }
    };
    // PulseGuide's (#3909): the mode the driver holds, and the mount is not asked. During a motion of this driver
    // it is no answer; such a pulse is refused, or accepted, for the motion.
    struct PulseGateChecks : GateChecks {
        void check_tracking() const {
            if (driver.motion_owner_.slew_running() || driver.manual_axis_slewing_[0] ||
                driver.manual_axis_slewing_[1]) {
                return;
            }
            if (const auto held = driver.polled_.read(); held && held->value.tracking_mode == 0) {
                throw AlpacaException(std::string(who) + " requires Tracking to be true",
                                      AlpacaError::InvalidOperation);
            }
        }
    };
    // A slew's Tracking check may release the held mutex_ `lock` to ask the mount. This type cannot be built without
    // the lock, so a missing lock does not compile (#2415).
    struct SlewGateChecks : GateChecks {
        std::unique_lock<std::mutex>& lock;

        void check_tracking() const { driver.check_tracking_for_slew(lock, who); }
    };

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

    // #3204: the park target while SetPark was never called, computed at each Park so it never depends on where the
    // mount was. The handset GoTo takes RA and Dec, so both defaults are converted at the current sidereal time.
    // An Alt-Az mount parks at Az 0, Alt 0, the north point of the horizon: hour angle 12 h below the north pole north
    // of the equator, hour angle 0 south of it. Any other mount, a model the driver cannot name included, parks at the
    // visible celestial pole, stopping kDefaultParkDecDegrees short of it, at hour angle +/-6 h: there the dec axis
    // lies in the meridian plane, which is the counterweight-down home (kHomeHourAngleOffsetHours in the Sky-Watcher
    // direct driver). The sign follows the side of pier the mount reports, so check_goto_pier_side() sees no flip to
    // refuse. The last value is true for Az 0, Alt 0, a target that the sky moves away from (#4114).
    std::tuple<double, double, bool> default_park_target(std::unique_lock<std::mutex>& lock) {
        std::optional<AlignmentMode> alignment;
        try {
            alignment = alignment_mode_locked();
        } catch (const AlpacaException&) {  // NOLINT(bugprone-empty-catch): an unknown model parks equatorial
        }
        const bool have_site = ensure_site_info_cached(lock);
        check_connected();
        if (!have_site) {
            ALPACA_LOG_WARN("Celestron",
                            "Park: no site is known, so the default park position (the celestial pole, or Az 0, "
                            "Alt 0 on an Alt-Az mount) cannot be computed; parking at the current position");
            return std::tuple_cat(measure_equatorial(lock), std::make_tuple(false));
        }
        if (alignment == AlignmentMode::AltAz) {
            return std::tuple_cat(altaz_park_target_locked(), std::make_tuple(true));
        }
        const double lst = park_sidereal_hours_locked();
        // The same live pier read as check_goto_pier_side(), so the gate always finds the side it reads.
        const char hw_side = hc_available_ ? without_lock(lock, [this] { return wrapper_.get_pier_side(); }) : '0';
        check_connected();
        const double hour_angle = hw_side == 'E' ? -6.0 : 6.0;
        return {util::wrap_hours(lst - hour_angle),
                site_latitude_cached_ < 0.0 ? -kDefaultParkDecDegrees : kDefaultParkDecDegrees, false};
    }

    // The instant SiderealTime and the pier gate use, so the target sits where the mount's clock puts it (#3426).
    double park_sidereal_hours_locked() const {
        return util::local_sidereal_hours(sidereal_instant_locked(), site_longitude_cached_);
    }

    // The RA and Dec of Az 0, Alt 0 now. The caller has a site.
    std::pair<double, double> altaz_park_target_locked() const {
        const double lst = park_sidereal_hours_locked();
        const double latitude = site_latitude_cached_;
        return latitude >= 0.0 ? std::make_pair(util::wrap_hours(lst - 12.0), 90.0 - latitude)
                               : std::make_pair(util::wrap_hours(lst), 90.0 + latitude);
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
            // The wrapper formats two unsigned wire bytes as decimal major.minor.
            const auto& firmware = mount_firmware_version_;
            if (firmware == "3.1" || firmware == "3.2" || firmware == "3.3" || firmware == "3.4") {
                return south ? 2 : 1;
            }
        }
        return south ? 3 : 2;
    }

    // Return whether the site is available. Retry a missing site at most once per interval with mutex_ free
    // for the exchange. A client site write during that read wins.
    bool ensure_site_info_cached(std::unique_lock<std::mutex>& lock) const {
        if (site_info_valid_) return true;
        const auto now = clock_.now();
        if (last_site_info_attempt_ != util::TaskClock::clock::time_point::min() &&
            (now - last_site_info_attempt_) < kSiteInfoRetryDelay) {
            return false;
        }
        last_site_info_attempt_ = now;
        const auto info = without_lock(lock, [this] {
            try {
                return std::optional<LocationInfo>(wrapper_.get_location());
            } catch (...) {
                return std::optional<LocationInfo>();
            }
        });
        if (connected_ && info && !site_info_valid_) {
            site_latitude_cached_ = info->latitude_degrees;
            site_longitude_cached_ = info->longitude_degrees;
            site_info_valid_ = true;
        }
        return site_info_valid_;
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
        return wrapper_.get_location();
    }

    // Centralized pier-safety gate used by both sync and async slew paths.
    // Called with mutex_ held; the alignment query runs with it free. Throws if the slew must be refused.
    void check_slew_safety(std::unique_lock<std::mutex>& lock, const char* context) const {
        bool aligned = false;
        std::string aligned_detail;
        try {
            aligned = without_lock(lock, [this] { return wrapper_.is_aligned(); });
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
    // cache follows a committed send: the mount was told, whoever owns the slot by now. A client's Tracking write that
    // lands while this waits for the gate changes the cached mode and wins: the old mode is not sent after it (#3921).
    void restore_tracking_after_slew(std::unique_lock<std::mutex>& lock, const std::function<bool()>& owns) {
        const int mode = tracking_mode_for_control(lock);
        if (mode == 0) {
            return;
        }
        const auto still_wanted = [this, &owns, mode] {
            const auto frame = polled_.read();
            return owns() && frame && frame->value.tracking_mode == mode;
        };
        if (send_motion_locked(lock, still_wanted, [this, mode] { wrapper_.set_tracking_mode(mode); })) {
            set_tracking_mode_cached_locked(mode);
        }
    }

    // `owns` is tested before the read and again before the measurement is committed: a measurement taken by a slew
    // that lost the mount meanwhile is dropped (decision 0006 rule 6).
    void learn_ra_offset(std::unique_lock<std::mutex>& lock, double target_ra, const std::function<bool()>& owns) {
        if (!owns()) {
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

    // #2767: the forced flip drives both motors with MC_GOTO_FAST, past the handset's own GOTO and its limits, and has
    // no rig evidence yet. A GoTo that needs it is refused before the claim: nothing is sent and nothing is published.
    [[noreturn]] static void refuse_forced_flip(const char* member) {
        throw AlpacaException(std::string(member) +
                                  " refused: the target needs a forced meridian flip through the motor pass-through, "
                                  "which is disabled pending validation",
                              AlpacaError::InvalidOperation);
    }

    // Returns true when the handset may choose a different pier side and the landing must confirm its actual side.
    bool check_goto_pier_side(std::unique_lock<std::mutex>& lock, double ra, double dec, const char* member,
                              bool allow_handset_flip) {
        if (!hc_available_) return false;
        const bool have_site = ensure_site_info_cached(lock);
        check_connected();
        if (!have_site) return false;
        const char hw_side = without_lock(lock, [this] { return wrapper_.get_pier_side(); });
        check_connected();
        const int current = hw_side == 'W' ? 0 : (hw_side == 'E' ? 1 : -1);
        if (current < 0) return false;

        const double lst = util::local_sidereal_hours(sidereal_instant_locked(), site_longitude_cached_);
        const int destination = util::pier_side_for_hour_angle(util::shortest_ra_delta_hours(lst, ra));
        if (destination == current) return false;
        // The CGX handset handled both directions on the northern rig (#3231). CGX and CGX-L use the handset's
        // normal GoTo and limits. Park and other models retain the guard against a forced motor flip.
        const bool cgx_family = mount_model_id_ == 23 || mount_model_id_ == 24;
        if (!allow_handset_flip || !cgx_family || site_latitude_cached_ <= 0.0) refuse_forced_flip(member);
        const double altitude = util::alt_az_from_ra_dec(ra, dec, lst, site_latitude_cached_).first;
        if (altitude < 0.0) {
            throw AlpacaException("NexStar handset GoTo refused: cross-pier target is below the horizon",
                                  AlpacaError::InvalidOperation);
        }
        return true;
    }

    // The blocking slew's and the park's dispatch. The blocking slew's caller holds the initiator lock. The park
    // body runs on the slot thread without it; that is safe because every initiator that replaces motion claims the
    // slot first (claim_slew_slot_locked()), so a park body that was taken over finds `still_mine` false after each
    // exchange and writes nothing, and its goto passes the send gate only while it still owns the mount.
    // Each caller has already asked the alignment (check_slew_safety()). The blocking slew asks before its claim: a
    // refusal after it would leave the motion it took over with no stop and no bound (#3921).
    // `still_mine` is tested under mutex_ in code order: after the park body's pier read, at the gate, and after the
    // goto. A superseded body returns without writing further. A pier read that throws puts the stored errors back.
    void do_slew_to_coordinates(std::unique_lock<std::mutex>& lock, double ra, double dec,
                                const util::OperationContext* body_ctx, const std::function<bool()>& still_mine) {
        util::validate_ra_dec(ra, dec, "SlewToCoordinates");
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

        // The flip decision's pier read runs before any GOTO byte can go out: when it throws, what the publish below
        // overwrote goes back (decision 0022 rule 2). Slewing reads what the client was served before the call (the
        // snapshot's frame, which a poll may have set from the mount, not slewing_cached_), and the hold of an earlier
        // GOTO this call superseded keeps its own end instead of a fresh 8 s. The stored motion errors come back too: a
        // read that throws sends nothing, so a stored failure (a failed AbortSlew stop) stays what Slewing raises. The
        // poll failure counters stay reset, as they are at every claim. A GOTO send that throws is handled at the send
        // below. The Park body's failure path (fail_park) then ends its own state as before.
        const auto prev_frame = polled_.read();
        const bool prev_slewing_cached = slewing_cached_;
        const util::HoldWindow prev_hold = slew_hold_;
        const std::string prev_slew_error = last_slew_error_;
        const std::string prev_home_error = last_home_error_;
        const auto roll_back_locked = [&] {
            if (!connected_ || !still_mine()) {
                return;  // a newer owner (or the disconnect) has the state
            }
            set_slewing_flag_locked(prev_slewing_cached);
            if (prev_frame) {
                polled_.write([&prev_frame](PolledFrame& frame) {
                    frame.slewing = prev_frame->value.slewing;
                    frame.slewing_known = prev_frame->value.slewing_known;
                });
            }
            slew_hold_ = prev_hold;
            last_slew_error_ = prev_slew_error;
            last_home_error_ = prev_home_error;
        };

        drop_poll_in_flight_locked();
        set_slewing_locked(true);
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that retries a rejected goto (even via the blocking SlewToCoordinates)
        // must not be told the OLD goto failed. A pier read that throws below puts
        // the stored errors back (roll_back_locked).
        clear_motion_errors_locked();
        slew_hold_.arm(clock_.now(), std::chrono::seconds(8));

        if (body_ctx != nullptr) {
            // A hand-pad motion can change pier side after Park returned and before its worker sends the GOTO.
            try {
                check_goto_pier_side(lock, ra, dec, "Park", /*allow_handset_flip=*/false);
            } catch (...) {
                roll_back_locked();
                throw;
            }
        }
        if (!still_mine()) {
            return;
        }
        const bool hc = hc_available_;
        const bool precise = use_precise_commands_;
        // Test seam: an initiator lands between the flip decision and the GOTO. mutex_ is released only for a hook.
        if (const auto run = seams_.slew_dispatch()) without_lock(lock, run);
        bool sent = false;
        try {
            sent = send_over_jogs_locked(lock, /*home=*/false, still_mine, [&] {
                auto& protocol = wrapper_;
                if (hc) {
                    protocol.goto_ra_dec_raw(ra_raw_target, dec_raw_target, precise);
                } else {
                    protocol.mc_goto_fast(0, ra_raw_target);
                    protocol.mc_goto_fast(1, dec_raw_target);
                }
            });
        } catch (const std::exception& ex) {
            if (body_ctx == nullptr) {  // the Park body's fail_park stops the mount itself
                stop_after_failed_goto_locked(lock, std::string("SlewToCoordinates GOTO failed: ") + ex.what());
            }
            throw;
        }
        if (!sent) {
            return;
        }
        if (body_ctx != nullptr) {
            run_slew_body_hook(lock, *body_ctx);  // test seam: the GOTO is out, mutex_ is free (Park body only)
        }
        if (!still_mine()) {
            return;
        }
        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        parked_ = false;
        at_home_ = false;
    }

    // #2409, the shared landing gate (util::LandingGate): after the mount reports a GOTO done, its position is read
    // every `wait` (util::kStopVerifyPollInterval, mutex_ released by `wait`, false to give up) until two reads show it
    // still; one that came to rest more than util::kLandingFarMissArcsec from the target did not land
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
                           std::to_string(static_cast<long>(util::landing_miss_arcsec(reading.position, target))) +
                           " arcsec from the target (limit " +
                           std::to_string(static_cast<long>(util::kLandingFarMissArcsec)) +
                           " arcsec): the mount did not reach it";
                case util::Landing::Settling:
                    break;
            }
            if (clock_.now() >= give_up_at) {
                return std::string(kSlewNoRestText);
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
    // Returns false when a concurrent motion command took or cancelled the slew's claim `mine` while the lock was
    // released (the slew was superseded).
    bool wait_for_slew_complete(std::unique_lock<std::mutex>& lock, const util::MotionClaim& mine, double target_ra,
                                double target_dec, bool verify_pier) {
        const auto timeout = std::chrono::seconds(120);
        auto start = clock_.now();
        const auto start_grace = std::chrono::seconds(2);
        bool saw_slewing = false;
        auto sleep_unlocked = [&](std::chrono::milliseconds d) {
            without_lock(lock, [&] { clock_.sleep_for(d); });
            // The mount may have been disconnected while the lock was released.
            check_connected();
        };
        while (true) {
            if (lost_locked(mine)) {
                return false;
            }
            bool slewing = poll_hardware_slewing(lock, mine);
            // cppcheck-suppress identicalConditionAfterEarlyExit
            if (lost_locked(mine)) {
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
                fail_blocking_slew_locked(lock, "Slew timed out after 120s", mine, /*verify_stop=*/true);
                throw AlpacaException("Slew timed out");
            }
            sleep_unlocked(std::chrono::milliseconds(250));
        }
        goto_axes_ = 0;  // read as done above, under this claim
        std::optional<std::string> landing;
        try {
            landing = await_landing(lock, target_ra, target_dec, start + timeout, [&] {
                sleep_unlocked(std::chrono::duration_cast<std::chrono::milliseconds>(util::kStopVerifyPollInterval));
                return !lost_locked(mine);
            });
        } catch (const AlpacaException& ex) {
            if (ex.error_code() == AlpacaError::NotConnected) throw;
            landing = std::string("Slew completion handling failed: ") + ex.what();
        } catch (const std::exception& ex) {
            landing = std::string("Slew completion handling failed: ") + ex.what();
        }
        if (!landing || lost_locked(mine)) {
            return false;
        }
        if (!landing->empty()) {
            fail_blocking_slew_locked(lock, *landing, mine, /*verify_stop=*/*landing == kSlewNoRestText);
            throw AlpacaException(*landing, AlpacaError::DriverException);
        }
        // The position is read first; Slewing then flips beside it in one locked step.
        const SamplePlan plan = sample_plan_locked(true);
        const Measurement landed = without_lock(lock, [&] {
            const auto reading = take_measurement(plan);
            seams_.slewing_read(SlewingReadStep::BlockingLanding);
            return reading;
        });
        if (lost_locked(mine)) {
            return false;
        }
        if (verify_pier && !has_landing_pier(landed)) {
            fail_blocking_slew_locked(lock, kPierLandingNotVerified, mine, /*verify_stop=*/false);
            throw AlpacaException(kPierLandingNotVerified, AlpacaError::DriverException);
        }
        publish_measurement_locked(landed);
        set_slewing_locked(false);
        slew_hold_.clear();
        return true;
    }

    int device_number_;
    // This entry's own link (#3906): nothing sent, stopped or closed here can reach another entry's mount. mutable:
    // a getter's read is an exchange too.
    mutable CelestronProtocolWrapper wrapper_;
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
    mutable bool parked_;
    mutable bool at_home_;
    mutable bool homing_ = false;
    util::TaskClock::clock::time_point home_started_at_{};  // #2823: when MC_LEVEL_START went out; under mutex_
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
    mutable util::HoldWindow slew_hold_;  // under mutex_; Slewing's 8 s hold from a GOTO's start (decision 0022)
    mutable bool manual_axis_slewing_[2] = {false, false};
    // #4029: per axis, the running jog had an earlier time limit whose stop no check has verified; mutex_. Read it with
    // limit_stop_unverified_locked().
    std::array<bool, 2> limit_stop_unverified_{};
    // #2409: a Connect or a Disconnect over a lost link (#3738) found driver motion under way; the next
    // connect_session() that opens the port sends the stops before anything else. #4029: a stop of this session is owed
    // too, from its start_stop_check() (a home search's from its send) until the check verifies it. Kept across a
    // failed open and a Disconnect, since the mount may still be moving then too, and kept when the stop fails, whether
    // the Connect then completes or not; only a verified stop, polls of a mount at rest (note_poll()) or an accepted
    // GOTO, Park or FindHome end it. Under mutex_, but for connect_session(), which reads it with every other user kept
    // out.
    mutable util::RelinkMotionStop relink_stop_;
    // #2409: the claim of each axis's running MoveAxis, so the cap's stop (move_axis_cap_hooks()) acts only
    // while that MoveAxis still owns the axis. Under mutex_.
    mutable util::MotionClaim move_axis_claim_[2];
    std::string mount_firmware_version_;
    // Web-UI firmware copy, guarded by its own narrow mutex (not mutex_) so the
    // get_device_firmware() poll never blocks on the coarse connect lock.
    mutable std::mutex firmware_mutex_;
    std::string firmware_cache_;
    bool hc_available_ = true;
    int mount_model_id_;
    std::string mount_model_name_;
    bool use_precise_commands_;
    std::atomic<int> slew_settle_time_seconds_{0};

    std::optional<double> pending_site_latitude_;
    std::optional<double> pending_site_longitude_;
    std::optional<double> pending_site_elevation_;
    bool sync_time_on_connect_;
    const CelestronAlignmentSetting alignment_setting_;  // fork geometry from the device config (#860)
    GuideRate guide_rate_{};
    // IsPulseGuiding per axis (0 RA, 1 Dec): the pulse plus the completion delay (decision 0022).
    std::array<util::HoldWindow, 2> pulse_hold_{};
    std::string last_pulse_error_;  // under mutex_; why the last pulse ended short (fail_pulse()), else empty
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

    // A pulse holds the other axis's position at its pre-pulse value (pg_hold_, indexed by axis) and serves the
    // pulsed axis's expected position once (pg_correction_), each until its window ends.
    std::array<util::HoldWindow, 2> pg_hold_{};
    mutable std::array<util::HoldWindow, 2> pg_correction_{};
    mutable double pg_hold_ra_hours_ = 0.0;
    mutable double pg_hold_dec_degrees_ = 0.0;

    mutable double pg_ra_baseline_hours_ = 0.0;
    mutable double pg_ra_expected_delta_hours_ = 0.0;
    mutable double pg_dec_baseline_degrees_ = 0.0;
    mutable double pg_dec_expected_delta_degrees_ = 0.0;
    mutable bool sync_completed_this_session_ = false;
    bool has_ra_switch_ = false;
    bool has_dec_switch_ = false;
    bool has_gps_ = false;
    bool has_focuser_ = false;
    std::vector<CelestronProtocolWrapper::BusDevice> detected_devices_;
    bool park_position_set_ = false;
    mutable bool parking_ = false;  // park task in flight (Slewing true, AtPark false)
    bool park_stopped_tracking_ = false;  // the park in flight sent its tracking stop (#3109)
    int park_stopped_mode_ = 0;           // the mode that stop ends, from its send on
    mutable int aborted_park_mode_ = 0;   // #4068: that mode, which an AbortSlew of the park gives back; 0 when none
    double park_ra_hours_ = 0.0;
    double park_dec_degrees_ = 0.0;
    double ra_slew_offset_hours_ = 0.0;
    int ra_offset_samples_ = 0;
    int ra_offset_model_id_ = -1;
    // The per-axis motion owner (#2263): under mutex_ every motion command claims the axes it moves (a slew, Park or
    // FindHome both, a moving MoveAxis or a PulseGuide its own) and every stop cancels its axes. A body or a waiting
    // initiator holds a util::MotionClaim and has lost the mount once lost_locked() says so.
    mutable util::MotionOwner motion_owner_;
    // The newest slew, Park or FindHome claim; mutex_. The poll's home check, poll_hardware_slewing() and fail_home()
    // read it as the claim of the operation they serve.
    util::MotionClaim slew_claim_;
    // What can move an axis (#3306, #4014): manual_axis_slewing_ says that a MoveAxis may drive it, goto_axes_ (axis
    // bits) that a GOTO or home search which went out may drive it, and a slew claim says only who sends next, never
    // what moves. A bit of goto_axes_ ends once the check of a stop read the mount as still, the motion was read as
    // done, a MoveAxis took the axis (its jog flag stands for the axis from then on) or the session is over with no
    // stop owed; not when a newer slew claims the axes, nor when a stop is sent or answered: the mount can answer a
    // stop and move on. A PulseGuide on such an axis is refused, and any MoveAxis stop then stops both axes, as during
    // the GOTO (#2458). mutex_; `goto_is_home_` says that the motion is a home search. The poll reads its end with
    // MC_LEVEL_DONE, and that of a GOTO with MC_SLEW_DONE. A home search that was stopped may never report its end
    // (TODO: not measured on a mount), so the check of a stop ends it: start_stop_check() starts one after every stop
    // of both axes while the search is recorded here, and a PulseGuide, whose claim would end that check, is refused on
    // both axes while it runs. An Unpark with no Park in flight sends no stop and starts no check.
    mutable std::uint8_t goto_axes_ = 0;
    // #3921: the axis (as a bit) that may still run beside a MoveAxis on the other one, because the mount never
    // answered the stop of both axes before that MoveAxis. An answered stop of the axis, or a MoveAxis or GOTO that
    // takes it, ends the bit. No read does: the axis runs at a rate, and MC_SLEW_DONE then reads done. mutex_.
    mutable std::uint8_t unstopped_axes_ = 0;
    mutable bool goto_is_home_ = false;
    // #4068: a GOTO or home search went out, and the driver has not finished it: a GOTO can leave the mount with
    // tracking stopped, whatever tracking mode the hand controller reports. Its own landing restarts tracking and
    // ends this after the settle time, a Park or FindHome ends it on arrival. For one that was stopped, that failed or
    // that a MoveAxis took over, the check of the last stop does both. True whenever goto_axes_ is not 0. mutex_.
    mutable bool tracking_restore_due_ = false;
    // What the stop check watches, from the locked step of the stop's result until the check ends; mutex_. The slot
    // runs later: the body of a failed slew or Park starts it with no initiator lock, so a PulseGuide can come in
    // between.
    std::optional<util::MotionClaim> stop_check_;
    // start_stop_check() holds it from the check that its watch is the newest across abort_verify_.start(), so an older
    // start never supersedes a newer check. Lock order: initiator_mutex_, this, mutex_. No abort_verify_ body, getter
    // or other holder of mutex_ takes it.
    std::mutex stop_check_start_mutex_;
    std::optional<util::MotionClaim> starting_;  // the slew, Park or FindHome inside send_over_jogs_locked()
    // The claim of a blocking SlewToCoordinates from its claim until it returns; mutex_. While it is the newest slew
    // claim, Slewing reads true (get_slewing_locked()) and a published Slewing false does not end it for the owner
    // (set_slewing_flag_locked()).
    std::optional<util::MotionClaim> blocking_slew_;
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
    // initiator_mutex_, the wrapper's per-link lock, mutex_ (leaf), then the AsyncOperation slot and PolledState
    // mutexes. Never taken under mutex_ or by a slew or pulse body.
    std::mutex transition_mutex_;
    // Declared last, initialised last; must outlive the driver (decision 0005).
    util::TaskClock& clock_;
    // Test seams, bound in the constructor; empty in production. Declared before the slots, whose bodies run the hooks.
    CelestronTelescopeSeams seams_;
    // Declared after clock_ (the slots take it) and last, so they are destroyed
    // (and join) before any member their bodies touch. The slew slot carries
    // slew, Park and the completion tails; each axis has its own pulse slot and
    // generation, so a pulse on one axis never supersedes the other's.
    util::OperationGeneration slew_generation_;
    util::AsyncOperation slew_{"Celestron slew", slew_generation_, clock_};
    util::OperationGeneration pulse_generation_[2];
    util::AsyncOperation pulse_ops_[2] = {{"Celestron pulse guide (RA)", pulse_generation_[0], clock_},
                                          {"Celestron pulse guide (Dec)", pulse_generation_[1], clock_}};
    util::OperationGeneration poll_generation_;
    std::mutex status_poll_tick_mutex_;                   // held across one poll-body tick
    std::atomic<bool> poll_paused_{false};                // test seam: see probe()
    std::atomic<std::thread::id> direct_tick_thread_{};   // the thread inside poll_status_now_for_testing, if any
    // open-astro#2419, the host clock re-sync. Bumped under mutex_ by each client UTCDate write inside its own
    // exchange; a re-sync that sees it change since its decision does not write. Atomic so the hook reads it without
    // a lock.
    std::atomic<std::uint64_t> utc_write_generation_{0};
    // Each client UTCDate write and re-sync write takes the next stamp in its own exchange; the last one published
    // (both under mutex_). Only a later stamp publishes, so UTCDate follows the wire order.
    std::uint64_t time_write_sequence_ = 0;
    std::uint64_t published_time_sequence_ = 0;
    // Held across the whole set_connected() and by on_host_clock_changed() (try_lock only) across its check and
    // start(), so a re-sync starts only in a settled connected session and none starts behind a disconnect's join.
    // Lock order: transition_mutex_, this, initiator_mutex_. No body takes it.
    std::mutex clock_resync_gate_mutex_;
    // Decision 0009 rule 3: when the link was lost, on the task clock; consumed by the next Connect. Declared before
    // polled_, whose on_lost() writes it.
    util::LinkLostStamp link_lost_at_;
    // The connect's first probe: it returns `seed_` and publishes it (the seed carries nothing known when the mount
    // did not answer). Set by the connect thread alone, around polled_.start().
    PolledFrame seed_;
    std::atomic<bool> seeding_{false};
    std::atomic<int> probe_tick_{0};  // probe count since construction; a multiple of kSlowPollEvery is a full sample
    // Decision 0010: the polled frame the getters and DeviceState read, with the poll that fills it, the fault latch
    // and the link-loss rule (decision 0009). Loss closes the transport on the poll thread (no autonomous reconnect).
    // Declared after every member the probe touches, so its poll joins before they die, and before the re-sync slot,
    // whose body reads its loss latch.
    mutable util::PolledState<PolledFrame> polled_{
        clock_,
        poll_generation_,
        {kStatusPollPeriod, kLinkFailureThreshold, kSnapshotMaxAge, "Celestron mount"},
        [this] { return probe(); },
        [this] { release_lost_link(); }};
    // A change seen while set_connected() held the gate (owed), and the connect's untrusted-clock warning (#2480).
    util::HostClockWriteGate host_clock_gate_{"Celestron"};
    // Declared last, so it is destroyed (and joins) first: its body touches the members above.
    util::OperationGeneration clock_resync_generation_;
    util::AsyncOperation clock_resync_{"Celestron clock re-sync", clock_resync_generation_, clock_};
    // #2409: AbortSlew's verified stop (verify_abort_stop()). Its own slot, so its start() never reaps a slew body's
    // thread; any claim of the slew slot cancels it. Declared last, so it is destroyed (and joins) first.
    util::OperationGeneration abort_verify_generation_;
    util::AsyncOperation abort_verify_{"Celestron AbortSlew stop check", abort_verify_generation_, clock_};
    // Issue #2651, #3304: the MoveAxis cap of each axis; cancelled from const paths. Declared after everything the
    // bodies touch.
    mutable util::MoveAxisCap move_axis_cap_{"Celestron", clock_, "the driver stopped it"};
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

std::optional<util::TaskClock::clock::time_point> consume_nexstar_link_lost_at_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<CelestronTelescopeDriver&>(driver).consume_link_lost_at_for_testing();
}

CelestronTelescopeSeams& nexstar_seams_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<CelestronTelescopeDriver&>(driver).seams();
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

namespace {
std::function<std::vector<CelestronPortInfo>()> scan_for_testing;
}  // namespace

void set_celestron_scan_for_testing(std::function<std::vector<CelestronPortInfo>()> scan) {
    scan_for_testing = std::move(scan);
}

ConnectionInfo resolve_celestron_serial_auto(int mount_index) {
    auto ports = scan_for_testing ? scan_for_testing() : enumerate_celestron_ports();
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
