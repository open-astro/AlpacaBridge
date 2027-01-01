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

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/command_unanswered.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/host_clock_write_gate.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_owner.h>
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/util/move_axis_cap.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/raw_command_policy.h>
#include <alpacacore/util/slew_settle.h>
#include <alpacacore/util/state_snapshot.h>
#include <alpacacore/util/telescope_command_gate.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/zwo/zwo_mount_identity.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <iomanip>
#include <mutex>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>

namespace alpacacore::vendor::zwo {

namespace {

constexpr double kSiderealRateDegPerSec = 360.0 / 86164.0905;

constexpr double kMaxMoveAxisRateDegPerSec = kSiderealRateDegPerSec * 1440.0;
// A guide-rate readback this close to the sent multiple confirms the write (the wrapper's own match bound).
constexpr double kGuideRateReadbackTolerance = 0.02;
// The ZWO AM limits for the command gate (#2258): the connected check reads the fault, so it runs before parked; a
// MoveAxis stop skips it. set_guide_rate() keeps the "0.10-0.90 x"
// check, which is on the larger axis, and refuses 0 (#2462).
constexpr util::TelescopeCommandLimits kCommandLimits = [] {
    util::TelescopeCommandLimits limits;
    limits.clock_range = util::MountClockRange::Utc2000To2079;
    limits.pulse_guide_order = util::ParkedFaultOrder::FaultFirst;
    limits.pulse_guide_max_ms = kDefaultMaxPulseGuideMs;  // #2292: was a silent clamp to 60 s
    limits.move_axis_axes = 2;
    limits.move_axis_max_rate = kMaxMoveAxisRateDegPerSec;
    // ZWO's stop is |rate| < 1e-9, strictly under: 1e-9 itself stays a move (#2415, #2606).
    limits.move_axis_stop_epsilon = util::kMoveAxisStopBelow1e9;
    limits.move_axis_order = util::ParkedFaultOrder::FaultFirst;
    limits.stop_checks_fault = false;
    limits.slew_order = util::ParkedFaultOrder::FaultFirst;
    limits.sync_order = util::ParkedFaultOrder::FaultFirst;
    limits.guide_rate_ra_min = 0.0;
    limits.guide_rate_dec_min = 0.0;
    limits.texts.pulse_direction = "PulseGuide direction must be 0..3";
    limits.texts.pulse_duration = "PulseGuide duration must be 0 to 60000 ms";
    limits.texts.move_axis_axis = "Axis must be 0 or 1";
    limits.texts.move_axis_rate_not_finite = "Axis rate out of range";
    limits.texts.move_axis_rate_range = "Axis rate out of range";
    limits.texts.guide_rate_not_finite = "GuideRate values must be finite";
    limits.texts.guide_rate_range = "GuideRate must not be negative";
    limits.tracking_rate_max = 2;
    limits.texts.tracking_rate = "TrackingRate must be 0 (sidereal), 1 (lunar), or 2 (solar)";
    return limits;
}();
constexpr double kHoursToDegrees = 15.0;
constexpr double kMinSiteElevationMeters = -300.0;
constexpr double kMaxSiteElevationMeters = 10000.0;
constexpr auto kDefaultSlewTimeout = std::chrono::minutes(15);
constexpr auto kParkMotionSettle = std::chrono::seconds(2);
constexpr auto kPulseGuideHold = std::chrono::milliseconds(500);

// Every Dec offset write takes this bound (#3832): +/-90, as Sync always did; only Sync moves it more than a pulse.
double bound_dec_offset(double degrees) { return std::clamp(degrees, -90.0, 90.0); }

std::int64_t days_from_civil(int year, unsigned month, unsigned day) {
    year -= month <= 2;
    const int era = (year >= 0 ? year : year - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(year - era * 400);
    const unsigned doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return static_cast<std::int64_t>(era) * 146097 + static_cast<std::int64_t>(doe) - 719468;
}

void civil_from_days(std::int64_t days, int& year, unsigned& month, unsigned& day) {
    days += 719468;
    const std::int64_t era = (days >= 0 ? days : days - 146096) / 146097;
    const unsigned doe = static_cast<unsigned>(days - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    year = static_cast<int>(yoe) + static_cast<int>(era) * 400;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    day = doy - (153 * mp + 2) / 5 + 1;
    month = mp + (mp < 10 ? 3 : -9);
    year += (month <= 2);
}

std::chrono::system_clock::time_point to_utc_time_point(const TimeInfo& info) {
    const std::chrono::year_month_day date{std::chrono::year{info.year},
                                           std::chrono::month{static_cast<unsigned>(info.month)},
                                           std::chrono::day{static_cast<unsigned>(info.day)}};
    if (!date.ok() || info.hour < 0 || info.hour > 23 || info.minute < 0 || info.minute > 59 || info.second < 0 ||
        info.second > 59)
        throw AlpacaException("Invalid mount date/time sample", AlpacaError::DriverException);
    const auto days = days_from_civil(info.year, static_cast<unsigned>(info.month), static_cast<unsigned>(info.day));
    std::int64_t local_seconds = days * 86400 +
                                 static_cast<std::int64_t>(info.hour) * 3600 +
                                 static_cast<std::int64_t>(info.minute) * 60 +
                                 static_cast<std::int64_t>(info.second);
    local_seconds -= static_cast<std::int64_t>(info.timezone_offset_minutes) * 60;
    return std::chrono::system_clock::time_point{std::chrono::seconds(local_seconds)};
}

TimeInfo from_utc_time_point(std::chrono::system_clock::time_point utc, int timezone_offset_minutes) {
    const auto seconds_since_epoch = std::chrono::duration_cast<std::chrono::seconds>(utc.time_since_epoch()).count();
    const std::int64_t local_seconds = seconds_since_epoch + static_cast<std::int64_t>(timezone_offset_minutes) * 60;

    const auto day_count = std::chrono::floor<std::chrono::days>(std::chrono::seconds{local_seconds}).count();
    const std::int64_t second_of_day = local_seconds - day_count * 86400;  // in [0, 86400)

    int year = 1970;
    unsigned month = 1;
    unsigned day = 1;
    civil_from_days(day_count, year, month, day);

    TimeInfo out;
    out.year = year;
    out.month = static_cast<int>(month);
    out.day = static_cast<int>(day);
    out.hour = static_cast<int>(second_of_day / 3600);
    out.minute = static_cast<int>((second_of_day % 3600) / 60);
    out.second = static_cast<int>(second_of_day % 60);
    out.timezone_offset_minutes = timezone_offset_minutes;
    return out;
}

} // namespace

class ZWOTelescopeDriver : public TelescopeDriver, protected alpacacore::AsyncConnectable {
    struct PolledFrame {
        std::optional<StatusInfo> status;
        std::optional<EquatorialCoordinates> equatorial;
        std::optional<HorizontalCoordinates> horizontal;
        std::optional<bool> tracking;
        std::optional<bool> parked;
        std::optional<int> pier_side;
        std::optional<util::TaskClock::clock::time_point> mandatory_at;
    };

public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    ZWOTelescopeDriver(int device_number, const ConnectionInfo& connection_info,
                       std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
                       std::optional<double> site_elevation_m, std::optional<bool> sync_time_on_connect,
                       util::TaskClock& clock)
        : AsyncConnectable("ZWO"),
          device_number_(device_number),
          connection_info_(connection_info),
          clock_(clock),
          snapshot_(clock, kSnapshotMaxAge),
          poll_operation_("ZWO telemetry", poll_generation_, clock),
          connected_(false),
          caches_ready_(false),
          mount_info_(),
          target_ra_hours_(0.0),
          target_dec_degrees_(0.0),
          target_ra_set_(false),
          target_dec_set_(false),
          ra_offset_hours_(0.0),
          dec_offset_deg_(0.0),
          aperture_diameter_m_(0.0),
          aperture_area_m2_(0.0),
          focal_length_m_(0.0),
          site_latitude_deg_(site_latitude_deg.value_or(0.0)),
          site_longitude_deg_(site_longitude_deg.value_or(0.0)),
          site_coords_valid_(site_latitude_deg.has_value() && site_longitude_deg.has_value()),
          site_elevation_m_(site_elevation_m),
          guide_rate_({0.5 * kSiderealRateDegPerSec, 0.5 * kSiderealRateDegPerSec}),
          tracking_rate_cached_(0),
          tracking_rate_valid_(false),
          tracking_state_cached_(false),
          tracking_state_valid_(false),
          cached_equatorial_(),
          cached_status_(),
          park_state_cached_(),
          poll_stop_(false),
          poll_pause_(false),
          timezone_offset_minutes_(0),
          timezone_valid_(false),
          manual_axis_slewing_({false, false}),
          manual_axis_tracking_restore_({std::nullopt, std::nullopt}),
          parked_cached_(false),
          park_command_active_(false),
          park_command_started_(std::chrono::steady_clock::time_point{}),
          park_motion_seen_(false),
          unpark_in_progress_(false),
          pending_site_latitude_(site_latitude_deg),
          pending_site_longitude_(site_longitude_deg),
          pending_site_elevation_(site_elevation_m),
          sync_time_on_connect_(sync_time_on_connect.value_or(true)) {
        seams_.goto_spawn.bind(goto_slot_);
        seams_.teardown_spawn.bind(teardown_slot_);
        seams_.pulse_spawn.bind_sink([this](const util::TestSpawn::Spawn& spawn) {
            for (auto& slot : pulse_slot_) slot.set_spawn_for_testing(spawn);
        });
        seams_.move_axis_cap_spawn.bind(move_axis_cap_);
        seams_.clock_resync_spawn.bind(clock_resync_slot_);
        seams_.stop_verify_spawn.bind(stop_verify_slot_);
    }

    enum class CloseTarget : std::uint8_t { Driver, Transport };

    // Both the driver's destructor and the deferred transport close are best effort, with the original cause logged.
    void close_and_warn(CloseTarget target) {
        try {
            if (target == CloseTarget::Driver) {
                ZWOTelescopeDriver::set_connected(false);
            } else {
                protocol_.disconnect();
            }
        } catch (const std::exception& e) {
            const char* context =
                target == CloseTarget::Driver ? "Error while disconnecting ZWO mount driver: " : "Disconnect failed: ";
            ALPACA_LOG_WARN("ZWO", std::string(context) + e.what());
        }
    }

    ~ZWOTelescopeDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_.load()) {
            close_and_warn(CloseTarget::Driver);
        }
        // Join EVERY background body before members are destroyed, under
        // transition_mutex_ like the other reapers (failure 0011): the GOTO
        // body (fenced first), the last disconnect teardown (which itself joins
        // the pulse drain and the poll), and -- if we were never connected or a
        // teardown never ran -- the pulse drain and the poll directly.
        std::lock_guard<std::mutex> lifecycle_lock(transition_mutex_);
        fence_goto();
        goto_slot_.cancel_all_and_join();
        move_axis_cap_.join();
        clock_resync_slot_.cancel_all_and_join();
        teardown_slot_.cancel_all_and_join();
        stop_pulse_drain();
        stop_poll_thread();
        stop_verify_slot_.cancel_all_and_join();  // after the poll, whose bounds may start it (#2966)
    }

    int get_device_number() const override {
        return device_number_;
    }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!mount_info_.empty()) {
            return util::branded_name("ZWO", mount_info_);
        }
        return "ZWO Telescope";
    }

    DeviceType get_device_type() const override {
        return DeviceType::Telescope;
    }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!mount_info_.empty()) {
            // mount_info_ holds only a model is_zwo_mount_model() accepts (AM3, AM5N, ...), all alphanumeric.
            return "ZWO_MOUNT_" + mount_info_ + "_" + std::to_string(device_number_);
        }
        return "ZWO_MOUNT_" + std::to_string(device_number_);
    }

    std::string get_description() const override {
        return "ZWO AM Mount Driver (Serial/TCP LX200-compatible protocol)";
    }

    std::string get_driver_info() const override {
        return "AlpacaCore ZWO Mount Driver";
    }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 4; }

    bool get_connected() const override {
        // The handshake must finish before Connected is visible; a failed warm-up leaves telemetry unavailable.
        return connected_.load() && caches_ready_.load();
    }

    std::string get_link_fault() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        return link_fault_locked();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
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

        // Serialize whole set_connected bodies (sync PUT, async-task tail,
        // Connected=true refresh). The poll, pulse, GOTO and teardown slots
        // below are started, reaped and flag-gated here; two overlapping
        // bodies (e.g. the async connect task's start_poll_thread racing a
        // sync disconnect teardown's stop_poll_thread) would reap the same
        // slot from two threads and re-clear poll_stop_ under the other
        // side's join -- a permanent wedge (found by the [stress] telescope
        // suite; failure 0011). No body takes this mutex.
        // open-astro#2419: a host clock change on_host_clock_changed() saw while this call held transition_mutex_
        // starts its re-sync once the call has released the lock (pick_up_pending_clock_resync()); a disconnect, or a
        // connect that failed, drops it. Declared before lifecycle_lock, so destroyed after it.
        struct PendingClockResync {
            ZWOTelescopeDriver& self;
            ~PendingClockResync() { self.pick_up_pending_clock_resync(true); }
        } pending_clock_resync{*this};
        std::lock_guard<std::mutex> lifecycle_lock(transition_mutex_);
        // A change seen before this call took the lock is this call's to cover: a connect (or the redundant refresh)
        // reads the trust and writes the host time itself, and a disconnect drops it. So a reconnect never inherits a
        // change seen during an earlier disconnect whose own pick-up lost the lock to it.
        host_clock_gate_.drop_owed();

        if (!connected) {
            const bool was_connected = connected_.exchange(false);
            caches_ready_.store(false);
            seams_.stop_verify("disconnecting");  // test seam
            std::string fault;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                fault = health_.fault();
                snapshot_.reset();
                health_.reset();
                loss_reason_.clear();
                mount_identity_.reset();
                utc_offset_.clear();
                ++utc_session_;
            }
            poll_stop_.store(true);
            protocol_.cancel_pending_io();
            if (was_connected) stop_motion_before_close(fault);
            // open-astro#720: fence before teardown, so a pending GOTO setup
            // cannot send ":MS" after Connected=false returns. Disconnect is a
            // stop path, so it also reaps the body (decision 0006 rule 3).
            fence_goto();
            end_goto_session();  // the mount runs an accepted GOTO on, unwatched
            goto_slot_.cancel_all_and_join();
            // A cap body sends nothing once connected_ is false (its gate checks it); join it before the link closes.
            move_axis_cap_.join();
            // A host clock re-sync sends nothing once connected_ is false; join it before the link closes.
            clock_resync_slot_.cancel_all_and_join();
            stop_verify_slot_.cancel_all_and_join();  // the stop check sends nothing once connected_ is false (#2966)

            // The teardown runs in its own slot, never detached: the destructor
            // (and the next connect) reaps it, so it can never touch a destroyed
            // driver (C2). Reap the previous teardown first, so two never run
            // at once. A disconnect stops a MoveAxis, and a GOTO whose stop
            // was not sent (above): any other accepted GOTO keeps running
            // after Connected=false.
            teardown_slot_.cancel_all_and_join();
            // The body ignores its stop reason: the wipe and the close always run.
            teardown_slot_.start([this](util::OperationContext&) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    clear_jogs_locked();
                    slew_hold_.clear();
                    for (auto& pulse : pulse_) {
                        pulse.hold.clear();
                        pulse.sent_end = std::chrono::steady_clock::time_point::min();
                    }
                    ra_offset_hours_ = 0.0;
                    dec_offset_deg_ = 0.0;
                    park_command_active_ = false;
                    park_motion_seen_ = false;
                    parked_cached_ = false;
                    park_command_started_ = std::chrono::steady_clock::time_point{};
                    park_state_cached_.reset();
                    tracking_state_valid_ = false;
                    tracking_rate_valid_ = false;
                    manual_axis_tracking_restore_[0] = std::nullopt;
                    manual_axis_tracking_restore_[1] = std::nullopt;
                    target_ra_hours_ = 0.0;
                    target_dec_degrees_ = 0.0;
                    target_ra_set_ = false;
                    target_dec_set_ = false;
                    clear_last_slew_error_locked();
                }
                stop_poll_thread();
                stop_verify_slot_.cancel_all_and_join();  // after the poll, whose bounds may start it (#2966)
                stop_pulse_drain();
                close_and_warn(CloseTarget::Transport);
            });
            return;
        }

        // Serialize with a still-running async disconnect teardown so its
        // state wipe / protocol disconnect cannot interleave with this
        // connect (the teardown takes mutex_ too, but only join gives a
        // strict ordering).
        teardown_slot_.cancel_all_and_join();

        // transition_mutex_ is this driver's transition lock and the protocol wrapper's own mutex is
        // its I/O lock: the handshake below runs under them and never under mutex_, which each step
        // takes for the short state publish only (decision 0016).
        auto& protocol = protocol_;
        auto reset_session_state_for_connect = [&](bool keep_telemetry_caches = false) {
            std::lock_guard<std::mutex> pulse_lock(pulse_mutex_);
            std::lock_guard<std::mutex> lock(mutex_);
            // #2408: a redundant Connected=true (keep_telemetry_caches) keeps the bookkeeping of a motion still
            // running and the Sync offset, so the MoveAxis cap, the relink stop and the reported position hold.
            if (!keep_telemetry_caches) {
                clear_jogs_locked();
                slew_hold_.clear();
            }
            // Per axis (#2263). A kept drain (#2095) still runs the task it popped: the pulse window and the next
            // pulse's start cover it, not the dropped queue. A redundant connect drops the queued pulses but keeps a
            // running drain in charge (drain_active stays set), so the next pulse queues behind its step instead of
            // overlapping it. A real connect has joined the drain (stop_pulse_drain()) and clears the flag.
            for (auto& pulse : pulse_) {
                const bool drain_kept = keep_telemetry_caches && pulse.drain_active;
                if (drain_kept) {
                    const auto now = clock_.now();
                    pulse.hold.arm(now, (pulse.task_end + kPulseGuideHold) - now);
                } else {
                    pulse.hold.clear();
                    pulse.sent_end = std::chrono::steady_clock::time_point::min();
                }
                drop_unsent_pulses_locked(pulse);  // a real connect zeroes the offsets below
                pulse.queue_end = drain_kept ? pulse.task_end : std::chrono::steady_clock::time_point{};
                if (!keep_telemetry_caches) pulse.drain_active = false;
            }
            if (!keep_telemetry_caches) {
                ra_offset_hours_ = 0.0;
                dec_offset_deg_ = 0.0;
                utc_offset_.clear();
                ++utc_session_;
                snapshot_.reset();
                health_.reset();
                (void)link_lost_at_.consume();
                loss_reason_.clear();
                last_mandatory_at_ = clock_.now();
                poll_stop_.store(false);
                clear_last_slew_error_locked();
                last_pulse_error_.clear();
            }
            if (!keep_telemetry_caches) {
                // open-astro#409: once per REAL connection. The
                // keep_telemetry_caches=true caller is the "Connected=true
                // while already connected" no-op, and re-arming there would
                // log a line per poll for a client that re-sends both.
                client_disagreement_warned_ = false;
                host_clock_warned_ = false;
                host_clock_gate_.begin_connect();  // the untrusted-clock WARN, once per real connection (#2480)
                cached_equatorial_.reset();
                cached_status_.reset();
                park_state_cached_.reset();
                tracking_state_valid_ = false;
            }
            poll_pause_.store(false);
            if (!keep_telemetry_caches) {
                park_command_active_ = false;
                park_command_started_ = std::chrono::steady_clock::time_point{};
                park_motion_seen_ = false;
                unpark_in_progress_ = false;
                manual_axis_tracking_restore_[0] = std::nullopt;
                manual_axis_tracking_restore_[1] = std::nullopt;
            }
            if (!keep_telemetry_caches) {
                // parked_cached_ is the sticky "inferred parked" flag — only
                // clear it on a full (fresh) connect, never on a no-op
                // reconnect, or a redundant Connected=true while parked would
                // silently un-park the driver once the short park_state_cached_
                // TTL elapses.
                parked_cached_ = false;
                park_state_cached_.reset();
                tracking_state_valid_ = false;
                tracking_rate_valid_ = false;  // only a full connect reads it again
            }
            target_ra_hours_ = 0.0;
            target_dec_degrees_ = 0.0;
            target_ra_set_ = false;
            target_dec_set_ = false;
        };
        // `may_write` (the redundant refresh's) runs under the I/O lock just before each site or time write and
        // returns false to send nothing (decision 0016 rule 6); the real connect passes none.
        auto apply_or_load_site_info = [&](const std::function<bool()>& may_write = nullptr) {
            // Held across the whole send and read-back, so a setter's write lands before or after this
            // exchange and the read-back never overwrites it.
            std::lock_guard<std::mutex> site_write(site_write_mutex_);
            std::optional<double> pending_latitude;
            std::optional<double> pending_longitude;
            bool coords_valid = false;
            double known_latitude = 0.0;
            double known_longitude = 0.0;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                pending_latitude = pending_site_latitude_;
                pending_longitude = pending_site_longitude_;
                coords_valid = site_coords_valid_;
                known_latitude = site_latitude_deg_;
                known_longitude = site_longitude_deg_;
            }
            std::optional<SiteInfo> preferred_site;
            if (pending_latitude.has_value() || pending_longitude.has_value() || coords_valid) {
                SiteInfo site;
                bool has_latitude = false;
                bool has_longitude = false;
                if (pending_latitude.has_value()) {
                    site.latitude_degrees = pending_latitude.value();
                    has_latitude = true;
                } else if (coords_valid) {
                    site.latitude_degrees = known_latitude;
                    has_latitude = true;
                }
                if (pending_longitude.has_value()) {
                    site.longitude_degrees = pending_longitude.value();
                    has_longitude = true;
                } else if (coords_valid) {
                    site.longitude_degrees = known_longitude;
                    has_longitude = true;
                }
                if (has_latitude && has_longitude) {
                    preferred_site = site;
                }
            }

            if (preferred_site.has_value()) {
                try {
                    if (!protocol.set_site_info_if([&]() -> std::optional<SiteInfo> {
                            if (may_write && !may_write()) return std::nullopt;
                            return preferred_site;
                        })) {
                        return;
                    }
                    std::lock_guard<std::mutex> lock(mutex_);
                    site_latitude_deg_ = preferred_site->latitude_degrees;
                    site_longitude_deg_ = preferred_site->longitude_degrees;
                    site_coords_valid_ = true;
                    pending_site_latitude_ = preferred_site->latitude_degrees;
                    pending_site_longitude_ = preferred_site->longitude_degrees;
                    return;
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("ZWO", "Unable to apply configured site info on connect: " + std::string(e.what()));
                }
            }

            try {
                const SiteInfo site = protocol.get_site_info();
                std::lock_guard<std::mutex> lock(mutex_);
                site_latitude_deg_ = site.latitude_degrees;
                site_longitude_deg_ = site.longitude_degrees;
                site_coords_valid_ = true;
            } catch (const std::exception&) {
            }
        };
        auto apply_pending_elevation = [&]() {
            std::lock_guard<std::mutex> lock(mutex_);
            if (pending_site_elevation_.has_value()) {
                site_elevation_m_ = pending_site_elevation_.value();
            }
        };
        // `client_writes_seen`: utc_client_writes_ when the link went up. A client UTCDate write that landed since
        // is newer than the host clock and wins: the sync skips the time write (the site still goes out).
        // The redundant Connected=true refresh logs the untrusted skip at DEBUG: host_clock_gate_ warns once per real
        // connection (#2480). `may_write` (the redundant refresh's) runs under the I/O lock just before each site or
        // time write and returns false to send nothing (decision 0016 rule 6); the real connect passes none.
        auto sync_mount_time_if_configured = [&](std::uint64_t client_writes_seen,
                                                 const std::function<bool()>& may_write = nullptr) {
            if (!sync_time_on_connect_) {
                return;
            }

            // open-astro#2419: the host clock goes into the mount only once it is trusted (NTP-synchronised, or set
            // or confirmed by a client, or a step seen since start). A Pi with no RTC boots on the time of its last
            // shutdown. Read before any driver lock: the probe asks the kernel. The site write below does not
            // depend on it, and the connect still seeds UTCDate from the mount clock (refresh_mount_time()).
            const bool host_clock_trusted = host_clock_gate_.may_write();
            const auto now = std::chrono::system_clock::now();
            {
                // Snapshot and send under the site write lock, so a concurrent setter's value is not re-sent stale.
                std::lock_guard<std::mutex> site_write(site_write_mutex_);
                std::optional<SiteInfo> site;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (site_coords_valid_) {
                        site = SiteInfo{};
                        site->latitude_degrees = site_latitude_deg_;
                        site->longitude_degrees = site_longitude_deg_;
                    }
                }
                if (site.has_value() && !protocol.set_site_info_if([&]() -> std::optional<SiteInfo> {
                        if (may_write && !may_write()) return std::nullopt;
                        return site;
                    })) {
                    return;
                }
            }

            if (!host_clock_trusted) return;

            // Use UTC timezone on mount time sync to avoid timezone-sign ambiguities.
            const int offset_minutes = 0;
            TimeInfo info = from_utc_time_point(now, offset_minutes);
            const bool host_synchronized = util::ClientUtcWarning::host_synchronized();
            std::lock_guard<std::mutex> time_write(time_write_mutex_);
            if (!protocol.set_time_info_if([&]() -> std::optional<TimeInfo> {
                    if (may_write && !may_write()) return std::nullopt;
                    std::lock_guard<std::mutex> lock(mutex_);
                    // A client write on this connection wins until disconnect, even over a later refresh (#2286).
                    if (utc_client_writes_ != client_writes_seen || client_utc_session_ == utc_session_) {
                        return std::nullopt;
                    }
                    warn_host_clock_write_locked(host_synchronized);
                    return info;
                })) {
                return;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            utc_offset_.set(now, clock_.now());
            timezone_offset_minutes_ = offset_minutes;
            timezone_valid_ = true;
        };

        // A disconnect returned above, so `connected` is true from here.
        if (connected_.load()) {
            // No-op reconnect (client sends Connected=true while already
            // connected, e.g. the Platform 7 async /connect handshake). The
            // mount never went away, so keep the telemetry caches warm —
            // clearing them forces every first property read after connect to
            // pay live serial round-trips (~95 ms each on the AM5N's USB-ACM
            // link), which blows the ASCOM FAST 0.1 s target during ConformU.
            // #2408: the site and the clock feed the mount's limit and pier maths, so a refresh while this driver
            // moves the mount writes neither, on the view the host clock re-sync also skips on. Each write decides
            // under the I/O lock, so a motion that starts during the refresh's earlier exchanges is seen.
            const auto idle = [this] {
                std::lock_guard<std::mutex> lock(mutex_);
                return !driver_motion_active_locked();
            };
            stop_poll_thread();
            poll_stop_.store(false);
            reset_session_state_for_connect(/*keep_telemetry_caches=*/true);
            const std::uint64_t client_writes_seen = utc_client_writes_copy();
            apply_or_load_site_info(idle);
            apply_pending_elevation();
            try {
                sync_mount_time_if_configured(client_writes_seen, idle);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(
                    "ZWO", "Unable to synchronize mount time/site on Connected=true refresh: " + std::string(e.what()));
            }
            try {
                refresh_mount_time(true);
            } catch (const std::exception& e) {
                ALPACA_LOG_DEBUG("ZWO", "Mount UTC unavailable on refresh: " + std::string(e.what()));
            }
            refresh_cached_values();
            start_poll_thread();
            return;
        }

        if (connected) {
            stop_poll_thread();
            stop_pulse_drain();
            fence_goto();
            end_goto_session();
            goto_slot_.cancel_all_and_join();
            move_axis_cap_.join();
            clock_resync_slot_.cancel_all_and_join();  // a re-sync of the lost session never reaches this one
            stop_verify_slot_.cancel_all_and_join();   // nor a stop check of it (#2966); the poll is stopped above
            reset_session_state_for_connect();
            if (!protocol.connect(connection_info_, connect_cancel())) {
                if (const std::string cancelled = connect_cancel_message("ZWO mount"); !cancelled.empty()) {
                    throw AlpacaException(cancelled, AlpacaError::NotConnected);
                }
                // The wrapper's reason (a port another device holds, #1202)
                // goes to the operator.
                const std::string reason = protocol.last_connect_error();
                throw AlpacaException(
                    reason.empty() ? "Failed to connect to ZWO mount" : "Failed to connect to ZWO mount: " + reason,
                    AlpacaError::NotConnected);
            }
            try {
                // Verify identity before even offline-capable setters may write to the open link.
                caches_ready_.store(false);
                const std::string mount_info = protocol.get_mount_info();
                const std::string mount_serial = protocol.get_mount_serial_number(mount_info);
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!verified_mount_serial_.empty() && verified_mount_serial_ != mount_serial) {
                        throw AlpacaException(
                            "ZWO endpoint identifies a different mount. Restore the original mount, or restart the "
                            "service to use an intentionally replaced mount.",
                            AlpacaError::DriverException);
                    }
                    mount_identity_.claim(mount_serial, connection_info_.type == ConnectionType::Auto, device_number_);
                    if (verified_mount_serial_.empty()) verified_mount_serial_ = mount_serial;
                    mount_info_ = is_zwo_mount_model(mount_info) ? mount_info : std::string();
                }
                protocol.finish_identity_check();
                // #2408 (#2396 AB-9): a link that dropped while a GOTO, a MoveAxis, a Park or a FindHome ran is
                // stopped before anything else is written, so the reconnect does not leave that motion running
                // unwatched.
                bool stop_first = false;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    stop_first = relink_stop_.stop_owed();
                }
                if (stop_first) {
                    protocol.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    request_stop_verify_locked(/*owed=*/true);  // checked and sent again, as AbortSlew's (#3348)
                    ALPACA_LOG_INFO("ZWO", "Connect: sent the :Q that the last session left owed");
                }
                const std::uint64_t client_writes_seen = utc_client_writes_copy();
                connected_.store(true);

                apply_or_load_site_info();
                apply_pending_elevation();

                // A client write that lands while the read below is on the wire is newer than the reading, so the
                // publish skips when set_guide_rate() bumped the counter in between.
                std::uint64_t guide_rate_writes_seen = 0;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    guide_rate_writes_seen = guide_rate_writes_;
                }
                bool guide_rate_set = false;
                GuideRate guide_rate{};
                for (int attempt = 0; attempt < 3 && !guide_rate_set; ++attempt) {
                    try {
                        const double guide_rate_multiple = protocol.get_guide_rate();
                        const double guide_rate_deg_per_sec = guide_rate_multiple * kSiderealRateDegPerSec;
                        guide_rate = {guide_rate_deg_per_sec, guide_rate_deg_per_sec};
                        guide_rate_set = true;
                    } catch (const std::exception&) {
                        if (attempt == 0) {
                            clock_.sleep_for(std::chrono::milliseconds(150));
                        }
                    }
                }
                if (!guide_rate_set) {
                    ALPACA_LOG_WARN("ZWO",
                                    "Unable to read guide rate; GuideRate is unavailable until a reconnect reads it or "
                                    "a write sets it");
                }
                {
                    // #2314: no reading means no rate. The getters raise until a write sets one; guide_rate_ keeps
                    // its last value only for the pulse-guide estimate.
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (guide_rate_writes_ == guide_rate_writes_seen) {
                        if (guide_rate_set) guide_rate_ = guide_rate;
                        guide_rate_known_ = guide_rate_set;
                    }
                }

                try {
                    const int tracking_rate = protocol.get_tracking_rate();
                    std::lock_guard<std::mutex> lock(mutex_);
                    tracking_rate_cached_ = tracking_rate;
                    tracking_rate_valid_ = true;
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): TrackingRate stays unavailable
                    // TrackingRate stays unavailable until a successful client write.
                }

                try {
                    sync_mount_time_if_configured(client_writes_seen);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("ZWO",
                                    "Unable to synchronize mount time/site on connect: " + std::string(e.what()));
                }
                try {
                    refresh_mount_time(true);
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG("ZWO", "Mount UTC unavailable on connect: " + std::string(e.what()));
                }
                // Try the first measurement before publishing Connected; failure is unavailable telemetry, not a guess.
                refresh_cached_values();
                if (!connected_.load() || protocol.link_lost())
                    throw AlpacaException("ZWO mount transport lost during connect", AlpacaError::DriverException);
                caches_ready_.store(true);
                start_poll_thread();
                start_pending_stop_verify();
                return;
            } catch (...) {
                connected_.store(false);
                caches_ready_.store(false);
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    snapshot_.reset();
                    health_.reset();
                    loss_reason_.clear();
                    mount_identity_.reset();
                    utc_offset_.clear();
                    ++utc_session_;
                }
                protocol.cancel_pending_io();
                stop_poll_thread();
                stop_verify_slot_.cancel_all_and_join();  // after the poll, whose bounds may start it (#2966)
                stop_pulse_drain();
                protocol.disconnect();
                throw;
            }
        }
    }

    // open-astro#2419: the server's 1 s timer saw the host clock step or become trusted. With syncTimeOnConnect on,
    // a connected mount gets the host time again, the way the connect writes it, on the re-sync slot. The timer thread
    // calls this with no lock held: no I/O, no join, and no wait for transition_mutex_ (a connect or a disconnect
    // holding it leaves a pending flag that its exit, or this hook's second look, acts on). AsyncOperation::start()
    // itself can wait up to kStaleReapTimeout (2 s) when three replaced bodies are still running, as on a blocked link
    // (#2432).
    void on_host_clock_changed(const util::HostClockEvent& event) noexcept override {
        if (!sync_time_on_connect_) return;  // fixed at construction
        try {
            std::unique_lock<std::mutex> transition(transition_mutex_, std::try_to_lock);
            if (!transition.owns_lock()) {
                seams_.clock_resync("deferred");  // test seam: between the try_lock and the flag
                host_clock_gate_.owe(event);
                // The holder may have looked for the flag and released the lock before the store: look again here,
                // so the change is never lost (and, while disconnected, is dropped now, not left for a reconnect).
                pick_up_pending_clock_resync(false);
                return;
            }
            start_clock_resync_locked(util::HostClockWriteGate::describe(event));
        } catch (...) {  // NOLINT(bugprone-empty-catch): a timer-thread hook must not throw (the string building)
        }
    }

    std::vector<std::string> get_supported_actions() const override {
        if (!get_connected()) return {};  // listed while connected, like every telescope action
        return {std::string(util::kFindHomeSensorSearchAction), std::string(util::kMotionSafetyAction)};
    }

    std::string action(std::string_view action_name, std::string_view) override {
        if (util::is_findhome_sensor_search_action(action_name)) {
            // FindHome sends :hC#, a slew to the home position the mount stores.
            if (!get_connected()) throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
            const bool sensor_search = false;
            return util::format_findhome_sensor_search(sensor_search, util::kFindHomeGotoStoredHome, "");
        }
        if (util::is_motion_safety_action(action_name)) {
            // The bare AM5 accepted a same-side GoTo and a westward RA jog past its -5 degree meridian limit
            // (#2943). The firmware's GoTo height limit alone does not qualify as driver_limits.
            if (!get_connected()) throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
            return util::format_motion_safety(!allow_raw_motion_commands(), util::PierSideSource::HaModel, false);
        }
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }

    bool can_action(std::string_view action_name) const override {
        return get_connected() &&
               (util::is_findhome_sensor_search_action(action_name) || util::is_motion_safety_action(action_name));
    }

    // #2818: each Command* member refuses a command off the AM read list (InvalidOperation) after the connection
    // check and before any I/O, whatever `raw` says, unless the device's "Allow raw motion commands" setting is on;
    // it sends the string the policy returns, never the client's original.
    std::string command_blind(std::string_view command, bool) override {
        check_connected();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::ZwoAm, util::kCommandBlindMember, command, allow_raw_motion_commands());
        if (util::allowed_raw_read(util::RawCommandProtocol::ZwoAm, checked)) {
            // A read has a reply. Sent blind, its 40 ms drain can miss it and leave it for the telemetry poll to
            // read as its own (the owed-reply fence, #2103), so it goes out as an exchange and the reply is dropped.
            (void)protocol_.send_command(checked, false);
        } else {
            protocol_.send_command_blind(checked);
            note_raw_command(checked);
        }
        return "";
    }

    bool command_bool(std::string_view command, bool) override {
        check_connected();
        const std::string checked = util::checked_raw_command(util::RawCommandProtocol::ZwoAm, util::kCommandBoolMember,
                                                              command, allow_raw_motion_commands());
        const std::string response = protocol_.send_command(checked, false);
        note_raw_command(checked);
        if (response.empty()) {
            return false;
        }
        const char ch = response[0];
        return ch == '1' || ch == 'T' || ch == 't' || ch == 'Y' || ch == 'y';
    }

    std::string command_string(std::string_view command, bool) override {
        check_connected();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::ZwoAm, util::kCommandStringMember, command, allow_raw_motion_commands());
        std::string response = protocol_.send_command(checked, false);
        note_raw_command(checked);
        return response;
    }

    AlignmentMode get_alignment_mode() const override {
        const auto status = measured(read_frame().status, "AlignmentMode");
        if (status.mode == MountMode::AltAzimuth) {
            return AlignmentMode::AltAz;
        }
        if (status.mode == MountMode::Unknown) {
            throw AlpacaException("AlignmentMode telemetry is not available yet", AlpacaError::DriverException);
        }
        return AlignmentMode::GermanPolar;
    }

    double get_altitude() const override { return measured(read_frame().horizontal, "Altitude").altitude_degrees; }

    // The optics and SlewSettleTime are the client's values, not the mount's: answered on a faulted link, but
    // NotConnected while disconnected or not ready like every other member (ASCOM contract precedence). The optics
    // setters are not ASCOM members: the catalog and updatedevice (#2057) inject the configured values with them,
    // connected or not.
    double get_aperture_diameter() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked(/*skip_fault=*/true);
        return aperture_diameter_m_;
    }

    void set_aperture_diameter(double meters) override {
        if (!std::isfinite(meters) || meters < 0.0) {
            throw AlpacaException("ApertureDiameter must be >= 0", AlpacaError::InvalidValue);
        }

        std::lock_guard<std::mutex> lock(mutex_);
        aperture_diameter_m_ = meters;
        const double radius = meters * 0.5;
        aperture_area_m2_ = std::numbers::pi * radius * radius;
    }

    double get_aperture_area() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked(/*skip_fault=*/true);
        return aperture_area_m2_;
    }

    bool get_at_home() const override { return measured(read_frame().status, "AtHome").at_home; }

    bool get_at_park() const override {
        check_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (park_failed_) throw AlpacaException(last_slew_error_, AlpacaError::DriverException);
        return measured(frame_locked().parked, "AtPark");
    }

    double get_azimuth() const override { return measured(read_frame().horizontal, "Azimuth").azimuth_degrees; }

    bool get_can_find_home() const override { return true; }
    bool get_can_park() const override { return true; }
    bool get_can_pulse_guide() const override { return true; }

    bool get_is_pulse_guiding() const override {
        check_connected();
        const auto now = clock_.now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!last_pulse_error_.empty()) throw AlpacaException(last_pulse_error_, AlpacaError::DriverException);
        return pulse_guiding_locked(now);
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
        check_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        const auto eq = measured(frame_locked().equatorial, "Declination");
        return std::clamp(eq.dec_degrees + dec_offset_deg_, -90.0, 90.0);
    }

    double get_declination_rate() const override {
        check_connected();
        return 0.0;
    }

    void set_declination_rate(double) override {
        check_connected_only();
        throw AlpacaException("DeclinationRate is not supported", AlpacaError::NotImplemented);
    }

    bool get_tracking() const override { return measured(read_frame().tracking, "Tracking"); }

    void set_tracking(bool tracking) override { write_tracking(tracking, TrackingWriter::Client); }

private:
    enum class TrackingWriter : std::uint8_t { Client, Park, JogEnd };

    // #4169 (decided by the owner on 2026-12-28): the client's last Tracking write is the state the mount has after a
    // jog ends. A client write the mount took is therefore the state the running jog's end puts back. It goes to every
    // jogging axis that holds a saved state, or to a jogging one when none holds any. Caller holds mutex_.
    void note_client_tracking_write_locked(bool tracking) {
        ++client_tracking_writes_;
        client_tracking_ = tracking;
        tracking_to_restore_ = tracking;  // newer than a restore that is still to come
        bool held = false;
        for (int axis = 0; axis < 2; ++axis) {
            if (manual_axis_slewing_[axis] && manual_axis_tracking_restore_[axis].has_value()) {
                manual_axis_tracking_restore_[axis] = tracking;
                held = true;
            }
        }
        if (held) return;
        for (int axis = 0; axis < 2; ++axis) {
            if (manual_axis_slewing_[axis]) {
                manual_axis_tracking_restore_[axis] = tracking;
                return;
            }
        }
    }

    // `client_writes` is JogEnd's: the client write count when the stop took the state it puts back. A client write
    // since then is newer, so the restore sends nothing.
    void write_tracking(bool tracking, TrackingWriter writer, std::uint64_t client_writes = 0) {
        check_connected();
        if (tracking) {
            // Per ITelescopeV4 / ConformU: enabling tracking while parked must
            // throw InvalidWhileParked; disabling is allowed (harmless). Check
            // BEFORE the tracking-state fast path below, which would otherwise
            // return early without the parked validation.
            ensure_not_parked("Tracking");
        }
        auto& protocol = protocol_;
        const auto overtaken_locked = [&] {
            return writer == TrackingWriter::JogEnd && client_tracking_writes_ != client_writes;
        };
        std::unique_lock<std::mutex> write_lock(tracking_write_mutex_);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (overtaken_locked()) return;
            const auto frame = fresh_frame_locked();
            const bool no_op = frame && frame->tracking == tracking;
            if (!tracking || no_op) goto_tracking_off_ = !tracking;  // turning it on counts once the mount took it
            if (no_op) {
                if (writer == TrackingWriter::Client) note_client_tracking_write_locked(tracking);
                return;  // it changes nothing, so it must not drop the poll in flight
            }
            snapshot_.write([](PolledFrame&) {});
        }
        auto wait_for_pulse_completion = [this](std::chrono::milliseconds max_wait) {
            const auto deadline = clock_.now() + max_wait;
            while (clock_.now() < deadline) {
                std::chrono::steady_clock::time_point pulse_end;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    pulse_end = pulse_until_locked();
                }
                const auto now = clock_.now();
                if (pulse_end <= now) {
                    return;
                }
                auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(pulse_end - now);
                if (remaining > std::chrono::milliseconds(200)) {
                    remaining = std::chrono::milliseconds(200);
                }
                clock_.sleep_for(remaining);
            }
        };

        auto infer_tracking_from_status = [&protocol]() -> std::optional<bool> {
            try {
                const StatusInfo status = protocol.get_status();
                return !status.no_tracking;
            } catch (const std::exception&) {
                return std::nullopt;
            }
        };

        // #3921: a ":Te" never lands between a Park's ":Td" and its ":hP" (#2097), nor on a mount that parked during
        // the waits here. Park sends its own Tracking=false with initiator_mutex_ held, so only Tracking=true takes it,
        // and not during the pulse wait, which would hold up an AbortSlew.
        std::unique_lock<std::mutex> initiator_lock(initiator_mutex_, std::defer_lock);
        if (tracking) {
            write_lock.unlock();  // a Tracking=false never waits for a pulse
            wait_for_pulse_completion(std::chrono::milliseconds(1500));
            initiator_lock.lock();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (park_command_active_) {
                    throw AlpacaException("Tracking cannot be turned on while the mount parks",
                                          AlpacaError::InvalidOperation);
                }
            }
            ensure_not_parked("Tracking");  // after the check above: a Park still running can end between the two
            write_lock.lock();
            std::lock_guard<std::mutex> lock(mutex_);
            if (overtaken_locked()) return;
        }

        std::optional<AlpacaException> refused;
        try {
            protocol.set_tracking_enabled(tracking);
            if (writer == TrackingWriter::Client) {
                std::lock_guard<std::mutex> lock(mutex_);
                note_client_tracking_write_locked(tracking);
            }
        } catch (const AlpacaException& e) {
            refused = e;
        }
        // Verification is control-path I/O, never a public getter's fallback.
        if (infer_tracking_from_status() != tracking && refused) throw *refused;
        std::lock_guard<std::mutex> lock(mutex_);
        // The write failed, but the mount reads the written state: it is the client's write all the same.
        if (refused && writer == TrackingWriter::Client) note_client_tracking_write_locked(tracking);
        goto_tracking_off_ = !tracking;
        tracking_state_cached_ = tracking;
        tracking_state_valid_ = true;
        write_frame_locked();
    }

public:
    double get_focal_length() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked(/*skip_fault=*/true);
        return focal_length_m_;
    }

    void set_focal_length(double meters) override {
        if (!std::isfinite(meters) || meters < 0.0) {
            throw AlpacaException("FocalLength must be >= 0", AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        focal_length_m_ = meters;
    }

    GuideRate get_guide_rate() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();
        if (!guide_rate_known_) {
            throw AlpacaException("GuideRate is unknown: the mount did not answer the guide-rate read at connect",
                                  AlpacaError::DriverException);
        }
        return guide_rate_;
    }

    void set_guide_rate(const GuideRate& rate) override {
        // #2257: a negative rate, or a rate outside the mount's 0.10-0.90 x sidereal, is refused before any other
        // check and never clamped. open-astro#2462: that includes 0, which is never stored unsent (a stored 0 made
        // every PulseGuide a no-op).
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::RightAscension, rate.ra);
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::Declination, rate.dec);
        const double effective = std::max(rate.ra, rate.dec);
        constexpr double kEps = 1e-9;
        const double raw_multiple = effective / kSiderealRateDegPerSec;
        if (raw_multiple < 0.10 - kEps || raw_multiple > 0.90 + kEps) {
            throw AlpacaException("GuideRate must be 0.10-0.90 x sidereal", AlpacaError::InvalidValue);
        }
        // Only rounding within kEps of a bound reaches this clamp; the wrapper refuses anything past [0.10, 0.90].
        const double guide_rate_multiple = std::clamp(raw_multiple, 0.10, 0.90);
        check_writable_state();

        if (connected_.load()) {
            // The wrapper returns the mount's own readback, after either encoding (#2462).
            const double actual_multiple = protocol_.set_guide_rate(guide_rate_multiple);
            const double actual_deg_per_sec = actual_multiple * kSiderealRateDegPerSec;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                guide_rate_ = {actual_deg_per_sec, actual_deg_per_sec};
                guide_rate_known_ = true;
                ++guide_rate_writes_;
            }
            // GuideRate keeps what the mount reports; a write the mount did not take is an error, not a silent pass.
            if (std::abs(actual_multiple - guide_rate_multiple) > kGuideRateReadbackTolerance) {
                throw AlpacaException("ZWO mount did not accept guide rate " + std::to_string(guide_rate_multiple) +
                                          "x; it reports " + std::to_string(actual_multiple) + "x",
                                      AlpacaError::DriverException);
            }
            return;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        guide_rate_ = {effective, effective};
        guide_rate_known_ = true;
        ++guide_rate_writes_;
    }

    void set_guide_rate_right_ascension(double value) override { set_guide_rate({value, value}); }
    void set_guide_rate_declination(double value) override { set_guide_rate({value, value}); }

    double get_right_ascension() const override {
        check_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        const auto eq = measured(frame_locked().equatorial, "RightAscension");
        double wrapped = std::fmod(eq.ra_hours + ra_offset_hours_, 24.0);
        if (wrapped < 0.0) {
            wrapped += 24.0;
        }
        return wrapped;
    }

    double get_right_ascension_rate() const override {
        check_connected();
        return 0.0;
    }

    void set_right_ascension_rate(double) override {
        check_connected_only();
        throw AlpacaException("RightAscensionRate is not supported", AlpacaError::NotImplemented);
    }

    int get_side_of_pier() const override {
        check_connected();

        // Compute SideOfPier from the current hour angle rather than querying :Gm#.
        // The :Gm# response from ZWO firmware does not reliably map to the ASCOM
        // pierEast/pierWest convention, and get_destination_side_of_pier already uses
        // this HA-based approach correctly.
        double longitude = 0.0;
        bool has_longitude = false;
        std::chrono::system_clock::time_point sidereal_at;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (site_coords_valid_) {
                longitude = site_longitude_deg_;
                has_longitude = true;
            }
            sidereal_at = sidereal_instant_locked();
        }

        if (has_longitude) {
            const double current_ra = get_right_ascension();
            const double lst_hours = util::local_sidereal_hours(sidereal_at, longitude);
            const double ha = util::wrap_hour_angle(lst_hours - current_ra);
            // HA >= 0 → target west of meridian → pierEast (0)
            // HA <  0 → target east of meridian → pierWest (1)
            const int side = util::pier_side_for_hour_angle(ha);
            return side;
        }

        return measured(read_frame().pier_side, "SideOfPier");
    }

    int get_destination_side_of_pier(double ra, double dec) const override {
        util::check_destination_side_of_pier_arguments(ra, dec);
        double longitude = 0.0;
        bool has_longitude = false;
        std::chrono::system_clock::time_point sidereal_at;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (site_coords_valid_) {
                longitude = site_longitude_deg_;
                has_longitude = true;
            }
            sidereal_at = sidereal_instant_locked();
        }
        util::check_destination_side_of_pier_state(kCommandLimits, GateChecks{*this, "DestinationSideOfPier"});
        if (!has_longitude) {
            throw AlpacaException("SiteLongitude is not available for DestinationSideOfPier",
                                  AlpacaError::InvalidOperation);
        }

        const double lst_hours = util::local_sidereal_hours(sidereal_at, longitude);
        const double hour_angle = util::wrap_hour_angle(lst_hours - ra);

        // German equatorial: target west of meridian (hour angle >= 0) -> pier side East.
        return util::pier_side_for_hour_angle(hour_angle);
    }

    EquatorialSystem get_equatorial_system() const override {
        return EquatorialSystem::Topocentric;
    }

    // The driver applies no refraction correction, so it neither knows nor computes the flag (ITelescopeV4).
    bool get_does_refraction() const override {
        check_connected_only();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    void set_does_refraction(bool) override {
        check_connected_only();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    int get_slew_settle_time() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked(/*skip_fault=*/true);
        return settle_.seconds();
    }

    void set_slew_settle_time(int seconds) override {
        util::check_slew_settle_time(seconds);
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked(/*skip_fault=*/true);  // an ASCOM member: InvalidValue first, then NotConnected
        settle_.set(seconds);
    }

    void set_side_of_pier(int) override {
        check_connected_only();
        throw AlpacaException("SideOfPier is read-only for ZWO mount", AlpacaError::NotImplemented);
    }

    double get_sidereal_time() const override {
        check_connected();
        double longitude = 0.0;
        bool has_longitude = false;
        std::chrono::system_clock::time_point sidereal_at;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (site_coords_valid_) {
                longitude = site_longitude_deg_;
                has_longitude = true;
            }
            sidereal_at = sidereal_instant_locked();
        }
        if (!has_longitude) {
            throw AlpacaException("SiteLongitude is not available for SiderealTime", AlpacaError::InvalidOperation);
        }
        return util::local_sidereal_hours(sidereal_at, longitude);
    }

    // Under mutex_: the instant SiderealTime, SideOfPier and DestinationSideOfPier take local sidereal time at. The
    // mount's clock (the UTCDate anchor: a client's UTCDate write (#2286), a time write, or ":GMTI" at connect and
    // every 30 s in the poll) while it is known, so they agree with UTCDate and with the RA the mount reports by its
    // own clock; the host clock only before it is. open-astro#2419: an untrusted connect or GOTO no longer writes the
    // host clock into the mount, so the two can differ by the host's stale boot time.
    std::chrono::system_clock::time_point sidereal_instant_locked() const {
        if (const auto utc = utc_offset_.current(clock_.now())) return *utc;
        return std::chrono::system_clock::now();
    }

    double get_site_elevation() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();
        if (!site_elevation_m_) {
            throw AlpacaException("SiteElevation has not been set", AlpacaError::InvalidOperation);
        }
        return *site_elevation_m_;
    }

    void set_site_elevation(double elevation) override {
        if (!std::isfinite(elevation) || elevation < kMinSiteElevationMeters || elevation > kMaxSiteElevationMeters) {
            throw AlpacaException("SiteElevation must be in [-300,10000] meters", AlpacaError::InvalidValue);
        }
        check_writable_state();
        refuse_while_moving("SiteElevation");
        std::lock_guard<std::mutex> lock(mutex_);
        site_elevation_m_ = elevation;
        pending_site_elevation_ = elevation;
    }

    double get_site_latitude() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();
        if (!site_coords_valid_) {
            throw AlpacaException("Site coordinates not available", AlpacaError::InvalidOperation);
        }
        return site_latitude_deg_;
    }

    void set_site_latitude(double latitude) override {
        util::validate_latitude(latitude);
        check_writable_state();
        refuse_while_moving("SiteLatitude");

        // One site write at a time, so two concurrent setters, or a setter and the connect's site apply/re-send, reach
        // the mount in the order they published. No getter takes it.
        std::lock_guard<std::mutex> site_write(site_write_mutex_);
        std::optional<SiteInfo> to_send;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Capture whether a longitude is already known BEFORE publishing this
            // latitude: setting site_coords_valid_ first made has_longitude
            // unconditionally true, so a latitude-only set wrote longitude 0.0 to
            // the mount (M10). Partial site data must never be sent.
            const bool has_longitude = pending_site_longitude_.has_value() || site_coords_valid_;
            const double longitude =
                pending_site_longitude_.has_value() ? pending_site_longitude_.value() : site_longitude_deg_;
            site_latitude_deg_ = latitude;
            pending_site_latitude_ = latitude;
            if (has_longitude) {
                site_coords_valid_ = true;
            }
            if (connected_.load() && has_longitude) {
                to_send = SiteInfo{};
                to_send->latitude_degrees = site_latitude_deg_;
                to_send->longitude_degrees = longitude;
            }
        }
        // The serial write runs outside mutex_ so no getter waits on it (decision 0016).
        if (to_send.has_value()) {
            protocol_.set_site_info(to_send.value());
            std::lock_guard<std::mutex> lock(mutex_);
            pending_site_longitude_ = to_send->longitude_degrees;
            site_longitude_deg_ = to_send->longitude_degrees;
        }
    }

    double get_site_longitude() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();
        if (!site_coords_valid_) {
            throw AlpacaException("Site coordinates not available", AlpacaError::InvalidOperation);
        }
        return site_longitude_deg_;
    }

    void set_site_longitude(double longitude) override {
        util::validate_longitude(longitude);
        check_writable_state();
        refuse_while_moving("SiteLongitude");

        std::lock_guard<std::mutex> site_write(site_write_mutex_);  // see set_site_latitude
        std::optional<SiteInfo> to_send;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Mirror of set_site_latitude (M10): capture whether a latitude is
            // already known BEFORE publishing this longitude, so a longitude-only
            // set never writes latitude 0.0 to the mount.
            const bool has_latitude = pending_site_latitude_.has_value() || site_coords_valid_;
            const double latitude =
                pending_site_latitude_.has_value() ? pending_site_latitude_.value() : site_latitude_deg_;
            site_longitude_deg_ = longitude;
            pending_site_longitude_ = longitude;
            if (has_latitude) {
                site_coords_valid_ = true;
            }
            if (connected_.load() && has_latitude) {
                to_send = SiteInfo{};
                to_send->latitude_degrees = latitude;
                to_send->longitude_degrees = site_longitude_deg_;
            }
        }
        // The serial write runs outside mutex_ so no getter waits on it (decision 0016).
        if (to_send.has_value()) {
            protocol_.set_site_info(to_send.value());
            std::lock_guard<std::mutex> lock(mutex_);
            pending_site_latitude_ = to_send->latitude_degrees;
            site_latitude_deg_ = to_send->latitude_degrees;
        }
    }

    bool get_can_move_axis(int axis) const override {
        if (axis == 0 || axis == 1) {
            return true;
        }
        if (axis == 2) {
            return false;
        }
        throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
    }

    void move_axis(int axis, double rate) override {
        const bool stop = util::check_move_axis(kCommandLimits, axis, rate, GateChecks{*this, "MoveAxis"});

        // open-astro#720: a pending GOTO setup must not send ":MS" after the
        // stop or the jog below. One fence covers both branches. open-astro#2073:
        // initiator_mutex_ keeps a SlewAsync from claiming between the fence and
        // the command; it is released before the tracking restore.
        std::unique_lock<std::mutex> initiator_lock(initiator_mutex_);
        util::MotionOwner::JogStart jog;
        fence_goto();
        seams_.initiator("MoveAxis fenced");  // test seam: after the fence, before the claim
        // open-astro#2094, #2263: a stop cancels and a jog claims this axis only, ending its queued and running guide
        // pulses, so no ":Mg" on this axis follows the command; a pulse on the other axis keeps running.
        if (stop) {
            // #3905: the cap ends with the cancel, so one that comes due while the stop is on the wire keeps no text
            // for a stop that succeeds. A stop that cannot be sent starts a new cap below.
            const std::uint8_t axes = util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis);
            end_pulses(axes, [&] {
                motion_owner_.cancel_keep_jogs(axes);
                retire_cap_locked(axis);
            });
        } else {
            claim_move_axis(axis, jog);
        }
        seams_.initiator("MoveAxis");

        auto& protocol = protocol_;

        if (stop) {
            // open-astro#775: ":Q" stops every axis, but MoveAxis(axis, 0) must not
            // affect the other axis. Send only this axis's directional stops (the
            // active direction is not tracked, so both are sent; a stop for a
            // direction that is not moving is a no-op on the mount).
            bool other_axis_jogging = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                other_axis_jogging = manual_axis_slewing_[1 - axis];
            }
            std::optional<GotoEnder> ender(std::in_place, *this);
            try {
                if (axis == 0) {
                    protocol.stop_move_east();
                    protocol.stop_move_west();
                } else {
                    protocol.stop_move_north();
                    protocol.stop_move_south();
                }
                if (!other_axis_jogging) {
                    // No rig evidence that the directional stops alone halt a jog on
                    // this firmware (the original driver also sent ":Q"). With the
                    // other axis idle, the generic stop affects nothing else.
                    protocol.abort_motion();
                }
            } catch (...) {
                start_cap_of_kept_jog(axis);
                throw;
            }
            seams_.initiator("MoveAxis stopped");  // test seam

            std::optional<bool> restore_tracking;
            std::uint64_t client_tracking_writes = 0;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                // #3905: a stop that threw never gets here, and leaves the jog, with a new cap.
                end_caps(lock, util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
                client_tracking_writes = client_tracking_writes_;  // after the wait in end_caps(), with the saved state
                end_jog_locked(axis);
                restore_tracking = manual_axis_tracking_restore_[axis];
                manual_axis_tracking_restore_[axis] = std::nullopt;
                const int other = 1 - axis;
                if (manual_axis_slewing_[other]) {
                    // The other axis is still jogging: hand the saved tracking
                    // state to it so it is restored when that axis stops.
                    if (restore_tracking.has_value() && !manual_axis_tracking_restore_[other].has_value()) {
                        manual_axis_tracking_restore_[other] = restore_tracking;
                    }
                    restore_tracking = std::nullopt;
                } else {
                    park_command_active_ = false;
                    park_motion_seen_ = false;
                }
                // decision 0022 rule 2: the ":Q" above is an abort, as AbortSlew's is, so it ends the window (this
                // jog's, or that of the GOTO or Park it stopped) and Slewing reads the mount from here on. With the
                // other axis still jogging no ":Q" went out and that jog keeps the window.
                if (!other_axis_jogging) {
                    slew_hold_.clear();
                    end_goto_watch_locked();
                    home_stopped_ = true;
                }
                begin_tracking_restore_locked(restore_tracking);
                write_frame_locked();
            }
            ender.reset();  // the tracking restore below can wait for a pulse
            initiator_lock.unlock();
            seams_.initiator("MoveAxis restoring");  // test seam
            restore_tracking_after_jog(restore_tracking, client_tracking_writes);
            return;
        }

        // Use cached tracking state to avoid a mount round-trip that adds latency
        // on Wi-Fi links and can push response time past the STANDARD 1.0s target.
        std::optional<bool> tracking_before_move;
        std::uint64_t client_tracking_writes = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            client_tracking_writes = client_tracking_writes_;
            // With the other axis already jogging and holding a saved state, the cache is the Tracking that jog
            // dropped: saving it would override the saved one (#3409).
            const int other = 1 - axis;
            if (!manual_axis_slewing_[axis] &&
                !(manual_axis_slewing_[other] && manual_axis_tracking_restore_[other].has_value())) {
                // #3921: until the end of an earlier jog has put Tracking back, the cache is what that jog dropped.
                if (tracking_restores_pending_ != 0) {
                    tracking_before_move = tracking_to_restore_;
                } else if (tracking_state_valid_) {
                    tracking_before_move = tracking_state_cached_;
                }
            }
        }

        bump_motion_epoch();  // open-astro#1925: before ":Rv" and the jog

        // decision 0022 rule 2: Slewing is true before ":Rv" and the jog go out; a failed send gives the window back.
        const SlewHoldArm hold = arm_slew_hold(std::chrono::seconds(2));

        // Pause the poll thread so its protocol reads don't hold the protocol
        // mutex while we send the rate + move commands. On Wi-Fi the poll
        // thread's reads can add 200-400ms of contention per blocked command.
        poll_pause_.store(true);

        // Always un-pause, even when a protocol call throws — a throw here
        // previously left poll_pause_ stuck true and the poll thread parked
        // forever (M9).
        const GotoEnder ender(*this);
        try {
            const double multiplier = std::abs(rate) / kSiderealRateDegPerSec;
            seams_.goto_send(":Rv");
            protocol.set_move_rate_sidereal_multiple(multiplier);

            if (axis == 0) {
                if (rate > 0.0) {
                    protocol.start_move_east();
                } else {
                    protocol.start_move_west();
                }
            } else {
                if (rate > 0.0) {
                    protocol.start_move_north();
                } else {
                    protocol.start_move_south();
                }
            }
        } catch (...) {
            poll_pause_.store(false);
            restore_slew_hold(hold);
            start_cap_of_kept_jog(axis);
            throw;
        }

        poll_pause_.store(false);
        seams_.initiator("MoveAxis sent");

        util::MoveAxisCap::Ticket cap;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            jog.confirm();
            end_goto_watch_locked();
            manual_axis_slewing_[axis] = true;
            // #2408, #2651: each non-zero MoveAxis restarts the dead-man, from the command's return.
            cap = move_axis_cap_.arm(axis, move_axis_time_limit());
            limit_stop_unverified_[axis] = false;  // a new motion: the stop of the old limit is not for it
            if (tracking_before_move.has_value()) {
                manual_axis_tracking_restore_[axis] = tracking_before_move;
            }
            // #4169: a client write during the send found this axis not jogging yet, and it is newer than the state
            // read above.
            if (client_tracking_writes_ != client_tracking_writes) {
                const int other = 1 - axis;
                if (!(manual_axis_slewing_[other] && manual_axis_tracking_restore_[other].has_value())) {
                    manual_axis_tracking_restore_[axis] = client_tracking_;
                }
            }
            park_command_active_ = false;
            park_motion_seen_ = false;
            parked_cached_ = false;
            // Re-armed from the command's return.
            slew_hold_.arm(clock_.now(), std::chrono::seconds(2));
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that jogs an axis after a failed GOTO must not be told the OLD
            // goto failed.
            clear_last_slew_error_locked();
        }
        // With initiator_mutex_ still held (no mutex_, decision 0006 rule 4): a newer MoveAxis starts its cap only
        // after this one. A start the slot refuses stops the axis and throws.
        move_axis_cap_.start(cap, move_axis_cap_body(axis));
    }

    // ── The MoveAxis cap (#2408, #2651, #3304) ───────────────────────────────────────────────────────────────────
    // util::MoveAxisCap owns the per-axis slots, the start guard and the deadline run. The driver supplies one start's
    // body: the verified stop's hooks of that axis, the outcome it keeps for Slewing until the next motion command or a
    // reconnect, and the stop of a refused start (fail closed). The body owns the move only while it is neither
    // cancelled nor superseded, and it takes no initiator_mutex_ (decision 0006). A renewal and MoveAxis(axis, 0) end
    // it at their claim or cancel, and start a new one when they cannot be sent (start_cap_of_kept_jog()); a slew,
    // Park, FindHome and AbortSlew once the jog's stop went out (end_caps(), #3905), as does a Sync whose ":Q" stopped
    // the jog; so does a disconnect.
    util::MoveAxisCap::Body move_axis_cap_body(int axis) {
        return {
            .hooks = [this, axis](util::OperationContext& ctx) { return move_axis_cap_hooks(axis, ctx); },
            .outcome = [this, axis](const util::OperationContext& ctx, util::MoveAxisCap::Outcome outcome,
                                    const std::string& text) { keep_move_axis_cap_outcome(axis, ctx, outcome, text); },
            .emergency_stop = [this, axis] { return stop_refused_cap(axis); },
        };
    }

    // The stop of a move whose cap the slot refused, sent as MoveAxis(axis, 0) sends it. The caller holds
    // initiator_mutex_, so no newer command took the axis. A stop that fails leaves the axis reading as moving and
    // throws.
    bool stop_refused_cap(int axis) {
        bool other_axis_jogging = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            other_axis_jogging = manual_axis_slewing_[1 - axis];
        }
        if (axis == 0) {
            protocol_.stop_move_east();
            protocol_.stop_move_west();
        } else {
            protocol_.stop_move_north();
            protocol_.stop_move_south();
        }
        if (!other_axis_jogging) protocol_.abort_motion();
        std::lock_guard<std::mutex> lock(mutex_);
        move_axis_leases().note_axis_stopped(axis);  // #2856: the MoveAxis throws, so no route notes this stop
        motion_owner_.cancel(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
        end_jog_locked(axis);
        hand_tracking_restore_to_other_axis_locked(axis);
        // As MoveAxis(axis, 0) ends the window (decision 0022 rule 2): with the other axis still jogging no ":Q" went
        // out and that jog keeps it.
        if (!other_axis_jogging) slew_hold_.clear();
        write_frame_locked();
        return true;
    }

    // #4029: the time limit of the jog on `axis` has begun a stop that no check has verified. Under mutex_.
    bool limit_stop_unverified_locked(int axis) const {
        return manual_axis_slewing_[axis] && (limit_stop_unverified_[axis] || move_axis_cap_.stop_begun(axis));
    }

    // Ends the cap of `axis`, and keeps whether its stop was not verified: a new cap does not know it when the jog runs
    // on after a send that failed, and end_jog_locked() asks for it. Under mutex_.
    void retire_cap_locked(int axis) {
        limit_stop_unverified_[axis] = limit_stop_unverified_locked(axis);
        move_axis_cap_.cancel(axis);
    }

    // #3905: a MoveAxis command that could not be sent ended the cap of the jog on `axis` at its claim or its cancel.
    // That jog may still run, so while its flag stands it gets a new cap. The caller holds initiator_mutex_.
    void start_cap_of_kept_jog(int axis) {
        util::MoveAxisCap::Ticket kept;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (manual_axis_slewing_[axis]) kept = move_axis_cap_.arm(axis, move_axis_time_limit());
        }
        try {
            move_axis_cap_.start(kept, move_axis_cap_body(axis));  // a default ticket starts nothing
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the send's own error is thrown
        }
    }

    // #3921: the stop of a jog took the state `saved` out of it, and restore_tracking_after_jog() puts it back once the
    // caller has released its locks. Until then a new MoveAxis saves this state, not the cached Tracking. Under mutex_,
    // in the section that ends the jog.
    void begin_tracking_restore_locked(const std::optional<bool>& saved) {
        if (!saved.has_value()) return;
        ++tracking_restores_pending_;
        tracking_to_restore_ = *saved;
    }

    // Tracking can be dropped by stop/abort commands after manual motion: puts back the state the jog saved, after
    // begin_tracking_restore_locked() and with no driver lock held.
    // `client_writes` is client_tracking_writes_ when `saved` was taken: a newer client write wins (#4169).
    void restore_tracking_after_jog(const std::optional<bool>& saved, std::uint64_t client_writes) {
        if (!saved.has_value()) return;
        struct EndRestore {
            ZWOTelescopeDriver& driver;
            ~EndRestore() {
                std::lock_guard<std::mutex> lock(driver.mutex_);
                --driver.tracking_restores_pending_;
            }
        } end_restore{*this};
        try {
            write_tracking(*saved, TrackingWriter::JogEnd, client_writes);
        } catch (const std::exception& ex) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (park_command_active_ || parked_cached_) return;  // the Park that took over ends tracking
            }
            ALPACA_LOG_WARN("ZWO", "Unable to restore tracking state after MoveAxis stop: " + std::string(ex.what()));
        }
    }

    // The jog of `axis` ends once a stop went out. #4396: after a time limit whose stop was not verified, the mount can
    // ignore this one too. It is owed until a check or the polls verify it, or the mount takes a new GOTO, Park or
    // FindHome (#4029). The cap has ended with retire_cap_locked(). Under mutex_.
    void end_jog_locked(int axis) {
        manual_axis_slewing_[axis] = false;
        motion_owner_.set_jogging(axis, false);
        if (std::exchange(limit_stop_unverified_[axis], false) && !relink_stop_.stop_unanswered()) {
            relink_stop_.owe(clock_.now());
        }
    }

    // Ends the caps of `axes`, whose jogs were stopped, and waits for a cap stop already past its gate: the next
    // command follows it on the wire. `lock` (mutex_) is released while it waits.
    void end_caps(std::unique_lock<std::mutex>& lock, std::uint8_t axes) {
        for (int axis = 0; axis < 2; ++axis) {
            if (has_axis(axes, axis)) retire_cap_locked(axis);
        }
        pulse_send_cv_.wait(lock, [this] { return cap_stops_in_flight_ == 0; });
    }

    // `axis` stops jogging: its saved Tracking state goes to the other axis while that one still jogs, as MoveAxis
    // (axis, 0) hands it over, because a later jog saves none while the other holds one (#3409). Caller holds mutex_.
    void hand_tracking_restore_to_other_axis_locked(int axis) {
        const int other = 1 - axis;
        if (manual_axis_slewing_[other] && !manual_axis_tracking_restore_[other].has_value()) {
            manual_axis_tracking_restore_[other] = manual_axis_tracking_restore_[axis];
        }
        manual_axis_tracking_restore_[axis] = std::nullopt;
    }

    // True while the cap body of `axis` still owns its move: not cancelled or superseded, connected and the axis still
    // jogging. Caller holds mutex_.
    bool move_axis_cap_owns_locked(int axis, const util::OperationContext& ctx) const {
        return ctx.stop_reason() == util::StopReason::None && connected_.load() && manual_axis_slewing_[axis];
    }

    // One gated cap stop (decision 0006 rule 6). In one mutex_ section it checks that the body still owns its jog,
    // reads whether the other axis jogs or has a MoveAxis between its claim and its return, and counts the call; the
    // wire calls follow with mutex_ released. A command on either axis claims under mutex_ and then waits for this
    // count in end_pulses(), so it either follows the whole call on the wire or was claimed first: this call then sends
    // nothing, or no ":Q" that would stop the other axis's new jog. The stops are the directional ones of MoveAxis
    // (axis, 0), and ":Q" only when the other axis has no jog.
    void send_move_axis_cap_stop(int axis, const util::OperationContext& ctx) {
        bool other_busy = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!move_axis_cap_owns_locked(axis, ctx)) return;
            other_busy = motion_owner_.jogging(1 - axis);
            ++cap_stops_in_flight_;
        }
        struct EndStop {
            ZWOTelescopeDriver& driver;
            ~EndStop() {
                std::lock_guard<std::mutex> lock(driver.mutex_);
                --driver.cap_stops_in_flight_;
                driver.pulse_send_cv_.notify_all();
            }
        } end_stop{*this};
        seams_.goto_send(axis == 0 ? ":Qe" : ":Qn");
        if (axis == 0) {
            protocol_.stop_move_east();
            protocol_.stop_move_west();
        } else {
            protocol_.stop_move_north();
            protocol_.stop_move_south();
        }
        if (!other_busy) protocol_.abort_motion();
    }

    // The hooks of one axis's verified stop. Each runs with no driver lock held between exchanges (decision 0016). The
    // status is the mount's (":GU" reports the whole mount), so it reads stopped while the other axis jogs or has a
    // MoveAxis pending and the axis's own position decides; the position is the axis's own coordinate with the other
    // field pinned (RA and Dec, or azimuth and altitude on an alt-az mount).
    util::StopVerifyHooks move_axis_cap_hooks(int axis, const util::OperationContext& ctx) {
        const auto send_stop = [this, axis, &ctx] { send_move_axis_cap_stop(axis, ctx); };
        const auto read_status = [this, axis]() -> std::optional<util::MotionStatusReading> {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_.load()) return std::nullopt;
                if (motion_owner_.jogging(1 - axis)) {
                    return util::MotionStatusReading{false, clock_.now()};
                }
            }
            const StatusInfo status = protocol_.get_status();
            return util::MotionStatusReading{!status.stop_or_tracking, clock_.now()};
        };
        const auto read_position = [this, axis]() -> std::optional<util::PositionReading> {
            bool alt_az = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_.load()) return std::nullopt;
                alt_az = cached_status_ && cached_status_->mode == MountMode::AltAzimuth;
            }
            double first = 0.0;
            double second = 0.0;
            if (alt_az) {
                // TODO: near the zenith the azimuth of a tracking alt-az mount moves faster than StillnessCheck's
                // tolerance, so an axis-0 cap stop can read as not verified; the check needs a tracking-rate allowance.
                const HorizontalCoordinates horizontal = protocol_.get_current_horizontal();
                first = horizontal.azimuth_degrees / kHoursToDegrees;
                second = horizontal.altitude_degrees;
            } else {
                const EquatorialCoordinates equatorial = protocol_.get_current_equatorial();
                first = equatorial.ra_hours;
                second = equatorial.dec_degrees;
            }
            // The axis's coordinate: axis 0 reports it as hours (the field axis_movement_arcsec scales back by 15).
            const util::MountPosition position{axis == 0 ? first : 0.0, axis == 0 ? 0.0 : second};
            return util::PositionReading{position, clock_.now()};
        };
        return {send_stop, read_status, read_position};
    }

    // What the cap kept, only while the body still owns its move. The stop verified: the axis is at rest and Slewing
    // raises the text (INFO, decision 0007 rule 9: a client causes it). The stop did not verify: the flag stays, so the
    // axis may still move and Slewing raises the failure (WARN).
    // Lease book (#2856): note_axis_stopped() stays here, under mutex_ beside the flag write.
    void keep_move_axis_cap_outcome(int axis, const util::OperationContext& ctx, util::MoveAxisCap::Outcome outcome,
                                    const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!move_axis_cap_owns_locked(axis, ctx)) return;  // a newer command, a stop or a disconnect owns the axis
        last_slew_error_ = util::MoveAxisCap::report(outcome, last_slew_error_, text);
        if (outcome == util::MoveAxisCap::Outcome::StopFailed) {
            write_frame_locked();
            ALPACA_LOG_WARN("ZWO", last_slew_error_);
            return;
        }
        move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jog
        motion_owner_.cancel(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
        limit_stop_unverified_[axis] = false;
        end_jog_locked(axis);
        hand_tracking_restore_to_other_axis_locked(axis);
        write_frame_locked();
        ALPACA_LOG_INFO("ZWO", last_slew_error_);
    }

    std::pair<double, double> get_axis_rate_range(int axis) const override {
        if (axis == 0 || axis == 1) {
            return {0.0, kMaxMoveAxisRateDegPerSec};
        }
        return {0.0, 0.0};
    }

    std::vector<std::pair<double, double>> get_axis_rate_ranges(int axis) const override {
        if (axis == 0 || axis == 1) {
            return {{0.0, kMaxMoveAxisRateDegPerSec}};
        }
        if (axis == 2) {
            return {};
        }
        throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
    }

    bool get_slewing() const override {
        if (slewing_without_settle()) return true;
        std::lock_guard<std::mutex> lock(mutex_);
        return settle_.active(clock_.now());
    }

    // Slewing without the settle time after a landing: what the driver's own waits ask.
    bool slewing_without_settle() const {
        check_connected();

        const auto now = clock_.now();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // open-astro#575: surface a stored async-slew failure as an error
            // instead of a silent false, until AbortSlew or a new slew
            // initiator clears it (see last_slew_error_). Checked before the
            // force window below so a rejected GOTO reports the error right
            // away instead of waiting it out.
            if (!last_slew_error_.empty()) {
                throw AlpacaException(last_slew_error_);
            }
            if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
                return true;
            }
            if (slew_hold_.active(now)) {
                return true;
            }
            if (own_goto_in_flight_locked()) return true;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (park_command_active_) return true;
        const auto frame = frame_locked();
        return !frame.parked.value_or(false) && !measured(frame.status, "Slewing").stop_or_tracking;
    }

    double get_target_declination() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();
        if (!target_dec_set_) {
            throw AlpacaException::asked_too_early("TargetDeclination has not been set");
        }
        return target_dec_degrees_;
    }

    void set_target_declination(double dec) override {
        util::check_target_declination_arguments(dec);
        check_writable_state();
        std::lock_guard<std::mutex> target_lock(target_write_mutex_);

        {
            std::lock_guard<std::mutex> lock(mutex_);
            target_dec_degrees_ = dec;
            target_dec_set_ = true;
        }

        if (connected_.load()) {
            protocol_.set_target_dec(dec);
        }
    }

    double get_target_right_ascension() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();
        if (!target_ra_set_) {
            throw AlpacaException::asked_too_early("TargetRightAscension has not been set");
        }
        return target_ra_hours_;
    }

    void set_target_right_ascension(double ra) override {
        util::check_target_right_ascension_arguments(ra);
        check_writable_state();
        std::lock_guard<std::mutex> target_lock(target_write_mutex_);

        {
            std::lock_guard<std::mutex> lock(mutex_);
            target_ra_hours_ = ra;
            target_ra_set_ = true;
        }

        if (connected_.load()) {
            protocol_.set_target_ra(ra);
        }
    }

    int get_tracking_rate() const override {
        check_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!tracking_rate_valid_)
            throw AlpacaException("TrackingRate telemetry is not available yet", AlpacaError::DriverException);
        return tracking_rate_cached_;
    }

    void set_tracking_rate(int rate) override {
        util::check_tracking_rate(kCommandLimits, rate, GateChecks{*this, "TrackingRate"});

        protocol_.set_tracking_rate(rate);

        std::lock_guard<std::mutex> lock(mutex_);
        tracking_rate_cached_ = rate;
        tracking_rate_valid_ = true;
    }

    std::vector<int> get_tracking_rates() const override {
        return {0, 1, 2};
    }

    std::chrono::system_clock::time_point get_utc_date() const override {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();
        if (const auto utc = utc_offset_.current(clock_.now())) return *utc;
        throw AlpacaException("UTCDate has not been established; set the mount time first",
                              AlpacaError::InvalidOperation);
    }

    std::optional<std::chrono::system_clock::time_point> utc_anchor_for_testing() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return utc_offset_.current(clock_.now());
    }

    void set_utc_date(std::chrono::system_clock::time_point utc) override {
        util::check_utc_date_arguments(kCommandLimits, utc);
        check_writable_state();
        refuse_while_moving("UTCDate");
        std::uint64_t session;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            session = utc_session_;
            ++utc_write_generation_;  // a host clock re-sync decided before this write sends and publishes nothing
        }
        // Use UTC timezone on mount time sync to avoid timezone-sign ambiguities.
        const int offset_minutes = 0;
        TimeInfo info = from_utc_time_point(utc, offset_minutes);
        const auto client_minus_host = utc - std::chrono::system_clock::now();  // before the write (#409)

        // The wire write and the anchor below go together, so the connect's host-time
        // sync cannot land between them and leave the mount and the anchor apart.
        std::lock_guard<std::mutex> time_write(time_write_mutex_);
        const bool written = connected_.load();
        if (written) {
            protocol_.set_time_info(info);
            std::lock_guard<std::mutex> lock(mutex_);
            ++utc_client_writes_;  // newer than the connect's host-time sync, which then skips
        }

        std::lock_guard<std::mutex> lock(mutex_);
        // A completed write to an old link must not replace a new session's or offline client's anchor.
        if (session != utc_session_) return;
        utc_offset_.set(utc, clock_.now());
        if (written) client_utc_session_ = session;
        timezone_offset_minutes_ = offset_minutes;
        timezone_valid_ = true;
        if (connected_.load()) {
            // The mount now runs on the client's clock and so does the cached
            // pointing time; on a disciplined host say so once (open-astro#409).
            alpacacore::util::ClientUtcWarning::warn_once("ZWO", client_minus_host, client_disagreement_warned_);
        }
    }

    void find_home() override {
        check_connected();
        ensure_not_parked("FindHome");
        // open-astro#720: a pending GOTO setup must not send ":MS" after ":hC". open-astro#2073: nor may a SlewAsync
        // claim between the fence and ":hC" (initiator_mutex_, held to the end).
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        fence_goto();
        PendingCommand pending(*this);
        claim_slew(pending, /*home=*/true);
        clear_jog_for_initiator();
        seams_.initiator("FindHome");
        bump_motion_epoch();  // open-astro#1925: before ":hC"
        // decision 0022 rule 2: Slewing is true before ":hC" goes out; a failed send gives the window back.
        const SlewHoldArm hold = arm_slew_hold(std::chrono::seconds(5));
        const GotoEnder ender(*this);
        try {
            seams_.goto_send(":hC");
            protocol_.go_home();
        } catch (...) {
            restore_slew_hold(hold);
            throw;
        }
        seams_.initiator("FindHome sent");
        std::lock_guard<std::mutex> lock(mutex_);
        end_goto_watch_locked();
        parked_cached_ = false;
        park_command_active_ = false;
        park_motion_seen_ = false;
        park_state_cached_ = false;
        write_frame_locked();
        // Re-armed from the command's return: it covers the polls before the mount's status shows motion.
        slew_hold_.arm(clock_.now(), std::chrono::seconds(5));
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that calls FindHome after a failed GOTO must not be told the OLD
        // goto failed while it's homing.
        clear_last_slew_error_locked();
        end_owed_stop_locked();
        home_command_active_ = true;           // #2408: until the poll sees it end, for refuse_while_moving()
        home_command_started_ = clock_.now();  // #2823: the home-search bound runs from here
        home_deadline_.reset();
        home_stopped_ = false;
    }

    void park() override {
        check_connected();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (park_failed_) clear_last_slew_error_locked();
        }
        // open-astro#720: a pending GOTO setup must not send ":MS" after ":hP". open-astro#2073: nor may a SlewAsync
        // claim between the fence and ":hP" (initiator_mutex_, held to the end: the ":GU" mode read, the ":Td" and
        // ":GU" of Tracking=false (#2097) and the no-reply ":hP", wire time an AbortSlew would wait for on the I/O
        // lock anyway).
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        fence_goto();
        PendingCommand pending(*this);
        claim_slew(pending);
        clear_jog_for_initiator();
        seams_.initiator("Park");
        if (get_at_park()) {
            std::lock_guard<std::mutex> lock(mutex_);
            clear_last_slew_error_locked();
            end_owed_stop_locked();
            return;
        }
        auto& protocol = protocol_;
        // Older firmware can omit both mode flags: get_status() returns Unknown in that case.
        // An exception means there was no usable read on which to authorize this motion.
        if (protocol.get_status().mode == MountMode::AltAzimuth) {
            throw AlpacaException("Park is only supported by the mount in equatorial (GEM) mode",
                                  AlpacaError::InvalidOperation);
        }
        bump_motion_epoch();  // open-astro#1925: before ":Td" and ":hP", after the no-op and AltAz returns
        // open-astro#2097: an AM5 on firmware 1.8.8 ignores ":hP#" while tracking is on (rig: no motion for 30 s, then
        // parked within 6 s of the same ":hP#" after ":Td#"). A parked mount does not track, so stop tracking first.
        write_tracking(false, TrackingWriter::Park);

        // decision 0022 rule 2: Slewing is true before ":hP" goes out (after the no-op return, the AltAz refusal and
        // the ":Td", which start no motion); a failed send gives the window back.
        const SlewHoldArm hold = arm_slew_hold(std::chrono::seconds(5));
        const GotoEnder ender(*this);
        try {
            seams_.goto_send(":hP");
            protocol.park();
        } catch (...) {
            restore_slew_hold(hold);
            throw;
        }
        seams_.initiator("Park sent");

        std::lock_guard<std::mutex> lock(mutex_);
        end_goto_watch_locked();
        end_owed_stop_locked();
        parked_cached_ = false;
        park_command_active_ = true;
        park_command_started_ = clock_.now();
        park_motion_seen_ = false;
        // Re-armed from the command's return: it covers the polls before the mount's status shows motion.
        slew_hold_.arm(clock_.now(), std::chrono::seconds(5));
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that calls Park after a failed GOTO must not be told the OLD goto
        // failed while it's parking.
        clear_last_slew_error_locked();
    }

    void abort_slew() override {
        // The stop check (#2966) starts once the locks below are released: declared first, destroyed last.
        const StopVerifyStarter start_stop_verify_after{*this};
        check_connected(/*skip_fault=*/true);
        ensure_not_parked("AbortSlew");
        stop_axes(util::MotionOwner::kBothAxes);
        // open-astro#575 / #720: fence a GOTO body still writing the target
        // (revoke its claim, wait for its call in flight), so it neither sends
        // ":MS" after this abort nor records its rejection as a slew failure. A
        // ":MS" already on the wire when the fence lands goes out before the
        // ":Q" below, which stops it. open-astro#2073: initiator_mutex_ (held to the end) keeps a SlewAsync from
        // claiming between the fence and ":Q".
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        fence_goto();
        bool owed = false;
        {
            // #3921: before the ":Q", which can fail: the stop check then sends it again. Not during a jog, a Park or a
            // FindHome, which keep their own limit when it fails: a later ":Q" would stop a Park that then reads as
            // parked, and a jog whose flag stays.
            std::lock_guard<std::mutex> lock(mutex_);
            if (!jog_park_or_home_locked()) {
                if (goto_watch_) goto_watch_->target.reset();  // where this GOTO stops is no missed target
                stop_unsent_ = true;
                stop_verify_pending_ = true;
            }
            // #4029: owed with nothing sent, so no poll ends it. A mount at rest is owed no stop; the frame shows the
            // motion this driver started too (write_frame_locked()).
            const auto frame = snapshot_.read();
            owed = frame && frame->value.status && !frame->value.status->stop_or_tracking;
            if (owed) relink_stop_.owe();
        }
        seams_.initiator("AbortSlew");
        protocol_.abort_motion();
        std::unique_lock<std::mutex> lock(mutex_);
        end_caps(lock, util::MotionOwner::kBothAxes);  // #3905: a ":Q" that threw leaves the jogs and their caps
        end_jog_locked(0);
        end_jog_locked(1);
        end_goto_watch_locked();
        manual_axis_tracking_restore_[0] = std::nullopt;
        manual_axis_tracking_restore_[1] = std::nullopt;
        park_command_active_ = false;
        park_motion_seen_ = false;
        slew_hold_.clear();
        // open-astro#575: AbortSlew is a valid clearing command for a stored
        // slew failure -- the client acted on the error, so the next
        // Slewing read must answer normally again.
        clear_last_slew_error_locked();
        // #2408 (#2396 AB-4): a stop the mount did not hear counted as done. The stop check verifies it (#2966).
        request_stop_verify_locked(owed);
    }

    void pulse_guide(int direction, int duration) override {
        util::check_pulse_guide(kCommandLimits, direction, duration, GateChecks{*this, "PulseGuide"});
        const bool ra_axis = (direction == 2 || direction == 3);
        const bool dec_axis = (direction == 0 || direction == 1);

        // 0..kDefaultMaxPulseGuideMs: the gate refuses a longer pulse (#2292); it is no longer clamped.
        const int effective_duration = duration;
        double guide_rate_deg_per_sec = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            refuse_pulse_during_slew_locked(clock_.now());  // for a zero duration; checked again as the pulse is queued
            if (effective_duration == 0) {
                motion_owner_.check_pulse_axis(ra_axis ? 0 : 1);  // the claim below refuses the others (#4115)
                return;
            }
            guide_rate_deg_per_sec = ra_axis ? guide_rate_.ra : guide_rate_.dec;
        }
        guide_rate_deg_per_sec = std::abs(guide_rate_deg_per_sec);
        if (guide_rate_deg_per_sec <= 0.0) {
            // ITelescopeV4: a pulse that cannot move the mount is refused (#3921). Only the mount's own ":Ggr" reads 0.
            throw AlpacaException("PulseGuide requires a guide rate above zero; set a GuideRate first",
                                  AlpacaError::InvalidOperation);
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto reading = snapshot_.read();
            if (reading && reading->value.equatorial) {
                const auto& eq = *reading->value.equatorial;
                ALPACA_LOG_DEBUG(
                    "ZWO",
                    "PulseGuide pre dir=" + std::to_string(direction) +
                        " ra_hours=" + std::to_string(eq.ra_hours) +
                        " dec_deg=" + std::to_string(eq.dec_degrees));
            }
        }

        ALPACA_LOG_DEBUG(
            "ZWO",
            "PulseGuide start dir=" + std::to_string(direction) +
                " duration_ms=" + std::to_string(effective_duration) +
                " ra_axis=" + std::string(ra_axis ? "true" : "false") +
                " dec_axis=" + std::string(dec_axis ? "true" : "false") +
                " guide_rate_deg_per_sec=" + std::to_string(guide_rate_deg_per_sec) +
                " tracking=" + std::string(get_tracking() ? "true" : "false"));

        const double duration_sec = static_cast<double>(effective_duration) / 1000.0;
        const double expected_deg = guide_rate_deg_per_sec * duration_sec;
        const double expected_hours = ra_axis
            ? ((direction == 3 ? -expected_deg : expected_deg) / 15.0)
            : 0.0;
        const double expected_dec = dec_axis
            ? (direction == 1 ? -expected_deg : expected_deg)
            : 0.0;

        PulseTask task;
        task.direction = direction;
        task.duration_ms = effective_duration;
        task.ra_axis = ra_axis;
        task.guide_rate_deg_per_sec = 0.0;
        task.expected_ra_hours = expected_hours;
        task.expected_dec_degrees = expected_dec;

        seams_.initiator("PulseGuideQueue");
        const int axis = ra_axis ? 0 : 1;  // #2263: each axis has its own queue, drain and window
        // open-astro#2096: the drain decision and its start are one step against a reset and another PulseGuide, so a
        // late start never supersedes a newer drain that already took a task.
        std::lock_guard<std::mutex> start_lock(pulse_start_mutex_);
        bool start_drain = false;
        util::MotionClaim claim;
        util::HoldWindow pulse_before;  // the window this call replaces, for a refused drain start
        util::HoldWindow::mono pulse_armed_until{};
        {
            // open-astro#2093: the epoch moves in the same section that queues the task, under target_write_mutex_,
            // so an older Sync's ownership check and its stop fall wholly before the queue (and its reset drops this
            // pulse, or it sees the new epoch) and never after this pulse's ":Mg". A pure bump: a stored slew failure
            // stays.
            std::lock_guard<std::mutex> target_lock(target_write_mutex_);
            // Match the connect reset's pulse -> state order (#714); state remains the leaf.
            std::lock_guard<std::mutex> lock(pulse_mutex_);
            std::lock_guard<std::mutex> state_lock(mutex_);
            const auto now = clock_.now();
            // #2263, #2459, ITelescopeV4: refused while a slew, park or home runs, or while MoveAxis moves this axis;
            // nothing has changed yet. The other axis is not checked.
            refuse_pulse_during_slew_locked(now);
            auto& pulse = pulse_[axis];
            // A queued pulse shares the drain's claim. end_pulses() clears drain_active under these same locks
            // when it claims a jog, so the next pulse on that axis must pass the new drain's jog check.
            start_drain = !pulse.drain_active;
            if (start_drain) claim = motion_owner_.claim(util::MotionCommand::PulseGuide, axis);
            ++slew_error_epoch_;
            last_pulse_error_.clear();
            const auto start_time = std::max(pulse.queue_end, now);
            pulse.queue_end = start_time + std::chrono::milliseconds(effective_duration);
            ra_offset_hours_ += expected_hours;
            dec_offset_deg_ = bound_dec_offset(dec_offset_deg_ + expected_dec);
            pulse_before = pulse.hold;
            pulse.hold.arm(now, (pulse.queue_end - now) + kPulseGuideHold);
            pulse_armed_until = pulse.hold.until();
            pulse.queue.push_back(task);
            snapshot_.write([](PolledFrame&) {});
            if (start_drain) {
                // A new drain has taken no task yet: a redundant connect before it pops one keeps no stale end (#2095).
                pulse.task_end = now;
            }
            pulse.drain_active = true;
        }
        if (!start_drain) return;
        seams_.initiator("PulseGuide");
        try {
            pulse_slot_[axis].start(
                [this, axis, claim](util::OperationContext& ctx) { drain_pulses(ctx, axis, claim); });
        } catch (...) {
            // No drain runs, so nobody would send what is queued (decision 0006 "Thread refusal").
            {
                std::lock_guard<std::mutex> lock(pulse_mutex_);
                std::lock_guard<std::mutex> state_lock(mutex_);
                auto& pulse = pulse_[axis];
                // #3907: a connect since the queue section has dropped this pulse already, and its offset with it.
                drop_unsent_pulses_locked(pulse);
                pulse.queue_end = std::chrono::steady_clock::time_point{};
                pulse.drain_active = false;
                // decision 0022 rule 2: no ":Mg" goes out, so the pulse window is given back as this call found it.
                // This call found no drain, so no pulse still owns the window; the value it replaced is restored, not
                // cleared, because its end is the link-staleness base after a guide pause (update_link_state()).
                // Not when a connect or a disconnect has replaced the window since (pulse_start_mutex_ keeps out
                // every other writer).
                if (pulse.hold.until() == pulse_armed_until) pulse.hold = pulse_before;
            }
            if (!connected_.load()) throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
            throw;
        }
    }

    void set_park() override {
        check_connected();
        // Held to the end: no motion starts between the check and the mount storing its position.
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        {
            // As Slewing. A guide pulse does not count: stop_axes() ends it.
            std::lock_guard<std::mutex> lock(mutex_);
            const auto reading = snapshot_.read();
            const bool reads_moving = reading && reading->value.status && !reading->value.parked.value_or(false) &&
                                      !reading->value.status->stop_or_tracking;
            const auto now = clock_.now();
            if (own_command_moving_locked() || slew_hold_.active(now) || settle_.active(now) ||
                (reads_moving && !pulse_guiding_locked(now))) {
                throw AlpacaException("SetPark is not allowed while the mount is moving",
                                      AlpacaError::InvalidOperation);
            }
        }
        stop_axes(util::MotionOwner::kBothAxes);
        if (!protocol_.set_custom_park_here()) {
            throw AlpacaException("Mount rejected set park request", AlpacaError::InvalidOperation);
        }
    }

    void slew_to_coordinates(double ra, double dec) override {
        wait_for_slew(start_slew_to_coordinates(ra, dec, "SlewToCoordinates"));
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        start_slew_to_coordinates(ra, dec, "SlewToCoordinatesAsync");
    }

    void slew_to_target() override { wait_for_slew(start_slew_to_target()); }

    void slew_to_target_async() override { start_slew_to_target(); }

    // Returns the GOTO's claim, for wait_for_slew().
    std::uint64_t start_slew_to_target() {
        check_connected();
        ensure_not_parked("SlewToTargetAsync");
        double ra = 0.0;
        double dec = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException::asked_too_early("Target coordinates not set");
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        return start_slew(ra, dec, "SlewToTargetAsync");
    }

    // The GOTO body: site/time sync, then ":Sr"/":Sd"/":MS" with the one e7 retry. Every wire call goes through
    // the send gate (send_goto_locked()). decision 0006 "Claim": the body writes driver state only while it holds the
    // claim it was started for, and releases the poll pause in the same mutex_ section as its flag block; a body that
    // lost the claim writes nothing but the watch over a GOTO the mount took (send_goto_start(), #3921), because the
    // fence that took the claim already cleaned up.
    void run_goto(util::OperationContext& ctx, std::uint64_t claim, double target_ra, double target_dec) {
        // open-astro#720: a GOTO that stops before ":MS" (or after the mount rejected it) started no slew, so it must
        // not leave its 5 s Slewing force window behind. A GOTO it was to replace runs on (#3921).
        // decision 0022 rule 2: that window ends here, and Slewing raises a kept error.
        auto abandon = [&](const std::string& error = {}) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (goto_claim_ != claim) return;
            // open-astro#575: a stopped body (a fence, a newer GOTO, a lost link, Connected=false) is not a failure.
            if (!error.empty() && ctx.stop_reason() == util::StopReason::None && connected_.load()) {
                last_slew_error_ = "SlewToTargetAsync failed: " + error;
                last_slew_error_claim_ = claim;
            }
            slew_hold_.clear();
            goto_claim_ = 0;
            poll_pause_.store(false);
        };
        auto send = [&](std::string_view label, auto&& fn) {
            std::unique_lock<std::mutex> lock(mutex_);
            return send_goto_locked(lock, claim, ctx, label, fn);
        };
        auto& protocol = protocol_;
        try {
            if (!synchronize_mount_time_and_site_for_goto(ctx, claim)) {
                abandon();
                return;
            }
            for (int attempt = 0; attempt < 3; ++attempt) {
                try {
                    // Target registers are shared with Sync and property writes; restore both on every retry.
                    std::lock_guard<std::mutex> target_lock(target_write_mutex_);
                    bool accepted = false;
                    if (!send(":Sr", [&] { protocol.set_target_ra(target_ra); }) ||
                        !send(":Sd", [&] { protocol.set_target_dec(target_dec); }) ||
                        !send(":MS", [&] { accepted = send_goto_start(claim, target_ra, target_dec); })) {
                        abandon();
                        return;
                    }
                    if (!accepted) {
                        throw AlpacaException("Mount rejected GOTO request", AlpacaError::InvalidOperation);
                    }
                    return;
                } catch (const AlpacaException& ex) {
                    // #2408 (#2396 AB-2): ":MS" with no reply or "N/A" is not acceptance, and the mount may have
                    // started: stop it and fail. The mount may miss that ":Q" too, so the watch send_goto_start() began
                    // stays until a poll sees the mount at rest (#3921).
                    if (is_ms_unconfirmed_error(ex)) {
                        ALPACA_LOG_WARN("ZWO", std::string(ex.what()) + "; stopping the mount");
                        const auto stop = [&] {
                            owe_stop();
                            protocol.abort_motion();
                            std::lock_guard<std::mutex> lock(mutex_);
                            relink_stop_.owe(clock_.now());  // #4029: until the polls see the mount at rest
                        };
                        if (!send(":Q", stop)) {
                            abandon();
                            return;
                        }
                        abandon(ex.what());
                        return;
                    }
                    // #2408: e3 (busy) is a refusal too, never a stop-and-resend: nothing shows it is transient.
                    // #2408 (#2396 AB-13): e5 (target under the horizon) is a refusal: an error, never sent again
                    // after a site and time re-push (#2395, "Motion fails closed"). Only e7, the mount's own "time
                    // and position not synchronized", is answered once with the site and time it asked for.
                    if (attempt == 0 && is_ms_time_site_not_synchronized_error(ex)) {
                        ALPACA_LOG_WARN("ZWO", "GOTO rejected with e7; synchronizing site/time and retrying once");
                        if (!synchronize_mount_time_and_site_for_goto(ctx, claim)) {
                            abandon();
                            return;
                        }
                        continue;
                    }
                    if (is_ms_time_site_not_synchronized_error(ex)) {
                        ALPACA_LOG_WARN("ZWO",
                                        "GOTO rejected by mount (e7: time and position not synchronized); "
                                        "verify SiteLatitude/SiteLongitude and UTCDate.");
                    } else if (is_ms_target_under_horizon_error(ex)) {
                        // The client chose the target, so this is a client-caused failure (decision 0007 rule 9).
                        ALPACA_LOG_INFO("ZWO",
                                        "GOTO rejected by mount (e5: target under horizon); "
                                        "verify SiteLatitude/SiteLongitude and UTCDate.");
                    } else {
                        ALPACA_LOG_WARN("ZWO", "GOTO failed: " + std::string(ex.what()));
                    }
                    abandon(ex.what());
                    return;
                }
            }
        } catch (const std::exception& ex) {
            ALPACA_LOG_WARN("ZWO", "GOTO failed: " + std::string(ex.what()));
            abandon(ex.what());
        }
    }

    void sync_to_coordinates(double ra, double dec) override {
        util::check_sync_arguments(ra, dec, "SyncToCoordinates");
        check_connected();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            target_ra_hours_ = ra;
            target_dec_degrees_ = dec;
            target_ra_set_ = true;
            target_dec_set_ = true;
        }
        // Sync the caller's own pair; a concurrent target setter must not replace it.
        sync_to_pair(ra, dec, "SyncToCoordinates");
    }

    void sync_to_target() override {
        check_connected();
        ensure_not_parked("SyncToTarget");

        double target_ra = 0.0;
        double target_dec = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException::asked_too_early("Target coordinates not set");
            }
            target_ra = target_ra_hours_;
            target_dec = target_dec_degrees_;
        }

        util::check_sync_arguments(target_ra, target_dec, "SyncToTarget");
        sync_to_pair(target_ra, target_dec, "SyncToTarget");
    }

    // Syncs to the given pair; callers validate it (and, for SyncToCoordinates, publish it) first.
    void sync_to_pair(double target_ra, double target_dec, const char* operation) {
        util::check_sync_state(kCommandLimits, GateChecks{*this, operation});
        // #2408: a handset mount keeps its reference across power-ups, so every Sync is bounded from the reported
        // position, before anything is sent. Read from the mount: a GOTO start drops the polled position.
        const EquatorialCoordinates before = protocol_.get_current_equatorial();
        util::MountPosition reported{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            reported = {before.ra_hours + ra_offset_hours_,
                        std::clamp(before.dec_degrees + dec_offset_deg_, -90.0, 90.0)};
        }
        util::check_sync_bound(operation, reported, {target_ra, target_dec}, max_sync_offset_degrees());
        // A pending setup/retry must not consume the target registers replaced by Sync.
        // An accepted GOTO stays watched until the mount takes the sync, which it refuses while it moves (e4).
        fence_goto();
        // The epoch is read in the reset's section (#2093): a pulse queued before it is dropped, one queued after it
        // moves the epoch this Sync checks.
        const uint64_t sync_epoch = stop_axes(util::MotionOwner::kBothAxes);

        auto& protocol = protocol_;

        // Every newer initiator (GOTO, PulseGuide, MoveAxis, FindHome, Park, Unpark, AbortSlew) bumps
        // slew_error_epoch_. Once it has moved, a newer command owns the motion and this older Sync must not stop it,
        // unless that command is a GOTO the mount has not accepted yet: its retry restores its own target. GOTO,
        // MoveAxis, FindHome, Park and Unpark bump it under target_write_mutex_ before their wire command
        // (open-astro#1925), and PulseGuide in the section that queues its pulse (#2093), so each check below and the
        // wire call it guards land wholly before that command or not at all.
        // Caller holds target_write_mutex_: a newer GOTO holds it across each MS attempt and clears
        // goto_claim_ on acceptance under it, so the check and MS acceptance cannot interleave.
        auto require_ownership = [&]() {
            std::lock_guard<std::mutex> lock(mutex_);
            if (slew_error_epoch_ != sync_epoch && goto_claim_ == 0) {
                throw AlpacaException("Sync superseded by a newer command", AlpacaError::InvalidOperation);
            }
        };

        // The mount took the sync, so it is at rest: a GOTO it ran is over, and its target means nothing in the new
        // coordinates. Under target_write_mutex_, so a newer GOTO is not accepted yet.
        auto goto_at_rest = [&]() {
            seams_.initiator("Sync sent");  // test seam
            std::lock_guard<std::mutex> lock(mutex_);
            if (goto_watch_) end_goto_watch_locked();
        };

        auto attempt_sync = [&]() {
            std::lock_guard<std::mutex> target_lock(target_write_mutex_);
            require_ownership();
            const GotoEnder ender(*this);  // the poll could compare the new coordinates with the GOTO's target
            try {
                protocol.sync_target_equatorial(target_ra, target_dec);
                goto_at_rest();
                return true;
            } catch (const AlpacaException& ex) {
                if (is_equipment_moving_error(ex)) {
                    return false;
                }
                if (ex.error_code() != AlpacaError::InvalidValue) {
                    throw;
                }
                // Fallback for firmware that does not accept :SMMC.
                protocol.set_target_ra(target_ra);
                protocol.set_target_dec(target_dec);
                protocol.sync_target();
                goto_at_rest();
                return true;
            }
        };

        // The ":Q" of this Sync. Where it stops a GOTO is no missed target, and a FindHome it stops has not failed.
        auto stop_motion = [&]() {
            std::lock_guard<std::mutex> target_lock(target_write_mutex_);
            require_ownership();
            const GotoEnder ender(*this);
            protocol.abort_motion();
            seams_.initiator("Sync stopped");  // test seam
            std::lock_guard<std::mutex> lock(mutex_);
            if (goto_watch_) goto_watch_->target.reset();
            home_stopped_ = true;
        };

        // :SMMC can fail with e4 (equipment moving) if the mount is still settling
        // from a prior slew.  Wait for motion to stop and retry.
        if (!attempt_sync()) {
            stop_motion();
            for (int retry = 0; retry < 5; ++retry) {
                clock_.sleep_for(std::chrono::milliseconds(200));
                end_jogs_sync_stopped(sync_epoch);
                try {
                    if (!slewing_without_settle()) {
                        break;
                    }
                } catch (const std::exception&) {
                }
            }
            if (!attempt_sync()) {
                // Last resort: abort again and try the set-target + :CM path.
                // The sync command needs no GotoEnder here: this stop takes the target away.
                stop_motion();
                clock_.sleep_for(std::chrono::milliseconds(300));
                end_jogs_sync_stopped(sync_epoch);
                std::lock_guard<std::mutex> target_lock(target_write_mutex_);
                require_ownership();
                protocol.set_target_ra(target_ra);
                protocol.set_target_dec(target_dec);
                protocol.sync_target();
                goto_at_rest();
            }
        }
        // open-astro#2492: the offset is taken from a position read after the sync command. A cached sample can be
        // from before it (the poll publishes every 250 ms), and a sync the mount applied would then count twice.
        EquatorialCoordinates raw;
        bool has_raw = false;
        try {
            raw = protocol.get_current_equatorial();
            has_raw = true;
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the Sync keeps no offset when the read fails
            // No offset change; the cached position is dropped below.
        }
        if (has_raw) {
            const double ra_delta = util::wrap_hour_angle(target_ra - raw.ra_hours);
            const double dec_delta = target_dec - raw.dec_degrees;
            std::lock_guard<std::mutex> lock(mutex_);
            ra_offset_hours_ = std::fmod(ra_offset_hours_ + ra_delta, 24.0);
            if (ra_offset_hours_ < 0.0) {
                ra_offset_hours_ += 24.0;
            }
            dec_offset_deg_ = bound_dec_offset(dec_offset_deg_ + dec_delta);
            cached_equatorial_ = raw;
            write_frame_locked();
        } else {
            std::lock_guard<std::mutex> lock(mutex_);
            cached_equatorial_.reset();
            write_frame_locked();
        }
    }

    // #3905: the ":Q" of a Sync stops a MoveAxis too. Its jog and cap end here, once the mount reads stopped; until
    // then, and when the read fails, both stay. A command newer than the Sync (`sync_epoch`) owns the axes.
    void end_jogs_sync_stopped(std::uint64_t sync_epoch) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!manual_axis_slewing_[0] && !manual_axis_slewing_[1]) return;
        }
        try {
            if (!protocol_.get_status().stop_or_tracking) return;
        } catch (const std::exception&) {
            return;
        }
        std::optional<bool> restore_tracking;
        std::uint64_t client_tracking_writes = 0;
        // A MoveAxis is wholly before this step, and has moved the epoch, or after it, and finds the state to put back
        // (begin_tracking_restore_locked()).
        std::unique_lock<std::mutex> initiator_lock(initiator_mutex_);
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (slew_error_epoch_ != sync_epoch) return;
            // A cap stop already past its gate is waited for first, with the caps left alone: a PulseGuide that comes
            // during the wait owns the axes, and the jog it leaves keeps its cap. The caps then end with the flags.
            if (cap_stops_in_flight_ != 0) {
                lock.unlock();
                seams_.initiator("Sync waits");  // test seam
                lock.lock();
            }
            pulse_send_cv_.wait(lock, [this] { return cap_stops_in_flight_ == 0; });
            if (slew_error_epoch_ != sync_epoch) return;  // a command came during the wait
            for (const int axis : {0, 1}) {  // #2856: no route notes this stop
                retire_cap_locked(axis);
                if (manual_axis_slewing_[axis]) move_axis_leases().note_axis_stopped(axis);
            }
            end_jog_locked(0);
            end_jog_locked(1);
            client_tracking_writes = client_tracking_writes_;
            for (auto& saved : manual_axis_tracking_restore_) {
                if (saved.has_value()) restore_tracking = std::exchange(saved, std::nullopt);
            }
            begin_tracking_restore_locked(restore_tracking);
            slew_hold_.clear();
            write_frame_locked();
        }
        initiator_lock.unlock();
        seams_.initiator("Sync restoring");  // test seam
        restore_tracking_after_jog(restore_tracking, client_tracking_writes);
    }

    void slew_to_alt_az(double, double) override {
        check_connected_only();
        throw AlpacaException("SlewToAltAz is not supported by ZWO mount protocol", AlpacaError::NotImplemented);
    }

    void slew_to_alt_az_async(double, double) override {
        check_connected_only();
        throw AlpacaException("SlewToAltAzAsync is not supported by ZWO mount protocol", AlpacaError::NotImplemented);
    }

    void sync_to_alt_az(double, double) override {
        check_connected_only();
        throw AlpacaException("SyncToAltAz is not supported by ZWO mount protocol", AlpacaError::NotImplemented);
    }

    void unpark() override {
        check_connected();
        stop_axes(util::MotionOwner::kBothAxes);
        // The pulses and jogs stop first, then the lock, then the fence: AbortSlew's order. The lock is held to the
        // end, so a Park that comes meanwhile follows this Unpark on the wire and in the state (#3907).
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        fence_goto();
        seams_.initiator("Unpark");
        bump_motion_epoch();  // open-astro#1925: before ":Spu"
        auto& protocol = protocol_;
        // Guard the poll thread's park-state warm against re-parking us: some
        // firmware keeps reporting :Gps=Completed briefly after :Spu, and the
        // warm logic's Completed branch would otherwise flip parked_cached_
        // back to true (which then sticks, since the !parked_cached_ guard
        // never self-corrects). Set the flag under the lock before the :Spu
        // round-trip and clear it after the caches are reset below.
        {
            std::lock_guard<std::mutex> guard(mutex_);
            unpark_in_progress_ = true;
        }
        try {
            if (!protocol.unpark()) {
                std::optional<ParkStatus> park_status;
                try {
                    park_status = protocol.get_park_status();
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the unpark still succeeds
                    // :Gps unavailable — the unpark is still treated as success below.
                }

                if (!(park_status == ParkStatus::Unknown || park_status == ParkStatus::NotParked ||
                      !park_status.has_value())) {
                    throw AlpacaException("Mount rejected unpark request", AlpacaError::InvalidOperation);
                }

                ALPACA_LOG_WARN("ZWO",
                                "Unpark returned 0 while :Gps is unavailable/not-parked; "
                                "treating unpark as successful");
            }
            seams_.initiator("Unpark sent");

            std::lock_guard<std::mutex> lock(mutex_);
            parked_cached_ = false;
            park_command_active_ = false;
            park_motion_seen_ = false;
            unpark_in_progress_ = false;
            // Also drop the stale get_at_park() cache: ensure_not_parked() prefers
            // a fresh park_state_cached_ over parked_cached_, so a recent AtPark
            // read (true) would otherwise make operations like
            // set_tracking(true)/slew throw InvalidWhileParked right after a
            // successful unpark. The frame carries it: ensure_not_parked() reads frame.parked.
            park_state_cached_ = false;
            write_frame_locked();
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that unparks after a failed GOTO must not be told the OLD
            // goto failed. It moves nothing: a GOTO, a FindHome or a stop check still running goes on (#3921).
            clear_failure_locked();
        } catch (...) {
            // protocol.unpark()/get_park_status() can throw (serial/mount error):
            // always clear the guard so the poll thread's park-state warm is not
            // disabled permanently by a failed unpark.
            std::lock_guard<std::mutex> guard(mutex_);
            unpark_in_progress_ = false;
            throw;
        }
    }

private:
    static constexpr auto kSnapshotMaxAge = std::chrono::seconds(5);
    // A frame's tracking and park flags decide a command only while its mandatory sample is this young (decision
    // 0010 rule 5); a client write never renews the sample.
    static constexpr auto kFreshMandatoryAge = std::chrono::seconds(2);

    enum class ParkEvaluation {
        Unknown,
        NotParked,
        InProgress,
        Parked
    };

    ParkEvaluation evaluate_park_state_locked(ParkStatus park_status, const StatusInfo& mount_status,
                                              std::chrono::steady_clock::time_point now) const {
        // AM5 can omit GU's N even after Gps explicitly reports Park completed.
        if (park_command_active_ && !mount_status.stop_or_tracking && park_status != ParkStatus::Completed) {
            park_motion_seen_ = true;
            return ParkEvaluation::InProgress;
        }
        // decision 0022 rule 3 (#3693): the mount's answers decide a Park from the first status after ":hP", never
        // the hold window. On an AM5 that status already reports motion and ":Gps#" reads 1 until the stop (#3448);
        // the other AM models are unchecked. A Park that never moves is still caught by kParkMotionSettle below.
        // Every active park reaching the switch below has a stationary mandatory
        // status, except Completed, which the mount may report before GU shows N.
        const auto settled = [&] { return park_motion_seen_ || now - park_command_started_ >= kParkMotionSettle; };

        // A stopped mount after a park command whose ":Gps#" answers not-parked or in-progress. Motion seen since
        // ":hP#" and then a stop is a finished park. Stillness alone proves one only on the AM5N, whose ":hP#" does
        // not move it (SUPPORTED-DRIVERS). Other models answer ":Gps#" and move to park; an AM5 on firmware 1.8.8
        // ignores ":hP#" and keeps answering 0 (open-astro#2097), so a Park that never moved has failed: AtPark and
        // Slewing raise it until the next command, AbortSlew or a reconnect, as a ":Gps#" park error does.
        auto stationary_after_park_command = [&](const char* inferred) -> ParkEvaluation {
            park_command_active_ = false;
            if (park_motion_seen_ || mount_info_ == "AM5N") {
                ALPACA_LOG_WARN("ZWO", inferred);
                park_motion_seen_ = false;
                parked_cached_ = true;
                return ParkEvaluation::Parked;
            }
            park_failed_ = true;
            last_slew_error_ = "Park failed: the mount did not move after :hP# and :Gps# does not report it parked";
            ALPACA_LOG_WARN("ZWO", last_slew_error_);
            return ParkEvaluation::NotParked;
        };

        switch (park_status) {
            case ParkStatus::Unknown:
                // Some firmware does not implement :Gps. Infer completion from the mandatory motion sample after :hP.
                if (!park_command_active_) return parked_cached_ ? ParkEvaluation::Parked : ParkEvaluation::Unknown;
                if (!settled()) return ParkEvaluation::InProgress;
                ALPACA_LOG_WARN("ZWO",
                                ":Gps unavailable after park command; mount is stationary, inferring park complete");
                park_command_active_ = false;
                park_motion_seen_ = false;
                parked_cached_ = true;
                return ParkEvaluation::Parked;
            case ParkStatus::Completed:
                park_command_active_ = false;
                park_motion_seen_ = false;
                parked_cached_ = true;
                return ParkEvaluation::Parked;
            case ParkStatus::NotParked:
                if (!park_command_active_) {
                    park_motion_seen_ = false;
                    return parked_cached_ ? ParkEvaluation::Parked : ParkEvaluation::NotParked;
                }
                if (!settled()) return ParkEvaluation::InProgress;
                return stationary_after_park_command(
                    ":Gps reported not-parked after park command, but mount is stationary; inferring park complete");
            case ParkStatus::Error:
                park_command_active_ = false;
                park_motion_seen_ = false;
                parked_cached_ = false;
                return ParkEvaluation::NotParked;
            case ParkStatus::InProgress:
                if (park_command_active_) {
                    if (!settled()) return ParkEvaluation::InProgress;
                    return stationary_after_park_command(
                        ":Gps remained in-progress but mount is stationary; inferring park complete");
                }
                break;
        }
        // Firmware that reports stale in-progress without an active Park, or any unrecognized status.
        return parked_cached_ ? ParkEvaluation::Parked : ParkEvaluation::Unknown;
    }

    bool is_ms_time_site_not_synchronized_error(const AlpacaException& ex) const {
        const std::string message = ex.what();
        return message.find(":MS") != std::string::npos && message.find("e7") != std::string::npos;
    }

    bool is_ms_target_under_horizon_error(const AlpacaException& ex) const {
        const std::string message = ex.what();
        return message.find(":MS") != std::string::npos && message.find("e5") != std::string::npos;
    }

    // ZWOMountProtocolWrapper::goto_target() on a ":MS" with no reply or "N/A" (#2408).
    static bool is_ms_unconfirmed_error(const AlpacaException& ex) {
        return std::string_view(ex.what()).find(kGotoNotConfirmed) != std::string_view::npos;
    }

    bool is_equipment_moving_error(const AlpacaException& ex) const {
        const std::string message = ex.what();
        return message.find("e4") != std::string::npos;
    }

    // The parked and Tracking gate runs before the target is replaced, so a refused slew leaves it alone. Both read
    // cached state, and Tracking reads the mount (":GAT") only when its 2 s cache has aged out.
    std::uint64_t start_slew_to_coordinates(double ra, double dec, const char* who) {
        util::check_equatorial_slew(kCommandLimits, ra, dec, who, GateChecks{*this, who});
        {
            std::lock_guard<std::mutex> lock(mutex_);
            target_ra_hours_ = ra;
            target_dec_degrees_ = dec;
            target_ra_set_ = true;
            target_dec_set_ = true;
        }
        return start_slew(ra, dec, who);
    }

    // Every slew starts here, on the pair its caller gave: a target another client writes meanwhile does not redirect
    // it (#3921). Returns the GOTO's claim, for wait_for_slew().
    std::uint64_t start_slew(double target_ra, double target_dec, const char* who) {
        seams_.initiator("Slew start");
        check_connected();
        // Pause the poll thread early so its protocol reads don't hold the
        // protocol mutex while we set up the GOTO.  ensure_not_parked and
        // claim_slew() use only cached state / atomics, so pausing
        // the poll thread first is safe and avoids contention on Wi-Fi links.
        poll_pause_.store(true);
        // Sibling of the move_axis M9 fix: every gate below can throw -- never
        // leave poll_pause_ stuck true.
        // Until this call returns: past the initiator_mutex_ wait and the arm.
        PendingCommand pending(*this);
        try {
            ensure_not_parked(who);
            util::validate_ra_dec(target_ra, target_dec, who);
            // ITelescopeV4: an equatorial slew with Tracking false is
            // InvalidOperation (open-astro#1274; see require_tracking),
            // checked before claim_slew() cancels a pulse in
            // flight, so a refused slew leaves that motion alone.
            require_tracking(who);
            claim_slew(pending);
            seams_.initiator("SlewToTargetAsync");
        } catch (...) {
            poll_pause_.store(false);
            throw;
        }

        // decision 0006 "Claim": initiator_mutex_ makes the claim and the start one step per initiator, so the body
        // started last is always the one that holds goto_claim_. No body, fence, getter, connect or disconnect takes
        // it, so holding it across start() cannot block a stale body.
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        // #3905: the jogs are stopped before the first GOTO exchange, because the GOTO may never start.
        // TODO: no rig evidence says what the firmware does with ":MS" over a directional move. The stops make it
        // irrelevant.
        try {
            clear_jog_for_initiator();
        } catch (...) {
            poll_pause_.store(false);
            throw;
        }
        std::uint64_t claim = 0;
        bool setup_was_pending = false;
        util::HoldWindow hold_before;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Race (b): a disconnect that fenced after check_connected() above.
            if (!connected_.load()) {
                poll_pause_.store(false);
                throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
            }
            // The claim comes before the flags (decision 0006 rule 3); a superseded body waiting at the send
            // gate wakes and leaves.
            claim = goto_generation_.bump();
            setup_was_pending = std::exchange(goto_claim_, claim) != 0;
            goto_send_cv_.notify_all();
            hold_before = slew_hold_;
            slew_hold_.arm(clock_.now(), std::chrono::seconds(5));
            goto_tracking_off_ = false;
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that retries a rejected goto must not be told the OLD goto
            // failed. A FindHome keeps its record until the mount accepts the GOTO (#4051).
            end_stop_verify_locked();
            clear_failure_locked();
            parked_cached_ = false;
            park_command_active_ = false;
            park_motion_seen_ = false;
            cached_equatorial_.reset();
            write_frame_locked();
        }

        // The slot starts the new body without waiting for the one it replaces (decision 0006 rule 2).
        try {
            goto_slot_.start([this, target_ra, target_dec, claim](util::OperationContext& ctx) {
                run_goto(ctx, claim, target_ra, target_dec);
            });
        } catch (...) {
            // decision 0006 "Thread refusal": no body runs, so release the poll pause this call set and publish the
            // stopped state, unless a fence took the claim meanwhile (initiator_mutex_ keeps other slews out).
            poll_pause_.store(false);
            std::lock_guard<std::mutex> lock(mutex_);
            if (goto_claim_ == claim) {
                goto_claim_ = 0;
                if (setup_was_pending) {
                    slew_hold_.clear();
                } else {
                    slew_hold_ = hold_before;
                }
                write_frame_locked();
            }
            if (!connected_.load()) {
                throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
            }
            throw;
        }
        return claim;
    }

    // Waits for the GOTO started with `claim`, not for Slewing: a command that took the mount or a new session ends the
    // wait with an error (#3921), also during the settle time.
    void wait_for_slew(std::uint64_t claim) {
        // #2408 (#2396 AB-8): the poll loop stops a GOTO still running kDefaultSlewTimeout after ":MS" was accepted,
        // and Slewing then raises that, so this wait outlasts the bound by a few polls and reports the stop.
        const auto deadline = clock_.now() + kDefaultSlewTimeout + std::chrono::seconds(5);
        bool landed = false;
        while (true) {
            const auto now = clock_.now();
            if (!landed && now >= deadline) {
                throw AlpacaException("Slew operation timed out", AlpacaError::DriverException);
            }
            check_connected();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                landed = goto_landed_claim_ == claim;
                if (landed) {
                    if (!settle_.active(now)) return;
                } else if (last_slew_error_claim_ == claim ||
                           (goto_claim_ != claim && !(goto_watch_ && goto_watch_->claim == claim))) {
                    throw_slew_ended_locked(claim);
                }
            }
            clock_.sleep_for(std::chrono::milliseconds(200));
        }
    }

    // Why the GOTO started with `claim` ended without landing. Under mutex_.
    [[noreturn]] void throw_slew_ended_locked(std::uint64_t claim) const {
        if (claim <= ended_session_claim_) {
            throw AlpacaException("The connection to the ZWO mount was replaced while the slew was awaited",
                                  AlpacaError::NotConnected);
        }
        if (last_slew_error_claim_ == claim) throw AlpacaException(last_slew_error_);
        throw AlpacaException("Slew stopped or superseded by another motion command", AlpacaError::InvalidOperation);
    }

    // ITelescopeV4: an equatorial slew (open-astro#1274) or a PulseGuide (#3909) with Tracking false is
    // InvalidOperation. Read as the Tracking getter reads it, except during
    // this driver's own GOTO: ":GU" may drop the tracking flag while a GOTO
    // runs, and a retarget of it must not be refused for that. A commanded
    // Tracking=false is off, GOTO or not. A PulseGuide during a GOTO is refused as that, later.
    void require_tracking(const char* who) const {
        check_connected();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (own_goto_in_flight_locked() && !goto_tracking_off_) {
                return;
            }
        }
        if (!get_tracking()) {
            throw AlpacaException(std::string(who) + " requires Tracking to be true", AlpacaError::InvalidOperation);
        }
    }

    // A GOTO of this driver is being set up, or the mount runs one (open-astro#1274). A rejected GOTO is not in flight,
    // but the one it was to replace is (#3921). Under mutex_.
    bool own_goto_in_flight_locked() const { return goto_claim_ != 0 || goto_watch_; }

    // The command gate's state checks in ZWO's words (#2258), called without mutex_. A slew runs them before it
    // writes the target to the mount, which a refused slew must not.
    struct GateChecks {
        const ZWOTelescopeDriver& driver;
        const char* who = nullptr;

        void check_connected() const { driver.check_connected(/*skip_fault=*/true); }
        void check_not_parked(bool /*stop*/) const { driver.ensure_not_parked(who); }
        void check_no_fault() const { driver.check_connected(); }
        void check_tracking() const { driver.require_tracking(who); }
    };

    // #2263, util::MotionOwner: a command owns only the axes it moves. A slew, park or home claims both axes; a moving
    // MoveAxis claims its own; a stop cancels its axes. Each ends the queued and running guide pulses on those axes
    // (end_pulses()) and returns slew_error_epoch_ as read in that section (sync_to_pair(), #2093).
    //
    // A slew, park or home counts as running from its claim (`pending`, in the claim's section) until its call ends,
    // on the throw path too: between the claim and its own state (goto_claim_, park_command_active_, the slew window)
    // it does wire I/O or waits for initiator_mutex_, and a PulseGuide there must be refused (#2263). A jog in that gap
    // takes an axis from the slew claim, so the refusal reads this count itself (#2459).
    class PendingCommand {
    public:
        explicit PendingCommand(ZWOTelescopeDriver& driver) : driver_(driver) {}
        PendingCommand(const PendingCommand&) = delete;
        PendingCommand& operator=(const PendingCommand&) = delete;
        ~PendingCommand() {
            if (!counted_) return;
            std::lock_guard<std::mutex> lock(driver_.mutex_);
            --driver_.slew_commands_pending_;
        }

    private:
        friend class ZWOTelescopeDriver;
        void count_locked() {
            ++driver_.slew_commands_pending_;
            counted_ = true;
        }
        ZWOTelescopeDriver& driver_;
        bool counted_ = false;
    };

    uint64_t claim_slew(PendingCommand& pending, bool home = false) {
        return end_pulses(util::MotionOwner::kBothAxes, [&] {
            // SlewAsync can claim before taking initiator_mutex_. Leave jogs intact until the slew takes over.
            slew_claim_ = motion_owner_.claim_slew_keep_jogs();
            home_claimed_ = home;
            pending.count_locked();
            // #2966: the claim owns the mount, so an older stop check sends nothing from here on; a resend already past
            // its gate counts in cap_stops_in_flight_, which end_pulses() waits for before the claim's command.
            end_stop_verify_locked();
        });
    }

    uint64_t claim_move_axis(int axis, util::MotionOwner::JogStart& jog) {
        return end_pulses(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis), [&] {
            jog.claim(motion_owner_, axis);
            // #2651 (decision 0006 rules 3 and 6): the cap of the jog this one renews sends no stop from here on; a cap
            // stop already past its gate is waited for in end_pulses().
            retire_cap_locked(axis);
            end_stop_verify_locked();  // #2966, as in claim_slew()
        });
    }

    // #2263, #2459, ITelescopeV4: a PulseGuide is refused while a slew, park or home runs: while its claim is the
    // newest, from that claim until its call returns (PendingCommand) and while this driver's GOTO is in flight, so
    // also after a jog in the claim gap took an axis from the slew claim. Refused in the settle time after that GOTO
    // too (#4113). Under mutex_; it only ends a finished claim.
    void refuse_pulse_during_slew_locked(util::HoldWindow::mono now) {
        if (!slew_motion_running_locked(now)) {
            motion_owner_.finished(slew_claim_);
            home_claimed_ = false;  // the home is over too (#2459); only slew_motion_running_locked() reads it
        }
        if (motion_owner_.slew_running() || slew_commands_pending_ != 0 || own_goto_in_flight_locked()) {
            throw AlpacaException("PulseGuide is not allowed while a slew, park or home is running",
                                  AlpacaError::InvalidOperation);
        }
        util::refuse_pulse_in_settle_time(settle_.active(now));
    }

    // A new session, or the end of one, forgets the jogs. A stop ends them with end_jog_locked().
    void clear_jogs_locked() {
        limit_stop_unverified_ = {};
        for (int axis = 0; axis < 2; ++axis) {
            manual_axis_slewing_[axis] = false;
            motion_owner_.set_jogging(axis, false);
        }
    }

    // Sync, SetPark and Unpark only end pulses: a jog and its cap run on (#3905). AbortSlew keeps both until its ":Q"
    // returned; MoveAxis(axis, 0) does not use this, it ends the cap of its axis with the cancel.
    uint64_t stop_axes(std::uint8_t axes) {
        return end_pulses(axes, [&] { motion_owner_.cancel_keep_jogs(axes); });
    }

    static constexpr bool has_axis(std::uint8_t axes, int axis) { return (axes & (1U << axis)) != 0; }

    // One section per call: `owner_step` (the claim or the cancel), then, for each axis in `axes`, the queue cleared,
    // the slot cancel()ed (never joined, decision 0006 rule 3), the offset zeroed and the window ended. A pulse queued
    // after it starts a drain this cancel cannot reach, and the cancelled drain's reconciliation, which re-checks its
    // claim under mutex_, cannot write offsets after they are zeroed. pulse_start_mutex_ first: never between a
    // PulseGuide's drain decision and its start (#2096).
    template <typename OwnerStep>
    uint64_t end_pulses(std::uint8_t axes, OwnerStep&& owner_step) {
        std::unique_lock<std::mutex> start_lock(pulse_start_mutex_);
        std::unique_lock<std::mutex> pulse_lock(pulse_mutex_);
        std::unique_lock<std::mutex> lock(mutex_);
        owner_step();
        const auto now = clock_.now();
        for (int axis = 0; axis < 2; ++axis) {
            if (!has_axis(axes, axis)) continue;
            auto& pulse = pulse_[axis];
            pulse.queue.clear();
            pulse.queue_end = std::chrono::steady_clock::time_point{};
            pulse.drain_active = false;
            pulse_slot_[axis].cancel();
            (axis == 0 ? ra_offset_hours_ : dec_offset_deg_) = 0.0;
            // until = now, not clear(): the no-sample deadline counts from this reset (update_link_state()).
            pulse.hold.arm(now, std::chrono::nanoseconds::zero());
            pulse.sent_end = std::chrono::steady_clock::time_point::min();
        }
        snapshot_.write([](PolledFrame&) {});
        const uint64_t epoch = slew_error_epoch_;  // in this section (#2093): the wait below releases it
        // open-astro#2072: a step on these axes already past its check sends its ":Mg" after the cancel; wait for it,
        // so the caller's own command follows it on the wire. A step on another axis is not waited for (#2263).
        // pulse_mutex_ and pulse_start_mutex_ are released first (lock order: both before mutex_; pulse_guide()
        // callers must not queue behind a wire wait). Bounded by that one blind write behind the exchange in flight.
        // Call without the protocol mutex held: the counted send waits for it.
        pulse_lock.unlock();
        start_lock.unlock();
        // A cap stop past its gate is waited for too, on both axes whatever `axes` is: its ":Q" stops them both.
        pulse_send_cv_.wait(lock, [&] {
            if (cap_stops_in_flight_ != 0) return false;
            for (int axis = 0; axis < 2; ++axis) {
                if (has_axis(axes, axis) && pulse_[axis].sends_in_flight != 0) return false;
            }
            return true;
        });
        return epoch;
    }

    // #2263: whether the slew, park or home that slew_claim_ holds still runs. The mount runs these, not a driver
    // body, so the claim ends here once the driver's own state says the motion is over: no GOTO in flight (landed,
    // failed, fenced), no Park pending, the slew window closed and, after a FindHome, the mount not moving. Under
    // mutex_.
    bool slew_motion_running_locked(util::HoldWindow::mono now) const {
        if (slew_commands_pending_ != 0) return true;  // a call between its claim and its own state
        if (own_goto_in_flight_locked() || park_command_active_ || slew_hold_.active(now)) return true;
        // home_command_active_: a GOTO or Park that did not start took the claim from a FindHome that goes on (#4051).
        if (!home_claimed_ && !home_command_active_) return false;
        const auto reading = snapshot_.read();
        return reading && reading->value.status && !reading->value.status->stop_or_tracking;
    }

    // IsPulseGuiding: either axis's window (#2263). Under mutex_.
    bool pulse_guiding_locked(util::HoldWindow::mono now) const {
        return pulse_[0].hold.active(now) || pulse_[1].hold.active(now);
    }

    // The later of the two windows' ends: the Tracking-on wait and the link-staleness base. Under mutex_.
    util::HoldWindow::mono pulse_until_locked() const {
        return std::max(pulse_[0].hold.until(), pulse_[1].hold.until());
    }

    void ensure_not_parked(const char* operation) const {
        std::lock_guard<std::mutex> lock(mutex_);
        // A Disconnect can publish after the command's initial connection check.
        check_connected_locked(/*skip_fault=*/true);
        // A fresh mandatory sample reports the measured park state. Without one, park(), unpark() and the
        // park evaluator maintain the cached result, so this gate never waits on another mount exchange.
        const auto frame = fresh_frame_locked();
        const bool parked = frame && frame->parked.has_value() ? *frame->parked : parked_cached_;
        if (parked) {
            throw AlpacaException(std::string(operation) + " is not allowed while parked",
                                  AlpacaError::InvalidWhileParked);
        }
    }

    // Returns false, having sent nothing more, once the body no longer owns the mount (open-astro#720): every wire
    // call goes through the send gate, and the site and UTC caches are written only while the body holds its claim.
    bool synchronize_mount_time_and_site_for_goto(util::OperationContext& ctx, std::uint64_t claim) {
        auto& protocol = protocol_;
        // open-astro#2419: the host clock goes into the mount only once it is trusted; untrusted, the GOTO keeps the
        // mount clock (the connect's) and still sends the site. A client's UTCDate is resent either way (#2286). Read
        // before mutex_: both probes ask the kernel.
        const bool host_clock_trusted = util::HostClockTrust::trusted();
        const bool host_synchronized = util::ClientUtcWarning::host_synchronized();
        std::unique_lock<std::mutex> lock(mutex_);

        std::optional<SiteInfo> site_to_write;
        if (pending_site_latitude_.has_value() && pending_site_longitude_.has_value()) {
            SiteInfo pending;
            pending.latitude_degrees = pending_site_latitude_.value();
            pending.longitude_degrees = pending_site_longitude_.value();
            site_to_write = pending;
        } else if (site_coords_valid_) {
            SiteInfo cached;
            cached.latitude_degrees = site_latitude_deg_;
            cached.longitude_degrees = site_longitude_deg_;
            site_to_write = cached;
        }

        if (!site_to_write.has_value()) {
            std::optional<SiteInfo> read;
            if (!send_goto_locked(lock, claim, ctx, ":GMGE", [&] {
                    try {
                        read = protocol.get_site_info();
                    } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the GOTO goes on without a site
                        // No site on the mount: the GOTO goes on without a site write.
                    }
                })) {
                return false;
            }
            site_to_write = read;
        }

        if (site_to_write.has_value()) {
            if (!send_goto_locked(lock, claim, ctx, ":SMGE", [&] { protocol.set_site_info(site_to_write.value()); })) {
                return false;
            }
            if (goto_claim_ == claim) {
                site_latitude_deg_ = site_to_write->latitude_degrees;
                site_longitude_deg_ = site_to_write->longitude_degrees;
                site_coords_valid_ = true;
            }
        }

        // The mount answers e7 without a time write; resend the client's time when it wrote one (#2286).
        const auto client = client_utc_locked();
        if (!client) {
            if (!host_clock_trusted) return true;
            warn_host_clock_write_locked(host_synchronized);
        }
        const auto now = client.value_or(std::chrono::system_clock::now());
        const int offset_minutes = 0;
        const TimeInfo info = from_utc_time_point(now, offset_minutes);
        if (!send_goto_locked(lock, claim, ctx, ":SMTI", [&] { protocol.set_time_info(info); })) {
            return false;
        }
        if (!connected_.load() || goto_claim_ != claim) return false;
        if (client) return true;  // the client's anchor already holds this instant
        utc_offset_.set(now, clock_.now());
        timezone_offset_minutes_ = offset_minutes;
        timezone_valid_ = true;
        return true;
    }

    // The client's UTCDate when its write reached the mount on this connection (#2286, the #409 rule). Under mutex_.
    std::optional<std::chrono::system_clock::time_point> client_utc_locked() const {
        if (client_utc_session_ != utc_session_) return std::nullopt;
        return utc_offset_.current(clock_.now());
    }

    // Before the driver writes the host clock to the mount (#2286). Under mutex_; probe the host outside it.
    void warn_host_clock_write_locked(bool host_synchronized) {
        if (host_synchronized || host_clock_warned_) return;
        host_clock_warned_ = true;
        ALPACA_LOG_WARN("ZWO",
                        "The host clock is not synchronized and is being written to the mount; pointing "
                        "follows it until a client writes UTCDate (logged once per connection)");
    }

    // Call without mutex_, including safety stops; match Connected without waiting on the wire.
    void check_connected(bool skip_fault = false) const {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked(skip_fault);
    }

    // Absent capabilities: NotConnected while disconnected, else their NotImplemented code even on a faulted link.
    void check_connected_only() const { check_connected(/*skip_fault=*/true); }

    // skip_fault: a safety stop (AbortSlew) and an absent capability answer even on a faulted link.
    void check_connected_locked(bool skip_fault = false) const {
        if (!connected_.load() || !caches_ready_.load()) {
            throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
        }
        if (!skip_fault) {
            const auto fault = link_fault_locked();
            if (!fault.empty()) throw AlpacaException(fault, AlpacaError::DriverException);
        }
    }

    // A MoveAxis, a Park or a FindHome this driver started is running. Under mutex_.
    bool jog_park_or_home_locked() const {
        return manual_axis_slewing_[0] || manual_axis_slewing_[1] || park_command_active_ || home_command_active_;
    }

    // The same, or a GOTO. Under mutex_.
    bool own_command_moving_locked() const { return own_goto_in_flight_locked() || jog_park_or_home_locked(); }

    // #2408 (#2396 AB-10): the site and the clock feed the mount's limit and pier maths, so they are not changed under
    // a GOTO, a MoveAxis or a Park/FindHome this driver started.
    void refuse_while_moving(const char* property) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (own_command_moving_locked()) {
            throw AlpacaException(std::string(property) + " cannot be written while the mount is moving",
                                  AlpacaError::InvalidOperation);
        }
    }

    void check_writable_state() const {
        update_link_state();
        bool lost = false;
        std::string fault;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            lost = !loss_reason_.empty();
            fault = link_fault_locked();
        }
        if (lost && !connected_.load()) throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
        if (!fault.empty()) throw AlpacaException(fault, AlpacaError::DriverException);
    }

    std::string link_fault_locked() const {
        return health_.faulted() ? "ZWO mount communications compromised: " + health_.fault() : loss_reason_;
    }

    void update_link_state() const {
        if (!connected_.load()) return;
        std::unique_lock<std::mutex> lock(mutex_);
        const auto now = clock_.now();
        if (!connected_.load()) return;
        const bool transport_lost = protocol_.link_lost();
        // An intentional guide pause is not silence from the link; allow a full poll deadline afterward.
        const bool expired =
            caches_ready_.load() &&
            (health_.faulted() ? health_.fault_stale(now)
                               : now - std::max(last_mandatory_at_, pulse_until_locked()) >= util::kLinkStalenessBound);
        if (!transport_lost && !expired) return;
        loss_reason_ = link_fault_locked();
        if (loss_reason_.empty())
            loss_reason_ = transport_lost ? "ZWO mount transport lost" : "ZWO mount telemetry stalled for 30 s";
        // #2408 (#2396 AB-9): motion that was running when the link dropped is stopped by the next connect.
        // A stop still being checked counts: the mount may not have obeyed it (#3348). So does a GOTO wire call in
        // flight: a fence took its claim, and the mount may take its ":MS" all the same (#3921).
        relink_stop_.note_link_lost(own_command_moving_locked() || stop_unsent_ || stop_verify_pending_ ||
                                    stop_verify_slot_.running() || goto_sends_in_flight_ != 0);
        connected_.store(false);
        caches_ready_.store(false);
        mount_identity_.reset();
        utc_offset_.clear();
        ++utc_session_;
        link_lost_at_.note(now);
        snapshot_.reset();
        poll_stop_.store(true);
        // cancel() never blocks on a body, so it may run under mutex_ (decision 0006), in the section that drops the
        // link and so before any newer connect. The connect or teardown that follows clears the pulse queue.
        pulse_slot_[0].cancel();
        pulse_slot_[1].cancel();
        goto_slot_.cancel();
        move_axis_cap_.cancel_all();
        clock_resync_slot_.cancel();
        stop_verify_slot_.cancel();  // #2966: it sends nothing once connected_ is false; end its rounds now
        protocol_.cancel_pending_io();
        lock.unlock();
        // A GOTO body waiting at the send gate re-reads connected_ and leaves.
        goto_send_cv_.notify_all();
    }

    template <typename T>
    static T measured(const std::optional<T>& value, const char* property) {
        if (!value)
            throw AlpacaException(std::string(property) + " telemetry is not available yet",
                                  AlpacaError::DriverException);
        return *value;
    }

    PolledFrame frame_locked() const {
        const auto reading = snapshot_.read();
        if (!reading) throw AlpacaException("Mount telemetry is not available yet", AlpacaError::DriverException);
        return reading->value;
    }

    // The frame, when its mandatory sample is at most kFreshMandatoryAge old. Under mutex_.
    std::optional<PolledFrame> fresh_frame_locked() const {
        const auto reading = snapshot_.read();
        if (!reading || !reading->value.mandatory_at) return std::nullopt;
        if (clock_.now() - *reading->value.mandatory_at > kFreshMandatoryAge) return std::nullopt;
        return reading->value;
    }

    PolledFrame read_frame() const {
        check_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        return frame_locked();
    }

    std::optional<std::chrono::nanoseconds> device_state_age() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto reading = snapshot_.read();
        if (!reading) return std::nullopt;
        // A moving GU-only warm-up frame has no mandatory pair yet; retain its own measured age.
        return clock_.now() - reading->value.mandatory_at.value_or(reading->measured_at);
    }

    // Command-side mirrors are control state; only an accepted poll publishes measured telemetry.
    void write_frame_locked() {
        snapshot_.write([&](PolledFrame& frame) {
            frame.equatorial = cached_equatorial_;
            frame.tracking = tracking_state_valid_ ? std::optional<bool>(tracking_state_cached_) : std::nullopt;
            frame.parked = park_command_active_ ? std::optional<bool>(false) : park_state_cached_;
            if (frame.status && (own_goto_in_flight_locked() || park_command_active_ || manual_axis_slewing_[0] ||
                                 manual_axis_slewing_[1] || slew_hold_.active(clock_.now()))) {
                frame.status->at_home = false;
                frame.status->stop_or_tracking = false;
            }
        });
    }

    bool telemetry_paused() const {
        if (poll_pause_.load() || poll_stop_.load()) return true;
        std::lock_guard<std::mutex> lock(mutex_);
        return pulse_guiding_locked(clock_.now());
    }

    void refresh_cached_values() const {
        update_link_state();
        if (!connected_.load() || poll_stop_.load()) return;
        auto& protocol = protocol_;
        const auto token = snapshot_.begin_poll();
        const auto began = clock_.now();
        PolledFrame frame;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (const auto prior = snapshot_.read()) frame = prior->value;
        }
        std::optional<StatusInfo> status;
        std::optional<EquatorialCoordinates> eq;
        std::string failure;
        try {
            status = protocol.get_status();
            frame.tracking = !status->no_tracking;
            // Moving is evidence, but does not renew the mandatory sample's age.
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!status->stop_or_tracking) {
                    frame.status = status;
                    frame.status->at_home = false;
                }
                if (connected_.load() && snapshot_.publish(token, frame)) {
                    if (!status->stop_or_tracking) {
                        cached_status_ = status;
                    }
                    tracking_state_cached_ = *frame.tracking;
                    tracking_state_valid_ = true;
                }
            }
        } catch (const std::exception& e) {
            failure = e.what();
        }
        // A pause between GU and the pair is skipped work, not a failed exchange.
        if (telemetry_paused()) return;
        if (status) {
            try {
                eq = protocol.get_current_equatorial();
            } catch (const std::exception& e) {
                failure = e.what();
            }
        }
        update_link_state();
        if (!connected_.load() || poll_stop_.load()) return;
        if (!status || !eq) {
            std::optional<std::string> latched;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_.load()) return;
                latched = health_.note_failure(failure, 3, clock_.now());
            }
            if (latched) ALPACA_LOG_ERROR("ZWO", "Mount communications compromised: " + *latched);
            return;
        }
        frame.status = status;
        frame.equatorial = eq;
        frame.tracking = !status->no_tracking;
        frame.mandatory_at = clock_.now();
        bool restored = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_.load() || token != snapshot_.begin_poll()) return;
            // decision 0022 rules 2 and 3 (#3329, #3693): the first stopped status after the command lands the GOTO
            // or FindHome and clears the window; landing never waits on it. A sample begun before ":MS" acceptance or
            // ":hC" cannot get here: both write the snapshot, which drops it. On an AM5 the first ":GU#" after ":MS#"
            // and ":hC#" already reports motion (#3448); the other AM models are unchecked.
            // A FindHome that stops with no Home flag waits for it first, and then fails (#3907).
            const bool home_owed = home_command_active_ && !home_stopped_ && !status->at_home;
            if (!status->stop_or_tracking) {
                home_deadline_.reset();
            } else if (home_owed && !home_deadline_) {
                home_deadline_ = *frame.mandatory_at + util::kArrivalStatusGrace;
            }
            const bool home_waits = home_owed && home_deadline_ && *frame.mandatory_at < *home_deadline_;
            if (home_waits) frame.status->stop_or_tracking = false;
            // While a command that can end the GOTO is on the wire, nobody knows yet whether its target still counts
            // (GotoEnder, and a fenced ":MS" of a retarget): a later poll lands it.
            const bool target_in_doubt = goto_enders_in_flight_ != 0 || goto_sends_in_flight_ != 0;
            const bool lands = goto_claim_ == 0 && !target_in_doubt && (goto_watch_ || home_command_active_) &&
                               status->stop_or_tracking && !home_waits;
            if (lands) slew_hold_.clear();
            // Until then the window keeps the client's reads moving (rule 2); Park evaluation uses this sample too.
            if (slew_hold_.active(*frame.mandatory_at)) frame.status->stop_or_tracking = false;
            if (park_command_active_ || manual_axis_slewing_[0] || manual_axis_slewing_[1] ||
                !frame.status->stop_or_tracking) {
                frame.status->at_home = false;
            }
            if (!snapshot_.publish(token, frame)) return;
            relink_stop_.note_poll(!status->stop_or_tracking, {eq->ra_hours, eq->dec_degrees}, began);
            cached_status_ = status;  // Control paths keep raw telemetry, not the guarded client frame.
            cached_equatorial_ = eq;
            tracking_state_cached_ = *frame.tracking;
            tracking_state_valid_ = true;
            last_mandatory_at_ = *frame.mandatory_at;
            restored = health_.on_reply();
            // Setup/retries are not arrival; after MS acceptance, completion still needs the final pair.
            if (lands) {
                note_goto_landed_locked(*eq);
                home_command_active_ = false;  // the same stopped sample ends a FindHome
                if (home_owed) {
                    last_slew_error_ = "FindHome failed: the mount stopped and does not report that it is at home";
                    ALPACA_LOG_INFO("ZWO", last_slew_error_);  // a client-visible failure (decision 0007 rule 9)
                }
            }
        }
        if (restored) ALPACA_LOG_INFO("ZWO", "Mount communications restored");
        // Optional fields cannot postpone mandatory publication or restore a failed mandatory poll.
        if (telemetry_paused()) return;
        frame.horizontal.reset();
        try {
            frame.horizontal = protocol.get_current_horizontal();
        } catch (const std::exception&) {
        }
        if (telemetry_paused()) return;
        std::optional<ParkStatus> park_status;
        try {
            park_status = protocol.get_park_status();
        } catch (const std::exception&) {
        }
        if (telemetry_paused()) return;
        bool has_site = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            has_site = site_coords_valid_;
        }
        if (!has_site) {
            frame.pier_side.reset();
            try {
                const auto direction = protocol.get_mount_direction();
                frame.pier_side = (direction == 'E' || direction == 'e')   ? 1
                                  : (direction == 'W' || direction == 'w') ? 0
                                                                           : -1;
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): SideOfPier stays unavailable
                // Optional fallback failure leaves SideOfPier unavailable, not healthy or guessed.
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_.load() || token != snapshot_.begin_poll()) return;
        if (park_command_active_ && park_status == ParkStatus::Error) {
            park_failed_ = true;
            last_slew_error_ = "Park failed: mount reported a park error";
        }
        const bool park_was_active = park_command_active_;
        const auto evaluation =
            unpark_in_progress_
                ? ParkEvaluation::NotParked
                : evaluate_park_state_locked(park_status.value_or(ParkStatus::Unknown), *status, *frame.mandatory_at);
        // decision 0022 rule 2: a Park that ended, parked or failed (#2097 at kParkMotionSettle, a ":Gps#" error),
        // ends its window too; before #3693 a failure could only come after the window (#3693 review).
        if (park_was_active && evaluation != ParkEvaluation::InProgress) slew_hold_.clear();
        frame.parked = evaluation == ParkEvaluation::Parked || (!unpark_in_progress_ && parked_cached_);
        if (!snapshot_.publish(token, frame)) return;
        park_state_cached_ = frame.parked;
    }

    void refresh_mount_time(bool only_if_unset = false) {
        std::uint64_t session;
        std::uint64_t client_writes;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (only_if_unset && utc_offset_.valid()) return;
            session = utc_session_;
            client_writes = utc_client_writes_;
        }
        const auto mount_time = protocol_.get_time_info();
        const auto utc = to_utc_time_point(mount_time);
        if (!only_if_unset) seams_.time_sampled();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_.load() || poll_stop_.load() || session != utc_session_ || client_writes != utc_client_writes_ ||
            (only_if_unset && utc_offset_.valid()))
            return;
        utc_offset_.set(utc, clock_.now());
        timezone_offset_minutes_ = mount_time.timezone_offset_minutes;
        timezone_valid_ = true;
    }

    void start_poll_thread() {
        stop_poll_thread();
        poll_stop_.store(false);
        poll_operation_.start([this](util::OperationContext& ctx) {
            using namespace std::chrono_literals;
            // open-astro#2165: the poll's exchanges yield the I/O lock to waiting client commands between queries.
            const ZWOMountProtocolWrapper::BackgroundIoScope background_io;
            auto next_time_refresh = clock_.now() + 30s;
            while (!poll_stop_.load() && ctx.stop_reason() == util::StopReason::None) {
                update_link_state();
                // The pulse windows are mutex_-guarded everywhere else; an
                // unlocked read here is torn against a concurrent pulse (M12).
                bool guiding = false;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    guiding = pulse_guiding_locked(clock_.now());
                }
                if (poll_pause_.load() || guiding) {
                    if (!ctx.wait_for(50ms)) break;
                    continue;
                }
                if (!connected_.load()) {
                    break;
                }
                refresh_cached_values();
                if (!poll_stop_.load()) enforce_motion_bounds();
                const auto now = clock_.now();
                if (!poll_stop_.load() && now >= next_time_refresh) {
                    try {
                        refresh_mount_time();
                    } catch (const std::exception&) {
                    }
                    next_time_refresh = now + std::chrono::seconds(30);
                }
                if (!ctx.wait_for(250ms)) break;
            }
            release_lost_link();
        });
    }

    // The poll's last step: a lost link gives its port free. A Disconnect closes its link itself, after the stop of a
    // MoveAxis went out (stop_motion_before_close(), #4411).
    void release_lost_link() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (loss_reason_.empty()) return;
        }
        protocol_.try_disconnect();
    }

    void stop_poll_thread() {
        poll_stop_.store(true);
        seams_.stop_verify.run_noexcept("poll_stop");  // test seam; the destructor comes here too
        poll_operation_.cancel_all_and_join();
    }

    struct PulseTask {
        int direction = 0;
        int duration_ms = 0;
        bool ra_axis = false;
        double guide_rate_deg_per_sec = 0.0;
        double expected_ra_hours = 0.0;
        double expected_dec_degrees = 0.0;
    };

    // One axis's guide pulses (#2263; index 0 RA, East and West; 1 Dec, North and South), so a command on one axis
    // ends only that axis's pulses.
    struct PulseAxis {
        std::deque<PulseTask> queue;  // pulse_mutex_
        bool drain_active = false;    // pulse_mutex_: a drain body runs and will take a queued task
        // pulse_mutex_: the end of the task the drain last took, set when it pops it, and to now when a new drain
        // starts (#2095 redundant connect); a cancelled or failed task's end is therefore never read by a later drain.
        std::chrono::steady_clock::time_point task_end{};
        std::chrono::steady_clock::time_point queue_end{};  // pulse_mutex_: where the queued pulses end
        // mutex_: the IsPulseGuiding window (decision 0022, util::HoldWindow), ending at the last queued pulse plus
        // kPulseGuideHold; its end is also the link-staleness base during a guide pause.
        util::HoldWindow hold;
        // mutex_: a send stamp, not a deadline (decision 0022 rule 4). The end of the last ":Mg" step the drain sent
        // (clock_.now() at the send plus the step), so a failed ":Mg" after it keeps that step's completion hold in
        // `hold` (fail_pulse()). Reset with the window by end_pulses(), connect (unless a kept drain
        // still runs) and the disconnect teardown; min() while no step has been sent since.
        std::chrono::steady_clock::time_point sent_end = std::chrono::steady_clock::time_point::min();
        // mutex_, open-astro#2072, the pulse send gate: ":Mg" steps past their check and not yet sent, and the wait
        // end_pulses() makes for them. Separate from the GOTO count, so a GOTO send and fence_goto() never wait for a
        // pulse.
        unsigned sends_in_flight = 0;
    };

    // #3907: drops the queued pulses that no drain has taken, with the motion that each one added to the RA or Dec
    // offset when it was queued: the mount never gets it. Caller holds pulse_mutex_ and mutex_.
    void drop_unsent_pulses_locked(PulseAxis& pulse) {
        for (const PulseTask& task : pulse.queue) {
            ra_offset_hours_ -= task.expected_ra_hours;
            dec_offset_deg_ = bound_dec_offset(dec_offset_deg_ - task.expected_dec_degrees);
        }
        pulse.queue.clear();
    }

    // The pulse drain body of one axis (#2263): sends that axis's queued pulses in order, under the axis claim the
    // PulseGuide that started it took. pulse_guide() starts it when it finds no drain running on the axis
    // (drain_active); the drain clears that flag in the section where it finds the queue empty. A cancelled drain
    // (a stop, a link loss, disconnect) or a superseded one (a slew, park, home or MoveAxis on the axis, or a newer
    // drain on its slot) leaves the queue and the flag to whoever stopped or replaced it, and sends nothing more.
    void drain_pulses(util::OperationContext& ctx, int axis, const util::MotionClaim& claim) {
        while (true) {
            PulseTask task;
            {
                std::lock_guard<std::mutex> lock(pulse_mutex_);
                if (pulse_stopped(ctx, claim)) return;
                auto& pulse = pulse_[axis];
                if (pulse.queue.empty()) {
                    pulse.drain_active = false;
                    return;
                }
                task = pulse.queue.front();
                pulse.queue.pop_front();
                pulse.task_end = clock_.now() + std::chrono::milliseconds(task.duration_ms);
            }
            run_pulse_task(task, ctx, axis, claim);
        }
    }

    // A drain stops once its slot cancelled or replaced it or its axis claim is no longer current (decision 0006
    // rule 6: superseded wins in the owner; either way the drain sends nothing more).
    bool pulse_stopped(const util::OperationContext& ctx, const util::MotionClaim& claim) const {
        return ctx.stop_reason() != util::StopReason::None ||
               motion_owner_.stop_reason(claim) != util::StopReason::None;
    }

    void run_pulse_task(const PulseTask& task, util::OperationContext& ctx, int axis, const util::MotionClaim& claim) {
        auto& protocol = protocol_;
        auto& pulse = pulse_[axis];

        // A task popped before a command ended this axis's pulses must not re-extend IsPulseGuiding or send its :Mg
        // after it; both checks run under mutex_, which the claim or cancel holds (0006 Rule 3).
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (pulse_stopped(ctx, claim)) return;
            const auto now = clock_.now();
            const auto end = now + std::chrono::milliseconds(task.duration_ms) + kPulseGuideHold;
            if (!pulse.hold.active(end)) {  // extend only: arm when end >= until (equal is a no-op)
                pulse.hold.arm(now, end - now);
            }
        }

        ALPACA_LOG_INFO(
            "ZWO",
            "PulseGuide exec dir=" + std::to_string(task.direction) +
                " duration_ms=" + std::to_string(task.duration_ms));

        int remaining_ms = task.duration_ms;
        while (remaining_ms > 0) {
            const int step = std::min(remaining_ms, 3000);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_.load() || pulse_stopped(ctx, claim)) return;
                // open-astro#2072: counted in the same section as the check, so a command that ends this axis's
                // pulses after it waits for this ":Mg" (end_pulses()).
                ++pulse.sends_in_flight;
            }
            std::string failure;  // why this ":Mg" did not go out; empty when it did
            {
                struct EndPulseSend {
                    std::mutex& mutex;
                    unsigned& in_flight;
                    std::condition_variable& cv;
                    ~EndPulseSend() {
                        std::lock_guard<std::mutex> lock(mutex);
                        --in_flight;
                        cv.notify_all();
                    }
                } end_send{mutex_, pulse.sends_in_flight, pulse_send_cv_};
                try {
                    seams_.goto_send(":Mg");  // a hook that throws stands for a failed send
                    protocol.pulse_guide(task.direction, step);
                } catch (const std::exception& e) {
                    failure = "PulseGuide command failed: " + std::string(e.what());
                    ALPACA_LOG_WARN("ZWO", failure);
                }
            }
            if (!failure.empty()) {
                fail_pulse(ctx, axis, claim, task, remaining_ms, failure);
                break;
            }
            {
                // The completion hold a failed ":Mg" after this one keeps (fail_pulse()).
                std::lock_guard<std::mutex> lock(mutex_);
                if (!pulse_stopped(ctx, claim)) pulse.sent_end = clock_.now() + std::chrono::milliseconds(step);
            }
            // One clock wait per step; a cancel wakes it at once.
            if (!ctx.wait_for(std::chrono::milliseconds(step))) return;
            remaining_ms -= step;
        }

        // Rebase the predictive offset against the mount's actual position.
        // The mount may or may not update its reported coordinates during pulse
        // guiding; reconciling here prevents double-counting (offset + actual
        // movement) without losing the prediction when coordinates don't update.
        if (!pulse_stopped(ctx, claim)) {
            const auto token = snapshot_.begin_poll();
            try {
                // Best-effort reconciliation must not hold up the next queued pulse for a full link timeout.
                const EquatorialCoordinates eq = protocol.get_current_equatorial(250);
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_.load() || pulse_stopped(ctx, claim) || token != snapshot_.begin_poll())
                    return;  // IsPulseGuiding uses the published deadline, not this body's hold.
                if (cached_equatorial_.has_value()) {
                    // Compute the expected final position from the pre-pulse base + offset, on this axis and on the
                    // other axis while a pulse runs there too (#2263). An axis with no pulse keeps its offset: it may
                    // be jogging, so its cached base is stale and rebasing it would freeze its position.
                    const auto now = clock_.now();
                    if (axis == 0 || pulse_[0].hold.active(now)) {
                        double target_ra = std::fmod(cached_equatorial_->ra_hours + ra_offset_hours_, 24.0);
                        if (target_ra < 0.0) target_ra += 24.0;
                        // Rebase: set offset so actual_pos + new_offset = expected_final.
                        ra_offset_hours_ = util::wrap_hour_angle(target_ra - eq.ra_hours);
                    }
                    if (axis == 1 || pulse_[1].hold.active(now)) {
                        const double target_dec =
                            std::clamp(cached_equatorial_->dec_degrees + dec_offset_deg_, -90.0, 90.0);
                        dec_offset_deg_ = bound_dec_offset(target_dec - eq.dec_degrees);
                    }
                }
                cached_equatorial_ = eq;
                snapshot_.write([&](PolledFrame& frame) { frame.equatorial = eq; });
            } catch (const std::exception&) {
                // A failed reconciliation is not a new measurement.
            }
        }

        // Only hold after the last queued task on this axis.  Skipping the
        // hold between tasks prevents the total time of a queue from exceeding
        // ConformU's 6-second IsPulseGuiding timeout.
        bool more_queued = false;
        {
            std::lock_guard<std::mutex> lock(pulse_mutex_);
            more_queued = !pulse.queue.empty();
        }
        if (!more_queued) static_cast<void>(ctx.wait_for(kPulseGuideHold));
    }

    // decision 0022 rule 2: a ":Mg" that failed starts no pulse, so the running task gives up its share of its axis's
    // pulse window. The window also covers the pulses still queued behind it on that axis, so it is set to end where
    // they end (now plus their durations, plus the hold), not cleared; with none queued it ends now. A pulse step that
    // did go out (an earlier step of this task, or the task before it, which skipped its own hold because this one was
    // queued) keeps its completion hold: the window never ends before that step's end plus kPulseGuideHold, and never
    // later than the window it replaces, so a reset or a connect since that step leaves nothing of it. until = now
    // rather than clear(), as end_pulses() does: its end is the link-staleness base after a guide pause. The queue end
    // and the task end move with it, so a PulseGuide or a redundant connect after this counts no time for the failed
    // pulse. A drain a command or a link loss stopped leaves the window to them.
    // #3907: IsPulseGuiding raises `failure` until the next PulseGuide or a connect, and the axis's offset gives back
    // the `unsent_ms` of the task that never went out, before the caller rebases it on the mount's position.
    void fail_pulse(util::OperationContext& ctx, int axis, const util::MotionClaim& claim, const PulseTask& task,
                    int unsent_ms, const std::string& failure) {
        std::lock_guard<std::mutex> pulse_lock(pulse_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        if (pulse_stopped(ctx, claim)) return;
        auto& pulse = pulse_[axis];
        const auto now = clock_.now();
        std::chrono::milliseconds queued{0};
        for (const auto& queued_task : pulse.queue) queued += std::chrono::milliseconds(queued_task.duration_ms);
        pulse.task_end = now;
        pulse.queue_end = now + queued;
        const auto queue_until = pulse.queue.empty() ? now : now + queued + kPulseGuideHold;
        const auto sent_until = std::min(pulse.sent_end + kPulseGuideHold, pulse.hold.until());
        pulse.hold.arm(now, std::max(queue_until, sent_until) - now);
        const double unsent = static_cast<double>(unsent_ms) / task.duration_ms;
        ra_offset_hours_ -= task.expected_ra_hours * unsent;
        dec_offset_deg_ = bound_dec_offset(dec_offset_deg_ - task.expected_dec_degrees * unsent);
        last_pulse_error_ = failure;
    }

    // Stops both axes' pulse drains and drops what they had queued. The pulse slots' reapers are the disconnect
    // teardown, connect (after it reaped the teardown) and the destructor, never two at once.
    void stop_pulse_drain() {
        // Never between a PulseGuide's drain decision and its start (#2096). The disconnect teardown body takes it here
        // too; that is safe because no pulse body takes it and pulse_guide() never waits on the teardown slot.
        std::lock_guard<std::mutex> start_lock(pulse_start_mutex_);
        pulse_slot_[0].cancel_all_and_join();
        pulse_slot_[1].cancel_all_and_join();
        std::lock_guard<std::mutex> lock(pulse_mutex_);
        for (auto& pulse : pulse_) {
            pulse.queue.clear();
            pulse.queue_end = std::chrono::steady_clock::time_point{};
            pulse.drain_active = false;
        }
    }

    // open-astro#1925: a motion initiator (MoveAxis jog, FindHome, Park, Unpark) moves the epoch before its wire
    // command, under target_write_mutex_, so an older Sync's ownership check and its stop fall wholly before the
    // command or see the new epoch and send nothing. A pure bump: the stored failure is cleared after the command, as
    // before. Call with no lock held other than initiator_mutex_.
    void bump_motion_epoch() {
        std::lock_guard<std::mutex> target_lock(target_write_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        ++slew_error_epoch_;
    }

    // #3907: a raw command that is not a read can stop or replace a FindHome, so where the mount stops is no failure of
    // that one. Call after the send, with mutex_ free.
    void note_raw_command(const std::string& checked) {
        if (util::allowed_raw_read(util::RawCommandProtocol::ZwoAm, checked)) return;
        std::lock_guard<std::mutex> lock(mutex_);
        home_stopped_ = true;
    }

    // open-astro#575: every clear of the stored slew failure (new initiator,
    // AbortSlew, reconnect) starts a new epoch; see slew_error_epoch_.
    void clear_last_slew_error_locked() {
        end_stop_verify_locked();      // a newer command or a connect owns the motion: no stop is verified any more
        home_command_active_ = false;  // FindHome sets it again after its own clear
        clear_failure_locked();
    }

    // The failure alone, for an Unpark, which owns no motion.
    void clear_failure_locked() {
        last_slew_error_.clear();
        last_slew_error_claim_ = 0;
        park_failed_ = false;
        ++slew_error_epoch_;
        write_frame_locked();
    }

    // The GOTO send gate (the Celestron send_motion_locked() shape): every wire call of the GOTO body goes through
    // it, one call per entry. Under mutex_ it waits until no other call is in flight or the body has lost the mount,
    // then tests ownership (its claim, its stop reason, connected_) and counts the call in the same critical section,
    // so there is no gap between the check and the send (decision 0006 rule 3: the body re-checks its stop reason
    // under the driver mutex before it touches hardware). `lock` is released around `fn` (decision 0016 rule 1) and
    // held again on return or throw. Returns false, with `fn` not run, when the body no longer owns the mount.
    template <typename Fn>
    bool send_goto_locked(std::unique_lock<std::mutex>& lock, std::uint64_t claim, util::OperationContext& ctx,
                          std::string_view label, Fn&& fn) {
        const auto owns = [&] {
            return goto_claim_ == claim && ctx.stop_reason() == util::StopReason::None && connected_.load();
        };
        goto_send_cv_.wait(lock, [&] { return !owns() || goto_sends_in_flight_ == 0; });
        if (!owns()) {
            return false;
        }
        ++goto_sends_in_flight_;
        struct EndSend {
            std::unique_lock<std::mutex>& lock;
            unsigned& in_flight;
            std::condition_variable& cv;
            ~EndSend() {
                lock.lock();
                --in_flight;
                cv.notify_all();
            }
        } end_send{lock, goto_sends_in_flight_, goto_send_cv_};
        lock.unlock();
        seams_.goto_send(label);
        fn();
        return true;
    }

    // decision 0022 rule 2 for MoveAxis (jog), FindHome and Park: the slew window is armed before the command goes
    // out, so a Slewing read during the write is true. The arm keeps the window it replaced: a failed command gives it
    // back (restore_slew_hold()) to an earlier motion that still runs, since a send that threw started nothing new. The
    // caller holds initiator_mutex_, so no other initiator arms in between.
    struct SlewHoldArm {
        util::HoldWindow before;
        util::HoldWindow::mono armed_until;
    };

    SlewHoldArm arm_slew_hold(std::chrono::nanoseconds hold) {
        std::lock_guard<std::mutex> lock(mutex_);
        SlewHoldArm arm{slew_hold_, {}};
        slew_hold_.arm(clock_.now(), hold);
        arm.armed_until = slew_hold_.until();
        return arm;
    }

    // Unless a connect or a disconnect has replaced the window since the arm. The window goes back only to an owner
    // that still runs (an accepted GOTO, a Park, a FindHome, the other axis's jog): a GOTO the fence revoked has no
    // flag left for a stopped status to land (decision 0022 rule 3, #3693), so the mount's status decides Slewing.
    void restore_slew_hold(const SlewHoldArm& arm) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (slew_hold_.until() != arm.armed_until) return;
        if (own_command_moving_locked()) {
            slew_hold_ = arm.before;
        } else {
            slew_hold_.clear();
        }
    }

    // #2408 (#2396 AB-7): the GOTO this driver started came to rest. Farther than util::kLandingFarMissArcsec from its
    // target it failed, and Slewing raises it until the next motion command or a reconnect. The mount is at rest, so
    // nothing is sent. A GOTO that was stopped has no target to miss. Under mutex_.
    void note_goto_landed_locked(const EquatorialCoordinates& at) const {
        const auto landed = std::exchange(goto_watch_, std::nullopt);
        if (!landed || !landed->target) return;
        const util::MountPosition target{landed->target->ra_hours, landed->target->dec_degrees};
        const double miss = util::landing_miss_arcsec({at.ra_hours, at.dec_degrees}, target);
        if (miss <= util::kLandingFarMissArcsec) {
            goto_landed_claim_ = landed->claim;
            settle_.landed(clock_.now());
            return;
        }
        last_slew_error_claim_ = landed->claim;  // it replaces the refusal of a later GOTO (#3921)
        last_slew_error_ =
            "The slew failed: the mount stopped " + std::to_string(std::lround(miss)) + " arcsec from the target";
        ALPACA_LOG_WARN("ZWO", last_slew_error_);
    }

    // #2408 (#2396 AB-4, AB-8): run by the poll loop after each poll, so each bound holds while no client polls.
    // Decide once while holding initiator_mutex_ (try_lock: a held lock waits for the next poll) and mutex_.
    // The initiator lock keeps a newer command out between the decision and its stop.
    enum class BoundAction : std::uint8_t { None, GotoOverdue, ParkOverdue, HomeOverdue };

    BoundAction decide_bound_locked() {
        const auto now = clock_.now();
        if (goto_watch_ && goto_claim_ == 0 && now - goto_watch_->accepted_at >= kDefaultSlewTimeout) {
            return BoundAction::GotoOverdue;
        }
        // #2824: a Park still running at util::park_time_budget() after ":hP" is stopped the same way.
        if (park_command_active_ && now - park_command_started_ >= util::park_time_budget()) {
            return BoundAction::ParkOverdue;
        }
        // #2823: a FindHome still running at util::kMaxHomeSearchDuration after ":hC" is stopped the same way.
        if (home_command_active_ && goto_claim_ == 0 && now - home_command_started_ >= util::kMaxHomeSearchDuration) {
            return BoundAction::HomeOverdue;
        }
        return BoundAction::None;
    }

    void enforce_motion_bounds() {
        // A bound's stop is checked (#2966) once the locks below are released: declared first, destroyed last.
        const StopVerifyStarter start_stop_verify_after{*this};
        // try_lock, as the host clock re-sync body does: a Park or another initiator holding it across its wire time
        // keeps the poll running, and the bound is decided again on the next poll.
        std::unique_lock<std::mutex> initiator_lock(initiator_mutex_, std::try_to_lock);
        if (!initiator_lock.owns_lock()) return;
        BoundAction action = BoundAction::None;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_.load()) return;
            action = decide_bound_locked();
        }
        try {
            switch (action) {
                case BoundAction::None:
                    bound_stop_failed_ = false;
                    return;
                case BoundAction::GotoOverdue: {
                    // #3921: before the ":Q", which can fail: the bound then stays due for the next poll.
                    std::unique_lock<std::mutex> lock(mutex_);
                    // A Sync or a Disconnect, which take no initiator_mutex_, can end the watch or let a retarget's
                    // ":MS" replace it since the decision, and during the ":Q".
                    if (decide_bound_locked() != BoundAction::GotoOverdue || !goto_watch_) return;
                    const std::uint64_t overdue = goto_watch_->claim;
                    goto_watch_->target.reset();
                    stop_unsent_ = true;
                    last_slew_error_claim_ = overdue;
                    last_slew_error_ =
                        "The slew did not end within " +
                        std::to_string(std::chrono::duration_cast<std::chrono::minutes>(kDefaultSlewTimeout).count()) +
                        " min; the driver stopped it";
                    slew_hold_.clear();
                    write_frame_locked();
                    if (!bound_stop_failed_) ALPACA_LOG_WARN("ZWO", last_slew_error_);
                    relink_stop_.owe();
                    lock.unlock();
                    protocol_.abort_motion();
                    lock.lock();
                    stop_unsent_ = false;
                    if (goto_watch_ && goto_watch_->claim == overdue) goto_watch_.reset();
                    request_stop_verify_locked(
                        /*owed=*/true);  // #2408, #2966: checked and sent again (run_stop_verify())
                    return;
                }
                case BoundAction::ParkOverdue: {
                    owe_stop();
                    protocol_.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    park_command_active_ = false;  // this Park's bound is spent
                    park_motion_seen_ = false;
                    park_failed_ = true;                // AtPark and Slewing raise it until the next command
                    request_stop_verify_locked(/*owed=*/true);  // checked and sent again (run_stop_verify())
                    last_slew_error_ =
                        "Park did not end within " +
                        std::to_string(
                            std::chrono::duration_cast<std::chrono::seconds>(util::park_time_budget()).count()) +
                        " s; the driver stopped it";
                    slew_hold_.clear();
                    write_frame_locked();
                    ALPACA_LOG_WARN("ZWO", last_slew_error_);
                    return;
                }
                case BoundAction::HomeOverdue: {
                    owe_stop();
                    protocol_.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    home_command_active_ = false;       // this FindHome's bound is spent
                    request_stop_verify_locked(/*owed=*/true);  // checked and sent again (run_stop_verify())
                    last_slew_error_ = "FindHome did not end within " +
                                       std::to_string(util::kMaxHomeSearchDuration.count()) +
                                       " s; the driver stopped it";
                    slew_hold_.clear();
                    write_frame_locked();
                    ALPACA_LOG_WARN("ZWO", last_slew_error_);
                    return;
                }
            }
        } catch (const std::exception& e) {
            // The bound stays due: the next poll decides again and sends the stop again. Logged once, not per poll.
            if (std::exchange(bound_stop_failed_, true)) return;
            ALPACA_LOG_ERROR("ZWO", std::string("Could not stop the mount for a motion bound: ") + e.what());
        }
    }

    // ── The stop check (#2408, #2966) ─────────────────────────────────────────────────────────────────────────────
    // A ":Q" (AbortSlew's, or the one a GOTO, Park or FindHome bound sent) is not a stopped mount, and AbortSlew's may
    // not even have gone out (stop_unsent_, #3921), so the stop check follows it on its own slot
    // (stop_verify_slot_), through util::run_verified_stop(). Under mutex_ a stop only notes the request with the
    // motion epoch it belongs to; the caller starts the check with no driver lock held (StopVerifyStarter, decision
    // 0006 rule 4). The next motion claim (claim_slew(), claim_move_axis()) or any clear of the stored failure
    // (clear_last_slew_error_locked(): a new initiator, AbortSlew, a connect or a disconnect) ends it. Unpark and a
    // stop alone (Sync, SetPark, MoveAxis(axis, 0)) do not: a ":Q" after them stops nothing new.

    // `owed`: the next Connect repeats the stop until it is verified (#4029); false for the AbortSlew of a mount at
    // rest.
    void request_stop_verify_locked(bool owed) {
        stop_verify_pending_ = true;
        if (owed) relink_stop_.owe(clock_.now());
    }

    // #4029: before a ":Q" of the driver's own, which can fail: with nothing sent, no poll ends the record.
    void owe_stop() {
        std::lock_guard<std::mutex> lock(mutex_);
        relink_stop_.owe();
    }

    // #4029: the mount took a GOTO, Park or FindHome, or may have taken it, or is parked already, and a stop from
    // before that is not for it. A link that was lost during the command owes one for the new motion too.
    void end_owed_stop_locked() {
        if (!link_lost_at_.noted()) relink_stop_.stop_sent();
    }

    // The epoch a body owns moves on, so a body started late owns nothing. cancel() never blocks, so mutex_ may be
    // held.
    void end_stop_verify_locked() {
        stop_verify_pending_ = false;
        stop_unsent_ = false;
        ++stop_verify_epoch_;
        stop_verify_slot_.cancel();
    }

    // Starts the stop check a locked stop asked for. Call with no driver lock held. The request stands until the slot
    // took the check, so a link lost meanwhile owes the stop (#3921). A check the slot refuses to start verified
    // nothing and is not tried again: Slewing raises it (#4146).
    void start_pending_stop_verify() noexcept {
        const std::lock_guard<std::mutex> start_lock(stop_verify_start_mutex_);
        std::uint64_t epoch = 0;
        try {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!stop_verify_pending_ || !connected_.load()) return;
                epoch = stop_verify_epoch_;
            }
            seams_.stop_verify("before_start");  // test seam
            stop_verify_slot_.start([this, epoch](util::OperationContext& ctx) { run_stop_verify(ctx, epoch); });
            std::lock_guard<std::mutex> lock(mutex_);
            if (stop_verify_epoch_ == epoch) stop_verify_pending_ = false;
        } catch (const std::exception& ex) {
            fail_stop_verify_start(epoch, ex.what());
        } catch (...) {
            fail_stop_verify_start(epoch, "unknown exception");
        }
    }

    void fail_stop_verify_start(std::uint64_t epoch, const std::string& what) noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_verify_epoch_ != epoch || !connected_.load()) return;
        stop_verify_pending_ = false;
        add_stop_check_error_locked("The stop is not verified, the stop check did not start: " + what);
    }

    // Under mutex_: keeps why a stop is not verified, behind the failure that is stored: Slewing reports both, the
    // first cause first (#4146).
    void add_stop_check_error_locked(const std::string& text) {
        last_slew_error_ += (last_slew_error_.empty() ? "" : "; ") + text;
        if (goto_watch_) last_slew_error_claim_ = goto_watch_->claim;  // the GOTO that was to stop runs on
        write_frame_locked();
        ALPACA_LOG_ERROR("ZWO", last_slew_error_);
    }

    // Starts the pending stop check when a scope that held the driver locks has ended.
    struct StopVerifyStarter {
        ZWOTelescopeDriver& driver;
        ~StopVerifyStarter() { driver.start_pending_stop_verify(); }
    };

    // The body of the stop check: its caller sent the ":Q" or tried to, so the first send_stop is skipped. Every
    // util::kStopVerifyPollInterval it reads ":GU" and RA/Dec; the stop is verified when ":GU" shows no motion and two
    // position reads util::kStillSampleSpacing apart agree. ":Q" goes out again when a round ends unverified,
    // util::kStopResendRounds stops in all; one that never verifies makes Slewing raise util::kStopNotVerifiedText.
    // The hooks take mutex_ for the ownership check only, never across the wire (decision 0016), and send nothing once
    // the body is cancelled or superseded, its `epoch` is over or the driver is disconnected (decision 0006 rule 6). A
    // resend counts in cap_stops_in_flight_, which every claim waits for in end_pulses(), so a command that took
    // the mount first is never followed by this ":Q". A body that owns nothing never cancels the slot: cancel()
    // would reach a newer body.
    void run_stop_verify(util::OperationContext& ctx, std::uint64_t epoch) {
        const auto owns_locked = [&] {
            return connected_.load() && ctx.stop_reason() == util::StopReason::None && stop_verify_epoch_ == epoch;
        };
        bool first_call = true;
        bool seen_moving = false;
        bool stop_went_out = true;  // false: AbortSlew's ":Q" could not be sent, so no read verifies before a resend
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_went_out = !stop_unsent_;
        }
        const auto stop_reached_mount = [&](bool verified) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stop_verify_epoch_ != epoch) return;
            stop_unsent_ = false;
            if (relink_stop_.stop_owed() || seen_moving) relink_stop_.owe(clock_.now());  // #4029: none at rest
            if (verified) relink_stop_.stop_sent();
        };
        const auto send_stop = [&] {
            if (util::caller_sent_first_stop(first_call, stop_went_out)) return;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!owns_locked()) return;
                ++cap_stops_in_flight_;
            }
            struct EndStop {
                ZWOTelescopeDriver& driver;
                ~EndStop() {
                    std::lock_guard<std::mutex> lock(driver.mutex_);
                    --driver.cap_stops_in_flight_;
                    driver.pulse_send_cv_.notify_all();
                }
            } end_stop{*this};
            ALPACA_LOG_WARN("ZWO", "The stop is not verified; sending :Q again");
            protocol_.abort_motion();
            stop_reached_mount(/*verified=*/false);
        };
        const auto read_status = [&]() -> std::optional<util::MotionStatusReading> {
            seams_.stop_verify("read_status");  // test seam, no lock held
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!owns_locked()) return std::nullopt;
            }
            const StatusInfo status = protocol_.get_status();
            seen_moving = seen_moving || !status.stop_or_tracking;
            return util::MotionStatusReading{!status.stop_or_tracking, clock_.now()};
        };
        const auto read_position = [&]() -> std::optional<util::PositionReading> {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!owns_locked()) return std::nullopt;
            }
            const EquatorialCoordinates equatorial = protocol_.get_current_equatorial();
            return util::PositionReading{{equatorial.ra_hours, equatorial.dec_degrees}, clock_.now()};
        };
        const util::StopVerifyHooks hooks{std::cref(send_stop), std::cref(read_status), std::cref(read_position)};
        try {
            if (util::run_verified_stop(ctx, clock_, hooks)) {
                seams_.stop_verify("verified");  // test seam, no lock held
                stop_reached_mount(/*verified=*/true);
                ALPACA_LOG_DEBUG("ZWO", "The stop is verified");
            }
        } catch (const AlpacaException& ex) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!owns_locked()) return;
            add_stop_check_error_locked(ex.what());
        }
    }

    // #2408: Park and FindHome take over from a jog the client left running, as SlewAsync and AbortSlew do, so the
    // MoveAxis dead-man and refuse_while_moving() no longer act on it. The jogging axes get their directional stops
    // first (no ":Q", which would also stop what the command starts next), so the command does not start under a jog.
    // #3905: a stop that throws refuses the command, and the jog keeps its flag and its cap. Under initiator_mutex_.
    void clear_jog_for_initiator() {
        std::array<bool, 2> jogging{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            jogging = manual_axis_slewing_;
        }
        if (jogging[0]) {
            protocol_.stop_move_east();
            protocol_.stop_move_west();
        }
        if (jogging[1]) {
            protocol_.stop_move_north();
            protocol_.stop_move_south();
        }
        std::unique_lock<std::mutex> lock(mutex_);
        end_caps(lock, util::MotionOwner::kBothAxes);
        end_jog_locked(0);
        end_jog_locked(1);
        manual_axis_tracking_restore_[0] = std::nullopt;
        manual_axis_tracking_restore_[1] = std::nullopt;
    }

    // #3904: a MoveAxis has no end of its own, and a GOTO whose AbortSlew never reached the mount was to be stopped
    // (stop_unsent_, #3921), so a Disconnect (and the destructor, through it) stops them, with what MoveAxis(axis, 0)
    // sends: the directional stops, ":Q" unless a GOTO, Park or FindHome runs that nobody asked to stop, and ":Te" when
    // the jog found Tracking on. Called after cancel_pending_io(), so a MoveAxis still at its send is refused by the
    // wrapper and one already sent has its claim here. A stop that failed, or one sent to a mount whose telemetry is
    // failing (`fault`; the commands are blind), is owed by the next Connect.
    void stop_motion_before_close(std::string fault) {
        std::vector<std::string> stops;
        bool jogs = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto jogging = [this](int axis) { return manual_axis_slewing_[axis] || motion_owner_.jogging(axis); };
            if (jogging(0)) stops.insert(stops.end(), {":Qe", ":Qw"});
            if (jogging(1)) stops.insert(stops.end(), {":Qn", ":Qs"});
            // #4029: a time limit's stop that is not verified: the mount can ignore the one below too.
            if (limit_stop_unverified_locked(0) || limit_stop_unverified_locked(1)) relink_stop_.owe();
            jogs = !stops.empty();
            if (!jogs && !stop_unsent_) return;
            if (stop_unsent_ || (!own_goto_in_flight_locked() && !park_command_active_ && !home_command_active_)) {
                stops.emplace_back(":Q");
                if (manual_axis_tracking_restore_[0].value_or(false) ||
                    manual_axis_tracking_restore_[1].value_or(false))
                    stops.emplace_back(":Te");
            }
        }
        try {
            protocol_.send_final_stops(stops);
        } catch (const std::exception& e) {
            fault = e.what();
        }
        if (fault.empty()) return;
        ALPACA_LOG_WARN("ZWO", "Disconnect: stopping the mount failed: " + fault);
        std::lock_guard<std::mutex> lock(mutex_);
        relink_stop_.note_link_lost(jogs);  // a ":Q" that never went out is owed already, but not to a mount at rest
    }

    // open-astro#720 fence, for MoveAxis, FindHome, Park, AbortSlew, Sync and Unpark, and before the GOTO slot's
    // reap on disconnect, connect and destruction. One mutex_ section: take the claim from a GOTO still being set up,
    // clean up what it leaves without its ":MS" (its force window and its poll pause), cancel() the slot (never a
    // join, decision 0006 rule 3), then wait for the calls in flight. On return no body started before the call
    // owns the mount and none has a call on the wire, so the caller's own command is the next one. A GOTO the mount
    // accepted, one accepted during this wait too, stays watched (watch_goto_locked()): the caller's command may be
    // refused or stop nothing (#3921). Call without pulse_mutex_, target_write_mutex_, site_write_mutex_ or the
    // protocol mutex held: a body holds the count while it waits for those.
    void fence_goto() {
        std::unique_lock<std::mutex> lock(mutex_);
        if (goto_claim_ != 0) {
            slew_hold_.clear();
            poll_pause_.store(false);
            goto_claim_ = 0;
        }
        goto_slot_.cancel();
        goto_send_cv_.notify_all();
        if (goto_sends_in_flight_ != 0) {
            lock.unlock();
            seams_.initiator("fence waits");
            lock.lock();
        }
        goto_send_cv_.wait(lock, [this] { return goto_sends_in_flight_ == 0; });
    }

    // The watch over a GOTO the mount runs (#2408, #3921): Slewing, the 15 min bound and the landing check of the poll
    // loop, and the stop a lost link owes. It starts at the ":MS" the mount accepted and ends when the poll sees the
    // mount at rest, or in the section where another command took the mount over or stopped it. Under mutex_.
    void watch_goto_locked(std::uint64_t claim, std::optional<util::MountPosition> target) {
        goto_watch_ = GotoWatch{clock_.now(), claim, target};
        end_owed_stop_locked();
        goto_landed_claim_ = 0;
        settle_.clear();
        home_command_active_ = false;  // the GOTO took over from a FindHome
        // A stopped sample taken before MS acceptance cannot finish this GOTO.
        snapshot_.write([](PolledFrame&) {});
    }

    // Held from before a command that can end the watched GOTO goes out until its result is in the watch: MoveAxis,
    // MoveAxis(axis, 0), FindHome, Park, and the ":Q" and the sync command of a Sync. Between the two, a poll can read
    // the mount this command stopped, or the coordinates it changed, and would call that a missed target. So the poll
    // lands nothing meanwhile. A command that could not be sent leaves the watch as it was, and the next poll judges
    // it. AbortSlew and the GOTO time limit need none: they take the target away before their ":Q", because the stop
    // check sends that ":Q" again when it fails. Construct and destroy it without mutex_.
    class GotoEnder {
    public:
        explicit GotoEnder(ZWOTelescopeDriver& driver) : driver_(driver) {
            std::lock_guard<std::mutex> lock(driver_.mutex_);
            ++driver_.goto_enders_in_flight_;
        }
        ~GotoEnder() {
            std::lock_guard<std::mutex> lock(driver_.mutex_);
            --driver_.goto_enders_in_flight_;
        }
        GotoEnder(const GotoEnder&) = delete;
        GotoEnder& operator=(const GotoEnder&) = delete;

    private:
        ZWOTelescopeDriver& driver_;
    };

    // A GOTO still being set up goes on. Under mutex_.
    void end_goto_watch_locked() {
        goto_watch_.reset();
        goto_landed_claim_ = 0;
        settle_.clear();
    }

    // After fence_goto(), at a Disconnect and before a new link opens.
    void end_goto_session() {
        std::lock_guard<std::mutex> lock(mutex_);
        end_goto_watch_locked();
        ended_session_claim_ = goto_generation_.current();
    }

    // The ":MS" of the GOTO body, inside its send gate, so a fence that waits for it finds the GOTO watched. With no
    // reply, "N/A" or a link lost under the exchange the mount may move too, but nobody knows whether to the target.
    bool send_goto_start(std::uint64_t claim, double target_ra, double target_dec) {
        try {
            if (!protocol_.goto_target()) return false;
        } catch (const util::CommandUnanswered&) {
            std::lock_guard<std::mutex> lock(mutex_);
            watch_goto_locked(claim, std::nullopt);
            throw;
        }
        seams_.goto_send(":MS accepted");  // test seam
        std::lock_guard<std::mutex> lock(mutex_);
        watch_goto_locked(claim, util::MountPosition{target_ra, target_dec});
        if (goto_claim_ == claim) {
            goto_claim_ = 0;
            slew_hold_.arm(clock_.now(), std::chrono::seconds(5));
            poll_pause_.store(false);
        }
        return true;
    }

    // Under transition_mutex_ and no other driver lock: starts a host clock re-sync for a connected mount with a
    // trusted host clock (syncTimeOnConnect is on: on_host_clock_changed() is the only way here). A refused start() (a
    // slot draining, a refused thread, stale bodies on a blocked link) is logged; the next host clock change tries
    // again.
    void start_clock_resync_locked(std::string why) noexcept {
        try {
            // Qualified: this also runs from the destructor's set_connected(false), where virtual dispatch is off.
            if (!ZWOTelescopeDriver::get_connected() || !util::HostClockTrust::trusted()) return;
            clock_resync_slot_.start(
                [this, why = std::move(why)](util::OperationContext& ctx) { run_clock_resync(ctx, why); });
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("ZWO", std::string("Could not start the mount clock re-sync: ") + e.what());
        } catch (...) {
            ALPACA_LOG_WARN("ZWO", "Could not start the mount clock re-sync");
        }
    }

    // With no driver lock held: starts the re-sync for a change on_host_clock_changed() could not act on (#2419),
    // from set_connected()'s exit once it released transition_mutex_, and from the hook right after it set the
    // flag. Whoever touches the lock last sees the flag: a failed try_lock means a newer holder, whose own exit looks
    // again. Never waits for the lock. `from_set_connected` only feeds the test seam.
    void pick_up_pending_clock_resync(bool from_set_connected) noexcept {
        if (from_set_connected) seams_.clock_resync.run_noexcept("released");  // test seam, no lock held
        if (!host_clock_gate_.owed()) return;
        std::unique_lock<std::mutex> transition(transition_mutex_, std::try_to_lock);
        if (!transition.owns_lock()) return;
        if (!host_clock_gate_.take_owed()) return;
        start_clock_resync_locked("Host clock changed during a connect or disconnect");
    }

    // Under mutex_: motion the driver tracks -- a jog, the slew, park or home slew_claim_ holds (a GOTO it started
    // until a status read shows it stopped or it failed, a Park, the slew hold window, a FindHome while the mount
    // moves: slew_motion_running_locked()), a pulse on either axis (queued or running, plus its hold), or a polled
    // ":GU" that says the mount slews (the same view as Slewing).
    bool driver_motion_active_locked() const {
        const auto now = clock_.now();
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1] || slew_motion_running_locked(now) ||
            pulse_guiding_locked(now))
            return true;
        const auto reading = snapshot_.read();
        return reading && reading->value.status && !reading->value.parked.value_or(false) &&
               !reading->value.status->stop_or_tracking;
    }

    // open-astro#2419: the re-sync body. It writes the host time into the mount the way the connect does (":SMTI",
    // UTC offset 0), and only when, inside that one exchange, the link is still this session's, no client UTCDate
    // write landed since the body started, and no driver motion is under way. The motion check runs under the I/O
    // lock (set_time_info_if()) with initiator_mutex_ held: a pulse marks itself before its ":Mg" waits for the I/O
    // lock, and Park, FindHome, MoveAxis, AbortSlew and SlewAsync hold initiator_mutex_ from before their command
    // until they publish their motion, so no motion starts between the check and the write. Motion is waited out:
    // the body looks again every util::kHostClockResyncMotionPoll on the task clock, cancellable (a disconnect, a newer
    // start, a link loss), for at most util::kHostClockResyncMotionBound; past that it gives up and the next host clock
    // change tries again.
    // A failed write is logged and leaves the mount clock and the UTCDate anchor as they were; it latches nothing.
    void run_clock_resync(util::OperationContext& ctx, const std::string& why) {
        struct Done {  // test seam: "done" on every way out, after the publish
            const util::TestHook<void(std::string_view)>& hook;
            ~Done() { hook.run_noexcept("done"); }
        } done{seams_.clock_resync};
        seams_.clock_resync("started");
        std::uint64_t generation = 0;
        std::uint64_t session = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_.load() || ctx.stop_reason() != util::StopReason::None) return;
            // #2286: a client's UTCDate on this connection is the mount's time source until disconnect; a later one
            // moves utc_write_generation_, which the exchange and the publish below check.
            if (client_utc_session_ == utc_session_) {
                ALPACA_LOG_DEBUG("ZWO", why + "; a client's UTCDate holds the mount clock, so no re-sync");
                return;
            }
            generation = utc_write_generation_;
            session = utc_session_;
        }
        seams_.clock_resync("decided");  // test seam: no driver lock held
        const auto give_up_at = clock_.now() + util::kHostClockResyncMotionBound;
        bool wait_logged = false;
        std::chrono::system_clock::time_point sent_utc{};
        util::TaskClock::clock::time_point sent_at{};
        while (true) {
            enum class Outcome : std::uint8_t { Busy, Moving, Superseded, Sent } outcome = Outcome::Busy;
            try {
                std::unique_lock<std::mutex> initiator(initiator_mutex_, std::try_to_lock);
                if (initiator.owns_lock()) {
                    // Test seam: past every check made before the exchange; the motion check below runs inside it.
                    seams_.clock_resync("exchange");
                    outcome = Outcome::Superseded;
                    protocol_.set_time_info_if([&]() -> std::optional<TimeInfo> {
                        std::lock_guard<std::mutex> lock(mutex_);
                        if (!connected_.load() || ctx.stop_reason() != util::StopReason::None ||
                            session != utc_session_ || generation != utc_write_generation_) {
                            outcome = Outcome::Superseded;
                            return std::nullopt;
                        }
                        if (driver_motion_active_locked()) {
                            outcome = Outcome::Moving;
                            return std::nullopt;
                        }
                        outcome = Outcome::Sent;
                        sent_utc = std::chrono::system_clock::now();
                        sent_at = clock_.now();
                        return from_utc_time_point(sent_utc, 0);
                    });
                }
            } catch (const std::exception& e) {
                if (!connected_.load() || ctx.stop_reason() != util::StopReason::None) return;  // a disconnect, quiet
                ALPACA_LOG_WARN("ZWO", why + "; the mount clock re-sync failed, leaving the mount clock as it was: " +
                                           std::string(e.what()));
                return;
            }
            if (outcome == Outcome::Sent) break;
            if (outcome == Outcome::Superseded) return;
            seams_.clock_resync("waiting");  // test seam: no driver lock held
            if (!wait_logged) {
                ALPACA_LOG_INFO("ZWO", why + "; the mount is moving, so the mount clock re-sync waits for it to stop");
                wait_logged = true;
            }
            if (clock_.now() >= give_up_at) {
                ALPACA_LOG_WARN("ZWO", why +
                                           "; the mount kept moving, so the mount clock was not re-synced (the next "
                                           "host clock change tries again)");
                return;
            }
            if (!ctx.wait_for(util::kHostClockResyncMotionPoll)) return;
        }
        seams_.clock_resync("sent");  // test seam: no driver lock held
        std::lock_guard<std::mutex> lock(mutex_);
        // A client UTCDate write after ours is later on the wire, so it keeps the anchor.
        if (!connected_.load() || session != utc_session_ || generation != utc_write_generation_) return;
        utc_offset_.set(sent_utc, sent_at);
        timezone_offset_minutes_ = 0;
        timezone_valid_ = true;
        ALPACA_LOG_INFO("ZWO", why + "; the mount clock is re-synced from the host clock");
    }

public:
    // The test seams, for seams_for_testing().
    ZwoTelescopeSeams& seams() { return seams_; }

private:
    const int device_number_;
    const ConnectionInfo connection_info_;

    MountIdentityClaim mount_identity_;
    // Outlives every worker; the destructor joins them before closing this entry's link.
    mutable ZWOMountProtocolWrapper protocol_{true};
    util::TaskClock& clock_;
    mutable util::StateSnapshot<PolledFrame> snapshot_;
    util::OperationGeneration poll_generation_;
    util::AsyncOperation poll_operation_;
    mutable util::PolledLinkHealth health_;
    mutable util::LinkLostStamp link_lost_at_;
    mutable std::string loss_reason_;
    mutable util::TaskClock::clock::time_point last_mandatory_at_{};

    mutable std::atomic<bool> connected_;
    // The initial telemetry attempt has finished, successfully or not.
    mutable std::atomic<bool> caches_ready_;

    mutable std::mutex mutex_;
    // Serializes target writes through CM/MS, the Sync epoch bumps (bump_motion_epoch()) and PulseGuide's queue section
    // (its epoch bump, #2093), never held across a join or a driver wait; getters never take it. Order: after
    // initiator_mutex_ and pulse_start_mutex_, before pulse_mutex_, the protocol wrapper's mutex and mutex_.
    std::mutex target_write_mutex_;
    // Serialises every site write to the mount: the latitude/longitude setters, and the connect's site apply,
    // read-back and re-send. No getter takes it. Order: transition_mutex_, then this, then the protocol
    // wrapper's mutex, then mutex_.
    std::mutex site_write_mutex_;
    // Serialises every Tracking write to the mount (write_tracking()): the no-op check, the send and the note of a
    // client write, but not the wait for a guide pulse. A jog's end that puts Tracking back checks under it that no
    // client write is newer (#4169). No getter takes it. Order: initiator_mutex_, then this, then the protocol
    // wrapper's mutex, then mutex_.
    std::mutex tracking_write_mutex_;
    // Client Tracking writes the mount took, and the newest one's value; guarded by mutex_ (#4169).
    std::uint64_t client_tracking_writes_ = 0;
    bool client_tracking_ = false;
    // Serialises every time write with the anchor it sets: set_utc_date() and the
    // connect's time sync. No getter takes it. Order: transition_mutex_, then this,
    // then the protocol wrapper's mutex, then mutex_.
    std::mutex time_write_mutex_;
    std::uint64_t utc_client_writes_ = 0;  // client UTCDate writes that reached the wire; guarded by mutex_

    std::uint64_t utc_client_writes_copy() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return utc_client_writes_;
    }
    bool client_disagreement_warned_ = false;  // open-astro#409, re-armed on connect
    bool host_clock_warned_ = false;           // open-astro#2286, re-armed on connect
    // utc_session_ of the client UTCDate write that reached the mount; guarded by mutex_ (#2286).
    std::optional<std::uint64_t> client_utc_session_;

    std::string mount_info_;
    // Active claims release on teardown; this identity lasts until the driver is recreated.
    std::string verified_mount_serial_;  // mutex_

    double target_ra_hours_;
    double target_dec_degrees_;
    bool target_ra_set_;
    bool target_dec_set_;
    mutable double ra_offset_hours_;
    mutable double dec_offset_deg_;

    double aperture_diameter_m_;
    double aperture_area_m2_;
    double focal_length_m_;

    mutable double site_latitude_deg_;
    mutable double site_longitude_deg_;
    mutable bool site_coords_valid_;
    std::optional<double> site_elevation_m_;  // nullopt until set or configured

    // SlewSettleTime and the settle time after a GOTO lands (decision 0022 rule 6). The window is under mutex_ and
    // lives as long as goto_landed_claim_, so a command that is refused or cannot be sent leaves it (#3921).
    mutable util::SlewSettle settle_;

    mutable GuideRate guide_rate_;
    // Bumped under mutex_ by every set_guide_rate(); the connect publishes its reading only when unchanged.
    std::uint64_t guide_rate_writes_{0};
    // False after a connect that could not read the rate and saw no write meanwhile (#2314); guarded by mutex_.
    bool guide_rate_known_{true};
    mutable int tracking_rate_cached_;
    mutable bool tracking_rate_valid_;
    mutable bool tracking_state_cached_;
    mutable bool tracking_state_valid_;
    mutable std::optional<EquatorialCoordinates> cached_equatorial_;
    mutable std::optional<StatusInfo> cached_status_;
    mutable std::optional<bool> park_state_cached_;
    mutable std::atomic<bool> poll_stop_;
    std::atomic<bool> poll_pause_;

    mutable util::UtcOffset utc_offset_;
    mutable std::uint64_t utc_session_ = 0;
    // open-astro#2419: bumped under mutex_ by every client UTCDate write, so a host clock re-sync decided before it
    // neither sends nor publishes over it (run_clock_resync()).
    std::uint64_t utc_write_generation_ = 0;

    mutable int timezone_offset_minutes_;
    mutable bool timezone_valid_;

    std::array<bool, 2> manual_axis_slewing_;
    // #4029: per axis, the running jog had an earlier time limit whose stop no check has verified; mutex_. Read it with
    // limit_stop_unverified_locked().
    std::array<bool, 2> limit_stop_unverified_{};
    std::array<std::optional<bool>, 2> manual_axis_tracking_restore_;
    // #3921, under mutex_: the jog ends that still put Tracking back (begin_tracking_restore_locked()), and the state
    // that the newest of them, or a client Tracking write since, leaves behind.
    int tracking_restores_pending_ = 0;
    bool tracking_to_restore_ = false;
    // The Slewing force window (decision 0022, util::HoldWindow): armed for 2 s / 5 s by the initiators, read by
    // get_slewing() and the frame until the first mandatory status after the command; landing never reads it (#3693).
    // Under mutex_.
    mutable util::HoldWindow slew_hold_;
    bool goto_tracking_off_ = false;  // mutex_: Tracking=false was commanded since the last GOTO started
    // The GOTO the mount runs (watch_goto_locked(), #2408), under mutex_. A newer GOTO being set up leaves it (#3921).
    struct GotoWatch {
        std::chrono::steady_clock::time_point accepted_at;
        std::uint64_t claim = 0;
        std::optional<util::MountPosition> target;  // empty once it was stopped, or when nobody knows it
    };
    mutable std::optional<GotoWatch> goto_watch_;
    // Under mutex_: the GOTO that came to rest on its target, until another command moves or stops the mount (0: none).
    mutable std::uint64_t goto_landed_claim_ = 0;
    // Under mutex_: the last GOTO claim of an ended session (wait_for_slew()).
    std::uint64_t ended_session_claim_ = 0;
    // #2966: a pending stop check belongs to the current epoch. Ending the epoch clears the request under the
    // same mutex. A started worker keeps its captured epoch and checks it before each exchange.
    bool stop_verify_pending_ = false;
    std::uint64_t stop_verify_epoch_ = 0;
    // mutex_: a ":Q" for the running GOTO (AbortSlew's or its bound's) has not gone out (#3921). A Disconnect sends it.
    bool stop_unsent_ = false;
    bool bound_stop_failed_ = false;  // initiator_mutex_: the stop of a bound that is still due failed, and was logged
    // A link that dropped while a GOTO or a MoveAxis ran (#2396 AB-9), or a stop that no check has verified (#4029):
    // the next connect stops the mount first.
    mutable util::RelinkMotionStop relink_stop_;
    // A FindHome this driver started that the poll has not yet seen end (refuse_while_moving()).
    mutable bool home_command_active_ = false;
    std::chrono::steady_clock::time_point home_command_started_{};  // #2823: when ":hC" went out; under mutex_
    // Under mutex_: until when a FindHome that stopped may still report home (#3907). Empty while the mount moves.
    mutable std::optional<std::chrono::steady_clock::time_point> home_deadline_;
    // Under mutex_: MoveAxis(axis, 0) or a Sync sent a ":Q" for this FindHome (#4051), or a client a raw command that
    // is not a read (#3907). It ends where the mount stops, with no error; until a poll sees that, it may go on, so its
    // record and its time limit stay.
    bool home_stopped_ = false;
    // open-astro#575: an async slew that fails AFTER the initiator returned
    // (mount rejects the GOTO, logged and forgotten by the setup body) used
    // to leave Slewing read FALSE once slew_hold_ expired --
    // indistinguishable from a landed goto. Set (under mutex_) by the GOTO
    // body on a REAL failure while it holds its claim (never once it was
    // stopped), cleared by the next slew initiator, AbortSlew, and
    // connect/disconnect. Consulted by get_slewing() before the force window.
    mutable std::string last_slew_error_;
    mutable std::uint64_t last_slew_error_claim_ = 0;  // mutex_: the GOTO it belongs to (0: none), for wait_for_slew()
    std::string last_pulse_error_;  // under mutex_; the last ":Mg" that failed (fail_pulse()), else empty
    mutable bool park_failed_ = false;
    // Bumped by every clear_last_slew_error_locked() and by pulse_guide()'s queue section (#2093), under mutex_:
    // Sync's motion-ownership epoch, so an older Sync learns that a newer motion command owns the mount
    // (sync_to_pair()).
    uint64_t slew_error_epoch_ = 0;
    // open-astro#2096: pulse_guide() holds it across its queue section and pulse_slot_[axis].start();
    // end_pulses() and stop_pulse_drain() (the teardown, connect, destructor) take it first. Order: after
    // initiator_mutex_ and transition_mutex_, before target_write_mutex_ and pulse_mutex_. Of the slot bodies only
    // the disconnect teardown takes it (through stop_pulse_drain()); no pulse body, getter or fence does, and
    // pulse_guide() never waits on the teardown slot, so holding it across start() or the drain join cannot deadlock.
    // A teardown can wait behind a PulseGuide's start() (its 2 s stale-body bound).
    std::mutex pulse_start_mutex_;
    mutable std::mutex pulse_mutex_;
    std::array<PulseAxis, 2> pulse_;  // #2263: per axis; see PulseAxis for which lock guards which field
    // #2263: the per-axis motion owner, under mutex_ (its stop_reason() reads atomics). slew_claim_ is the newest
    // slew, park or home claim, home_claimed_ whether it was FindHome's (slew_motion_running_locked()).
    // slew_commands_pending_ counts the slew, park and home calls between their claim and their return
    // (PendingCommand).
    util::MotionOwner motion_owner_;
    util::MotionClaim slew_claim_;
    bool home_claimed_ = false;
    int slew_commands_pending_ = 0;
    // Serializes set_connected() bodies (sync PUT / async task / refresh) and
    // the destructor's reaps, so the poll, pulse, GOTO and teardown slots'
    // start/reap and their stop flags can never interleave between two
    // bodies. Taken after the base pending-disconnect gates; never taken by
    // any body.
    std::mutex transition_mutex_;
    mutable bool parked_cached_;
    mutable bool park_command_active_;
    mutable std::chrono::steady_clock::time_point park_command_started_;
    mutable bool park_motion_seen_;
    // Set while unpark() is issuing :Spu so the poll thread's park-state warm
    // does not re-cache Completed from a stale :Gps read (mount firmware lag).
    mutable bool unpark_in_progress_;

    std::optional<double> pending_site_latitude_;
    std::optional<double> pending_site_longitude_;
    std::optional<double> pending_site_elevation_;
    bool sync_time_on_connect_;

    // The GOTO send gate (send_goto_locked(), fence_goto()), all under mutex_: the claim of the GOTO being set up
    // (0: none; only the slew claim sets it; a fence, the accepted ":MS" and a setup that failed zero it), the wire
    // calls GOTO bodies have committed, and the wait for them.
    std::uint64_t goto_claim_ = 0;
    unsigned goto_sends_in_flight_ = 0;
    unsigned goto_enders_in_flight_ = 0;  // mutex_: the GotoEnder scopes that are open
    // #2651: the MoveAxis cap stops (send_move_axis_cap_stop()) between their gate and the end of their wire calls,
    // under mutex_. Every claim and stop waits for it to reach 0 in end_pulses(), after its claim is visible, so a
    // command that took the axes first is never followed by a cap stop. Its own count, not goto_sends_in_flight_: a
    // SlewToTargetAsync claims with no fence and must not wait behind a GOTO body's sends.
    unsigned cap_stops_in_flight_ = 0;
    mutable std::condition_variable goto_send_cv_;
    // open-astro#2072: signalled when a ":Mg" send ends (PulseAxis::sends_in_flight); end_pulses() waits on it.
    std::condition_variable pulse_send_cv_;
    // Orders initiators (open-astro#2073): SlewAsync holds it across the claim and goto_slot_.start(); Park, FindHome,
    // MoveAxis, Unpark and AbortSlew from before fence_goto() until their own command is sent, so no GOTO claims in
    // between; Tracking=true across its ":Te" and SetPark across its check and its command (#3921); a Sync whose ":Q"
    // stopped a jog while it ends that jog (#3905). Lock order: first, then pulse_start_mutex_, target_write_mutex_,
    // pulse_mutex_, the protocol mutex and mutex_ last (the leaf). Not a state lock: no getter takes it, so it may be
    // held across wire I/O, including the pulse-send wait in end_pulses(). Never taken by a body, fence_goto(), a
    // getter or set_connected(), except the host clock re-sync body (run_clock_resync()) and the poll body's motion
    // bounds (enforce_motion_bounds(), #2408), which only try_lock it and so never wait for it.
    std::mutex initiator_mutex_;
    // Test seams, bound in the constructor; empty in production. The destructor joins every body that runs a hook
    // before any member dies.
    ZwoTelescopeSeams seams_;
    util::OperationGeneration goto_generation_;
    util::OperationGeneration pulse_generation_[2];  // #2263: one per axis, shared with neither the other axis nor GOTO
    util::OperationGeneration teardown_generation_;
    util::OperationGeneration clock_resync_generation_;
    // open-astro#2419: a host clock change on_host_clock_changed() saw while transition_mutex_ was held (owed), and
    // the connect's untrusted-clock warning (#2480).
    util::HostClockWriteGate host_clock_gate_{"ZWO"};
    // start_pending_stop_verify() holds it from its epoch check across stop_verify_slot_.start(), so a start with an
    // older epoch never supersedes a newer check. Taken before mutex_; no body, getter or other lock holder takes it.
    std::mutex stop_verify_start_mutex_;
    util::OperationGeneration stop_verify_generation_;
    // Declared last, so they are destroyed (and join) before any member their bodies touch; the teardown slot
    // first, because its body joins the pulse slot.
    mutable util::AsyncOperation goto_slot_{"ZWO SlewToTargetAsync", goto_generation_, clock_};
    mutable util::AsyncOperation pulse_slot_[2] = {{"ZWO PulseGuide (RA)", pulse_generation_[0], clock_},
                                                   {"ZWO PulseGuide (Dec)", pulse_generation_[1], clock_}};
    util::AsyncOperation teardown_slot_{"ZWO disconnect", teardown_generation_, clock_};
    // #2651, #3304: the MoveAxis cap of each axis; cancelled when the link drops (a const path).
    mutable util::MoveAxisCap move_axis_cap_{"ZWO", clock_, "the driver stopped it"};
    // open-astro#2419: the host clock re-sync (run_clock_resync()); started and joined under transition_mutex_.
    mutable util::AsyncOperation clock_resync_slot_{"ZWO clock re-sync", clock_resync_generation_, clock_};
    // #2966: the stop check (run_stop_verify()); the poll body may start it, so it is joined after the poll.
    mutable util::AsyncOperation stop_verify_slot_{"ZWO stop check", stop_verify_generation_, clock_};
};

std::optional<std::chrono::system_clock::time_point> utc_anchor_for_testing(const TelescopeDriver& driver) {
    const auto* zwo = dynamic_cast<const ZWOTelescopeDriver*>(&driver);
    return zwo ? zwo->utc_anchor_for_testing() : std::nullopt;
}

ZwoTelescopeSeams& seams_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<ZWOTelescopeDriver&>(driver).seams();
}

std::unique_ptr<TelescopeDriver> create_zwo_telescope(int device_number, const ConnectionInfo& connection_info,
                                                      util::TaskClock& clock) {
    return create_zwo_telescope_with_site(device_number, connection_info, std::nullopt, std::nullopt, std::nullopt,
                                          std::nullopt, clock);
}

std::unique_ptr<TelescopeDriver> create_zwo_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, util::TaskClock& clock) {
    return std::make_unique<ZWOTelescopeDriver>(device_number, connection_info, site_latitude_deg, site_longitude_deg,
                                                site_elevation_m, sync_time_on_connect, clock);
}

} // namespace alpacacore::vendor::zwo
