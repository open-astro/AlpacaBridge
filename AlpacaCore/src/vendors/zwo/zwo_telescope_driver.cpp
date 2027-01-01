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
// #3907: how long a FindHome whose mount has stopped waits for the Home flag (":GU#" 'H') before it counts as failed.
// An AM5 sets the flag in the first status that shows the stop (#3448), so a good home there never waits. AM3 and AM5N
// set it too (AtHome is true in their ConformU reports), but the time from the stop to the flag was not measured. On
// AM3N, AM7 and in alt-az mode the flag is unverified: only the vendor's protocol document names it. The wait is long
// for that reason. It costs a home that shows the flag nothing and only delays the report of one that stopped short.
constexpr auto kHomeFlagGrace = std::chrono::seconds(10);

std::int64_t floor_div(std::int64_t value, std::int64_t divisor) {
    std::int64_t quotient = value / divisor;
    const std::int64_t remainder = value % divisor;
    if (remainder != 0 && ((remainder > 0) != (divisor > 0))) {
        --quotient;
    }
    return quotient;
}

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

    const std::int64_t day_count = floor_div(local_seconds, 86400);
    const std::int64_t second_of_day = local_seconds - day_count * 86400;  // floor_div keeps this in [0, 86400)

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
          slew_settle_time_s_(0),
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
          sync_time_on_connect_(sync_time_on_connect.value_or(true)) {}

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
            if (stop_verify_hook_) stop_verify_hook_("disconnecting");  // test seam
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
            if (was_connected) stop_jogs_before_close(fault);
            // open-astro#720: fence before teardown, so a pending GOTO setup
            // cannot send ":MS" after Connected=false returns. Disconnect is a
            // stop path, so it also reaps the body (decision 0006 rule 3).
            fence_goto();
            goto_slot_.cancel_all_and_join();
            // A cap body sends nothing once connected_ is false (its gate checks it); join it before the link closes.
            move_axis_cap_.join();
            // A host clock re-sync sends nothing once connected_ is false; join it before the link closes.
            clock_resync_slot_.cancel_all_and_join();
            stop_verify_slot_.cancel_all_and_join();  // the stop check sends nothing once connected_ is false (#2966)

            // The teardown runs in its own slot, never detached: the destructor
            // (and the next connect) reaps it, so it can never touch a destroyed
            // driver (C2). Reap the previous teardown first, so two never run
            // at once. A disconnect stops a MoveAxis only (above): an accepted
            // GOTO keeps running after Connected=false.
            teardown_slot_.cancel_all_and_join();
            // The body ignores its stop reason: the wipe and the close always run.
            teardown_slot_.start([this](util::OperationContext&) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    manual_axis_slewing_[0] = false;
                    manual_axis_slewing_[1] = false;
                    limit_stop_unverified_ = {};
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
                manual_axis_slewing_[0] = false;
                manual_axis_slewing_[1] = false;
                limit_stop_unverified_ = {};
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
                tracking_rate_valid_ = false;  // only a real connect reads the rate again (#3921)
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
                    request_stop_verify_locked();  // checked and sent again, as AbortSlew's (#3348)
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
                if (clock_resync_hook_) clock_resync_hook_("deferred");  // test seam: between the try_lock and the flag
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
        // A command with no reply (":Q#") gives an empty response; one that could not be sent throws and is not noted.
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
        tracking_to_restore_ = tracking;  // a restore still under way is not sent then (write_tracking())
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
        // #3921: nor does a jog's end write under a Park that came since its stop, or on a mount that has parked.
        const auto overtaken_locked = [&] {
            return writer == TrackingWriter::JogEnd &&
                   (client_tracking_writes_ != client_writes || park_command_active_ || parked_cached_);
        };
        std::unique_lock<std::mutex> initiator_lock(initiator_mutex_, std::defer_lock);
        std::unique_lock<std::mutex> write_lock(tracking_write_mutex_);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (overtaken_locked()) return;
            if (!tracking) {
                goto_watch_only_ = true;  // a commanded Tracking=false is off, GOTO or not; its limit runs on (#3921)
            }
            if (const auto frame = fresh_frame_locked(); frame && frame->tracking == tracking) {
                if (writer == TrackingWriter::Client) note_client_tracking_write_locked(tracking);
                return;  // a no-op write changes nothing, so it must not drop the poll in flight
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

        if (tracking) {
            write_lock.unlock();  // a Tracking=false never waits for a pulse
            wait_for_pulse_completion(std::chrono::milliseconds(1500));
            // #3921: a Park holds this lock from before its ":Td" until its ":hP" went out, and an AM5 on firmware
            // 1.8.8 ignores ":hP" while it tracks (#2097), so the ":Te" goes out before both or not at all.
            if (writer == TrackingWriter::JogEnd) initiator_lock.lock();
            write_lock.lock();
            std::lock_guard<std::mutex> lock(mutex_);
            if (overtaken_locked()) return;
        }

        std::optional<AlpacaException> last_error;
        bool command_ok = false;
        try {
            protocol.set_tracking_enabled(tracking);
            command_ok = true;
            if (writer == TrackingWriter::Client) {
                std::lock_guard<std::mutex> lock(mutex_);
                note_client_tracking_write_locked(tracking);
                if (tracking) home_stopped_ = true;
            }
        } catch (const AlpacaException& e) {
            last_error = e;
        }
        if (initiator_lock.owns_lock()) initiator_lock.unlock();

        // Verification is control-path I/O, never a public getter's fallback.
        const std::optional<bool> current_state = infer_tracking_from_status();

        if (current_state.has_value() && current_state.value() == tracking) {
            std::lock_guard<std::mutex> lock(mutex_);
            tracking_state_cached_ = tracking;
            tracking_state_valid_ = true;
            // The write failed, but the mount reads the written state: it is the client's write all the same.
            if (!command_ok && writer == TrackingWriter::Client) {
                note_client_tracking_write_locked(tracking);
                if (tracking) home_stopped_ = true;
            }
            write_frame_locked();
            return;
        }

        if (command_ok) {
            std::lock_guard<std::mutex> lock(mutex_);
            tracking_state_cached_ = tracking;
            tracking_state_valid_ = true;
            write_frame_locked();
            return;
        }

        // command_ok is false only when the write threw, which set last_error.
        throw last_error.value();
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
            return get_side_of_pier();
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
        return slew_settle_time_s_;
    }

    void set_slew_settle_time(int seconds) override {
        if (seconds < 0) {
            throw AlpacaException("SlewSettleTime must be >= 0", AlpacaError::InvalidValue);
        }
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked(/*skip_fault=*/true);  // an ASCOM member: InvalidValue first, then NotConnected
        slew_settle_time_s_ = seconds;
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
            throw AlpacaException("SiteLongitude is not available for SiderealTime", AlpacaError::DriverException);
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
            throw AlpacaException("Site coordinates not available", AlpacaError::ValueNotSet);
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
            throw AlpacaException("Site coordinates not available", AlpacaError::ValueNotSet);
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
        PendingCommand pending(*this, jog_pending_[axis]);  // a jog, from its claim until this call returns (#2459)
        const std::uint64_t fenced_goto = fence_goto();
        if (initiator_hook_) initiator_hook_("MoveAxis fenced");  // test seam: after the fence, before the claim
        // open-astro#2094, #2263: a stop cancels and a jog claims this axis only, ending its queued and running guide
        // pulses, so no ":Mg" on this axis follows the command; a pulse on the other axis keeps running.
        if (stop) {
            // The cap of the jog ends with the cancel, so a cap that comes due while the stop is on the wire keeps no
            // outcome for a stop that succeeds. A stop that cannot be sent starts a new cap below (#3905).
            const std::uint8_t axes = util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis);
            end_pulses(axes, [&] {
                motion_owner_.cancel(axes);
                move_axis_cap_.cancel(axis);
            });
        } else {
            claim_move_axis(axis, pending);
        }
        if (initiator_hook_) initiator_hook_("MoveAxis");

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
                // #3905: the stop did not go out, so the jog keeps its flag and gets a cap again. A GOTO that it was to
                // stop keeps its time limit (#3921).
                start_cap_of_kept_jog(axis);
                keep_unstopped_goto(fenced_goto);
                throw;
            }

            std::optional<bool> restore_tracking;
            std::uint64_t client_tracking_writes = 0;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                client_tracking_writes = client_tracking_writes_;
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
                    home_stopped_ = true;
                }
                begin_tracking_restore_locked(restore_tracking);
                write_frame_locked();
            }
            initiator_lock.unlock();
            if (initiator_hook_) initiator_hook_("MoveAxis stopped");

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
                // #3921: while the end of an earlier jog still puts Tracking back, the cache is what that jog dropped.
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
        try {
            const double multiplier = std::abs(rate) / kSiderealRateDegPerSec;
            if (goto_send_hook_) goto_send_hook_(":Rv");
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
            // #3905: the claim ended the cap of the jog this call renews, which may still run.
            start_cap_of_kept_jog(axis);
            throw;
        }

        poll_pause_.store(false);
        if (initiator_hook_) initiator_hook_("MoveAxis sent");

        util::MoveAxisCap::Ticket cap;
        {
            std::lock_guard<std::mutex> lock(mutex_);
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
            // Re-armed from the command's return, as before: landing still counts this guard (rule 3, open).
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
    // cancelled nor superseded, and it takes no initiator_mutex_ (decision 0006). A renewal, a slew, Park and FindHome
    // end it at their claim (a slew, Park or FindHome whose jog stop fails starts a new one, #3904), and so does
    // MoveAxis(axis, 0) (a renewal or a stop that cannot be sent starts a new one, #3905); AbortSlew and a Sync whose
    // ":Q" stopped the jog end it once that stop went out (end_caps(), #3905); so does a disconnect.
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
        end_jog_locked(axis);
        hand_tracking_restore_to_other_axis_locked(axis);
        // As MoveAxis(axis, 0) ends the window (decision 0022 rule 2): with the other axis still jogging no ":Q" went
        // out and that jog keeps it.
        if (!other_axis_jogging) slew_hold_.clear();
        write_frame_locked();
        return true;
    }

    // #3905: a MoveAxis command that could not be sent ended the cap of the jog on `axis` at its claim or cancel. While
    // that jog still has its flag it gets a new cap of the full time limit. A start that the slot refuses stops the
    // axis; its error is not thrown, because the caller throws the error of its own send. The caller holds
    // initiator_mutex_ and no mutex_.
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

    // #3921: the stop of a jog took the state `saved` out of it and puts it back once the caller has released its
    // locks (restore_tracking_after_jog()). Until then a new MoveAxis saves this state, not the cached Tracking. Under
    // mutex_, in the section that ends the jog.
    void begin_tracking_restore_locked(const std::optional<bool>& saved) {
        if (!saved.has_value()) return;
        ++tracking_restores_pending_;
        tracking_to_restore_ = *saved;
    }

    // Tracking can be dropped by stop/abort commands after manual motion: puts back the state the jog saved, after
    // begin_tracking_restore_locked() and with no driver lock held.
    // `client_writes` is the client write count when the stop took that state (write_tracking()).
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
            ALPACA_LOG_WARN("ZWO", "Unable to restore tracking state after MoveAxis stop: " + std::string(ex.what()));
        }
    }

    // The jog of `axis` ends once a stop went out. #4396: after a time limit whose stop was not verified, the mount can
    // ignore this one too. It is owed until a check or the polls verify it, or the mount takes a new GOTO, Park or
    // FindHome (#4029). Under mutex_.
    void end_jog_locked(int axis) {
        manual_axis_slewing_[axis] = false;
        if (std::exchange(limit_stop_unverified_[axis], false) && !relink_stop_.stop_unanswered()) {
            relink_stop_.owe(clock_.now());
        }
    }

    // Ends the caps of `axes`, whose jogs were stopped, and waits for a cap stop already past its gate: the next
    // command follows it on the wire. `lock` (mutex_) is released while it waits.
    void end_caps(std::unique_lock<std::mutex>& lock, std::uint8_t axes) {
        for (int axis = 0; axis < 2; ++axis) {
            if (has_axis(axes, axis)) move_axis_cap_.cancel(axis);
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
            other_busy = manual_axis_slewing_[1 - axis] || jog_pending_[1 - axis] != 0;
            limit_stop_unverified_[axis] = true;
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
        if (goto_send_hook_) goto_send_hook_(axis == 0 ? ":Qe" : ":Qn");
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
                if (manual_axis_slewing_[1 - axis] || jog_pending_[1 - axis] != 0) {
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
            // The axis's coordinate: axis 0 reports it as hours (the field axis_miss_arcsec scales back by 15).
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
        last_slew_error_ = text;
        if (outcome == util::MoveAxisCap::Outcome::StopFailed) {
            write_frame_locked();
            ALPACA_LOG_WARN("ZWO", last_slew_error_);
            return;
        }
        move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jog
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
            if (goto_counts_locked()) return true;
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
            throw AlpacaException("TargetDeclination has not been set", AlpacaError::ValueNotSet);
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
            throw AlpacaException("TargetRightAscension has not been set", AlpacaError::ValueNotSet);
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
        PendingCommand pending(*this, slew_commands_pending_);
        claim_slew(pending, /*home=*/true);
        clear_jog_for_initiator();
        if (initiator_hook_) initiator_hook_("FindHome");
        bump_motion_epoch();  // open-astro#1925: before ":hC"
        // decision 0022 rule 2: Slewing is true before ":hC" goes out; a failed send gives the window back.
        const SlewHoldArm hold = arm_slew_hold(std::chrono::seconds(5));
        try {
            if (goto_send_hook_) goto_send_hook_(":hC");
            protocol_.go_home();
        } catch (...) {
            restore_slew_hold(hold);
            throw;
        }
        if (initiator_hook_) initiator_hook_("FindHome sent");
        std::lock_guard<std::mutex> lock(mutex_);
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
        home_command_active_ = true;  // #2408: until the poll sees it end, for refuse_while_moving()
        slew_motion_seen_ = false;
        home_command_started_ = clock_.now();  // #2823: the home-search bound runs from here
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
        PendingCommand pending(*this, slew_commands_pending_);
        claim_slew(pending);
        clear_jog_for_initiator();
        if (initiator_hook_) initiator_hook_("Park");
        if (get_at_park()) {
            std::lock_guard<std::mutex> lock(mutex_);
            end_owed_stop_locked();
            // #3907: this Park is done, so Slewing does not raise the failure of an older motion after it. Only the
            // stored failure ends: not clear_last_slew_error_locked(), which also moves the Sync epoch and ends a
            // FindHome's record, and a Park that sends nothing did neither in 7.0.0 (bump_motion_epoch() below).
            last_slew_error_.clear();
            park_failed_ = false;
            home_stopped_ = true;  // nor the failure of a FindHome that still waits for its Home flag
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
        try {
            if (goto_send_hook_) goto_send_hook_(":hP");
            protocol.park();
        } catch (...) {
            restore_slew_hold(hold);
            throw;
        }
        if (initiator_hook_) initiator_hook_("Park sent");

        std::lock_guard<std::mutex> lock(mutex_);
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
        const std::uint64_t fenced_goto = fence_goto();
        bool owed = false;
        {
            // #4029: owed with nothing sent, so no poll ends it. A mount at rest is owed no stop; the frame shows the
            // motion this driver started too (write_frame_locked()).
            std::lock_guard<std::mutex> lock(mutex_);
            const auto frame = snapshot_.read();
            owed =
                own_command_moving_locked() || (frame && frame->value.status && !frame->value.status->stop_or_tracking);
            if (owed) relink_stop_.owe();
        }
        if (initiator_hook_) initiator_hook_("AbortSlew");
        try {
            protocol_.abort_motion();
        } catch (...) {
            // #3921: the GOTO keeps its time limit, and the stop check sends the ":Q" again. Not during a jog, a Park
            // or a FindHome, which keep their own limit: a later ":Q" would stop a Park that then reads as parked, and
            // a jog whose flag stays.
            std::lock_guard<std::mutex> lock(mutex_);
            keep_unstopped_goto_locked(fenced_goto);
            if (owed && !jog_park_or_home_locked()) request_unsent_stop_locked();
            throw;
        }
        std::unique_lock<std::mutex> lock(mutex_);
        end_caps(lock, util::MotionOwner::kBothAxes);  // #3905: a ":Q" that threw leaves the jogs and their caps
        end_jog_locked(0);
        end_jog_locked(1);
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
        if (!get_tracking()) {
            throw AlpacaException(
                "PulseGuide requires Tracking to be enabled",
                AlpacaError::InvalidOperation);
        }
        const bool ra_axis = (direction == 2 || direction == 3);
        const bool dec_axis = (direction == 0 || direction == 1);

        // 0..kDefaultMaxPulseGuideMs: the gate refuses a longer pulse (#2292); it is no longer clamped.
        const int effective_duration = duration;
        double guide_rate_deg_per_sec = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            guide_rate_deg_per_sec = ra_axis ? guide_rate_.ra : guide_rate_.dec;
        }
        guide_rate_deg_per_sec = std::abs(guide_rate_deg_per_sec);
        if (guide_rate_deg_per_sec <= 0.0) {
            ALPACA_LOG_WARN("ZWO", "PulseGuide requested with zero guide rate; no motion will be applied");
            return;
        }

        if (effective_duration <= 0) {
            return;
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

        if (initiator_hook_) initiator_hook_("PulseGuideQueue");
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
            if (manual_axis_slewing_[axis] || jog_pending_[axis] != 0) {
                throw AlpacaException("PulseGuide is not allowed on an axis MoveAxis is moving",
                                      AlpacaError::InvalidOperation);
            }
            ++slew_error_epoch_;
            auto& pulse = pulse_[axis];
            const auto start_time = std::max(pulse.queue_end, now);
            pulse.queue_end = start_time + std::chrono::milliseconds(effective_duration);
            ra_offset_hours_ += expected_hours;
            dec_offset_deg_ += expected_dec;
            dec_offset_deg_ = std::clamp(dec_offset_deg_, -180.0, 180.0);
            pulse_before = pulse.hold;
            pulse.hold.arm(now, (pulse.queue_end - now) + kPulseGuideHold);
            pulse_armed_until = pulse.hold.until();
            pulse.queue.push_back(task);
            snapshot_.write([](PolledFrame&) {});
            // A drain that is running on this axis takes the task under its own claim; only the caller that finds
            // none starts one, and claims the axis for it (#2263).
            start_drain = !pulse.drain_active;
            if (start_drain) {
                // A new drain has taken no task yet: a redundant connect before it pops one keeps no stale end (#2095).
                pulse.task_end = now;
                claim = motion_owner_.claim(util::MotionCommand::PulseGuide, axis);
            }
            pulse.drain_active = true;
        }
        if (!start_drain) return;
        if (initiator_hook_) initiator_hook_("PulseGuide");
        try {
            pulse_slot_[axis].start(
                [this, axis, claim](util::OperationContext& ctx) { drain_pulses(ctx, axis, claim); });
        } catch (...) {
            // No drain runs, so nobody would send what is queued (decision 0006 "Thread refusal").
            {
                std::lock_guard<std::mutex> lock(pulse_mutex_);
                std::lock_guard<std::mutex> state_lock(mutex_);
                auto& pulse = pulse_[axis];
                // #3907: this pulse never went out, so RA and Dec give back what its queue section added. A connect
                // since then has dropped it from the queue, and its part of the offset with it.
                drop_unsent_pulses_locked(pulse);
                pulse.queue_end = std::chrono::steady_clock::time_point{};
                pulse.drain_active = false;
                // decision 0022 rule 2: no ":Mg" goes out, so the pulse window is given back as this call found it.
                // This call found no drain, so no pulse still owns the window; the value it replaced is restored, not
                // cleared, because its end is the link-staleness base after a guide pause (update_link_state()).
                // Not when a redundant Connected=true or a disconnect has replaced the window since
                // (pulse_start_mutex_ keeps out every other writer).
                if (pulse.hold.until() == pulse_armed_until) pulse.hold = pulse_before;
            }
            if (!connected_.load()) throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
            throw;
        }
    }

    void set_park() override {
        check_connected();
        stop_axes(util::MotionOwner::kBothAxes);
        if (!protocol_.set_custom_park_here()) {
            throw AlpacaException("Mount rejected set park request", AlpacaError::InvalidOperation);
        }
    }

    void slew_to_coordinates(double ra, double dec) override {
        // start_slew() handles ensure_not_parked and claim_slew(); avoid redundant mount queries here. The Tracking
        // gate runs first, though: the target setters below write to the mount.
        util::check_equatorial_slew(kCommandLimits, ra, dec, "SlewToCoordinates",
                                    GateChecks{*this, "SlewToCoordinates"});
        set_target_right_ascension(ra);
        set_target_declination(dec);
        // #3921: the caller's own pair, as SlewToCoordinatesAsync does: a client that writes the target meanwhile must
        // not send this slew elsewhere.
        start_slew(ra, dec);
        wait_for_slew();
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        // start_slew() handles claim_slew() and the target
        // checks. The parked and Tracking gate runs here too, before the target
        // is replaced: both read cached state, and Tracking reads the mount (":GAT")
        // only when its 2 s cache has aged out.
        util::check_equatorial_slew(kCommandLimits, ra, dec, "SlewToCoordinatesAsync",
                                    GateChecks{*this, "SlewToCoordinatesAsync"});
        {
            std::lock_guard<std::mutex> lock(mutex_);
            target_ra_hours_ = ra;
            target_dec_degrees_ = dec;
            target_ra_set_ = true;
            target_dec_set_ = true;
        }
        start_slew(ra, dec);  // the caller's own pair; a concurrent target setter must not replace it (#3921)
    }

    void slew_to_target() override {
        // slew_to_target_async() handles ensure_not_parked and claim_slew().
        slew_to_target_async();
        wait_for_slew();
    }

private:
    // The end of a synchronous slew that start_slew() started, with the client's settle time.
    void wait_for_slew() {
        // #2408 (#2396 AB-8): the poll loop stops a GOTO still running kDefaultSlewTimeout after ":MS" was accepted,
        // and Slewing then raises that, so this wait outlasts the bound by a few polls and reports the stop.
        const auto deadline = clock_.now() + kDefaultSlewTimeout + std::chrono::seconds(5);
        while (clock_.now() < deadline) {
            if (!get_slewing()) {
                int settle = 0;
                {
                    // The member, not the ASCOM getter: the wait reads the client's value, it is not a client read.
                    std::lock_guard<std::mutex> lock(mutex_);
                    settle = slew_settle_time_s_;
                }
                if (settle > 0) {
                    clock_.sleep_for(std::chrono::seconds(settle));
                }
                return;
            }
            clock_.sleep_for(std::chrono::milliseconds(200));
        }

        throw AlpacaException("Slew operation timed out", AlpacaError::DriverException);
    }

public:
    void slew_to_target_async() override {
        check_connected();
        ensure_not_parked("SlewToTargetAsync");
        double target_ra = 0.0;
        double target_dec = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException("Target coordinates not set", AlpacaError::ValueNotSet);
            }
            target_ra = target_ra_hours_;
            target_dec = target_dec_degrees_;
        }
        start_slew(target_ra, target_dec);
    }

private:
    // Starts the GOTO to the given pair, for every slew. SlewToTarget reads the shared target into it once; the others
    // pass the pair they were called with.
    void start_slew(double target_ra, double target_dec) {
        if (initiator_hook_) initiator_hook_("Slew start");  // test seam, no lock held
        check_connected();
        // Pause the poll thread early so its protocol reads don't hold the
        // protocol mutex while we set up the GOTO.  ensure_not_parked and
        // claim_slew() use only cached state / atomics, so pausing
        // the poll thread first is safe and avoids contention on Wi-Fi links.
        poll_pause_.store(true);
        // Sibling of the move_axis M9 fix: every gate below can throw -- never
        // leave poll_pause_ stuck true.
        // Until this call returns: past the initiator_mutex_ wait and the arm.
        PendingCommand pending(*this, slew_commands_pending_);
        try {
            ensure_not_parked("SlewToTargetAsync");
            util::validate_ra_dec(target_ra, target_dec, "SlewToTargetAsync");
            // ITelescopeV4: an equatorial slew with Tracking false is
            // InvalidOperation (open-astro#1274; see require_tracking_for_slew),
            // checked before claim_slew() cancels a pulse in
            // flight, so a refused slew leaves that motion alone.
            require_tracking_for_slew("SlewToTargetAsync");
            claim_slew(pending);
            if (initiator_hook_) initiator_hook_("SlewToTargetAsync");
        } catch (...) {
            poll_pause_.store(false);
            throw;
        }

        // decision 0006 "Claim": initiator_mutex_ makes the claim and the start one step per initiator, so the body
        // started last is always the one that holds goto_claim_. Only slew initiators take it; no body, fence, getter,
        // connect or disconnect does, so holding it across start() cannot block a stale body.
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        // #3904: a jog is stopped before the first GOTO exchange, because the GOTO may be refused or never sent.
        try {
            clear_jog_for_initiator();
        } catch (...) {
            poll_pause_.store(false);
            throw;
        }
        std::uint64_t claim = 0;
        bool setup_was_pending = false;
        bool goto_was_active = false;
        bool goto_was_watch_only = false;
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
            goto_claim_ = claim;
            goto_send_cv_.notify_all();
            setup_was_pending = goto_setup_pending_;
            goto_was_active = goto_active_;
            goto_was_watch_only = goto_watch_only_;
            hold_before = slew_hold_;
            slew_hold_.arm(clock_.now(), std::chrono::seconds(5));
            goto_active_ = true;
            goto_watch_only_ = false;
            goto_setup_pending_ = true;
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that retries a rejected goto must not be told the OLD goto
            // failed.
            clear_last_slew_error_locked();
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
                goto_setup_pending_ = false;
                goto_active_ = setup_was_pending ? false : goto_was_active;
                goto_watch_only_ = goto_was_watch_only;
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
    }

    // The GOTO body: site/time sync, then ":Sr"/":Sd"/":MS" with the e3/e5/e7 retries. Every wire call goes through
    // the send gate (send_goto_locked()). decision 0006 "Claim": the body writes driver state only while it holds the
    // claim it was started for, and releases the poll pause in the same mutex_ section as its flag block; a body that
    // lost the claim writes nothing, because the fence that took it already cleaned up.
    void run_goto(util::OperationContext& ctx, std::uint64_t claim, double target_ra, double target_dec) {
        // open-astro#720: a GOTO that stops before ":MS" (or after the mount rejected it) started no slew, so it must
        // not leave its 5 s Slewing force window behind.
        auto abandon = [&]() {
            std::lock_guard<std::mutex> lock(mutex_);
            if (goto_claim_ != claim) return;
            slew_hold_.clear();
            goto_active_ = false;
            goto_setup_pending_ = false;
            poll_pause_.store(false);
        };
        // open-astro#575: a stopped body (a fence, a newer GOTO, a lost link, Connected=false) is not a failure.
        auto fail = [&](const std::string& what) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (goto_claim_ == claim && ctx.stop_reason() == util::StopReason::None && connected_.load()) {
                    last_slew_error_ = "SlewToTargetAsync failed: " + what;
                    // decision 0022 rule 2: a failed dispatch (a rejected or thrown ":MS", a failed setup) started
                    // no slew, so its window ends here, as abandon()'s does; Slewing raises the kept error.
                    slew_hold_.clear();
                    goto_setup_pending_ = false;
                    poll_pause_.store(false);
                    return;
                }
            }
            abandon();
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
                        !send(":MS", [&] { accepted = protocol.goto_target(); })) {
                        abandon();
                        return;
                    }
                    if (!accepted) {
                        throw AlpacaException("Mount rejected GOTO request", AlpacaError::InvalidOperation);
                    }
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (goto_claim_ == claim) {
                        end_owed_stop_locked();
                        goto_setup_pending_ = false;
                        slew_hold_.arm(clock_.now(), std::chrono::seconds(5));
                        slew_motion_seen_ = false;
                        // #2408: the slew bound and the landing check run from here, on this target.
                        goto_bound_claim_ = claim;
                        goto_accepted_at_ = clock_.now();
                        goto_bound_ra_ = target_ra;
                        goto_bound_dec_ = target_dec;
                        // A stopped sample taken before MS acceptance cannot finish this GOTO.
                        snapshot_.write([](PolledFrame&) {});
                        poll_pause_.store(false);
                    }
                    return;
                } catch (const AlpacaException& ex) {
                    // #2408 (#2396 AB-2): ":MS" with no reply or "N/A" is not acceptance, and the mount may have
                    // started: stop it and fail.
                    if (is_ms_unconfirmed_error(ex)) {
                        ALPACA_LOG_WARN("ZWO", std::string(ex.what()) + "; stopping the mount");
                        const auto stop = [&] {
                            owe_stop();
                            try {
                                protocol.abort_motion();
                            } catch (...) {
                                // #3921: the mount may run this GOTO, so it gets the time limit of an accepted one,
                                // and the stop check sends the ":Q" again (started below, after fail()).
                                std::lock_guard<std::mutex> lock(mutex_);
                                if (goto_claim_ == claim) {
                                    goto_bound_claim_ = claim;
                                    goto_accepted_at_ = clock_.now();
                                    request_unsent_stop_locked();
                                }
                                throw;
                            }
                            std::lock_guard<std::mutex> lock(mutex_);
                            relink_stop_.owe(clock_.now());  // #4029: until the polls see the mount at rest
                        };
                        if (!send(":Q", stop)) {
                            abandon();
                            return;
                        }
                        fail(ex.what());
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
                    fail(ex.what());
                    return;
                }
            }
        } catch (const std::exception& ex) {
            ALPACA_LOG_WARN("ZWO", "GOTO failed: " + std::string(ex.what()));
            fail(ex.what());
            start_pending_stop_verify();
        }
    }

public:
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
                throw AlpacaException("Target coordinates not set", AlpacaError::ValueNotSet);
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
        // This clears setup ownership/errors, not an accepted physical slew; moving-response recovery below stops it.
        const std::uint64_t fenced_goto = fence_goto();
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
        // goto_setup_pending_ on acceptance under it, so the check and MS acceptance cannot interleave.
        auto require_ownership = [&]() {
            std::lock_guard<std::mutex> lock(mutex_);
            if (slew_error_epoch_ != sync_epoch && !goto_setup_pending_) {
                throw AlpacaException("Sync superseded by a newer command", AlpacaError::InvalidOperation);
            }
        };

        // Caller holds target_write_mutex_ and has checked the ownership. #3921: when the ":Q" cannot be sent, the GOTO
        // that the fence above ended may run on, so it keeps its time limit, unless a newer command came: that one has
        // fenced too, although the epoch moves only just before it is sent. Else the limit comes due during its motion.
        auto stop_mount = [&]() {
            try {
                protocol.abort_motion();
            } catch (...) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (last_fenced_goto_ == fenced_goto) keep_unstopped_goto_locked(fenced_goto);
                throw;
            }
        };

        auto attempt_sync = [&]() {
            std::lock_guard<std::mutex> target_lock(target_write_mutex_);
            require_ownership();
            try {
                protocol.sync_target_equatorial(target_ra, target_dec);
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
                return true;
            }
        };

        // :SMMC can fail with e4 (equipment moving) if the mount is still settling
        // from a prior slew.  Wait for motion to stop and retry.
        if (!attempt_sync()) {
            {
                std::lock_guard<std::mutex> target_lock(target_write_mutex_);
                require_ownership();
                stop_mount();
                std::lock_guard<std::mutex> lock(mutex_);
                home_stopped_ = true;
            }
            for (int retry = 0; retry < 5; ++retry) {
                clock_.sleep_for(std::chrono::milliseconds(200));
                end_jogs_sync_stopped(sync_epoch);
                try {
                    if (!get_slewing()) {
                        break;
                    }
                } catch (const std::exception&) {
                }
            }
            if (!attempt_sync()) {
                // Last resort: abort again and try the set-target + :CM path.
                {
                    std::lock_guard<std::mutex> target_lock(target_write_mutex_);
                    require_ownership();
                    stop_mount();
                }
                clock_.sleep_for(std::chrono::milliseconds(300));
                end_jogs_sync_stopped(sync_epoch);
                std::lock_guard<std::mutex> target_lock(target_write_mutex_);
                require_ownership();
                protocol.set_target_ra(target_ra);
                protocol.set_target_dec(target_dec);
                protocol.sync_target();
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
            dec_offset_deg_ = std::clamp(dec_offset_deg_ + dec_delta, -90.0, 90.0);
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
        // A MoveAxis that came first has moved the epoch once it releases the lock; one that comes after it finds the
        // state to put back (begin_tracking_restore_locked()).
        std::unique_lock<std::mutex> initiator_lock(initiator_mutex_);
        std::optional<bool> restore_tracking;
        std::uint64_t client_tracking_writes = 0;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (slew_error_epoch_ != sync_epoch) return;
            // A cap stop already past its gate is waited for first, with the caps left alone: a PulseGuide that comes
            // during the wait owns the axes, and the jog it leaves keeps its cap. The caps end with the flags, in one
            // section, so a cap body that reaches its gate later finds no jog and sends nothing.
            if (cap_stops_in_flight_ != 0 && initiator_hook_) initiator_hook_("Sync waits");  // test seam, under mutex_
            pulse_send_cv_.wait(lock, [this] { return cap_stops_in_flight_ == 0; });
            if (slew_error_epoch_ != sync_epoch) return;  // a PulseGuide came during the wait
            move_axis_cap_.cancel(0);
            move_axis_cap_.cancel(1);
            for (const int axis : {0, 1}) {  // #2856: no route notes this stop, so the driver ends the book's MoveAxis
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
        if (initiator_hook_) initiator_hook_("Sync stopped");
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
        fence_goto();
        stop_axes(util::MotionOwner::kBothAxes);
        if (initiator_hook_) initiator_hook_("Unpark");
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
            if (initiator_hook_) initiator_hook_("Unpark sent");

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
            // goto failed.
            clear_last_slew_error_locked();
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
        // Early stationary/completed replies can precede motion; keep completion behind the startup guard until the
        // mount has shown motion (decision 0022 rule 3, #3329).
        if (park_command_active_ && !park_motion_seen_ && slew_hold_.active(now) && park_status != ParkStatus::Error) {
            return ParkEvaluation::InProgress;
        }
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

    // ITelescopeV4: an equatorial slew with Tracking false is InvalidOperation
    // (open-astro#1274). Read as the Tracking getter reads it, except during
    // this driver's own GOTO: ":GU" may drop the tracking flag while a GOTO
    // runs, and a retarget of it must not be refused for that.
    void require_tracking_for_slew(const char* who) const {
        check_connected();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (own_goto_in_flight_locked()) {
                return;
            }
        }
        if (!get_tracking()) {
            throw AlpacaException(std::string(who) + " requires Tracking to be true", AlpacaError::InvalidOperation);
        }
    }

    // #3921: the GOTO as the client sees it: Slewing, the published frame and every refusal use this one. After
    // Tracking=false only the driver still watches it: its time limit and its relink stop read goto_active_ alone.
    bool goto_counts_locked() const { return goto_active_ && !goto_watch_only_; }

    // Set by slew_to_target_async(); the force window covers the GOTO's start,
    // then the polled ":GU" (no 'N': the mount is slewing) its flight. A
    // rejected GOTO (last_slew_error_) is not in flight.
    bool own_goto_in_flight_locked() const { return goto_counts_locked() && last_slew_error_.empty(); }

    // The command gate's state checks in ZWO's words (#2258), called without mutex_. A slew runs them before it
    // writes the target to the mount, which a refused slew must not.
    struct GateChecks {
        const ZWOTelescopeDriver& driver;
        const char* who = nullptr;

        void check_connected() const { driver.check_connected(/*skip_fault=*/true); }
        void check_not_parked(bool /*stop*/) const { driver.ensure_not_parked(who); }
        void check_no_fault() const { driver.check_connected(); }
        void check_tracking() const { driver.require_tracking_for_slew(who); }
    };

    // #2263, util::MotionOwner: a command owns only the axes it moves. A slew, park or home claims both axes; a moving
    // MoveAxis claims its own; a stop cancels its axes. Each ends the queued and running guide pulses on those axes
    // (end_pulses()) and returns slew_error_epoch_ as read in that section (sync_to_pair(), #2093).
    //
    // A slew, park or home counts as running from its claim (`pending`, in the claim's section) until its call ends,
    // on the throw path too: between the claim and its own state (goto_active_, park_command_active_, the slew window)
    // it does wire I/O or waits for initiator_mutex_, and a PulseGuide there must be refused (#2263). A jog in that gap
    // takes an axis from the slew claim, so the refusal reads this count itself (#2459). A jog counts the same way
    // (jog_pending_[axis]) from its claim until its call returns, over its ":Rv" and jog command, before its flag is
    // set (#2459).
    class PendingCommand {
    public:
        PendingCommand(ZWOTelescopeDriver& driver, int& count) : driver_(driver), count_(count) {}
        PendingCommand(const PendingCommand&) = delete;
        PendingCommand& operator=(const PendingCommand&) = delete;
        ~PendingCommand() {
            if (!counted_) return;
            std::lock_guard<std::mutex> lock(driver_.mutex_);
            --count_;
        }

    private:
        friend class ZWOTelescopeDriver;
        void count_locked() {
            ++count_;
            counted_ = true;
        }
        ZWOTelescopeDriver& driver_;
        int& count_;
        bool counted_ = false;
    };

    uint64_t claim_slew(PendingCommand& pending, bool home = false) {
        return end_pulses(util::MotionOwner::kBothAxes, [&] {
            slew_claim_ = motion_owner_.claim(util::MotionCommand::Slew);
            home_claimed_ = home;
            pending.count_locked();
            // #2651 (decision 0006 rules 3 and 6): the caps of the jogs this command replaces send no stop from here
            // on; a cap stop already past its gate is waited for in end_pulses(). clear_jog_for_initiator() stops
            // those jogs next, and starts their caps again when that stop fails (#3904).
            move_axis_cap_.cancel_all();
            // #2966: the claim owns the mount, so an older stop check sends nothing from here on; a resend already past
            // its gate counts in cap_stops_in_flight_, which end_pulses() waits for before the claim's command.
            end_stop_verify_locked();
        });
    }

    uint64_t claim_move_axis(int axis, PendingCommand& pending) {
        return end_pulses(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis), [&] {
            static_cast<void>(motion_owner_.claim(util::MotionCommand::MoveAxis, axis));
            pending.count_locked();
            // #2651 (decision 0006 rules 3 and 6): the cap of the jog this one renews sends no stop from here on; a cap
            // stop already past its gate is waited for in end_pulses().
            move_axis_cap_.cancel(axis);
            end_stop_verify_locked();  // #2966, as in claim_slew()
        });
    }

    // #2263, #2459, ITelescopeV4: a PulseGuide is refused while a slew, park or home runs: while its claim is the
    // newest, from that claim until its call returns (PendingCommand) and while this driver's GOTO is in flight, so
    // also after a jog in the claim gap took an axis from the slew claim. Under mutex_; it only ends a finished claim.
    void refuse_pulse_during_slew_locked(util::HoldWindow::mono now) {
        if (!slew_motion_running_locked(now)) {
            motion_owner_.finished(slew_claim_);
            home_claimed_ = false;  // the home is over too (#2459); only slew_motion_running_locked() reads it
        }
        if (motion_owner_.slew_running() || slew_commands_pending_ != 0 || own_goto_in_flight_locked()) {
            throw AlpacaException("PulseGuide is not allowed while a slew, park or home is running",
                                  AlpacaError::InvalidOperation);
        }
    }

    // Sync, SetPark and Unpark only end pulses: a jog and its cap run on (#3905). AbortSlew keeps both until its ":Q"
    // returned (end_caps()). MoveAxis(axis, 0) does not use this: it cancels the cap of its axis with the cancel.
    uint64_t stop_axes(std::uint8_t axes) {
        return end_pulses(axes, [&] { motion_owner_.cancel(axes); });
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
        if (!home_claimed_) return false;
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

    // The same, or a GOTO, also one that only the driver still watches: what a lost link owes a stop. Under mutex_.
    bool own_command_moving_locked() const { return goto_active_ || jog_park_or_home_locked(); }

    // #2408 (#2396 AB-10): the site and the clock feed the mount's limit and pier maths, so they are not changed under
    // a GOTO, a MoveAxis or a Park/FindHome this driver started.
    void refuse_while_moving(const char* property) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (goto_counts_locked() || jog_park_or_home_locked()) {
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
        // A stop still being checked counts: the mount may not have obeyed it (#3348).
        relink_stop_.note_link_lost(own_command_moving_locked() || stop_verify_pending_ || stop_verify_slot_.running());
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
            if (frame.status && (goto_counts_locked() || park_command_active_ || manual_axis_slewing_[0] ||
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
            // decision 0022 rules 2 and 3 (#3329): the window covers only the polls before the mount shows motion. A
            // stopped status after motion lands the GOTO or FindHome and clears the window.
            if (!goto_setup_pending_ && (goto_counts_locked() || home_command_active_)) {
                if (!status->stop_or_tracking) {
                    slew_motion_seen_ = true;
                } else if (slew_motion_seen_) {
                    slew_hold_.clear();
                }
            }
            // Setup/retries are not arrival; after MS acceptance, completion still needs the final pair.
            const bool at_rest =
                !goto_setup_pending_ && status->stop_or_tracking && !slew_hold_.active(*frame.mandatory_at);
            const bool home_waits = home_waits_for_flag_locked(at_rest, *status, *frame.mandatory_at);
            // Frame, GOTO completion and Park evaluation must all use this mandatory sample's guard deadline.
            if (slew_hold_.active(*frame.mandatory_at) || home_waits) frame.status->stop_or_tracking = false;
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
            if (at_rest && !home_waits) {
                if (goto_active_) note_goto_landed_locked(*eq);
                goto_active_ = false;
                if (home_flag_wait_.until() != util::HoldWindow::mono::min()) {  // no Home flag in time (#3907)
                    last_slew_error_ = "FindHome failed: the mount stopped and does not report that it is at home";
                    ALPACA_LOG_INFO("ZWO", last_slew_error_);
                    home_flag_wait_.clear();
                }
                home_command_active_ = false;  // the same stopped sample past the force window ends a FindHome
                slew_motion_seen_ = false;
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
        if (park_was_active && evaluation == ParkEvaluation::Parked) slew_hold_.clear();  // decision 0022 rule 2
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
        if (!only_if_unset && time_sampled_hook_) time_sampled_hook_();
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
    // MoveAxis went out (stop_jogs_before_close(), #4411).
    void release_lost_link() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (loss_reason_.empty()) return;
        }
        protocol_.try_disconnect();
    }

    void stop_poll_thread() {
        poll_stop_.store(true);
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
        // `hold` (release_failed_pulse_window()). Reset with the window by end_pulses(), connect (unless a kept drain
        // still runs) and the disconnect teardown; min() while no step has been sent since.
        std::chrono::steady_clock::time_point sent_end = std::chrono::steady_clock::time_point::min();
        // mutex_, open-astro#2072, the pulse send gate: ":Mg" steps past their check and not yet sent, and the wait
        // end_pulses() makes for them. Separate from the GOTO count, so a GOTO send and fence_goto() never wait for a
        // pulse.
        unsigned sends_in_flight = 0;
    };

    // Drops the queued pulses that no drain has taken, with the motion that each one added to the RA or Dec offset when
    // it was queued: the mount never gets it (#3907). The pulse a drain has taken is not in the queue. Caller holds
    // pulse_mutex_ and mutex_.
    void drop_unsent_pulses_locked(PulseAxis& pulse) {
        for (const PulseTask& task : pulse.queue) {
            ra_offset_hours_ -= task.expected_ra_hours;
            dec_offset_deg_ = std::clamp(dec_offset_deg_ - task.expected_dec_degrees, -180.0, 180.0);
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
            bool sent = true;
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
                    if (goto_send_hook_) goto_send_hook_(":Mg");  // a hook that throws stands for a failed send
                    protocol.pulse_guide(task.direction, step);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("ZWO", "PulseGuide command failed: " + std::string(e.what()));
                    sent = false;
                }
            }
            if (!sent) {
                release_failed_pulse_window(ctx, axis, claim, task, remaining_ms);
                break;
            }
            {
                // The completion hold a failed ":Mg" after this one keeps (release_failed_pulse_window()).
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
                        dec_offset_deg_ = target_dec - eq.dec_degrees;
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
    // #3907: the axis's offset gives back the `unsent_ms` of the task that never went out, before the caller rebases
    // it on the mount's position, so RA and Dec do not include motion that the mount never got.
    void release_failed_pulse_window(util::OperationContext& ctx, int axis, const util::MotionClaim& claim,
                                     const PulseTask& task, int unsent_ms) {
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
        dec_offset_deg_ = std::clamp(dec_offset_deg_ - task.expected_dec_degrees * unsent, -180.0, 180.0);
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

    // #3907: a raw command that is not a read can stop or replace a FindHome, so where that one stops is no failure.
    // Call after the send, with mutex_ free.
    void note_raw_command(const std::string& checked) {
        if (util::allowed_raw_read(util::RawCommandProtocol::ZwoAm, checked)) return;
        std::lock_guard<std::mutex> lock(mutex_);
        home_stopped_ = true;
    }

    // #3907: whether the FindHome of the record still waits for the mount's Home flag on this status sample. The wait
    // starts when the mount is at rest with no flag and starts again when it moves on. It is over with home_flag_wait_
    // still armed when the flag did not come in time: the mount stopped short. A FindHome that the client stopped is
    // not judged (#4051). Under mutex_.
    bool home_waits_for_flag_locked(bool at_rest, const StatusInfo& status, util::HoldWindow::mono sampled_at) const {
        if (!home_command_active_ || home_stopped_ || !at_rest || status.at_home) {
            home_flag_wait_.clear();
            return false;
        }
        if (home_flag_wait_.until() == util::HoldWindow::mono::min()) home_flag_wait_.arm(sampled_at, kHomeFlagGrace);
        return home_flag_wait_.active(sampled_at);
    }

    // open-astro#575: every clear of the stored slew failure (new initiator,
    // AbortSlew, reconnect) starts a new epoch; see slew_error_epoch_.
    void clear_last_slew_error_locked() {
        last_slew_error_.clear();
        park_failed_ = false;
        end_stop_verify_locked();      // a newer command or a connect owns the motion: no stop is verified any more
        home_command_active_ = false;  // FindHome sets it again after its own clear
        home_stopped_ = false;
        home_flag_wait_.clear();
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
        if (goto_send_hook_) goto_send_hook_(label);
        fn();
        return true;
    }

    // decision 0022 rule 2 for MoveAxis (jog), FindHome and Park: the slew window is armed before the command goes
    // out, so a Slewing read during the write is true. The arm keeps the window it replaced: a failed command
    // restores it (restore_slew_hold()) rather than clearing it, because an earlier motion the fence did not stop (an
    // accepted GOTO, a Park, the other axis's jog) may still own it, and a send that threw started nothing new. The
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

    // Unless a connect or a disconnect has replaced the window since the arm.
    void restore_slew_hold(const SlewHoldArm& arm) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (slew_hold_.until() == arm.armed_until) slew_hold_ = arm.before;
    }

    // open-astro#720 fence, for MoveAxis, FindHome, Park, AbortSlew, Sync and Unpark, and before the GOTO slot's
    // reap on disconnect, connect and destruction. One mutex_ section: take the claim from any GOTO body, clean up
    // what a body that never sent ":MS" leaves (its force window and its poll pause), cancel() the slot (never a
    // join, decision 0006 rule 3), then wait for the calls in flight. On return no body started before the call
    // owns the mount and none has a call on the wire, so the caller's own command is the next one. Call without
    // pulse_mutex_, target_write_mutex_, site_write_mutex_ or the protocol mutex held: a body holds the count while
    // it waits for those.
    // Great-circle distance in arcsec between two RA (hours) / Dec (degrees) points.
    static double separation_arcsec(double ra1_hours, double dec1_deg, double ra2_hours, double dec2_deg) {
        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
        const double d1 = dec1_deg * kDegToRad;
        const double d2 = dec2_deg * kDegToRad;
        const double dra = (ra1_hours - ra2_hours) * kHoursToDegrees * kDegToRad;
        const double c =
            std::clamp(std::sin(d1) * std::sin(d2) + std::cos(d1) * std::cos(d2) * std::cos(dra), -1.0, 1.0);
        return std::acos(c) / kDegToRad * 3600.0;
    }

    // #2408 (#2396 AB-7): the GOTO this driver started came to rest. Farther than util::kLandingFarMissArcsec from its
    // target it failed, and Slewing raises it until the next motion command or a reconnect. The mount is at rest, so
    // nothing is sent. A GOTO that only the driver still watches is not judged. Under mutex_.
    void note_goto_landed_locked(const EquatorialCoordinates& at) const {
        if (!goto_accepted_at_ || goto_bound_claim_ != goto_claim_) return;
        goto_accepted_at_.reset();
        if (goto_watch_only_) return;
        const double miss = separation_arcsec(at.ra_hours, at.dec_degrees, goto_bound_ra_, goto_bound_dec_);
        if (miss <= util::kLandingFarMissArcsec || !last_slew_error_.empty()) return;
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
        if (goto_active_ && !goto_setup_pending_ && goto_claim_ != 0 && goto_bound_claim_ == goto_claim_ &&
            goto_accepted_at_ && now - *goto_accepted_at_ >= kDefaultSlewTimeout) {
            return BoundAction::GotoOverdue;
        }
        // #2824: a Park still running at util::park_time_budget() after ":hP" is stopped the same way.
        if (park_command_active_ && now - park_command_started_ >= util::park_time_budget()) {
            return BoundAction::ParkOverdue;
        }
        // #2823: a FindHome still running at util::kMaxHomeSearchDuration after ":hC" is stopped the same way.
        if (home_command_active_ && now - home_command_started_ >= util::kMaxHomeSearchDuration) {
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
                    // #3921: the ":Q" first. While it cannot be sent, this GOTO keeps its claim and its bound.
                    owe_stop();
                    protocol_.abort_motion();
                    fence_goto();
                    std::lock_guard<std::mutex> lock(mutex_);
                    goto_accepted_at_.reset();  // this GOTO's bound is spent
                    request_stop_verify_locked();  // #2408, #2966: checked and sent again (run_stop_verify())
                    last_slew_error_ =
                        "The slew did not end within " +
                        std::to_string(std::chrono::duration_cast<std::chrono::minutes>(kDefaultSlewTimeout).count()) +
                        " min; the driver stopped it";
                    slew_hold_.clear();
                    write_frame_locked();
                    ALPACA_LOG_WARN("ZWO", last_slew_error_);
                    return;
                }
                case BoundAction::ParkOverdue: {
                    owe_stop();
                    protocol_.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    park_command_active_ = false;  // this Park's bound is spent
                    park_motion_seen_ = false;
                    park_failed_ = true;                // AtPark and Slewing raise it until the next command
                    request_stop_verify_locked();       // checked and sent again (run_stop_verify())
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
                    request_stop_verify_locked();       // checked and sent again (run_stop_verify())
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
            // The next poll decides again; a stop that never reaches the mount keeps the bound due. Logged once, not
            // per poll.
            if (std::exchange(bound_stop_failed_, true)) return;
            ALPACA_LOG_ERROR("ZWO", std::string("Could not stop the mount for a motion bound: ") + e.what());
        }
    }

    // ── The stop check (#2408, #2966) ─────────────────────────────────────────────────────────────────────────────
    // A ":Q" that went out (AbortSlew's, or the one a GOTO, Park or FindHome bound sent) is not a stopped mount, and
    // AbortSlew's or that of a GOTO with no clear answer can fail to go out (#3921), so the stop check follows it on
    // its own slot (stop_verify_slot_), through util::run_verified_stop(). Under mutex_ a stop only notes the request
    // with the motion epoch it belongs to; the caller starts the check with no driver lock held (StopVerifyStarter,
    // decision 0006 rule 4). The next motion claim (claim_slew(), claim_move_axis()) or any clear of the stored failure
    // (clear_last_slew_error_locked(): a new initiator, AbortSlew, a connect or a disconnect) ends it. A stop alone
    // (Sync, SetPark, MoveAxis(axis, 0)) does not: a ":Q" after it stops nothing new.

    void request_stop_verify_locked(bool owed = true) {
        stop_verify_pending_ = true;
        stop_unsent_ = false;
        if (owed) relink_stop_.owe(clock_.now());  // #4029: until it is verified
    }

    // #3921: the ":Q" could not be sent. The stop check sends it again; the caller has noted it in relink_stop_.
    void request_unsent_stop_locked() {
        stop_verify_pending_ = true;
        stop_unsent_ = true;
    }

    // #4029: before a ":Q" of the driver's own, which can fail: with nothing sent, no poll ends the record.
    void owe_stop() {
        std::lock_guard<std::mutex> lock(mutex_);
        relink_stop_.owe();
    }

    // #4029: the mount took a GOTO, Park or FindHome, or is parked already, and a stop from before that is not for it.
    // A link that was lost during the command owes one for the new motion too.
    void end_owed_stop_locked() {
        if (loss_reason_.empty()) relink_stop_.stop_sent();
    }

    // The epoch a body owns moves on, so a body started late owns nothing. cancel() never blocks, so mutex_ may be
    // held.
    void end_stop_verify_locked() {
        stop_verify_pending_ = false;
        ++stop_verify_epoch_;
        stop_verify_slot_.cancel();
    }

    // Starts the stop check a locked stop asked for. Call with no driver lock held. A start the slot refuses is logged:
    // the check is the safety net on top of a stop that went out, or of the error that the caller reports.
    void start_pending_stop_verify() noexcept {
        try {
            const std::lock_guard<std::mutex> start_lock(stop_verify_start_mutex_);
            std::uint64_t epoch = 0;
            bool went_out = true;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!stop_verify_pending_ || !connected_.load()) return;
                epoch = stop_verify_epoch_;
                went_out = !stop_unsent_;
                stop_verify_pending_ = false;
            }
            if (stop_verify_hook_) stop_verify_hook_("before_start");  // test seam, no lock held
            stop_verify_slot_.start(
                [this, epoch, went_out](util::OperationContext& ctx) { run_stop_verify(ctx, epoch, went_out); });
        } catch (const std::exception& ex) {
            ALPACA_LOG_WARN("ZWO", std::string("The stop check did not start: ") + ex.what());
        } catch (...) {
            ALPACA_LOG_WARN("ZWO", "The stop check did not start: unknown exception");
        }
    }

    // Starts the pending stop check when a scope that held the driver locks has ended.
    struct StopVerifyStarter {
        ZWOTelescopeDriver& driver;
        ~StopVerifyStarter() { driver.start_pending_stop_verify(); }
    };

    // The body of the stop check: its caller sent the ":Q" (`went_out`) or tried to, so the first send_stop is skipped,
    // and after a failed one no read verifies before a resend went out. Every util::kStopVerifyPollInterval it reads
    // ":GU" and RA/Dec; the stop is verified when ":GU" shows no motion and two position reads
    // util::kStillSampleSpacing apart agree. ":Q" goes out again when a round ends unverified, util::kStopResendRounds
    // stops in all; one that never verifies makes Slewing raise util::kStopNotVerifiedText. The hooks take mutex_ for
    // the ownership check only, never across the wire (decision 0016), and send nothing once the body is cancelled or
    // superseded, its `epoch` is over or the driver is disconnected (decision 0006 rule 6). A resend counts in
    // cap_stops_in_flight_, which every claim waits for in end_pulses(), so a command that took the mount first is
    // never followed by this ":Q". A body that owns nothing never cancels the slot: cancel() would reach a newer body.
    void run_stop_verify(util::OperationContext& ctx, std::uint64_t epoch, bool went_out) {
        const auto owns_locked = [&] {
            return connected_.load() && ctx.stop_reason() == util::StopReason::None && stop_verify_epoch_ == epoch;
        };
        bool first_call = true;
        bool seen_moving = false;
        const auto send_stop = [&] {
            if (util::caller_sent_first_stop(first_call, went_out)) return;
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
            ALPACA_LOG_WARN("ZWO", went_out ? "The mount still reports motion after a stop; sending :Q again"
                                            : "The last stop could not be sent; sending :Q again");
            protocol_.abort_motion();
            went_out = true;
            std::lock_guard<std::mutex> lock(mutex_);
            if (owns_locked() && seen_moving) relink_stop_.owe(clock_.now());  // #4029: a mount at rest is owed none
        };
        const auto read_status = [&]() -> std::optional<util::MotionStatusReading> {
            if (stop_verify_hook_) stop_verify_hook_("read_status");  // test seam, no lock held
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
                std::lock_guard<std::mutex> lock(mutex_);
                if (stop_verify_epoch_ == epoch) relink_stop_.stop_sent();
                ALPACA_LOG_DEBUG("ZWO", "The stop is verified");
            }
        } catch (const AlpacaException& ex) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!owns_locked()) return;
            last_slew_error_ = ex.what();
            write_frame_locked();
            ALPACA_LOG_ERROR("ZWO", last_slew_error_);
        }
    }

    // #2408: SlewAsync, Park and FindHome take over from a jog the client left running, as AbortSlew does, so the
    // MoveAxis dead-man and refuse_while_moving() no longer act on it. The jogging axes get their directional stops
    // first (no ":Q", which would also stop what the command starts next), so the command does not start under a jog.
    // #3904: a stop that throws refuses the command and leaves the jog its flags, so a Disconnect stops the axis, and
    // a new cap: the claim ended the old one, and the jog may still run. Under initiator_mutex_, without mutex_.
    void clear_jog_for_initiator() {
        std::array<bool, 2> jogging{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            jogging = manual_axis_slewing_;
        }
        try {
            if (jogging[0]) {
                protocol_.stop_move_east();
                protocol_.stop_move_west();
            }
            if (jogging[1]) {
                protocol_.stop_move_north();
                protocol_.stop_move_south();
            }
        } catch (...) {
            for (int axis = 0; axis < 2; ++axis) {
                if (jogging[axis]) restart_cap(axis);
            }
            throw;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        end_jog_locked(0);
        end_jog_locked(1);
        manual_axis_tracking_restore_[0] = std::nullopt;
        manual_axis_tracking_restore_[1] = std::nullopt;
    }

    void restart_cap(int axis) {
        util::MoveAxisCap::Ticket cap;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cap = move_axis_cap_.arm(axis, move_axis_time_limit());
        }
        move_axis_cap_.start(cap, move_axis_cap_body(axis));
    }

    // #3904: a MoveAxis has no end of its own, so a Disconnect (and the destructor, through it) stops it, with what
    // MoveAxis(axis, 0) sends: the directional stops, ":Q" unless an accepted GOTO, a Park or a FindHome runs, and
    // ":Te" when the jog found Tracking on (a MoveAxis still in its call has not saved that yet: it gets the stops
    // only). Called after cancel_pending_io(), so a MoveAxis still at its send is refused by the wrapper and one
    // already sent is counted in jog_pending_ here. A stop that failed, or one sent to a mount whose telemetry is
    // failing (`fault`; the commands are blind), is owed by the next Connect.
    void stop_jogs_before_close(std::string fault) {
        std::vector<std::string> stops;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // #4396: the mount can ignore the stops below as it did those of the time limit.
            if (limit_stop_unverified_[0] || limit_stop_unverified_[1]) relink_stop_.owe();
            const auto jogging = [this](int axis) { return manual_axis_slewing_[axis] || jog_pending_[axis] != 0; };
            if (jogging(0)) stops.insert(stops.end(), {":Qe", ":Qw"});
            if (jogging(1)) stops.insert(stops.end(), {":Qn", ":Qs"});
            if (stops.empty()) return;
            if (!own_goto_in_flight_locked() && !park_command_active_ && !home_command_active_) {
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
        ALPACA_LOG_WARN("ZWO", "Disconnect: stopping MoveAxis failed: " + fault);
        std::lock_guard<std::mutex> lock(mutex_);
        relink_stop_.note_link_lost(true);
    }

    // Returns the claim of the GOTO it ended, 0 when none ran, for keep_unstopped_goto_locked().
    std::uint64_t fence_goto() {
        std::unique_lock<std::mutex> lock(mutex_);
        const std::uint64_t ended = goto_active_ ? goto_claim_ : 0;
        last_fenced_goto_ = ended;
        if (goto_claim_ != 0 && goto_setup_pending_) {
            slew_hold_.clear();
            poll_pause_.store(false);
        }
        goto_active_ = false;
        goto_setup_pending_ = false;
        goto_claim_ = 0;
        goto_slot_.cancel();
        goto_send_cv_.notify_all();
        goto_send_cv_.wait(lock, [this] { return goto_sends_in_flight_ == 0; });
        return ended;
    }

    // #3921: a fence ended the GOTO `ended` for the client, and the ":Q" that was to stop it could not be sent. The
    // driver still watches it: its time limit and its relink stop hold until the polls see the mount at rest. A setup
    // that was fenced can have sent its ":MS", so its limit runs from here. A new claim: the fenced body, which can
    // still be on its way out, must not find its own. Under mutex_.
    void keep_unstopped_goto_locked(std::uint64_t ended) {
        if (ended == 0 || goto_claim_ != 0) return;
        relink_stop_.note_link_lost(!connected_.load() && !loss_reason_.empty());
        if (goto_bound_claim_ != ended || !goto_accepted_at_) goto_accepted_at_ = clock_.now();
        goto_claim_ = goto_bound_claim_ = goto_generation_.bump();
        goto_active_ = true;
        goto_watch_only_ = true;
    }

    // The same for a caller without mutex_.
    void keep_unstopped_goto(std::uint64_t ended) {
        std::lock_guard<std::mutex> lock(mutex_);
        keep_unstopped_goto_locked(ended);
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
        try {
            if (from_set_connected && clock_resync_hook_) clock_resync_hook_("released");  // test seam, no lock held
        } catch (...) {  // NOLINT(bugprone-empty-catch): a test seam must not escape a destructor
        }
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
            const std::function<void(std::string_view)>& hook;
            ~Done() {
                if (hook) hook("done");
            }
        } done{clock_resync_hook_};
        if (clock_resync_hook_) clock_resync_hook_("started");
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
        if (clock_resync_hook_) clock_resync_hook_("decided");  // test seam: no driver lock held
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
                    if (clock_resync_hook_) clock_resync_hook_("exchange");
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
            if (clock_resync_hook_) clock_resync_hook_("waiting");  // test seam: no driver lock held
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
        if (clock_resync_hook_) clock_resync_hook_("sent");  // test seam: no driver lock held
        std::lock_guard<std::mutex> lock(mutex_);
        // A client UTCDate write after ours is later on the wire, so it keeps the anchor.
        if (!connected_.load() || session != utc_session_ || generation != utc_write_generation_) return;
        utc_offset_.set(sent_utc, sent_at);
        timezone_offset_minutes_ = 0;
        timezone_valid_ = true;
        ALPACA_LOG_INFO("ZWO", why + "; the mount clock is re-synced from the host clock");
    }

public:
    void set_clock_resync_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        clock_resync_slot_.set_spawn_for_testing(std::move(spawn));
    }
    void set_time_sampled_hook_for_testing(std::function<void()> hook) { time_sampled_hook_ = std::move(hook); }

    void set_clock_resync_hook_for_testing(std::function<void(std::string_view)> hook) {
        clock_resync_hook_ = std::move(hook);
    }
    void set_stop_verify_hook_for_testing(std::function<void(std::string_view)> hook) {
        stop_verify_hook_ = std::move(hook);
    }
    void set_goto_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        goto_slot_.set_spawn_for_testing(std::move(spawn));
    }
    void set_teardown_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        teardown_slot_.set_spawn_for_testing(std::move(spawn));
    }
    void set_pulse_spawn_for_testing(const std::function<std::thread(std::function<void()>)>& spawn) {
        pulse_slot_[0].set_spawn_for_testing(spawn);
        pulse_slot_[1].set_spawn_for_testing(spawn);
    }
    void set_goto_send_hook_for_testing(std::function<void(std::string_view)> hook) {
        goto_send_hook_ = std::move(hook);
    }
    void set_move_axis_cap_spawn_for_testing(const std::function<std::thread(std::function<void()>)>& spawn) {
        move_axis_cap_.set_spawn_for_testing(spawn);
    }
    void set_initiator_hook_for_testing(std::function<void(std::string_view)> hook) {
        initiator_hook_ = std::move(hook);
    }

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

    int slew_settle_time_s_;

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
    // #4396: per axis, the time limit of the running jog has sent a stop that no check has verified. Under mutex_.
    std::array<bool, 2> limit_stop_unverified_{};
    std::array<std::optional<bool>, 2> manual_axis_tracking_restore_;
    // #3921, under mutex_: the jog ends that still put Tracking back (begin_tracking_restore_locked()) and the state
    // the newest of them, or a client Tracking write since, leaves behind.
    int tracking_restores_pending_ = 0;
    bool tracking_to_restore_ = false;
    // The Slewing force window (decision 0022, util::HoldWindow): armed for 2 s / 5 s by the initiators, read by
    // get_slewing() and the frame, and by park/GOTO completion only until the mount's status shows motion (#3329).
    // Under mutex_.
    mutable util::HoldWindow slew_hold_;
    // A GOTO this driver started may still be in flight (open-astro#1274):
    // see own_goto_in_flight_locked(). Under mutex_.
    mutable bool goto_active_ = false;
    // mutex_, #3921: the client turned Tracking off since that GOTO started. The GOTO no longer counts for the client
    // (goto_counts_locked()) and its landing is not judged, but the mount may run on, so the driver still watches it.
    // Stays set until the next GOTO, also after Tracking=true.
    bool goto_watch_only_ = false;
    bool goto_setup_pending_ = false;  // mutex_: retries remain setup until MS succeeds
    std::uint64_t last_fenced_goto_ = 0;  // mutex_, #3921: what the newest fence_goto() returned, for a Sync
    // #2408: what the poll loop's bounds read (enforce_motion_bounds(), the landing check), all under mutex_. The
    // accepted GOTO's claim, the time ":MS" was accepted (empty while no GOTO bound runs) and its target.
    mutable std::uint64_t goto_bound_claim_ = 0;
    mutable std::optional<std::chrono::steady_clock::time_point> goto_accepted_at_;
    double goto_bound_ra_ = 0.0;
    double goto_bound_dec_ = 0.0;
    // #2966: a pending stop check belongs to the current epoch. Ending the epoch clears the request under the
    // same mutex. A started worker keeps its captured epoch and checks it before each exchange.
    bool stop_verify_pending_ = false;
    bool stop_unsent_ = false;  // the ":Q" of the pending request could not be sent (#3921)
    std::uint64_t stop_verify_epoch_ = 0;
    bool bound_stop_failed_ = false;  // poll body only: the stop of a bound that is still due failed, and was logged
    // The next connect stops the mount first: the link dropped while a GOTO or a MoveAxis ran (#2396 AB-9), or a ":Q"
    // of this session is not verified (#4029). Under mutex_.
    mutable util::RelinkMotionStop relink_stop_;
    // A FindHome this driver started that the poll has not yet seen end (refuse_while_moving()).
    mutable bool home_command_active_ = false;
    // #4051, #3907: a client's command stopped that FindHome (the ":Q" of MoveAxis(axis, 0) or a Sync), can have
    // changed it (Tracking=true, a raw command that is not a read) or found the mount parked. The record and the time
    // limit stay while the mount goes on, but where it stops is no failure. Set after the send; it says nothing while
    // home_command_active_ is false. Under mutex_.
    bool home_stopped_ = false;
    // #3907: the wait for the mount's Home flag, armed while it runs (home_waits_for_flag_locked()). Under mutex_.
    mutable util::HoldWindow home_flag_wait_;
    // The mount's status showed motion since this GOTO's ":MS" acceptance or this FindHome's ":hC" (#3329).
    // Under mutex_.
    mutable bool slew_motion_seen_ = false;
    std::chrono::steady_clock::time_point home_command_started_{};  // #2823: when ":hC" went out; under mutex_
    // open-astro#575: an async slew that fails AFTER the initiator returned
    // (mount rejects the GOTO, logged and forgotten by the setup body) used
    // to leave Slewing read FALSE once slew_hold_ expired --
    // indistinguishable from a landed goto. Set (under mutex_) by the GOTO
    // body on a REAL failure while it holds its claim (never once it was
    // stopped), cleared by the next slew initiator, AbortSlew, and
    // connect/disconnect. Consulted by get_slewing() before the force window.
    mutable std::string last_slew_error_;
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
    // #2459: the non-zero MoveAxis calls per axis between their claim and their return (PendingCommand). Under mutex_.
    std::array<int, 2> jog_pending_{};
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

    // The GOTO send gate (send_goto_locked(), fence_goto()), all under mutex_: the claim of the body that owns the
    // mount (0: none; only the slew claim sets it, only fence_goto() zeroes it), the wire calls GOTO bodies have
    // committed, and the wait for them.
    std::uint64_t goto_claim_ = 0;
    unsigned goto_sends_in_flight_ = 0;
    // #2651: the MoveAxis cap stops (send_move_axis_cap_stop()) between their gate and the end of their wire calls,
    // under mutex_. Every claim and stop waits for it to reach 0 in end_pulses(), after its claim is visible, so a
    // command that took the axes first is never followed by a cap stop. Its own count, not goto_sends_in_flight_: a
    // SlewToTargetAsync claims with no fence and must not wait behind a GOTO body's sends.
    unsigned cap_stops_in_flight_ = 0;
    mutable std::condition_variable goto_send_cv_;
    // open-astro#2072: signalled when a ":Mg" send ends (PulseAxis::sends_in_flight); end_pulses() waits on it.
    std::condition_variable pulse_send_cv_;
    // Orders initiators (open-astro#2073): SlewAsync holds it across the claim and goto_slot_.start(); Park, FindHome,
    // MoveAxis and AbortSlew from before fence_goto() until their own command is sent, so no GOTO claims in between.
    // A Sync whose ":Q" stopped a jog holds it while it ends that jog (#3905).
    // Lock order: first, then pulse_start_mutex_, target_write_mutex_, pulse_mutex_, the protocol mutex and mutex_
    // last (the leaf). Not a state lock: no getter takes it, so it may be held across wire I/O, including the
    // pulse-send wait in end_pulses(). Never taken by a body, fence_goto(), a getter or set_connected(), except the
    // host clock re-sync body (run_clock_resync()) and the poll body's motion bounds (enforce_motion_bounds(),
    // #2408), which only try_lock it and so never wait for it.
    std::mutex initiator_mutex_;
    // Test seam; set before the first slew. A failure it injects is a thrown std::exception (the pulse drain's catch).
    std::function<void(std::string_view)> goto_send_hook_;
    std::function<void(std::string_view)> initiator_hook_;  // test seam; set before connecting
    util::OperationGeneration goto_generation_;
    util::OperationGeneration pulse_generation_[2];  // #2263: one per axis, shared with neither the other axis nor GOTO
    util::OperationGeneration teardown_generation_;
    util::OperationGeneration clock_resync_generation_;
    // open-astro#2419: a host clock change on_host_clock_changed() saw while transition_mutex_ was held (owed), and
    // the connect's untrusted-clock warning (#2480).
    util::HostClockWriteGate host_clock_gate_{"ZWO"};
    std::function<void()> time_sampled_hook_;                  // after the periodic clock read, without the I/O lock
    std::function<void(std::string_view)> clock_resync_hook_;  // test seam; set before connecting
    std::function<void(std::string_view)> stop_verify_hook_;   // test seam (#2966); set before connecting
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

void set_goto_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_goto_spawn_for_testing(std::move(spawn));
    }
}

void set_teardown_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_teardown_spawn_for_testing(std::move(spawn));
    }
}

void set_pulse_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_pulse_spawn_for_testing(std::move(spawn));
    }
}

void set_goto_send_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_goto_send_hook_for_testing(std::move(hook));
    }
}

void set_move_axis_cap_spawn_for_testing(TelescopeDriver& driver,
                                         std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_move_axis_cap_spawn_for_testing(std::move(spawn));
    }
}

void set_initiator_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_initiator_hook_for_testing(std::move(hook));
    }
}

void set_clock_resync_spawn_for_testing(TelescopeDriver& driver,
                                        std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_clock_resync_spawn_for_testing(std::move(spawn));
    }
}

void set_time_sampled_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) zwo->set_time_sampled_hook_for_testing(std::move(hook));
}

void set_clock_resync_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_clock_resync_hook_for_testing(std::move(hook));
    }
}

void set_stop_verify_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_stop_verify_hook_for_testing(std::move(hook));
    }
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
