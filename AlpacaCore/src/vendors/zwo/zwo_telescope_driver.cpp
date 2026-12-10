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
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/state_snapshot.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/zwo/zwo_mount_identity.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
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
constexpr double kHoursToDegrees = 15.0;
constexpr double kMinSiteElevationMeters = -300.0;
constexpr double kMaxSiteElevationMeters = 10000.0;
constexpr auto kDefaultSlewTimeout = std::chrono::minutes(15);
// #2408 (#2396 AB-9): a MoveAxis that no new non-zero MoveAxis renews for this long is stopped by the poll loop.
constexpr auto kMaxMoveAxisDuration = std::chrono::seconds(60);
// #2408 (#2396 AB-7): a GOTO that comes to rest farther than this from its target failed; it did not land.
constexpr double kSlewFarMissArcsec = 600.0;
// #2408 (#2396 AB-4): while the mount still reports motion after AbortSlew, the poll loop sends ":Q" again, one per
// kAbortVerifyInterval, up to kAbortStopRounds ":Q" in all, then Slewing raises the failure.
constexpr int kAbortStopRounds = 3;
constexpr auto kAbortVerifyInterval = std::chrono::seconds(1);
constexpr auto kParkMotionSettle = std::chrono::seconds(2);
constexpr auto kPulseGuideHold = std::chrono::milliseconds(500);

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
    std::int64_t second_of_day = local_seconds - day_count * 86400;
    if (second_of_day < 0) {
        second_of_day += 86400;
    }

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

std::string sanitize_identifier(std::string value) {
    for (char& ch : value) {
        if (!(std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '-')) {
            ch = '_';
        }
    }
    return value;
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
          tracking_state_at_(std::chrono::steady_clock::time_point{}),
          cached_equatorial_(),
          cached_status_(),
          park_state_cached_(),
          cached_equatorial_at_(std::chrono::steady_clock::time_point{}),
          park_state_at_(std::chrono::steady_clock::time_point{}),
          poll_stop_(false),
          poll_pause_(false),
          timezone_offset_minutes_(0),
          timezone_valid_(false),
          manual_axis_slewing_({false, false}),
          manual_axis_tracking_restore_({std::nullopt, std::nullopt}),
          slew_force_until_(std::chrono::steady_clock::time_point{}),
          pulse_guiding_end_(std::chrono::steady_clock::time_point{}),
          pulse_queue_end_(std::chrono::steady_clock::time_point{}),
          parked_cached_(false),
          park_command_active_(false),
          park_command_started_(std::chrono::steady_clock::time_point{}),
          park_motion_seen_(false),
          unpark_in_progress_(false),
          pending_site_latitude_(site_latitude_deg),
          pending_site_longitude_(site_longitude_deg),
          pending_site_elevation_(site_elevation_m),
          sync_time_on_connect_(sync_time_on_connect.value_or(true)) {}

    ~ZWOTelescopeDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_.load()) {
            try {
                set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("ZWO", "Error while disconnecting ZWO mount driver: " + std::string(e.what()));
            }
        }
        // Join EVERY background body before members are destroyed, under
        // set_connected_mutex_ like the other reapers (failure 0011): the GOTO
        // body (fenced first), the last disconnect teardown (which itself joins
        // the pulse drain and the poll), and -- if we were never connected or a
        // teardown never ran -- the pulse drain and the poll directly.
        std::lock_guard<std::mutex> lifecycle_lock(set_connected_mutex_);
        fence_goto();
        goto_slot_.cancel_all_and_join();
        clock_resync_slot_.cancel_all_and_join();
        teardown_slot_.cancel_all_and_join();
        stop_pulse_drain();
        stop_poll_thread();
    }

    int get_device_number() const override {
        return device_number_;
    }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!mount_info_.empty()) {
            return "ZWO " + mount_info_;
        }
        return "ZWO Mount";
    }

    DeviceType get_device_type() const override {
        return DeviceType::Telescope;
    }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!mount_info_.empty()) {
            return "ZWO_MOUNT_" + sanitize_identifier(mount_info_) + "_" + std::to_string(device_number_);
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

    void connect() override {
        start_connection_task(true);
    }

    void disconnect() override {
        start_connection_task(false);
    }

    bool get_connecting() const override { return connection_task_active(); }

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
        // open-astro#2419: a host clock change on_host_clock_changed() saw while this call held set_connected_mutex_
        // starts its re-sync once the call has released the lock (pick_up_pending_clock_resync()); a disconnect, or a
        // connect that failed, drops it. Declared before lifecycle_lock, so destroyed after it.
        struct PendingClockResync {
            ZWOTelescopeDriver& self;
            ~PendingClockResync() { self.pick_up_pending_clock_resync(true); }
        } pending_clock_resync{*this};
        std::lock_guard<std::mutex> lifecycle_lock(set_connected_mutex_);
        // A change seen before this call took the lock is this call's to cover: a connect (or the redundant refresh)
        // reads the trust and writes the host time itself, and a disconnect drops it. So a reconnect never inherits a
        // change seen during an earlier disconnect whose own pick-up lost the lock to it.
        clock_resync_pending_.store(false);

        if (!connected) {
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
            poll_stop_.store(true);
            protocol_.cancel_pending_io();
            // open-astro#720: fence before teardown, so a pending GOTO setup
            // cannot send ":MS" after Connected=false returns. Disconnect is a
            // stop path, so it also reaps the body (decision 0006 rule 3).
            fence_goto();
            goto_slot_.cancel_all_and_join();
            // A host clock re-sync sends nothing once connected_ is false; join it before the link closes.
            clock_resync_slot_.cancel_all_and_join();

            // The teardown runs in its own slot, never detached: the destructor
            // (and the next connect) reaps it, so it can never touch a destroyed
            // driver (C2). Reap the previous teardown first, so two never run
            // at once. A disconnect sends no stop: an accepted GOTO keeps
            // running after Connected=false.
            teardown_slot_.cancel_all_and_join();
            // The body ignores its stop reason: the wipe and the close always run.
            teardown_slot_.start([this](util::OperationContext&) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    manual_axis_slewing_[0] = false;
                    manual_axis_slewing_[1] = false;
                    slew_force_until_ = std::chrono::steady_clock::time_point{};
                    pulse_guiding_end_ = std::chrono::steady_clock::time_point{};
                    ra_offset_hours_ = 0.0;
                    dec_offset_deg_ = 0.0;
                    park_command_active_ = false;
                    park_motion_seen_ = false;
                    parked_cached_ = false;
                    park_command_started_ = std::chrono::steady_clock::time_point{};
                    park_state_cached_.reset();
                    park_state_at_ = std::chrono::steady_clock::time_point{};
                    tracking_state_valid_ = false;
                    tracking_rate_valid_ = false;
                    tracking_state_at_ = std::chrono::steady_clock::time_point{};
                    manual_axis_tracking_restore_[0] = std::nullopt;
                    manual_axis_tracking_restore_[1] = std::nullopt;
                    target_ra_hours_ = 0.0;
                    target_dec_degrees_ = 0.0;
                    target_ra_set_ = false;
                    target_dec_set_ = false;
                    clear_last_slew_error_locked();
                }
                stop_poll_thread();
                stop_pulse_drain();
                try {
                    protocol_.disconnect();
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("ZWO", "Disconnect failed: " + std::string(e.what()));
                }
            });
            return;
        }

        // Serialize with a still-running async disconnect teardown so its
        // state wipe / protocol disconnect cannot interleave with this
        // connect (the teardown takes mutex_ too, but only join gives a
        // strict ordering).
        teardown_slot_.cancel_all_and_join();

        // set_connected_mutex_ is this driver's transition lock and the protocol wrapper's own mutex is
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
                slew_force_until_ = std::chrono::steady_clock::time_point{};
            }
            // A kept drain (#2095, below) still runs the task it popped: the pulse window and the next pulse's start
            // cover it, not the dropped queue.
            const bool drain_kept = keep_telemetry_caches && pulse_drain_active_;
            pulse_guiding_end_ =
                drain_kept ? pulse_task_end_ + kPulseGuideHold : std::chrono::steady_clock::time_point{};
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
                cached_equatorial_.reset();
                cached_status_.reset();
                park_state_cached_.reset();
                cached_equatorial_at_ = std::chrono::steady_clock::time_point{};
                park_state_at_ = std::chrono::steady_clock::time_point{};
                tracking_state_valid_ = false;
                tracking_state_at_ = std::chrono::steady_clock::time_point{};
            }
            poll_pause_.store(false);
            // A redundant connect drops the queued pulses but keeps a running drain in charge (pulse_drain_active_
            // stays set), so the next pulse queues behind its step instead of overlapping it (#2095). A real connect
            // has joined the drain (stop_pulse_drain()) and clears the flag.
            pulse_queue_.clear();
            pulse_queue_end_ = drain_kept ? pulse_task_end_ : std::chrono::steady_clock::time_point{};
            if (!keep_telemetry_caches) {
                pulse_drain_active_ = false;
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
                park_state_at_ = std::chrono::steady_clock::time_point{};
                tracking_state_valid_ = false;
                tracking_state_at_ = std::chrono::steady_clock::time_point{};
            }
            tracking_rate_valid_ = false;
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
        // `fresh_connect` is false for the redundant Connected=true refresh, which logs the untrusted skip at DEBUG.
        auto sync_mount_time_if_configured = [&](bool fresh_connect, const std::function<bool()>& may_write = nullptr) {
            if (!sync_time_on_connect_) {
                return;
            }

            // open-astro#2419: the host clock goes into the mount only once it is trusted (NTP-synchronised, or set
            // or confirmed by a client, or a step seen since start). A Pi with no RTC boots on the time of its last
            // shutdown. Read before any driver lock: the probe asks the kernel. The site write below does not
            // depend on it, and the connect still seeds UTCDate from the mount clock (refresh_mount_time()).
            const bool host_clock_trusted = util::HostClockTrust::trusted();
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

            if (!host_clock_trusted) {
                const std::string text =
                    "Host clock is not trusted (not NTP-synchronised, not set or confirmed by a client); leaving the "
                    "mount clock alone until the host clock is set or a client writes UTCDate";
                if (fresh_connect) {
                    ALPACA_LOG_WARN("ZWO", text);
                } else {
                    ALPACA_LOG_DEBUG("ZWO", text);
                }
                return;
            }

            // Use UTC timezone on mount time sync to avoid timezone-sign ambiguities.
            const int offset_minutes = 0;
            TimeInfo info = from_utc_time_point(now, offset_minutes);
            if (!protocol.set_time_info_if([&]() -> std::optional<TimeInfo> {
                    if (may_write && !may_write()) return std::nullopt;
                    return info;
                })) {
                return;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            utc_offset_.set(now, clock_.now());
            timezone_offset_minutes_ = offset_minutes;
            timezone_valid_ = true;
        };

        if (connected == connected_.load()) {
            if (!connected) {
                return;
            }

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
            apply_or_load_site_info(idle);
            apply_pending_elevation();
            try {
                sync_mount_time_if_configured(false, idle);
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
            clock_resync_slot_.cancel_all_and_join();  // a re-sync of the lost session never reaches this one
            reset_session_state_for_connect();
            if (!protocol.connect(connection_info_)) {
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
                    stop_first = relink_stop_pending_;
                }
                if (stop_first) {
                    protocol.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    relink_stop_pending_ = false;
                    // Sent, not yet verified: the poll loop checks it and sends ":Q" again, as after AbortSlew.
                    abort_stops_sent_ = 1;
                    abort_verify_at_ = clock_.now() + kAbortVerifyInterval;
                    ALPACA_LOG_INFO("ZWO", "Reconnect after a lost link: sent :Q for the motion that was running");
                }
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
                    const double fallback_multiple = 1.00;
                    const double fallback_deg_per_sec = fallback_multiple * kSiderealRateDegPerSec;
                    ALPACA_LOG_WARN("ZWO", "Unable to read guide rate; assuming 1.00x sidereal until updated");
                    guide_rate = {fallback_deg_per_sec, fallback_deg_per_sec};
                }
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (guide_rate_writes_ == guide_rate_writes_seen) {
                        guide_rate_ = guide_rate;
                    }
                }

                try {
                    const int tracking_rate = protocol.get_tracking_rate();
                    std::lock_guard<std::mutex> lock(mutex_);
                    tracking_rate_cached_ = tracking_rate;
                    tracking_rate_valid_ = true;
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch)
                    // TrackingRate stays unavailable until a successful client write.
                }

                try {
                    sync_mount_time_if_configured(true);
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
                stop_pulse_drain();
                protocol.disconnect();
                throw;
            }
        }
    }

    // open-astro#2419: the server's 1 s timer saw the host clock step or become trusted. With syncTimeOnConnect on,
    // a connected mount gets the host time again, the way the connect writes it, on the re-sync slot. The timer thread
    // calls this with no lock held: no I/O, no join, and no wait for set_connected_mutex_ (a connect or a disconnect
    // holding it leaves a pending flag that its exit, or this hook's second look, acts on). AsyncOperation::start()
    // itself can wait up to kStaleReapTimeout (2 s) when three replaced bodies are still running, as on a blocked link
    // (#2432).
    void on_host_clock_changed(const util::HostClockEvent& event) noexcept override {
        if (!sync_time_on_connect_) return;  // fixed at construction
        try {
            std::unique_lock<std::mutex> transition(set_connected_mutex_, std::try_to_lock);
            if (!transition.owns_lock()) {
                if (clock_resync_hook_) clock_resync_hook_("deferred");  // test seam: between the try_lock and the flag
                clock_resync_pending_.store(true);
                // The holder may have looked for the flag and released the lock before the store: look again here,
                // so the change is never lost (and, while disconnected, is dropped now, not left for a reconnect).
                pick_up_pending_clock_resync(false);
                return;
            }
            start_clock_resync_locked(event.kind == util::HostClockEvent::Kind::Stepped
                                          ? "Host clock stepped by " + std::to_string(event.step.count()) + " ms"
                                          : std::string("Host clock became trusted"));
        } catch (...) {  // NOLINT(bugprone-empty-catch): a timer-thread hook must not throw (the string building)
        }
    }

    std::vector<std::string> get_supported_actions() const override {
        if (!get_connected()) return {};  // listed while connected, like every telescope action
        return {std::string(util::kFindHomeSensorSearchAction)};
    }

    std::string action(std::string_view action_name, std::string_view) override {
        if (util::is_findhome_sensor_search_action(action_name)) {
            // FindHome sends :hC#, a slew to the home position the mount stores.
            if (!get_connected()) throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
            const bool sensor_search = false;
            return util::format_findhome_sensor_search(sensor_search, util::kFindHomeGotoStoredHome, "");
        }
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }

    bool can_action(std::string_view action_name) const override {
        return get_connected() && util::is_findhome_sensor_search_action(action_name);
    }

    std::string command_blind(std::string_view command, bool) override {
        check_connected();
        protocol_.send_command_blind(std::string(command));
        return "";
    }

    bool command_bool(std::string_view command, bool) override {
        check_connected();
        const std::string response = protocol_.send_command(std::string(command), false);
        if (response.empty()) {
            return false;
        }
        const char ch = response[0];
        return ch == '1' || ch == 'T' || ch == 't' || ch == 'Y' || ch == 'y';
    }

    std::string command_string(std::string_view command, bool) override {
        check_connected();
        return protocol_.send_command(std::string(command), false);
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

    double get_aperture_diameter() const override {
        std::lock_guard<std::mutex> lock(mutex_);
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
        std::lock_guard<std::mutex> lock(mutex_);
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
        return pulse_guiding_end_ > now;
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
        throw AlpacaException("DeclinationRate is not supported", AlpacaError::NotImplemented);
    }

    bool get_tracking() const override { return measured(read_frame().tracking, "Tracking"); }

    void set_tracking(bool tracking) override {
        check_connected();
        if (tracking) {
            // Per ITelescopeV4 / ConformU: enabling tracking while parked must
            // throw InvalidWhileParked; disabling is allowed (harmless). Check
            // BEFORE the tracking-state fast path below, which would otherwise
            // return early without the parked validation.
            ensure_not_parked("Tracking");
        }
        auto& protocol = protocol_;
        const auto now = clock_.now();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!tracking) {
                goto_active_ = false;  // a commanded Tracking=false is off, GOTO or not
            }
            if (tracking_state_valid_ && (now - tracking_state_at_) <= kFastTrackingTtl &&
                tracking_state_cached_ == tracking) {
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
                    pulse_end = pulse_guiding_end_;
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
            wait_for_pulse_completion(std::chrono::milliseconds(1500));
        }

        std::optional<AlpacaException> last_error;
        bool command_ok = false;
        try {
            protocol.set_tracking_enabled(tracking);
            command_ok = true;
        } catch (const AlpacaException& e) {
            last_error = e;
        }

        // Verification is control-path I/O, never a public getter's fallback.
        const std::optional<bool> current_state = infer_tracking_from_status();

        if (current_state.has_value() && current_state.value() == tracking) {
            std::lock_guard<std::mutex> lock(mutex_);
            tracking_state_cached_ = tracking;
            tracking_state_valid_ = true;
            tracking_state_at_ = clock_.now();
            write_frame_locked();
            return;
        }

        if (command_ok) {
            std::lock_guard<std::mutex> lock(mutex_);
            tracking_state_cached_ = tracking;
            tracking_state_valid_ = true;
            tracking_state_at_ = clock_.now();
            write_frame_locked();
            return;
        }

        if (last_error.has_value()) {
            throw last_error.value();
        }

        throw AlpacaException(
            std::string("Failed to ") + (tracking ? "enable" : "disable") + " tracking",
            AlpacaError::InvalidOperation);
    }

    double get_focal_length() const override {
        std::lock_guard<std::mutex> lock(mutex_);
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
        return guide_rate_;
    }

    void set_guide_rate(const GuideRate& rate) override {
        if (!std::isfinite(rate.ra) || !std::isfinite(rate.dec)) {
            throw AlpacaException("GuideRate values must be finite", AlpacaError::InvalidValue);
        }

        const double effective = std::max(std::abs(rate.ra), std::abs(rate.dec));
        // open-astro#2462: a rate of 0 is refused, never stored unsent (a stored 0 made every PulseGuide a no-op).
        if (effective <= 0.0 || effective > kMaxMoveAxisRateDegPerSec) {
            throw AlpacaException("GuideRate must be in (0, max axis rate] deg/sec", AlpacaError::InvalidValue);
        }
        check_writable_state();

        if (connected_.load()) {
            double guide_rate_multiple = effective / kSiderealRateDegPerSec;
            guide_rate_multiple = std::clamp(guide_rate_multiple, 0.10, 0.90);
            // The wrapper returns the mount's own readback, after either encoding (#2462).
            const double actual_multiple = protocol_.set_guide_rate(guide_rate_multiple);
            const double actual_deg_per_sec = actual_multiple * kSiderealRateDegPerSec;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                guide_rate_ = {actual_deg_per_sec, actual_deg_per_sec};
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
        util::validate_ra_dec(ra, dec, "DestinationSideOfPier");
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
        check_connected();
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
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    void set_does_refraction(bool) override {
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    int get_slew_settle_time() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return slew_settle_time_s_;
    }

    void set_slew_settle_time(int seconds) override {
        if (seconds < 0) {
            throw AlpacaException("SlewSettleTime must be >= 0", AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        slew_settle_time_s_ = seconds;
    }

    void set_side_of_pier(int) override {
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
    // mount's clock (the UTCDate anchor: a time write, or ":GMTI" at connect and every 30 s in the poll) while it is
    // known, so they agree with UTCDate and with the RA the mount reports by its own clock; the host clock only
    // before it is. open-astro#2419: an untrusted connect or GOTO no longer writes the host clock into the mount, so
    // the two can differ by the host's stale boot time.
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
        if (axis != 0 && axis != 1) {
            throw AlpacaException("Axis must be 0 or 1", AlpacaError::InvalidValue);
        }
        if (!std::isfinite(rate) || std::abs(rate) > kMaxMoveAxisRateDegPerSec) {
            throw AlpacaException("Axis rate out of range", AlpacaError::InvalidValue);
        }
        check_connected(std::abs(rate) < 1e-9);
        ensure_not_parked("MoveAxis");

        // open-astro#720: a pending GOTO setup must not send ":MS" after the
        // stop or the jog below. One fence covers both branches. open-astro#2073:
        // initiator_mutex_ keeps a SlewAsync from claiming between the fence and
        // the command; it is released before the tracking restore.
        std::unique_lock<std::mutex> initiator_lock(initiator_mutex_);
        fence_goto();
        // open-astro#2094: like every motion initiator, cancel queued and running guide pulses (stop and jog), so the
        // drain sends no further step and IsPulseGuiding reads false. A step already past its check can still land
        // after this command; the counted send wait that closes that (#2072) is main-only.
        reset_position_offsets();
        if (initiator_hook_) initiator_hook_("MoveAxis");

        auto& protocol = protocol_;

        if (std::abs(rate) < 1e-9) {
            // open-astro#775: ":Q" stops every axis, but MoveAxis(axis, 0) must not
            // affect the other axis. Send only this axis's directional stops (the
            // active direction is not tracked, so both are sent; a stop for a
            // direction that is not moving is a no-op on the mount).
            bool other_axis_jogging = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                other_axis_jogging = manual_axis_slewing_[1 - axis];
            }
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

            std::optional<bool> restore_tracking;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                manual_axis_slewing_[axis] = false;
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
                write_frame_locked();
            }
            initiator_lock.unlock();

            if (restore_tracking.has_value()) {
                // Tracking can be dropped by stop/abort commands after manual motion; restore prior state.
                const bool desired_tracking = restore_tracking.value();
                try {
                    set_tracking(desired_tracking);
                } catch (const std::exception& ex) {
                    ALPACA_LOG_WARN(
                        "ZWO",
                        "Unable to restore tracking state after MoveAxis stop: " +
                            std::string(ex.what()));
                }
            }
            return;
        }

        // Use cached tracking state to avoid a mount round-trip that adds latency
        // on Wi-Fi links and can push response time past the STANDARD 1.0s target.
        std::optional<bool> tracking_before_move;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // With the other axis already jogging and holding a saved state, the cache is the Tracking that jog
            // dropped: saving it would override the saved one (#3409).
            const int other = 1 - axis;
            if (!manual_axis_slewing_[axis] &&
                !(manual_axis_slewing_[other] && manual_axis_tracking_restore_[other].has_value())) {
                if (tracking_state_valid_) {
                    tracking_before_move = tracking_state_cached_;
                }
            }
        }

        // Pause the poll thread so its protocol reads don't hold the protocol
        // mutex while we send the rate + move commands. On Wi-Fi the poll
        // thread's reads can add 200-400ms of contention per blocked command.
        poll_pause_.store(true);

        // Always un-pause, even when a protocol call throws — a throw here
        // previously left poll_pause_ stuck true and the poll thread parked
        // forever (M9).
        try {
            const double multiplier = std::abs(rate) / kSiderealRateDegPerSec;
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
            throw;
        }

        poll_pause_.store(false);

        std::lock_guard<std::mutex> lock(mutex_);
        manual_axis_slewing_[axis] = true;
        axis_move_renewed_at_[axis] = clock_.now();  // #2408: each non-zero MoveAxis restarts the dead-man
        if (tracking_before_move.has_value()) {
            manual_axis_tracking_restore_[axis] = tracking_before_move;
        }
        park_command_active_ = false;
        park_motion_seen_ = false;
        parked_cached_ = false;
        slew_force_until_ = clock_.now() + std::chrono::seconds(2);
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that jogs an axis after a failed GOTO must not be told the OLD
        // goto failed.
        clear_last_slew_error_locked();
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
            if (slew_force_until_ > now) {
                return true;
            }
            if (goto_active_) return true;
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
        util::validate_dec(dec, "TargetDeclination");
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
        util::validate_ra(ra, "TargetRightAscension");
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
        if (rate < 0 || rate > 2) {
            throw AlpacaException("TrackingRate must be 0 (sidereal), 1 (lunar), or 2 (solar)",
                                  AlpacaError::InvalidValue);
        }
        check_connected();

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

        if (connected_.load()) {
            protocol_.set_time_info(info);
        }

        std::lock_guard<std::mutex> lock(mutex_);
        // A completed write to an old link must not replace a new session's or offline client's anchor.
        if (session != utc_session_) return;
        utc_offset_.set(utc, clock_.now());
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
        reset_position_offsets();
        clear_jog_for_initiator();
        if (initiator_hook_) initiator_hook_("FindHome");
        protocol_.go_home();
        std::lock_guard<std::mutex> lock(mutex_);
        parked_cached_ = false;
        park_command_active_ = false;
        park_motion_seen_ = false;
        park_state_cached_ = false;
        park_state_at_ = std::chrono::steady_clock::time_point{};
        slew_force_until_ = clock_.now() + std::chrono::seconds(5);
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that calls FindHome after a failed GOTO must not be told the OLD
        // goto failed while it's homing.
        clear_last_slew_error_locked();
        home_command_active_ = true;  // #2408: until the poll sees it end, for refuse_while_moving()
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
        reset_position_offsets();
        clear_jog_for_initiator();
        if (initiator_hook_) initiator_hook_("Park");
        if (get_at_park()) {
            return;
        }
        auto& protocol = protocol_;
        try {
            if (protocol.get_status().mode == MountMode::AltAzimuth) {
                throw AlpacaException(
                    "Park is only supported by the mount in equatorial (GEM) mode",
                    AlpacaError::InvalidOperation);
            }
        } catch (const AlpacaException&) {
            throw;
        } catch (const std::exception&) {
            // Continue: older firmware may not expose mode flags consistently.
        }
        // open-astro#2097: an AM5 on firmware 1.8.8 ignores ":hP#" while tracking is on (rig: no motion for 30 s, then
        // parked within 6 s of the same ":hP#" after ":Td#"). A parked mount does not track, so stop tracking first.
        set_tracking(false);

        protocol.park();

        std::lock_guard<std::mutex> lock(mutex_);
        parked_cached_ = false;
        park_command_active_ = true;
        park_command_started_ = clock_.now();
        park_motion_seen_ = false;
        slew_force_until_ = clock_.now() + std::chrono::seconds(5);
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that calls Park after a failed GOTO must not be told the OLD goto
        // failed while it's parking.
        clear_last_slew_error_locked();
    }

    void abort_slew() override {
        check_connected(true);
        ensure_not_parked("AbortSlew");
        reset_position_offsets();
        // open-astro#575 / #720: fence a GOTO body still writing the target
        // (revoke its claim, wait for its call in flight), so it neither sends
        // ":MS" after this abort nor records its rejection as a slew failure. A
        // ":MS" already on the wire when the fence lands goes out before the
        // ":Q" below, which stops it. open-astro#2073: initiator_mutex_ (held to the end) keeps a SlewAsync from
        // claiming between the fence and ":Q".
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        fence_goto();
        if (initiator_hook_) initiator_hook_("AbortSlew");
        protocol_.abort_motion();
        std::lock_guard<std::mutex> lock(mutex_);
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
        manual_axis_tracking_restore_[0] = std::nullopt;
        manual_axis_tracking_restore_[1] = std::nullopt;
        park_command_active_ = false;
        park_motion_seen_ = false;
        slew_force_until_ = std::chrono::steady_clock::time_point{};
        // open-astro#575: AbortSlew is a valid clearing command for a stored
        // slew failure -- the client acted on the error, so the next
        // Slewing read must answer normally again.
        clear_last_slew_error_locked();
        // #2408 (#2396 AB-4): the poll loop checks that the mount stopped and sends ":Q" again if not.
        abort_stops_sent_ = 1;
        abort_verify_at_ = clock_.now() + kAbortVerifyInterval;
    }

    void pulse_guide(int direction, int duration) override {
        if (duration < 0) {
            throw AlpacaException("PulseGuide duration must be >= 0", AlpacaError::InvalidValue);
        }
        if (direction < 0 || direction > 3) {
            throw AlpacaException("PulseGuide direction must be 0..3", AlpacaError::InvalidValue);
        }
        check_connected();
        ensure_not_parked("PulseGuide");
        if (!get_tracking()) {
            throw AlpacaException(
                "PulseGuide requires Tracking to be enabled",
                AlpacaError::InvalidOperation);
        }
        const bool ra_axis = (direction == 2 || direction == 3);
        const bool dec_axis = (direction == 0 || direction == 1);

        const int effective_duration = std::clamp(duration, 0, 60000);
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
            if (cached_equatorial_.has_value() && (clock_.now() - cached_equatorial_at_) <= kFastEquatorialTtlForRead) {
                const auto& eq = cached_equatorial_.value();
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
        // open-astro#2096: the drain decision and its start are one step against a reset and another PulseGuide, so a
        // late start never supersedes a newer drain that already took a task.
        std::lock_guard<std::mutex> start_lock(pulse_start_mutex_);
        bool start_drain = false;
        {
            // open-astro#2093: the epoch moves in the same section that queues the task, under target_write_mutex_,
            // so an older Sync's ownership check and its stop fall wholly before the queue (and its reset drops this
            // pulse, or it sees the new epoch) and never after this pulse's ":Mg". A pure bump: a stored slew failure
            // stays.
            std::lock_guard<std::mutex> target_lock(target_write_mutex_);
            // Match the connect reset's pulse -> state order (#714); state remains the leaf.
            std::lock_guard<std::mutex> lock(pulse_mutex_);
            std::lock_guard<std::mutex> state_lock(mutex_);
            ++slew_error_epoch_;
            const auto now = clock_.now();
            const auto start_time = std::max(pulse_queue_end_, now);
            pulse_queue_end_ = start_time + std::chrono::milliseconds(effective_duration);
            ra_offset_hours_ += expected_hours;
            dec_offset_deg_ += expected_dec;
            dec_offset_deg_ = std::clamp(dec_offset_deg_, -180.0, 180.0);
            pulse_guiding_end_ = pulse_queue_end_ + kPulseGuideHold;
            pulse_queue_.push_back(task);
            snapshot_.write([](PolledFrame&) {});
            // A drain that is running takes the task; only the caller that finds none starts one.
            start_drain = !pulse_drain_active_;
            // A new drain has taken no task yet: a redundant connect before it pops one keeps no stale end (#2095).
            if (start_drain) pulse_task_end_ = now;
            pulse_drain_active_ = true;
        }
        if (!start_drain) return;
        if (initiator_hook_) initiator_hook_("PulseGuide");
        try {
            pulse_slot_.start([this](util::OperationContext& ctx) { drain_pulses(ctx); });
        } catch (...) {
            // No drain runs, so nobody would send what is queued (decision 0006 "Thread refusal").
            {
                std::lock_guard<std::mutex> lock(pulse_mutex_);
                pulse_queue_.clear();
                pulse_queue_end_ = std::chrono::steady_clock::time_point{};
                pulse_drain_active_ = false;
            }
            if (!connected_.load()) throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
            throw;
        }
    }

    void set_park() override {
        check_connected();
        reset_position_offsets();
        if (!protocol_.set_custom_park_here()) {
            throw AlpacaException("Mount rejected set park request", AlpacaError::InvalidOperation);
        }
    }

    void slew_to_coordinates(double ra, double dec) override {
        // slew_to_target() -> slew_to_target_async() handles ensure_not_parked and
        // reset_position_offsets; avoid redundant mount queries here. The Tracking
        // gate runs first, though: the target setters below write to the mount.
        util::validate_ra_dec(ra, dec, "SlewToCoordinates");
        check_equatorial_slew_allowed("SlewToCoordinates");
        set_target_right_ascension(ra);
        set_target_declination(dec);
        slew_to_target();
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        // slew_to_target_async() handles reset_position_offsets and the target
        // checks. The parked and Tracking gate runs here too, before the target
        // is replaced: both read cached state, and Tracking reads the mount (":GAT")
        // only when its 2 s cache has aged out.
        util::validate_ra_dec(ra, dec, "SlewToCoordinatesAsync");
        check_equatorial_slew_allowed("SlewToCoordinatesAsync");
        {
            std::lock_guard<std::mutex> lock(mutex_);
            target_ra_hours_ = ra;
            target_dec_degrees_ = dec;
            target_ra_set_ = true;
            target_dec_set_ = true;
        }
        slew_to_target_async();
    }

    void slew_to_target() override {
        // slew_to_target_async() handles ensure_not_parked and reset_position_offsets.
        slew_to_target_async();

        // #2408 (#2396 AB-8): the poll loop stops a GOTO still running kDefaultSlewTimeout after ":MS" was accepted,
        // and Slewing then raises that, so this wait outlasts the bound by a few polls and reports the stop.
        const auto deadline = clock_.now() + kDefaultSlewTimeout + std::chrono::seconds(5);
        while (clock_.now() < deadline) {
            if (!get_slewing()) {
                const int settle = get_slew_settle_time();
                if (settle > 0) {
                    clock_.sleep_for(std::chrono::seconds(settle));
                }
                return;
            }
            clock_.sleep_for(std::chrono::milliseconds(200));
        }

        throw AlpacaException("Slew operation timed out", AlpacaError::DriverException);
    }

    void slew_to_target_async() override {
        check_connected();
        // Pause the poll thread early so its protocol reads don't hold the
        // protocol mutex while we set up the GOTO.  ensure_not_parked and
        // reset_position_offsets use only cached state / atomics, so pausing
        // the poll thread first is safe and avoids contention on Wi-Fi links.
        poll_pause_.store(true);
        // Sibling of the move_axis M9 fix: every gate below can throw -- never
        // leave poll_pause_ stuck true.
        double target_ra = 0.0;
        double target_dec = 0.0;
        try {
            ensure_not_parked("SlewToTargetAsync");
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!target_ra_set_ || !target_dec_set_) {
                    throw AlpacaException("Target coordinates not set", AlpacaError::ValueNotSet);
                }
                target_ra = target_ra_hours_;
                target_dec = target_dec_degrees_;
            }
            util::validate_ra_dec(target_ra, target_dec, "SlewToTargetAsync");
            // ITelescopeV4: an equatorial slew with Tracking false is
            // InvalidOperation (open-astro#1274; see require_tracking_for_slew),
            // checked before reset_position_offsets() cancels a pulse in
            // flight, so a refused slew leaves that motion alone.
            require_tracking_for_slew("SlewToTargetAsync");
            reset_position_offsets();
        } catch (...) {
            poll_pause_.store(false);
            throw;
        }

        // decision 0006 "Claim": initiator_mutex_ makes the claim and the start one step per initiator, so the body
        // started last is always the one that holds goto_claim_. Only slew initiators take it; no body, fence, getter,
        // connect or disconnect does, so holding it across start() cannot block a stale body.
        std::lock_guard<std::mutex> initiator_lock(initiator_mutex_);
        std::uint64_t claim = 0;
        bool setup_was_pending = false;
        bool goto_was_active = false;
        auto force_until_before = std::chrono::steady_clock::time_point{};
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
            force_until_before = slew_force_until_;
            manual_axis_slewing_[0] = false;
            manual_axis_slewing_[1] = false;
            manual_axis_tracking_restore_[0] = std::nullopt;
            manual_axis_tracking_restore_[1] = std::nullopt;
            slew_force_until_ = clock_.now() + std::chrono::seconds(5);
            goto_active_ = true;
            goto_setup_pending_ = true;
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that retries a rejected goto must not be told the OLD goto
            // failed.
            clear_last_slew_error_locked();
            parked_cached_ = false;
            park_command_active_ = false;
            park_motion_seen_ = false;
            cached_equatorial_.reset();
            cached_equatorial_at_ = std::chrono::steady_clock::time_point{};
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
                slew_force_until_ = setup_was_pending ? std::chrono::steady_clock::time_point{} : force_until_before;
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
            slew_force_until_ = std::chrono::steady_clock::time_point{};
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
                        goto_setup_pending_ = false;
                        slew_force_until_ = clock_.now() + std::chrono::seconds(5);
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
                        if (!send(":Q", [&] { protocol.abort_motion(); })) {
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
        }
    }

    void sync_to_coordinates(double ra, double dec) override {
        util::validate_ra_dec(ra, dec, "SyncToCoordinates");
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

        util::validate_ra_dec(target_ra, target_dec, "SyncToTarget");
        sync_to_pair(target_ra, target_dec, "SyncToTarget");
    }

    // Syncs to the given pair; callers validate it (and, for SyncToCoordinates, publish it) first.
    void sync_to_pair(double target_ra, double target_dec, const char* operation) {
        check_connected();
        ensure_not_parked(operation);
        // #2408: a handset mount keeps its reference across power-ups, so every Sync is bounded from the reported
        // position, before anything is sent. Read from the mount: a GOTO start drops the polled position.
        const EquatorialCoordinates before = protocol_.get_current_equatorial();
        util::MountPosition reported{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            reported = {before.ra_hours + ra_offset_hours_,
                        std::clamp(before.dec_degrees + dec_offset_deg_, -90.0, 90.0)};
        }
        util::check_sync_bound(operation, reported, {target_ra, target_dec}, util::kMaxSyncOffsetDegrees);
        // A pending setup/retry must not consume the target registers replaced by Sync.
        // This clears setup ownership/errors, not an accepted physical slew; moving-response recovery below stops it.
        fence_goto();
        // The epoch is read in the reset's section (#2093): a pulse queued before it is dropped, one queued after it
        // moves the epoch this Sync checks.
        const uint64_t sync_epoch = reset_position_offsets();

        auto& protocol = protocol_;

        // Every newer initiator (GOTO, PulseGuide, MoveAxis, FindHome, Park, Unpark, AbortSlew) bumps
        // slew_error_epoch_. Once it has moved, a newer command owns the motion and this older Sync must not stop it,
        // unless that command is a GOTO the mount has not accepted yet: its retry restores its own target. GOTO
        // acceptance and PulseGuide (#2093, in the section that queues its pulse) are fenced exactly; MoveAxis,
        // FindHome, Park and Unpark bump the epoch after their wire command, so a check that lands in that window can
        // still stop them.
        // Caller holds target_write_mutex_: a newer GOTO holds it across each MS attempt and clears
        // goto_setup_pending_ on acceptance under it, so the check and MS acceptance cannot interleave.
        auto require_ownership = [&]() {
            std::lock_guard<std::mutex> lock(mutex_);
            if (slew_error_epoch_ != sync_epoch && !goto_setup_pending_) {
                throw AlpacaException("Sync superseded by a newer motion command", AlpacaError::InvalidOperation);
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
                protocol.abort_motion();
            }
            for (int retry = 0; retry < 5; ++retry) {
                clock_.sleep_for(std::chrono::milliseconds(200));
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
                    protocol.abort_motion();
                }
                clock_.sleep_for(std::chrono::milliseconds(300));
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
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch)
            // No offset change; the cached position is dropped below.
        }
        const auto now = clock_.now();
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
            cached_equatorial_at_ = now;
            write_frame_locked();
        } else {
            std::lock_guard<std::mutex> lock(mutex_);
            cached_equatorial_.reset();
            cached_equatorial_at_ = std::chrono::steady_clock::time_point{};
            write_frame_locked();
        }
    }

    void slew_to_alt_az(double, double) override {
        throw AlpacaException("SlewToAltAz is not supported by ZWO mount protocol", AlpacaError::NotImplemented);
    }

    void slew_to_alt_az_async(double, double) override {
        throw AlpacaException("SlewToAltAzAsync is not supported by ZWO mount protocol", AlpacaError::NotImplemented);
    }

    void sync_to_alt_az(double, double) override {
        throw AlpacaException("SyncToAltAz is not supported by ZWO mount protocol", AlpacaError::NotImplemented);
    }

    void unpark() override {
        check_connected();
        fence_goto();
        reset_position_offsets();
        if (initiator_hook_) initiator_hook_("Unpark");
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
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch)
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

            std::lock_guard<std::mutex> lock(mutex_);
            parked_cached_ = false;
            park_command_active_ = false;
            park_motion_seen_ = false;
            unpark_in_progress_ = false;
            // Also drop the stale get_at_park() cache: ensure_not_parked() prefers
            // a fresh park_state_cached_ over parked_cached_, so a recent AtPark
            // read (true, within kFastParkTtl) would otherwise make operations like
            // set_tracking(true)/slew throw InvalidWhileParked right after a
            // successful unpark.
            park_state_cached_ = false;
            park_state_at_ = clock_.now();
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
    // Longer TTL for equatorial cache so RA/Dec reads meet FAST target over high-latency (e.g. WiFi) links.
    static constexpr auto kFastEquatorialTtlForRead = std::chrono::seconds(5);
    static constexpr auto kFastTrackingTtl = std::chrono::seconds(2);
    static constexpr auto kFastParkTtl = std::chrono::seconds(2);

    enum class ParkEvaluation {
        Unknown,
        NotParked,
        InProgress,
        Parked
    };

    ParkEvaluation evaluate_park_state_locked(const std::optional<ParkStatus>& park_status,
                                              const std::optional<StatusInfo>& mount_status,
                                              std::chrono::steady_clock::time_point now) const {
        // AM5 can omit GU's N even after Gps explicitly reports Park completed.
        if (park_command_active_ && mount_status && !mount_status->stop_or_tracking &&
            park_status != ParkStatus::Completed) {
            park_motion_seen_ = true;
            return ParkEvaluation::InProgress;
        }
        // Early stationary/completed replies can precede motion; keep completion behind the startup guard.
        if (park_command_active_ && slew_force_until_ > now && park_status != ParkStatus::Error) {
            return ParkEvaluation::InProgress;
        }
        auto infer_with_unavailable_park_status = [&]() -> ParkEvaluation {
            if (!park_command_active_) {
                return parked_cached_ ? ParkEvaluation::Parked : ParkEvaluation::Unknown;
            }

            // Some firmware revisions do not implement :Gps; infer completion from motion state after :hP.
            if (!mount_status.has_value()) {
                return ParkEvaluation::InProgress;
            }
            if (!mount_status->stop_or_tracking) {
                park_motion_seen_ = true;
                return ParkEvaluation::InProgress;
            }
            if (park_motion_seen_ || now - park_command_started_ >= kParkMotionSettle) {
                ALPACA_LOG_WARN(
                    "ZWO",
                    ":Gps unavailable after park command; mount is stationary, inferring park complete");
                park_command_active_ = false;
                park_motion_seen_ = false;
                parked_cached_ = true;
                return ParkEvaluation::Parked;
            }
            return ParkEvaluation::InProgress;
        };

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

        if (!park_status.has_value()) {
            return infer_with_unavailable_park_status();
        }

        switch (park_status.value()) {
        case ParkStatus::Unknown:
            return infer_with_unavailable_park_status();
        case ParkStatus::Completed:
            park_command_active_ = false;
            park_motion_seen_ = false;
            parked_cached_ = true;
            return ParkEvaluation::Parked;
        case ParkStatus::NotParked:
            if (!park_command_active_) {
                park_motion_seen_ = false;
                if (parked_cached_) {
                    return ParkEvaluation::Parked;
                }
                parked_cached_ = false;
                return ParkEvaluation::NotParked;
            }

            if (mount_status.has_value()) {
                if (!mount_status->stop_or_tracking) {
                    park_motion_seen_ = true;
                    return ParkEvaluation::InProgress;
                }

                if (park_motion_seen_ || now - park_command_started_ >= kParkMotionSettle) {
                    return stationary_after_park_command(
                        ":Gps reported not-parked after park command, but mount is stationary; inferring park "
                        "complete");
                }
            }

            return ParkEvaluation::InProgress;
        case ParkStatus::Error:
            park_command_active_ = false;
            park_motion_seen_ = false;
            parked_cached_ = false;
            return ParkEvaluation::NotParked;
        case ParkStatus::InProgress:
            if (!park_command_active_) {
                // :Gps can report stale in-progress when no park command is active.
                return parked_cached_ ? ParkEvaluation::Parked : ParkEvaluation::Unknown;
            }

            if (mount_status.has_value()) {
                if (!mount_status->stop_or_tracking) {
                    park_motion_seen_ = true;
                    return ParkEvaluation::InProgress;
                }

                if (park_motion_seen_ || now - park_command_started_ >= kParkMotionSettle) {
                    return stationary_after_park_command(
                        ":Gps remained in-progress but mount is stationary; inferring park complete");
                }
            }

            return ParkEvaluation::InProgress;
        default:
            return parked_cached_ ? ParkEvaluation::Parked : ParkEvaluation::Unknown;
        }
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

    // Set by slew_to_target_async(); the force window covers the GOTO's start,
    // then the polled ":GU" (no 'N': the mount is slewing) its flight. A
    // rejected GOTO (last_slew_error_) is not in flight.
    bool own_goto_in_flight_locked() const { return goto_active_ && last_slew_error_.empty(); }

    // The gate the coordinate forms run before they touch the target: they
    // write it to the mount, which a refused slew must not.
    void check_equatorial_slew_allowed(const char* who) const {
        check_connected();
        ensure_not_parked(who);
        require_tracking_for_slew(who);
    }

    // Returns slew_error_epoch_ as read in its section (sync_to_pair(), #2093).
    uint64_t reset_position_offsets() {
        // One section: a pulse queued after it starts a drain this cancel cannot reach, and the cancelled drain's
        // reconciliation, which re-checks its stop reason under mutex_, cannot write offsets after they are zeroed.
        // pulse_start_mutex_ first: never between a PulseGuide's drain decision and its start (#2096).
        std::lock_guard<std::mutex> start_lock(pulse_start_mutex_);
        std::lock_guard<std::mutex> pulse_lock(pulse_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        pulse_queue_.clear();
        pulse_queue_end_ = std::chrono::steady_clock::time_point{};
        pulse_drain_active_ = false;
        pulse_slot_.cancel();
        ra_offset_hours_ = 0.0;
        dec_offset_deg_ = 0.0;
        pulse_guiding_end_ = clock_.now();
        snapshot_.write([](PolledFrame&) {});
        return slew_error_epoch_;
    }

    void ensure_not_parked(const char* operation) const {
        if (!connected_.load()) {
            return;
        }

        // Park transitions are always driven by our own park()/unpark() code,
        // which updates parked_cached_ immediately.  Use the cached value to
        // avoid mount round-trips that add ~500ms+ latency on Wi-Fi links.
        // If a fresh park_state_cached_ is available, prefer it; otherwise
        // fall back to parked_cached_ rather than querying the mount.
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = clock_.now();
            if (park_state_cached_.has_value() && (now - park_state_at_) <= kFastParkTtl) {
                if (park_state_cached_.value()) {
                    throw AlpacaException(std::string(operation) + " is not allowed while parked",
                                          AlpacaError::InvalidWhileParked);
                }
                return;
            }
            // No fresh park query cache — trust parked_cached_ which is kept
            // in sync by park(), unpark(), and evaluate_park_state().
            if (parked_cached_) {
                throw AlpacaException(std::string(operation) + " is not allowed while parked",
                                      AlpacaError::InvalidWhileParked);
            }
        }
    }

    // Returns false, having sent nothing more, once the body no longer owns the mount (open-astro#720): every wire
    // call goes through the send gate, and the site and UTC caches are written only while the body holds its claim.
    bool synchronize_mount_time_and_site_for_goto(util::OperationContext& ctx, std::uint64_t claim) {
        auto& protocol = protocol_;
        // open-astro#2419: the host clock goes into the mount only once it is trusted; untrusted, the GOTO keeps the
        // mount clock (the connect's, or a client's UTCDate) and still sends the site. Read before mutex_: the probe
        // asks the kernel.
        const bool host_clock_trusted = util::HostClockTrust::trusted();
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
                    } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch)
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

        if (!host_clock_trusted) return true;
        const auto now = std::chrono::system_clock::now();
        const int offset_minutes = 0;
        const TimeInfo info = from_utc_time_point(now, offset_minutes);
        if (!send_goto_locked(lock, claim, ctx, ":SMTI", [&] { protocol.set_time_info(info); })) {
            return false;
        }
        if (!connected_.load() || goto_claim_ != claim) return false;
        utc_offset_.set(now, clock_.now());
        timezone_offset_minutes_ = offset_minutes;
        timezone_valid_ = true;
        return true;
    }

    // Call without mutex_, including safety stops; match Connected without waiting on the wire.
    void check_connected(bool safety_stop = false) const {
        update_link_state();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked(safety_stop);
    }

    void check_connected_locked(bool safety_stop = false) const {
        if (!connected_.load() || !caches_ready_.load()) {
            throw AlpacaException("Telescope is not connected", AlpacaError::NotConnected);
        }
        if (!safety_stop) {
            const auto fault = link_fault_locked();
            if (!fault.empty()) throw AlpacaException(fault, AlpacaError::DriverException);
        }
    }

    // A GOTO, a MoveAxis, a Park or a FindHome this driver started is running. Under mutex_.
    bool own_command_moving_locked() const {
        return goto_active_ || manual_axis_slewing_[0] || manual_axis_slewing_[1] || park_command_active_ ||
               home_command_active_;
    }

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
                               : now - std::max(last_mandatory_at_, pulse_guiding_end_) >= util::kLinkStalenessBound);
        if (!transport_lost && !expired) return;
        loss_reason_ = link_fault_locked();
        if (loss_reason_.empty())
            loss_reason_ = transport_lost ? "ZWO mount transport lost" : "ZWO mount telemetry stalled for 30 s";
        // #2408 (#2396 AB-9): motion that was running when the link dropped is stopped by the next connect.
        // A stop still being checked counts: the mount may not have obeyed it.
        if (own_command_moving_locked() || abort_stops_sent_ > 0) relink_stop_pending_ = true;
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
        pulse_slot_.cancel();
        goto_slot_.cancel();
        clock_resync_slot_.cancel();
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
            if (frame.status && (goto_active_ || park_command_active_ || manual_axis_slewing_[0] ||
                                 manual_axis_slewing_[1] || slew_force_until_ > clock_.now())) {
                frame.status->at_home = false;
                frame.status->stop_or_tracking = false;
            }
        });
    }

    bool telemetry_paused() const {
        if (poll_pause_.load() || poll_stop_.load()) return true;
        std::lock_guard<std::mutex> lock(mutex_);
        return clock_.now() < pulse_guiding_end_;
    }

    void refresh_cached_values() const {
        update_link_state();
        if (!connected_.load() || poll_stop_.load()) return;
        auto& protocol = protocol_;
        const auto token = snapshot_.begin_poll();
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
            const auto now = clock_.now();
            // Frame, GOTO completion and Park evaluation must all use this mandatory sample's guard deadline.
            if (slew_force_until_ > *frame.mandatory_at) frame.status->stop_or_tracking = false;
            if (park_command_active_ || manual_axis_slewing_[0] || manual_axis_slewing_[1] ||
                !frame.status->stop_or_tracking) {
                frame.status->at_home = false;
            }
            if (!snapshot_.publish(token, frame)) return;
            cached_status_ = status;  // Control paths keep raw telemetry, not the guarded client frame.
            cached_equatorial_ = eq;
            cached_equatorial_at_ = now;
            tracking_state_cached_ = *frame.tracking;
            tracking_state_valid_ = true;
            tracking_state_at_ = now;
            last_mandatory_at_ = *frame.mandatory_at;
            restored = health_.on_reply();
            // Setup/retries are not arrival; after MS acceptance, completion still needs the final pair.
            if (!goto_setup_pending_ && status->stop_or_tracking && slew_force_until_ <= *frame.mandatory_at) {
                if (goto_active_) note_goto_landed_locked(*eq);
                goto_active_ = false;
                home_command_active_ = false;  // the same stopped sample past the force window ends a FindHome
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
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch)
                // Optional fallback failure leaves SideOfPier unavailable, not healthy or guessed.
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_.load() || token != snapshot_.begin_poll()) return;
        if (park_command_active_ && park_status == ParkStatus::Error) {
            park_failed_ = true;
            last_slew_error_ = "Park failed: mount reported a park error";
        }
        const auto evaluation = unpark_in_progress_
                                    ? ParkEvaluation::NotParked
                                    : evaluate_park_state_locked(park_status, status, *frame.mandatory_at);
        frame.parked = evaluation == ParkEvaluation::Parked || (!unpark_in_progress_ && parked_cached_);
        if (!snapshot_.publish(token, frame)) return;
        park_state_cached_ = frame.parked;
        park_state_at_ = *frame.mandatory_at;
    }

    void refresh_mount_time(bool only_if_unset = false) {
        std::uint64_t session;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (only_if_unset && utc_offset_.valid()) return;
            session = utc_session_;
        }
        const auto mount_time = protocol_.get_time_info();
        const auto utc = to_utc_time_point(mount_time);
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_.load() || poll_stop_.load() || session != utc_session_ ||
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
                // pulse_guiding_end_ is mutex_-guarded everywhere else; an
                // unlocked read here is torn against a concurrent pulse (M12).
                std::chrono::steady_clock::time_point pulse_end;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    pulse_end = pulse_guiding_end_;
                }
                if (poll_pause_.load() || clock_.now() < pulse_end) {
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
            if (!connected_.load()) protocol_.try_disconnect();
        });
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

    // The pulse drain body: sends the queued pulses in order. pulse_guide() starts it when it finds no drain running
    // (pulse_drain_active_); the drain clears that flag in the section where it finds the queue empty. A cancelled
    // drain (reset_position_offsets(), link loss, disconnect) or a superseded one leaves the queue and the flag to
    // whoever stopped or replaced it.
    void drain_pulses(util::OperationContext& ctx) {
        while (true) {
            PulseTask task;
            {
                std::lock_guard<std::mutex> lock(pulse_mutex_);
                if (ctx.stop_reason() != util::StopReason::None) return;
                if (pulse_queue_.empty()) {
                    pulse_drain_active_ = false;
                    return;
                }
                task = pulse_queue_.front();
                pulse_queue_.pop_front();
                pulse_task_end_ = clock_.now() + std::chrono::milliseconds(task.duration_ms);
            }
            run_pulse_task(task, ctx);
        }
    }

    void run_pulse_task(const PulseTask& task, util::OperationContext& ctx) {
        auto& protocol = protocol_;

        // A task popped before reset_position_offsets() cancelled the slot must not re-extend IsPulseGuiding or
        // send its :Mg after the reset; both checks run under mutex_, which the cancel holds (0006 Rule 3).
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (ctx.stop_reason() != util::StopReason::None) return;
            const auto now = clock_.now();
            const auto end = now + std::chrono::milliseconds(task.duration_ms) + kPulseGuideHold;
            if (end > pulse_guiding_end_) {
                pulse_guiding_end_ = end;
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
                if (!connected_.load() || ctx.stop_reason() != util::StopReason::None) return;
            }
            try {
                protocol.pulse_guide(task.direction, step);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("ZWO", "PulseGuide command failed: " + std::string(e.what()));
                break;
            }
            // One clock wait per step; a cancel wakes it at once.
            if (!ctx.wait_for(std::chrono::milliseconds(step))) return;
            remaining_ms -= step;
        }

        // Rebase the predictive offset against the mount's actual position.
        // The mount may or may not update its reported coordinates during pulse
        // guiding; reconciling here prevents double-counting (offset + actual
        // movement) without losing the prediction when coordinates don't update.
        if (ctx.stop_reason() == util::StopReason::None) {
            const auto token = snapshot_.begin_poll();
            try {
                // Best-effort reconciliation must not hold up the next queued pulse for a full link timeout.
                const EquatorialCoordinates eq = protocol.get_current_equatorial(250);
                std::lock_guard<std::mutex> lock(mutex_);
                if (!connected_.load() || ctx.stop_reason() != util::StopReason::None ||
                    token != snapshot_.begin_poll())
                    return;  // IsPulseGuiding uses the published deadline, not this body's hold.
                if (cached_equatorial_.has_value()) {
                    // Compute the expected final position from the pre-pulse base + offset.
                    double target_ra = std::fmod(cached_equatorial_->ra_hours + ra_offset_hours_, 24.0);
                    if (target_ra < 0.0) target_ra += 24.0;
                    const double target_dec = std::clamp(
                        cached_equatorial_->dec_degrees + dec_offset_deg_, -90.0, 90.0);
                    // Rebase: set offset so actual_pos + new_offset = expected_final.
                    ra_offset_hours_ = util::wrap_hour_angle(target_ra - eq.ra_hours);
                    dec_offset_deg_ = target_dec - eq.dec_degrees;
                }
                cached_equatorial_ = eq;
                cached_equatorial_at_ = clock_.now();
                snapshot_.write([&](PolledFrame& frame) { frame.equatorial = eq; });
            } catch (const std::exception&) {
                // A failed reconciliation is not a new measurement.
            }
        }

        // Only hold after the last queued task.  When multiple axes are
        // pulsed simultaneously (e.g. East + North), skipping the hold
        // between tasks prevents the total time from exceeding ConformU's
        // 6-second IsPulseGuiding timeout.
        bool more_queued = false;
        {
            std::lock_guard<std::mutex> lock(pulse_mutex_);
            more_queued = !pulse_queue_.empty();
        }
        if (!more_queued) static_cast<void>(ctx.wait_for(kPulseGuideHold));
    }

    // Stops the pulse drain and drops what it had queued. The pulse slot's reapers are the disconnect teardown,
    // connect (after it reaped the teardown) and the destructor, never two at once.
    void stop_pulse_drain() {
        // Never between a PulseGuide's drain decision and its start (#2096). The disconnect teardown body takes it here
        // too; that is safe because no pulse body takes it and pulse_guide() never waits on the teardown slot.
        std::lock_guard<std::mutex> start_lock(pulse_start_mutex_);
        pulse_slot_.cancel_all_and_join();
        std::lock_guard<std::mutex> lock(pulse_mutex_);
        pulse_queue_.clear();
        pulse_queue_end_ = std::chrono::steady_clock::time_point{};
        pulse_drain_active_ = false;
    }

    // open-astro#575: every clear of the stored slew failure (new initiator,
    // AbortSlew, reconnect) starts a new epoch; see slew_error_epoch_.
    void clear_last_slew_error_locked() {
        last_slew_error_.clear();
        park_failed_ = false;
        abort_stops_sent_ = 0;  // a newer command or a connect owns the motion: no AbortSlew is verified any more
        bound_stop_.reset();    // nor the slew bound's stop
        home_command_active_ = false;  // FindHome sets it again after its own clear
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

    // #2408 (#2396 AB-7): the GOTO this driver started came to rest. Farther than kSlewFarMissArcsec from its target
    // it failed, and Slewing raises it until the next motion command or a reconnect. The mount is at rest, so nothing
    // is sent. Under mutex_.
    void note_goto_landed_locked(const EquatorialCoordinates& at) const {
        if (!goto_accepted_at_ || goto_bound_claim_ != goto_claim_) return;
        goto_accepted_at_.reset();
        const double miss = separation_arcsec(at.ra_hours, at.dec_degrees, goto_bound_ra_, goto_bound_dec_);
        if (miss <= kSlewFarMissArcsec || !last_slew_error_.empty()) return;
        last_slew_error_ =
            "The slew failed: the mount stopped " + std::to_string(std::lround(miss)) + " arcsec from the target";
        ALPACA_LOG_WARN("ZWO", last_slew_error_);
    }

    // #2408 (#2396 AB-4, AB-8, AB-9): run by the poll loop after each poll, so each bound holds while no client polls.
    // It decides under mutex_, then acts under initiator_mutex_ (try_lock: a held lock waits for the next poll), the
    // lock every motion initiator holds, after deciding again: a command that came in between owns the motion.
    enum class BoundAction : std::uint8_t {
        None,
        GotoOverdue,
        AxisOverdue,
        AbortResend,
        AbortFailed,
        BoundStopResend,
        BoundStopFailed
    };

    BoundAction decide_bound_locked(int& axis) {
        const auto now = clock_.now();
        if (goto_active_ && !goto_setup_pending_ && goto_claim_ != 0 && goto_bound_claim_ == goto_claim_ &&
            goto_accepted_at_ && now - *goto_accepted_at_ >= kDefaultSlewTimeout) {
            return BoundAction::GotoOverdue;
        }
        if (bound_stop_) {
            std::optional<util::MotionStatusReading> status;
            if (cached_status_)
                status = util::MotionStatusReading{!cached_status_->stop_or_tracking, last_mandatory_at_};
            std::optional<util::PositionReading> position;
            if (cached_equatorial_) {
                position = util::PositionReading{{cached_equatorial_->ra_hours, cached_equatorial_->dec_degrees},
                                                 cached_equatorial_at_};
            }
            switch (bound_stop_->feed(now, status, position)) {
                case util::StopStep::Verified:
                    bound_stop_.reset();
                    break;
                case util::StopStep::Resend:
                    return BoundAction::BoundStopResend;
                case util::StopStep::Failed:
                    return BoundAction::BoundStopFailed;
                case util::StopStep::Wait:
                    break;
            }
        }
        for (int a = 0; a < 2; ++a) {
            if (manual_axis_slewing_[a] && now - axis_move_renewed_at_[a] >= kMaxMoveAxisDuration) {
                axis = a;
                return BoundAction::AxisOverdue;
            }
        }
        // Verified needs a status read taken after the last ":Q" had a full interval to act; with none yet, wait.
        // A read with no status is not evidence either way, so it waits too.
        if (abort_stops_sent_ > 0 && now >= abort_verify_at_ && last_mandatory_at_ >= abort_verify_at_ &&
            cached_status_) {
            if (cached_status_->stop_or_tracking) {
                abort_stops_sent_ = 0;
                return BoundAction::None;
            }
            return abort_stops_sent_ < kAbortStopRounds ? BoundAction::AbortResend : BoundAction::AbortFailed;
        }
        return BoundAction::None;
    }

    void enforce_motion_bounds() {
        int axis = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (decide_bound_locked(axis) == BoundAction::None) return;
        }
        // try_lock, as the host clock re-sync body does: a Park or another initiator holding it across its wire time
        // keeps the poll running, and the bound is decided again on the next poll.
        std::unique_lock<std::mutex> initiator_lock(initiator_mutex_, std::try_to_lock);
        if (!initiator_lock.owns_lock()) return;
        BoundAction action = BoundAction::None;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_.load()) return;
            action = decide_bound_locked(axis);
        }
        try {
            switch (action) {
                case BoundAction::None:
                    return;
                case BoundAction::GotoOverdue: {
                    fence_goto();
                    protocol_.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    goto_accepted_at_.reset();  // this GOTO's bound is spent
                    bound_stop_.emplace(clock_.now());  // #2408: checked and sent again (util::StopVerifier)
                    last_slew_error_ =
                        "The slew did not end within " +
                        std::to_string(std::chrono::duration_cast<std::chrono::minutes>(kDefaultSlewTimeout).count()) +
                        " min; the driver stopped it";
                    slew_force_until_ = std::chrono::steady_clock::time_point{};
                    write_frame_locked();
                    ALPACA_LOG_WARN("ZWO", last_slew_error_);
                    return;
                }
                case BoundAction::AxisOverdue: {
                    bool other_axis_jogging = false;
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        other_axis_jogging = manual_axis_slewing_[1 - axis];
                    }
                    // The same stops as MoveAxis(axis, 0).
                    if (axis == 0) {
                        protocol_.stop_move_east();
                        protocol_.stop_move_west();
                    } else {
                        protocol_.stop_move_north();
                        protocol_.stop_move_south();
                    }
                    if (!other_axis_jogging) protocol_.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    manual_axis_slewing_[axis] = false;
                    // As MoveAxis(axis, 0) hands it over: a later jog saves none while the other axis holds one
                    // (#3409).
                    const int other = 1 - axis;
                    if (manual_axis_slewing_[other] && !manual_axis_tracking_restore_[other].has_value()) {
                        manual_axis_tracking_restore_[other] = manual_axis_tracking_restore_[axis];
                    }
                    manual_axis_tracking_restore_[axis] = std::nullopt;
                    last_slew_error_ = "MoveAxis on axis " + std::to_string(axis) + " ran " +
                                       std::to_string(kMaxMoveAxisDuration.count()) +
                                       " s with no new MoveAxis; the driver stopped it";
                    write_frame_locked();
                    ALPACA_LOG_INFO("ZWO", last_slew_error_);  // a client can cause it: decision 0007 rule 9
                    return;
                }
                case BoundAction::AbortResend: {
                    protocol_.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    ++abort_stops_sent_;
                    abort_verify_at_ = clock_.now() + kAbortVerifyInterval;
                    ALPACA_LOG_WARN("ZWO", "AbortSlew: the mount still reports motion; sending :Q again");
                    return;
                }
                case BoundAction::BoundStopResend: {
                    protocol_.abort_motion();
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (bound_stop_) bound_stop_->stop_resent(clock_.now());
                    ALPACA_LOG_WARN("ZWO", "Slew bound: the mount still reports motion; sending :Q again");
                    return;
                }
                case BoundAction::BoundStopFailed: {
                    std::lock_guard<std::mutex> lock(mutex_);
                    bound_stop_.reset();
                    last_slew_error_ = util::kStopNotVerifiedText;
                    write_frame_locked();
                    ALPACA_LOG_ERROR("ZWO", last_slew_error_);
                    return;
                }
                case BoundAction::AbortFailed: {
                    std::lock_guard<std::mutex> lock(mutex_);
                    abort_stops_sent_ = 0;
                    last_slew_error_ = "AbortSlew: the mount still reports motion after " +
                                       std::to_string(kAbortStopRounds) + " stops";
                    write_frame_locked();
                    ALPACA_LOG_ERROR("ZWO", last_slew_error_);
                    return;
                }
            }
        } catch (const std::exception& e) {
            // The next poll decides again; a stop that never reaches the mount keeps the bound due.
            ALPACA_LOG_ERROR("ZWO", std::string("Could not stop the mount for a motion bound: ") + e.what());
        }
    }

    // #2408: Park and FindHome take over from a jog the client left running, as SlewAsync and AbortSlew do, so the
    // MoveAxis dead-man and refuse_while_moving() no longer act on it. The jogging axes get their directional stops
    // first (no ":Q", which would also stop what the command starts next), so the command does not start under a jog.
    // Under initiator_mutex_.
    void clear_jog_for_initiator() {
        std::array<bool, 2> jogging{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            jogging = manual_axis_slewing_;
            manual_axis_slewing_[0] = false;
            manual_axis_slewing_[1] = false;
            manual_axis_tracking_restore_[0] = std::nullopt;
            manual_axis_tracking_restore_[1] = std::nullopt;
        }
        if (jogging[0]) {
            protocol_.stop_move_east();
            protocol_.stop_move_west();
        }
        if (jogging[1]) {
            protocol_.stop_move_north();
            protocol_.stop_move_south();
        }
    }

    void fence_goto() {
        std::unique_lock<std::mutex> lock(mutex_);
        if (goto_claim_ != 0 && goto_setup_pending_) {
            slew_force_until_ = std::chrono::steady_clock::time_point{};
            poll_pause_.store(false);
        }
        goto_active_ = false;
        goto_setup_pending_ = false;
        goto_claim_ = 0;
        goto_slot_.cancel();
        goto_send_cv_.notify_all();
        goto_send_cv_.wait(lock, [this] { return goto_sends_in_flight_ == 0; });
    }

    // Under set_connected_mutex_ and no other driver lock: starts a host clock re-sync for a connected mount with a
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
    // from set_connected()'s exit once it released set_connected_mutex_, and from the hook right after it set the
    // flag. Whoever touches the lock last sees the flag: a failed try_lock means a newer holder, whose own exit looks
    // again. Never waits for the lock. `from_set_connected` only feeds the test seam.
    void pick_up_pending_clock_resync(bool from_set_connected) noexcept {
        try {
            if (from_set_connected && clock_resync_hook_) clock_resync_hook_("released");  // test seam, no lock held
        } catch (...) {  // NOLINT(bugprone-empty-catch): a test seam must not escape a destructor
        }
        if (!clock_resync_pending_.load()) return;
        std::unique_lock<std::mutex> transition(set_connected_mutex_, std::try_to_lock);
        if (!transition.owns_lock()) return;
        if (!clock_resync_pending_.exchange(false)) return;
        start_clock_resync_locked("Host clock changed during a connect or disconnect");
    }

    // Under mutex_: motion the driver tracks -- a jog, a GOTO it started (until a status read shows it stopped or it
    // failed), a Park, a FindHome or GOTO force window, a pulse (queued or running, plus its hold), or a polled
    // ":GU" that says the mount slews (the same view as Slewing, which covers a FindHome past its force window).
    bool driver_motion_active_locked() const {
        const auto now = clock_.now();
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1] || own_goto_in_flight_locked() || park_command_active_ ||
            slew_force_until_ > now || pulse_guiding_end_ > now)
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
    void set_clock_resync_hook_for_testing(std::function<void(std::string_view)> hook) {
        clock_resync_hook_ = std::move(hook);
    }
    void set_goto_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        goto_slot_.set_spawn_for_testing(std::move(spawn));
    }
    void set_teardown_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        teardown_slot_.set_spawn_for_testing(std::move(spawn));
    }
    void set_goto_send_hook_for_testing(std::function<void(std::string_view)> hook) {
        goto_send_hook_ = std::move(hook);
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
    // Serializes target writes through CM/MS and PulseGuide's queue section (its epoch bump, #2093), never held across
    // a join or a driver wait; getters never take it. Order: after pulse_start_mutex_, before pulse_mutex_, the
    // protocol wrapper's mutex and mutex_.
    std::mutex target_write_mutex_;
    // Serialises every site write to the mount: the latitude/longitude setters, and the connect's site apply,
    // read-back and re-send. No getter takes it. Order: set_connected_mutex_, then this, then the protocol
    // wrapper's mutex, then mutex_.
    std::mutex site_write_mutex_;
    bool client_disagreement_warned_ = false;  // open-astro#409, re-armed on connect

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
    mutable int tracking_rate_cached_;
    mutable bool tracking_rate_valid_;
    mutable bool tracking_state_cached_;
    mutable bool tracking_state_valid_;
    mutable std::chrono::steady_clock::time_point tracking_state_at_;
    mutable std::optional<EquatorialCoordinates> cached_equatorial_;
    mutable std::optional<StatusInfo> cached_status_;
    mutable std::optional<bool> park_state_cached_;
    mutable std::chrono::steady_clock::time_point cached_equatorial_at_;
    mutable std::chrono::steady_clock::time_point park_state_at_;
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
    std::array<std::optional<bool>, 2> manual_axis_tracking_restore_;
    std::chrono::steady_clock::time_point slew_force_until_;
    // A GOTO this driver started may still be in flight (open-astro#1274):
    // see own_goto_in_flight_locked(). Under mutex_.
    mutable bool goto_active_ = false;
    bool goto_setup_pending_ = false;  // mutex_: retries remain setup until MS succeeds
    // #2408: what the poll loop's bounds read (enforce_motion_bounds(), the landing check), all under mutex_. The
    // accepted GOTO's claim, the time ":MS" was accepted (empty while no GOTO bound runs) and its target.
    mutable std::uint64_t goto_bound_claim_ = 0;
    mutable std::optional<std::chrono::steady_clock::time_point> goto_accepted_at_;
    double goto_bound_ra_ = 0.0;
    double goto_bound_dec_ = 0.0;
    // The last non-zero MoveAxis per axis: the dead-man runs from it.
    std::array<std::chrono::steady_clock::time_point, 2> axis_move_renewed_at_{};
    // The ":Q" sent by the AbortSlew being verified (0 while none is) and when the next check is due.
    int abort_stops_sent_ = 0;
    // The slew bound's ":Q", checked and resent on the poll (#2408); empty when none is being verified.
    std::optional<util::StopVerifier> bound_stop_;
    std::chrono::steady_clock::time_point abort_verify_at_{};
    // A link that dropped while a GOTO or a MoveAxis ran: the next connect stops the mount first (#2396 AB-9).
    mutable bool relink_stop_pending_ = false;
    // A FindHome this driver started that the poll has not yet seen end (refuse_while_moving()).
    mutable bool home_command_active_ = false;
    // open-astro#575: an async slew that fails AFTER the initiator returned
    // (mount rejects the GOTO, logged and forgotten by the setup body) used
    // to leave Slewing read FALSE once slew_force_until_ expired --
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
    std::chrono::steady_clock::time_point pulse_guiding_end_;
    // open-astro#2096: pulse_guide() holds it across its queue section and pulse_slot_.start();
    // reset_position_offsets() and stop_pulse_drain() (the teardown, connect, destructor) take it first. Order: after
    // initiator_mutex_ and set_connected_mutex_, before target_write_mutex_ and pulse_mutex_. Of the slot bodies only
    // the disconnect teardown takes it (through stop_pulse_drain()); no pulse body, getter or fence does, and
    // pulse_guide() never waits on the teardown slot, so holding it across start() or the drain join cannot deadlock.
    // A teardown can wait behind a PulseGuide's start() (its 2 s stale-body bound).
    std::mutex pulse_start_mutex_;
    mutable std::mutex pulse_mutex_;
    std::deque<PulseTask> pulse_queue_;
    bool pulse_drain_active_ = false;  // pulse_mutex_: a drain body runs and will take a queued task
    // pulse_mutex_: the end of the task the drain last took, set when it pops it, and to now when a new drain starts
    // (#2095 redundant connect); a cancelled or failed task's end is therefore never read by a later drain.
    std::chrono::steady_clock::time_point pulse_task_end_;
    // Serializes set_connected() bodies (sync PUT / async task / refresh) and
    // the destructor's reaps, so the poll, pulse, GOTO and teardown slots'
    // start/reap and their stop flags can never interleave between two
    // bodies. Taken after the base pending-disconnect gates; never taken by
    // any body.
    std::mutex set_connected_mutex_;
    std::chrono::steady_clock::time_point pulse_queue_end_;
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
    mutable std::condition_variable goto_send_cv_;
    // Orders initiators (open-astro#2073): SlewAsync holds it across the claim and goto_slot_.start(); Park, FindHome,
    // MoveAxis and AbortSlew from before fence_goto() until their own command is sent, so no GOTO claims in between.
    // Lock order: first, then pulse_start_mutex_, target_write_mutex_, pulse_mutex_, the protocol mutex and mutex_
    // last. Not a state lock: no getter takes it, so it may be held across wire I/O. Never taken by a body,
    // fence_goto(), a getter or set_connected(), except the host clock re-sync body (run_clock_resync()) and the poll
    // body's motion bounds (enforce_motion_bounds(), #2408), which only try_lock it and so never wait for it.
    std::mutex initiator_mutex_;
    std::function<void(std::string_view)> goto_send_hook_;  // test seam; set before the first slew
    std::function<void(std::string_view)> initiator_hook_;  // test seam; set before connecting
    util::OperationGeneration goto_generation_;
    util::OperationGeneration pulse_generation_;
    util::OperationGeneration teardown_generation_;
    util::OperationGeneration clock_resync_generation_;
    // open-astro#2419: a host clock change on_host_clock_changed() saw while set_connected_mutex_ was held.
    std::atomic<bool> clock_resync_pending_{false};
    std::function<void(std::string_view)> clock_resync_hook_;  // test seam; set before connecting
    // Declared last, so they are destroyed (and join) before any member their bodies touch; the teardown slot
    // first, because its body joins the pulse slot.
    mutable util::AsyncOperation goto_slot_{"ZWO SlewToTargetAsync", goto_generation_, clock_};
    mutable util::AsyncOperation pulse_slot_{"ZWO PulseGuide", pulse_generation_, clock_};
    util::AsyncOperation teardown_slot_{"ZWO disconnect", teardown_generation_, clock_};
    // open-astro#2419: the host clock re-sync (run_clock_resync()); started and joined under set_connected_mutex_.
    mutable util::AsyncOperation clock_resync_slot_{"ZWO clock re-sync", clock_resync_generation_, clock_};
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

void set_goto_send_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_goto_send_hook_for_testing(std::move(hook));
    }
}

void set_initiator_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_initiator_hook_for_testing(std::move(hook));
    }
}

void set_clock_resync_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook) {
    if (auto* zwo = dynamic_cast<ZWOTelescopeDriver*>(&driver)) {
        zwo->set_clock_resync_hook_for_testing(std::move(hook));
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
