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

// The remotealpaca Telescope proxied device (decision 0023, issue #1753 slice 5, #2710) over UpstreamProxy
// (upstream_proxy.h), which holds every rule it shares with the other proxied devices. What is the Telescope's own
// stays here:
//
// - The frame (decision 0010): RightAscension, Declination, Altitude, Azimuth, SiderealTime, UTCDate, Slewing,
//   Tracking, AtPark, AtHome, SideOfPier and IsPulseGuiding, twelve GETs per poll (eleven where the upstream's
//   CanPulseGuide is false: IsPulseGuiding is then not implemented, and not asked). They are clocks: SiderealTime is
//   served advanced by the frame's age, UTCDate through util::UtcOffset anchored where it was read (decision 0014).
//   While this server's RightAscensionRate or DeclinationRate offset runs, RightAscension and Declination serve the
//   rate-offset model (util/rate_offset_model.h, #2923): the frame's position plus the offsets times its age.
//   Altitude and Azimuth then move with that position (#2968).
// - What the Connect reads once (Settings): the capabilities, CanMoveAxis and AxisRates per axis, the alignment, the
//   optics, the site, the rates, the targets, DoesRefraction and SlewSettleTime. They change only by a write, so this
//   server's writes write them through; a change another client makes upstream shows at the next Connect.
// - The commands, forwarded in the command slot in caller order. A command refuses in the gate's order: argument
//   (InvalidValue, judged here for the ranges every telescope shares), connected, link fault; the upstream judges the
//   rest (parked, Tracking, its own ranges), and its error passes through. AbortSlew and MoveAxis(axis, 0) are
//   forwarded even while the link is faulted.
// - The synchronous slews (SlewToCoordinates, SlewToTarget, SlewToAltAz) are deprecated in ITelescopeV4, and an
//   Alpaca mount should not implement them: they answer NotImplemented and CanSlew and CanSlewAltAz read false. A
//   synchronous slew forwarded would also outlast the 5 s per-call timeout.
// - The motion guards that fit a proxy (util/motion_guards.h): a MoveAxis this server sent is capped at
//   util::kMaxMoveAxisDuration by a verified stop in that axis's own slot (util::run_verified_stop), because the
//   upstream may cap nothing (the simulators, a COM driver behind ASCOM Remote); and a Connect after a link lost while
//   this server's GoTo, Park, FindHome or MoveAxis ran, or after a cap's stop that no check verified (#4421), stops
//   the mount first (util::RelinkMotionStop). The slew deadline, the landing gate and the sync bound are the upstream
//   driver's: the upstream runs the slew and keeps the pointing model.

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/alpaca_errors.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/rate_offset_model.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/telescope_command_gate.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/remotealpaca/remote_alpaca_client.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "upstream_proxy.h"

namespace alpacacore::vendor::remotealpaca {

namespace {

using detail::Answer;
using detail::answer_of;
using detail::number_text;
using TimePoint = std::chrono::system_clock::time_point;
using TaskTime = util::TaskClock::clock::time_point;
using RateRanges = std::vector<std::pair<double, double>>;

// Every Alpaca telescope is at least an ITelescopeV3 (Alpaca began with Platform 6). Its members are the ones this
// driver forwards; V4 added only Connect, Disconnect, Connecting and DeviceState, which this server answers itself.
// An older upstream has no Alpaca member set to map, so the Connect refuses it.
constexpr int kFirstSupportedVersion = 3;
constexpr int kAxes = 3;
constexpr double kSiderealPerSolar = 1.00273790935;

// The argument checks every telescope shares (the gate's universal ranges): no bound of the upstream's own is known
// here, so a PulseGuide takes the default bound and the upstream judges a MoveAxis rate.
util::TelescopeCommandLimits command_limits() {
    util::TelescopeCommandLimits limits;
    limits.pulse_guide_max_ms = kDefaultMaxPulseGuideMs;
    limits.guide_rate_ra_min = 0.0;
    limits.guide_rate_dec_min = 0.0;
    limits.tracking_rate_max = 3;      // DriveRates: sidereal, lunar, solar, King
    limits.stop_checks_fault = false;  // MoveAxis(axis, 0) is forwarded while the link is faulted
    return limits;
}

const util::TelescopeCommandLimits kLimits = command_limits();

// The polled frame (decision 0010): what the upstream answered for each member that changes while connected.
struct Frame {
    Answer<double> right_ascension;
    Answer<double> declination;
    TaskTime position_at{};  // when the upstream answered RightAscension: the rate-offset model's anchor time
    Answer<double> altitude;
    Answer<double> azimuth;
    Answer<double> sidereal_time;
    Answer<util::UtcOffset> utc_date;  // the upstream's UTCDate, anchored on the task clock where it was read
    Answer<bool> slewing;
    Answer<bool> tracking;
    Answer<bool> at_park;
    Answer<bool> at_home;
    Answer<int> side_of_pier;
    Answer<bool> is_pulse_guiding;
};

using Proxy = detail::UpstreamProxy<Frame>;

// What the Connect reads once, each a value or the upstream's error; this server's writes write them through.
struct Settings {
    Answer<bool> can_find_home;
    Answer<bool> can_park;
    Answer<bool> can_pulse_guide;
    Answer<bool> can_set_declination_rate;
    Answer<bool> can_set_guide_rates;
    Answer<bool> can_set_park;
    Answer<bool> can_set_pier_side;
    Answer<bool> can_set_right_ascension_rate;
    Answer<bool> can_set_tracking;
    Answer<bool> can_slew_alt_az_async;
    Answer<bool> can_slew_async;
    Answer<bool> can_sync;
    Answer<bool> can_sync_alt_az;
    Answer<bool> can_unpark;
    std::array<Answer<bool>, kAxes> can_move_axis;
    std::array<Answer<RateRanges>, kAxes> axis_rates;
    Answer<int> alignment_mode;
    Answer<int> equatorial_system;
    Answer<double> aperture_area;
    Answer<double> aperture_diameter;
    Answer<double> focal_length;
    Answer<bool> does_refraction;
    Answer<int> slew_settle_time;
    Answer<double> site_latitude;
    Answer<double> site_longitude;
    Answer<double> site_elevation;
    Answer<int> tracking_rate;
    Answer<std::vector<int>> tracking_rates;
    Answer<double> right_ascension_rate;
    Answer<double> declination_rate;
    Answer<double> guide_rate_right_ascension;
    Answer<double> guide_rate_declination;
    Answer<double> target_right_ascension;
    Answer<double> target_declination;
};

template <class T>
Answer<T> set_to(T value) {
    return {std::move(value), 0, {}};
}

// The upstream's UTCDate, ISO 8601 "YYYY-MM-DDTHH:MM:SS[.fraction][Z]" (the Alpaca form), or nullopt; a date the
// calendar does not have (2026-02-31) is nullopt too.
std::optional<TimePoint> parse_utc(const std::string& text) {
    int year = 0;
    int month = 0;
    int day = 0;
    int hour = 0;
    int minute = 0;
    int second = 0;
    int consumed = 0;
    if (std::sscanf(text.c_str(), "%4d-%2d-%2dT%2d:%2d:%2d%n", &year, &month, &day, &hour, &minute, &second,
                    &consumed) != 6 ||
        month < 1 || day < 1 || hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 60) {
        return std::nullopt;
    }
    const std::chrono::year_month_day date{std::chrono::year{year}, std::chrono::month{static_cast<unsigned>(month)},
                                           std::chrono::day{static_cast<unsigned>(day)}};
    if (!date.ok()) return std::nullopt;
    std::size_t at = static_cast<std::size_t>(consumed);
    std::chrono::nanoseconds fraction{0};
    if (at < text.size() && text[at] == '.') {
        long long scale = 100000000;
        for (++at; at < text.size() && std::isdigit(static_cast<unsigned char>(text[at])) != 0; ++at) {
            fraction += std::chrono::nanoseconds(static_cast<long long>(text[at] - '0') * scale);
            scale /= 10;
        }
    }
    if (at < text.size() && (text[at] == 'Z' || text[at] == 'z')) ++at;
    if (at != text.size() || year < 1678 || year > 2261) return std::nullopt;  // TimePoint's int64 ns span (#3215)
    const auto time = std::chrono::hours(hour) + std::chrono::minutes(minute) + std::chrono::seconds(second) + fraction;
    return std::chrono::sys_days(date) + std::chrono::duration_cast<TimePoint::duration>(time);
}

const char* on_off(bool value) { return value ? "True" : "False"; }

class RemoteAlpacaTelescopeDriver final : public TelescopeDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    RemoteAlpacaTelescopeDriver(int device_number, const RemoteDeviceConfig& config,
                                std::shared_ptr<util::HttpClient> http, ServerAddressSource self,
                                util::TaskClock& clock)
        : AsyncConnectable(detail::kComponent),
          device_number_(device_number),
          // ITelescopeV4 is the first Telescope with Connect; an ITelescopeV3 upstream gets Connected=true.
          proxy_({"telescope", "Telescope", 4, [this] { return sample(); }}, config, std::move(http), std::move(self),
                 clock) {
        for (int axis = 0; axis < kAxes; ++axis) {
            move_axis_cap_[axis] =
                std::make_unique<util::AsyncOperation>("remotealpaca MoveAxis cap " + std::to_string(axis),
                                                       cap_generation_[static_cast<std::size_t>(axis)], clock);
        }
        proxy_.set_command_waiting_hook([this] { seams_.command_waiting(); });
        proxy_.set_disconnect_hook([this] { seams_.disconnect(); });
        seams_.command_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { proxy_.set_command_spawn_for_testing(std::move(spawn)); });
        seams_.move_axis_cap_spawn.bind_sink([this](const util::TestSpawn::Spawn& spawn) {
            for (auto& cap : move_axis_cap_) cap->set_spawn_for_testing(spawn);
        });
    }

    ~RemoteAlpacaTelescopeDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members the task touches die.
        shutdown_connection();
        stop_move_axis_caps();
        proxy_.stop();
        stop_jogs_at_removal();
    }

    int get_device_number() const override { return device_number_; }

    // Once a Connect has read them: the brand and the upstream's Name (decision 0024), and the upstream's Description.
    std::string get_name() const override { return proxy_.name(); }
    std::string get_description() const override { return proxy_.description(); }
    DeviceType get_device_type() const override { return DeviceType::Telescope; }
    std::string fallback_unique_id() const override { return "REMOTEALPACA_TEL_" + std::to_string(device_number_); }
    std::string get_driver_info() const override { return "AlpacaCore Remote Alpaca Telescope Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 4; }  // ITelescopeV4 (Platform 7)

    // A loss the module latched (a frame or a fault past the bound) reads false at once, before on_lost() runs.
    bool get_connected() const override { return proxy_.connected_flag().load() && !proxy_.link_lost(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    // Decision 0009 rule 5: the latched fault, or after a loss the reason it was lost, kept until the next Connect or
    // Disconnect.
    std::string get_link_fault() const override { return proxy_.link_fault(); }

    void set_connected(bool connected) override {
        // Issue #528: the connect makes HTTP calls, so a sync disconnect must not slip in between its checks and its
        // store. Guards set_connected() against set_connected() only; no getter takes it.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (!connected && record_disconnect_if_connect_in_flight(proxy_.connected_flag().load())) {
            return;
        }
        if (connected && consume_pending_disconnect(get_connected())) {
            return;
        }
        if (connected && get_connected()) {
            return;  // idempotent: connected, and the poll is running
        }
        std::optional<Proxy::DisconnectScope> disconnecting;
        if (!connected) {
            // From here no command but a stop sends its PUT (checked_put()), and the jog stops queue behind any
            // move already running (they are a command), so a move that raced this Disconnect is stopped too; the caps
            // are joined after the stops, so a cap such a move started is joined as well.
            disconnecting.emplace(proxy_);
            stop_jogs_before_disconnect();
        }
        // The caps of the session that ends: a cap's stop runs as a command, which no Connect or Disconnect waits for
        // under a lock the cap needs.
        stop_move_axis_caps();
        end_motion_session();
        if (connected) {
            proxy_.connect([this] { return read_settings(); });
        } else {
            proxy_.disconnect();
        }
    }

    // ── Capabilities: read at Connect; while disconnected the last Connect's answer, false before any ───────────

    bool get_can_find_home() const override { return can(&Settings::can_find_home); }
    bool get_can_park() const override { return can(&Settings::can_park); }
    bool get_can_pulse_guide() const override { return can(&Settings::can_pulse_guide); }
    bool get_can_set_declination_rate() const override { return can(&Settings::can_set_declination_rate); }
    bool get_can_set_guide_rates() const override { return can(&Settings::can_set_guide_rates); }
    bool get_can_set_park() const override { return can(&Settings::can_set_park); }
    bool get_can_set_pier_side() const override { return can(&Settings::can_set_pier_side); }
    bool get_can_set_right_ascension_rate() const override { return can(&Settings::can_set_right_ascension_rate); }
    bool get_can_set_tracking() const override { return can(&Settings::can_set_tracking); }
    bool get_can_slew_alt_az_async() const override { return can(&Settings::can_slew_alt_az_async); }
    bool get_can_slew_async() const override { return can(&Settings::can_slew_async); }
    bool get_can_sync() const override { return can(&Settings::can_sync); }
    bool get_can_sync_alt_az() const override { return can(&Settings::can_sync_alt_az); }
    bool get_can_unpark() const override { return can(&Settings::can_unpark); }
    // The synchronous slews are not proxied (ITelescopeV4: an Alpaca mount returns false).
    bool get_can_slew() const override { return false; }
    bool get_can_slew_alt_az() const override { return false; }

    bool get_can_move_axis(int axis) const override {
        validate_axis(axis, "CanMoveAxis");
        return proxy_.with_state([this, axis](const Proxy::State&) {
            const Answer<bool>& answer = settings_.can_move_axis[static_cast<std::size_t>(axis)];
            if (!proxy_.connected()) return answer.value.value_or(false);
            return answer.get();
        });
    }

    std::pair<double, double> get_axis_rate_range(int axis) const override {
        const RateRanges ranges = get_axis_rate_ranges(axis);
        return ranges.empty() ? std::pair<double, double>{0.0, 0.0} : ranges.front();
    }

    std::vector<std::pair<double, double>> get_axis_rate_ranges(int axis) const override {
        validate_axis(axis, "AxisRates");
        return setting([axis](const Settings& s) { return s.axis_rates[static_cast<std::size_t>(axis)].get(); });
    }

    // ── Read at Connect, written through by this server's writes; static while faulted ────────────────────────

    AlignmentMode get_alignment_mode() const override {
        const int mode = setting([](const Settings& s) { return s.alignment_mode.get(); });
        if (mode < 0 || mode > 2) {
            throw AlpacaException("Upstream AlignmentMode " + std::to_string(mode) + " is not an ASCOM AlignmentModes",
                                  AlpacaError::DriverException);
        }
        return static_cast<AlignmentMode>(mode);
    }

    EquatorialSystem get_equatorial_system() const override {
        const int system = setting([](const Settings& s) { return s.equatorial_system.get(); });
        if (system < 0 || system > 4) {
            throw AlpacaException(
                "Upstream EquatorialSystem " + std::to_string(system) + " is not an ASCOM EquatorialCoordinateType",
                AlpacaError::DriverException);
        }
        return static_cast<EquatorialSystem>(system);
    }

    double get_aperture_area() const override {
        return setting([](const Settings& s) { return s.aperture_area.get(); });
    }
    double get_aperture_diameter() const override {
        return setting([](const Settings& s) { return s.aperture_diameter.get(); });
    }
    double get_focal_length() const override {
        return setting([](const Settings& s) { return s.focal_length.get(); });
    }

    // Config injection, not ASCOM members: the optics are the upstream's, and this vendor's config has none.
    void set_aperture_diameter(double) override {
        throw AlpacaException("The optics of a Remote Alpaca telescope are the upstream's",
                              AlpacaError::NotImplemented);
    }
    void set_focal_length(double) override {
        throw AlpacaException("The optics of a Remote Alpaca telescope are the upstream's",
                              AlpacaError::NotImplemented);
    }

    bool get_does_refraction() const override {
        return setting([](const Settings& s) { return s.does_refraction.get(); });
    }
    void set_does_refraction(bool value) override {
        write_setting("doesrefraction", {{"DoesRefraction", on_off(value)}},
                      [value](Settings& s) { s.does_refraction = set_to(value); });
    }

    int get_slew_settle_time() const override {
        return setting([](const Settings& s) { return s.slew_settle_time.get(); });
    }
    // The client's value, kept by the upstream: not refused while the link is faulted (the call itself may fail).
    void set_slew_settle_time(int seconds) override {
        if (seconds < 0) {
            throw AlpacaException("SlewSettleTime must be 0 or more seconds", AlpacaError::InvalidValue);
        }
        proxy_.require_connected();
        run([this, seconds](util::OperationContext& ctx) {
            proxy_.checked_put("slewsettletime", {{"SlewSettleTime", std::to_string(seconds)}});
            store(ctx, [seconds](Settings& s) { s.slew_settle_time = set_to(seconds); });
        });
    }

    double get_site_latitude() const override {
        return setting([](const Settings& s) { return s.site_latitude.get(); });
    }
    void set_site_latitude(double degrees) override {
        util::validate_latitude(degrees);
        write_setting("sitelatitude", {{"SiteLatitude", number_text(degrees)}},
                      [degrees](Settings& s) { s.site_latitude = set_to(degrees); });
    }

    double get_site_longitude() const override {
        return setting([](const Settings& s) { return s.site_longitude.get(); });
    }
    void set_site_longitude(double degrees) override {
        util::validate_longitude(degrees);
        write_setting("sitelongitude", {{"SiteLongitude", number_text(degrees)}},
                      [degrees](Settings& s) { s.site_longitude = set_to(degrees); });
    }

    double get_site_elevation() const override {
        return setting([](const Settings& s) { return s.site_elevation.get(); });
    }
    void set_site_elevation(double meters) override {
        if (!std::isfinite(meters) || meters < -300.0 || meters > 10000.0) {
            throw AlpacaException("SiteElevation must be in range -300 to 10000 meters", AlpacaError::InvalidValue);
        }
        write_setting("siteelevation", {{"SiteElevation", number_text(meters)}},
                      [meters](Settings& s) { s.site_elevation = set_to(meters); });
    }

    int get_tracking_rate() const override {
        return setting([](const Settings& s) { return s.tracking_rate.get(); });
    }
    void set_tracking_rate(int rate) override {
        util::check_tracking_rate_arguments(kLimits, rate);
        write_offset_setting("trackingrate", {{"TrackingRate", std::to_string(rate)}},
                             [rate](Settings& s) { s.tracking_rate = set_to(rate); });
    }

    std::vector<int> get_tracking_rates() const override {
        return setting([](const Settings& s) { return s.tracking_rates.get(); });
    }

    double get_right_ascension_rate() const override {
        return setting([](const Settings& s) { return s.right_ascension_rate.get(); });
    }
    void set_right_ascension_rate(double rate) override {
        util::check_rate_offset_arguments(kLimits, util::RateOffsetAxis::RightAscension, rate);
        write_offset_setting("rightascensionrate", {{"RightAscensionRate", number_text(rate)}},
                             [rate](Settings& s) { s.right_ascension_rate = set_to(rate); });
    }

    double get_declination_rate() const override {
        return setting([](const Settings& s) { return s.declination_rate.get(); });
    }
    void set_declination_rate(double rate) override {
        util::check_rate_offset_arguments(kLimits, util::RateOffsetAxis::Declination, rate);
        write_offset_setting("declinationrate", {{"DeclinationRate", number_text(rate)}},
                             [rate](Settings& s) { s.declination_rate = set_to(rate); });
    }

    GuideRate get_guide_rate() const override {
        return setting([](const Settings& s) {
            return GuideRate{s.guide_rate_right_ascension.get(), s.guide_rate_declination.get()};
        });
    }
    // Each axis is its own upstream member, so a write of one never writes the other back (#2465).
    void set_guide_rate(const GuideRate& rate) override {
        util::check_guide_rate_arguments(kLimits, util::GuideRateAxis::RightAscension, rate.ra);
        util::check_guide_rate_arguments(kLimits, util::GuideRateAxis::Declination, rate.dec);
        require_frame();
        run([this, rate](util::OperationContext& ctx) {
            proxy_.checked_put("guideraterightascension", {{"GuideRateRightAscension", number_text(rate.ra)}});
            store(ctx, [rate](Settings& s) { s.guide_rate_right_ascension = set_to(rate.ra); });
            // The second half of a command the upstream has begun to take: not checked again.
            proxy_.client().put("guideratedeclination", {{"GuideRateDeclination", number_text(rate.dec)}});
            store(ctx, [rate](Settings& s) { s.guide_rate_declination = set_to(rate.dec); });
        });
    }
    void set_guide_rate_right_ascension(double value) override {
        util::check_guide_rate_arguments(kLimits, util::GuideRateAxis::RightAscension, value);
        write_setting("guideraterightascension", {{"GuideRateRightAscension", number_text(value)}},
                      [value](Settings& s) { s.guide_rate_right_ascension = set_to(value); });
    }
    void set_guide_rate_declination(double value) override {
        util::check_guide_rate_arguments(kLimits, util::GuideRateAxis::Declination, value);
        write_setting("guideratedeclination", {{"GuideRateDeclination", number_text(value)}},
                      [value](Settings& s) { s.guide_rate_declination = set_to(value); });
    }

    // The upstream's targets: an unset one answers the upstream's own error, unchanged. Each setter writes its own
    // only, so the two stay independent.
    double get_target_right_ascension() const override {
        return setting([](const Settings& s) { return s.target_right_ascension.get(); });
    }
    void set_target_right_ascension(double hours) override {
        util::check_target_right_ascension_arguments(hours);
        write_setting("targetrightascension", {{"TargetRightAscension", number_text(hours)}},
                      [hours](Settings& s) { s.target_right_ascension = set_to(hours); });
    }
    double get_target_declination() const override {
        return setting([](const Settings& s) { return s.target_declination.get(); });
    }
    void set_target_declination(double degrees) override {
        util::check_target_declination_arguments(degrees);
        write_setting("targetdeclination", {{"TargetDeclination", number_text(degrees)}},
                      [degrees](Settings& s) { s.target_declination = set_to(degrees); });
    }

    // ── The frame: a stale frame is served, a latched fault refuses it (decision 0009 rule 1) ────────────────

    // RightAscension and Declination: the frame as read, or the rate-offset model while it runs (#2923).
    double get_right_ascension() const override {
        return served_position(&Frame::right_ascension, &util::RateOffsetAnchor::ra_hours);
    }
    double get_declination() const override {
        return served_position(&Frame::declination, &util::RateOffsetAnchor::dec_degrees);
    }
    // Altitude and Azimuth: the frame as read, or moved with the model's position while it runs (#2968).
    double get_altitude() const override { return served_horizontal(&Frame::altitude, true); }
    double get_azimuth() const override { return served_horizontal(&Frame::azimuth, false); }
    bool get_tracking() const override { return served(&Frame::tracking); }
    bool get_at_park() const override { return served(&Frame::at_park); }
    bool get_at_home() const override { return served(&Frame::at_home); }
    int get_side_of_pier() const override { return served(&Frame::side_of_pier); }
    bool get_is_pulse_guiding() const override { return served(&Frame::is_pulse_guiding); }

    // A MoveAxis cap that ended the move keeps its outcome here until the next motion command or Connect (a failed
    // async operation body keeps its error). Otherwise the frame: a lost link never writes it false, and a fault
    // refuses it, so Slewing stays unknown, never false, until a poll measures the mount.
    bool get_slewing() const override {
        return proxy_.with_connected([this](const Proxy::State& state) {
            if (!motion_error_.empty()) throw AlpacaException(motion_error_, AlpacaError::DriverException);
            return state.served().value.slewing.get();
        });
    }

    // SiderealTime: the upstream's value advanced by the frame's age on the task clock (decision 0005 rule 3).
    double get_sidereal_time() const override {
        return proxy_.with_connected([this](const Proxy::State& state) {
            const auto reading = state.served();
            const double hours = reading.value.sidereal_time.get();
            const double age_s = std::chrono::duration<double>(proxy_.clock().now() - reading.measured_at).count();
            return util::wrap_hours(hours + age_s * kSiderealPerSolar / 3600.0);
        });
    }

    // UTCDate (decision 0014): the upstream's value, or this server's write, plus the task-clock time since it was
    // read or written (util::UtcOffset). The frame goes with every Connect and Disconnect, and the offset with it.
    TimePoint get_utc_date() const override {
        return proxy_.with_connected([this](const Proxy::State& state) {
            const auto utc = state.served().value.utc_date.get().current(proxy_.clock().now());
            if (!utc) throw AlpacaException("Upstream UTCDate has no value", AlpacaError::DriverException);
            return *utc;
        });
    }

    void set_utc_date(TimePoint utc) override {
        require_frame();
        run([this, utc](util::OperationContext& ctx) {
            proxy_.checked_put("utcdate", {{"UTCDate", device_state_timestamp(utc)}});
            util::UtcOffset offset;
            offset.set(utc, proxy_.clock().now());
            write_frame(ctx, [offset](Frame& frame) { frame.utc_date = set_to(offset); });
        });
    }

    void set_tracking(bool tracking) override {
        require_frame();
        run([this, tracking](util::OperationContext& ctx) {
            proxy_.checked_put("tracking", {{"Tracking", on_off(tracking)}});
            drop_offset_model();  // first: a read between the two never extrapolates the old frame as tracking
            write_frame(ctx, [tracking](Frame& frame) { frame.tracking = set_to(tracking); });
        });
    }

    // A SideOfPier write flips the mount: a slew this server started.
    void set_side_of_pier(int side) override {
        if (side != 0 && side != 1) {
            throw AlpacaException("SideOfPier must be pierEast (0) or pierWest (1)", AlpacaError::InvalidValue);
        }
        require_frame();
        run([this, side](util::OperationContext& ctx) {
            // #4421: an upstream that is on that side already may answer and move nothing, so an old limit's stop stays
            // owed.
            replacing_motion("sideofpier", {{"SideOfPier", std::to_string(side)}}, /*sure_to_move=*/false);
            started_motion(ctx);
        });
    }

    // A parameterized query: no frame can hold it, so it is forwarded in the command slot (the per-call timeout
    // bounds it), after the arguments, the connection and the link fault.
    int get_destination_side_of_pier(double ra, double dec) const override {
        util::check_destination_side_of_pier_arguments(ra, dec);
        require_frame();
        int side = -1;
        auto* self = const_cast<RemoteAlpacaTelescopeDriver*>(this);
        self->run([self, ra, dec, &side](util::OperationContext&) {
            self->proxy_.require_sendable();
            side = self->proxy_.client().get_int(
                "destinationsideofpier", {{"RightAscension", number_text(ra)}, {"Declination", number_text(dec)}});
        });
        return side;
    }

    // ── Motion ──────────────────────────────────────────────────────────────────────────────────────────────────

    // Forwarded even while the link is faulted: the safety stop is refused only for a lost link (NotConnected).
    // Slewing is left to the poll (ITelescopeV4: it stays true until the motion has stopped).
    // The caps are cancelled only once the upstream took the stop: a stop with no reply leaves them armed.
    void abort_slew() override {
        proxy_.require_connected();
        run(
            [this](util::OperationContext&) {
                proxy_.client().put("abortslew");
                for (auto& cap : move_axis_cap_) cap->cancel();
                proxy_.with_state([this](Proxy::State&) {
                    driver_motion_ = false;
                    for (int axis = 0; axis < kAxes; ++axis) end_jog_locked(axis);
                    motion_error_.clear();
                });
            },
            /*stop=*/true);
    }

    // MoveAxis(axis, 0) is forwarded even while the link is faulted, as AbortSlew; its cap is cancelled only once the
    // upstream took the stop. A non-zero rate is refused while faulted; the upstream judges it against its AxisRates.
    // Slewing is written true at once, and the move is capped: the cap starts inside the move's command body, so it
    // keeps the caller order with every other command. A move whose PUT got no usable reply may have started the axis:
    // a stop goes out at once (best effort), and the axis stays this server's, so a loss owes the relink stop.
    void move_axis(int axis, double rate) override {
        const bool stop = util::check_move_axis(kLimits, axis, rate, StateChecks{*this});
        const auto index = static_cast<std::size_t>(axis);
        if (stop) {
            run(
                [this, axis](util::OperationContext&) {
                    end_jog(axis);
                    proxy_.with_state([this](Proxy::State&) { motion_error_.clear(); });
                },
                /*stop=*/true);
            return;
        }
        run([this, axis, index, rate](util::OperationContext& ctx) {
            try {
                owned_motion("moveaxis", {{"Axis", std::to_string(axis)}, {"Rate", number_text(rate)}});
            } catch (const RemoteTransportError&) {
                // The axis may run. A stop the upstream took ends it; after any other answer or none it is this
                // server's jog, capped, so the cap still stops it.
                const bool stopped = send_axis_stop(axis, "after a MoveAxis with no reply") == StopAnswer::Taken;
                proxy_.with_state([this, axis, index, stopped](Proxy::State&) {
                    axis_moving_[index] = true;
                    if (stopped) end_jog_locked(axis);
                });
                if (!stopped) {
                    try {
                        start_move_axis_cap(axis);
                        proxy_.with_state([this, index](Proxy::State&) { axis_moving_[index] = true; });  // as below
                    } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): it logged and sent a stop
                    }
                }
                throw;
            }
            proxy_.with_state([this, index](Proxy::State&) { axis_moving_[index] = true; });
            started_motion(ctx);
            start_move_axis_cap(axis);
            proxy_.with_state([this, index](Proxy::State&) {
                // Again: until the new cap replaced it, an older cap's check could end the new jog and keep its text
                // for Slewing. A cap sends no stop for a jog that is over.
                axis_moving_[index] = true;
                motion_error_.clear();  // another axis's outcome kept since goes too, as in started_motion()
                // Only now: the stop of a cap that could not start does not settle an older limit's stop (#4421).
                limit_stop_unverified_[index] = false;
            });
        });
    }

    // Not implemented where the upstream's CanPulseGuide is false (#4022), after the connection check.
    void pulse_guide(int direction, int duration) override {
        util::check_pulse_guide_arguments(kLimits, direction, duration);
        proxy_.with_connected(
            [this](const Proxy::State&) { detail::refuse_missing_pulse_guide(settings_.can_pulse_guide); });
        require_frame();
        run([this, direction, duration](util::OperationContext& ctx) {
            proxy_.checked_put("pulseguide",
                               {{"Direction", std::to_string(direction)}, {"Duration", std::to_string(duration)}});
            write_frame(ctx, [](Frame& frame) { frame.is_pulse_guiding = set_to(true); });
            drop_offset_model();
        });
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        util::check_equatorial_slew_arguments(ra, dec, "SlewToCoordinatesAsync");
        require_frame();
        run([this, ra, dec](util::OperationContext& ctx) {
            replacing_motion("slewtocoordinatesasync",
                             {{"RightAscension", number_text(ra)}, {"Declination", number_text(dec)}});
            started_motion(ctx);
            read_targets(ctx);
        });
    }

    void slew_to_target_async() override {
        require_frame();
        run([this](util::OperationContext& ctx) {
            replacing_motion("slewtotargetasync");
            started_motion(ctx);
        });
    }

    void slew_to_alt_az_async(double altitude, double azimuth) override {
        util::check_alt_az_arguments(kLimits, altitude, azimuth, "SlewToAltAzAsync");
        require_frame();
        run([this, altitude, azimuth](util::OperationContext& ctx) {
            replacing_motion("slewtoaltazasync",
                             {{"Altitude", number_text(altitude)}, {"Azimuth", number_text(azimuth)}});
            started_motion(ctx);
        });
    }

    // ITelescopeV4 deprecates the synchronous slews and an Alpaca mount should not implement them (CanSlew and
    // CanSlewAltAz are false). Each still judges its arguments and the connection first.
    void slew_to_coordinates(double ra, double dec) override {
        util::check_equatorial_slew_arguments(ra, dec, "SlewToCoordinates");
        refuse_synchronous_slew("SlewToCoordinates", "SlewToCoordinatesAsync");
    }
    void slew_to_target() override { refuse_synchronous_slew("SlewToTarget", "SlewToTargetAsync"); }
    void slew_to_alt_az(double altitude, double azimuth) override {
        util::check_alt_az_arguments(kLimits, altitude, azimuth, "SlewToAltAz");
        refuse_synchronous_slew("SlewToAltAz", "SlewToAltAzAsync");
    }

    // An asynchronous initiator on the upstream too: Slewing is written true at once; AtPark is the poll's.
    void park() override {
        require_frame();
        run([this](util::OperationContext& ctx) {
            replacing_motion("park");
            started_motion(ctx);
        });
    }

    void find_home() override {
        require_frame();
        run([this](util::OperationContext& ctx) {
            replacing_motion("findhome");
            started_motion(ctx);
        });
    }

    void unpark() override {
        require_frame();
        run([this](util::OperationContext& ctx) {
            proxy_.checked_put("unpark");
            write_frame(ctx, [](Frame& frame) { frame.at_park = set_to(false); });
        });
    }

    void set_park() override {
        require_frame();
        run([this](util::OperationContext&) { proxy_.checked_put("setpark"); });
    }

    // The upstream keeps the pointing model: no sync bound here. The synced position is written through.
    void sync_to_coordinates(double ra, double dec) override {
        util::check_sync_arguments(ra, dec, "SyncToCoordinates");
        require_frame();
        run([this, ra, dec](util::OperationContext& ctx) {
            proxy_.checked_put("synctocoordinates",
                               {{"RightAscension", number_text(ra)}, {"Declination", number_text(dec)}});
            write_through(ctx, [this, ra, dec](Proxy::State& state) {
                state.write([ra, dec](Frame& frame) {
                    frame.right_ascension = set_to(ra);
                    frame.declination = set_to(dec);
                });
                anchor_offset_model_at_sync_locked(state, ra, dec);
            });
            read_targets(ctx);
        });
    }

    // The synced position is the targets held: written through, or read at Connect and after a coordinate slew or sync.
    void sync_to_target() override {
        require_frame();
        run([this](util::OperationContext& ctx) {
            proxy_.checked_put("synctotarget");
            write_through(ctx, [this](Proxy::State& state) {
                const Answer<double> ra = settings_.target_right_ascension;
                const Answer<double> dec = settings_.target_declination;
                if (!ra.value || !dec.value) {  // the upstream took a target this server never read: the poll
                    offset_model_.drop(proxy_.clock().now());
                    return;
                }
                state.write([&ra, &dec](Frame& frame) {
                    frame.right_ascension = ra;
                    frame.declination = dec;
                });
                anchor_offset_model_at_sync_locked(state, *ra.value, *dec.value);
            });
        });
    }

    void sync_to_alt_az(double altitude, double azimuth) override {
        util::check_alt_az_arguments(kLimits, altitude, azimuth, "SyncToAltAz");
        require_frame();
        run([this, altitude, azimuth](util::OperationContext& ctx) {
            proxy_.checked_put("synctoaltaz", {{"Altitude", number_text(altitude)}, {"Azimuth", number_text(azimuth)}});
            write_frame(ctx, [altitude, azimuth](Frame& frame) {
                frame.altitude = set_to(altitude);
                frame.azimuth = set_to(azimuth);
            });
            drop_offset_model();
        });
    }

    void set_poll_paused(bool paused) { proxy_.set_poll_paused(paused); }

    // The test seams, for seams_for_testing().
    RemoteAlpacaTelescopeSeams& seams() { return seams_; }

protected:
    // DeviceState's TimeStamp is when the served frame was measured, not the request time (decision 0010).
    std::optional<std::chrono::nanoseconds> device_state_age() const override {
        return proxy_.with_state([](const util::PolledState<Frame>& state) { return state.age(); });
    }

private:
    // The gate's state checks for MoveAxis: connected and the link fault. The upstream judges parked.
    struct StateChecks {
        const RemoteAlpacaTelescopeDriver& driver;
        void check_connected() const { driver.proxy_.require_connected(); }
        void check_not_parked(bool) const {}
        void check_no_fault() const { driver.require_frame(); }
    };

    static void validate_axis(int axis, const char* member) {
        if (axis < 0 || axis >= kAxes) {
            throw AlpacaException(std::string(member) + " axis must be 0, 1 or 2", AlpacaError::InvalidValue);
        }
    }

    [[noreturn]] void refuse_synchronous_slew(const char* member, const char* async_member) const {
        proxy_.require_connected();
        throw AlpacaException(std::string(member) +
                                  " is deprecated in ITelescopeV4 and not proxied (CanSlew is false); "
                                  "use " +
                                  async_member,
                              AlpacaError::NotImplemented);
    }

    // A capability: while disconnected the last Connect's answer, false before any; connected, the upstream's answer
    // or its error. One state-lock hold picks the answer, so a racing Disconnect never makes the read throw.
    bool can(Answer<bool> Settings::*member) const {
        return proxy_.with_state([this, member](const Proxy::State&) {
            const Answer<bool>& answer = settings_.*member;
            if (!proxy_.connected()) return answer.value.value_or(false);
            return answer.get();
        });
    }

    // A Connect read: NotConnected while disconnected, answered while faulted (static metadata).
    template <class Fn>
    std::invoke_result_t<Fn&, const Settings&> setting(Fn&& fn) const {
        return proxy_.with_connected([this, &fn](const Proxy::State&) { return fn(settings_); });
    }

    // A frame member (a stale frame served, a fault refused), or the upstream's error unchanged.
    template <class T>
    T served(Answer<T> Frame::*member) const {
        return proxy_.with_connected(
            [member](const Proxy::State& state) { return (state.served().value.*member).get(); });
    }

    // RightAscension or Declination: the frame member's refusals first (a fault, no frame, the upstream's error), then
    // the rate-offset model while this server's offsets are set and it runs, else the frame as read.
    double served_position(Answer<double> Frame::*member, double util::RateOffsetAnchor::*coordinate) const {
        return proxy_.with_connected([this, member, coordinate](const Proxy::State& state) {
            const auto reading = state.served();
            const double measured = (reading.value.*member).get();
            if (!offsets_set_locked()) return measured;
            const auto model = offset_model_position_locked(reading, proxy_.clock().now());
            return model ? (*model).*coordinate : measured;
        });
    }

    // Altitude or Azimuth: the frame member's refusals first, then, while the model runs, the frame's value plus the
    // change from the frame's position at the frame's SiderealTime to the model's position at the served SiderealTime,
    // both at the site latitude (#2968). The difference keeps what the upstream's own conversion adds (refraction, the
    // equatorial system), so the value does not jump where the model starts. Else the frame as read.
    double served_horizontal(Answer<double> Frame::*member, bool altitude) const {
        return proxy_.with_connected([this, member, altitude](const Proxy::State& state) {
            const auto reading = state.served();
            const Frame& frame = reading.value;
            const double measured = (frame.*member).get();
            if (!offsets_set_locked() || !frame.sidereal_time.value || !settings_.site_latitude.value) return measured;
            const auto now = proxy_.clock().now();
            const auto model = offset_model_position_locked(reading, now);
            if (!model) return measured;
            const double latitude = *settings_.site_latitude.value;
            const double lst = *frame.sidereal_time.value;
            const double age_s = std::chrono::duration<double>(now - reading.measured_at).count();
            const auto then =
                util::alt_az_from_ra_dec(*frame.right_ascension.value, *frame.declination.value, lst, latitude);
            const auto served = util::alt_az_from_ra_dec(model->ra_hours, model->dec_degrees,
                                                         lst + age_s * kSiderealPerSolar / 3600.0, latitude);
            if (altitude) return std::clamp(measured + served.first - then.first, -90.0, 90.0);
            return util::wrap_degrees(measured + served.second - then.second);
        });
    }

    // ── The rate-offset model (#2923, util/rate_offset_model.h) ────────────────────────────────────────────────
    // The frame is up to a poll period old. While an offset runs, ConformU's read just after the write sees the
    // position at the write and the read 10 s later sees one a frame's age short, so the rate measured from the two
    // falls short by that share. The model serves the position at the time of the read. Everything below runs under
    // the proxy's state lock and makes no upstream call (decisions 0010 and 0016).

    // This server's offsets in the model's units: RightAscensionRate is seconds of RA per sidereal second and
    // DeclinationRate arcseconds per SI second (ITelescopeV4). An offset the upstream answered with an error is none.
    util::RateOffsetRates offset_rates_locked() const {
        return {settings_.right_ascension_rate.value.value_or(0.0) * kSiderealPerSolar / 3600.0,
                settings_.declination_rate.value.value_or(0.0) / 3600.0};
    }

    bool offsets_set_locked() const {
        const util::RateOffsetRates rates = offset_rates_locked();
        return rates.ra_hours_per_second != 0.0 || rates.dec_degrees_per_second != 0.0;
    }

    // Whether the model may run for `frame`: the frame says Tracking true, Slewing false, IsPulseGuiding false and
    // AtPark false (each read, not an error, but a mount that cannot pulse guide is not guiding, #4022); no GoTo, Park,
    // FindHome, flip or MoveAxis of this server runs; and TrackingRate is sidereal (ITelescopeV4: the offsets apply to
    // sidereal tracking, and the model has no other term).
    bool offset_model_allowed_locked(const Frame& frame) const {
        const auto reads = [](const Answer<bool>& answer, bool value) {
            return answer.value && *answer.value == value;
        };
        return reads(frame.tracking, true) && reads(frame.slewing, false) &&
               (detail::cannot_pulse_guide(settings_.can_pulse_guide) || reads(frame.is_pulse_guiding, false)) &&
               reads(frame.at_park, false) && !driver_motion_ &&
               std::none_of(axis_moving_.begin(), axis_moving_.end(), [](bool m) { return m; }) &&
               settings_.tracking_rate.value.value_or(-1) == 0;
    }

    // The model's position at `now` for `reading`, or nullopt when it does not run: a stale frame is served as it is
    // (decision 0010 rule 6), and so is a frame with no position or in a state the model does not run in. A frame whose
    // RightAscension was read after the model's last change anchors on its measurement; an older one leaves the anchor
    // that change set (the floor rule), and with none the model does not run.
    std::optional<util::RateOffsetAnchor> offset_model_position_locked(const Proxy::State::Reading& reading,
                                                                       TaskTime now) const {
        const Frame& frame = reading.value;
        if (reading.stale || !frame.right_ascension.value || !frame.declination.value ||
            !offset_model_allowed_locked(frame)) {
            return std::nullopt;
        }
        if (!offset_model_.predates(frame.position_at)) {
            return util::rate_offset_position(
                {*frame.right_ascension.value, *frame.declination.value, frame.position_at}, offset_rates_locked(),
                now);
        }
        return offset_model_.position(offset_rates_locked(), now);
    }

    // Before a RightAscensionRate, DeclinationRate or TrackingRate write is sent: the model holds the position the old
    // offsets reached (the model, else the held frame carried forward under them), so the new offsets never apply to
    // the time before the write; with no frame it may run for, no anchor. Now becomes the floor.
    void reanchor_offset_model() {
        proxy_.with_state([this](const Proxy::State& state) {
            const auto now = proxy_.clock().now();
            std::optional<util::RateOffsetAnchor> held;
            if (const auto reading = state.read()) {
                held = offset_model_position_locked(*reading, now);
                const Frame& frame = reading->value;
                if (!held && !reading->stale && frame.right_ascension.value && frame.declination.value &&
                    offset_model_allowed_locked(frame)) {
                    held = util::rate_offset_position(
                        {*frame.right_ascension.value, *frame.declination.value, frame.position_at},
                        offset_rates_locked(), now);
                }
            }
            offset_model_.reanchor(now, held);
        });
    }

    // A sync (after its write-through): a running offset goes on from the synced position; otherwise no anchor.
    void anchor_offset_model_at_sync_locked(const Proxy::State& state, double ra, double dec) {
        const auto now = proxy_.clock().now();
        const auto reading = state.read();
        if (offsets_set_locked() && reading && !reading->stale && offset_model_allowed_locked(reading->value)) {
            offset_model_.reanchor(now, util::RateOffsetAnchor{ra, dec, now});
        } else {
            offset_model_.drop(now);
        }
    }

    // A command that moves the mount on its own (a GoTo, Park, FindHome, flip, MoveAxis start or stop, PulseGuide,
    // AbortSlew), turns Tracking or syncs Alt/Az: no anchor, and only a frame read after it anchors the model again.
    void drop_offset_model() {
        proxy_.with_state([this](Proxy::State&) { offset_model_.drop(proxy_.clock().now()); });
    }

    // A command that needs the link: NotConnected, or refused while the link is faulted (decision 0009 rule 1).
    void require_frame() const {
        (void)proxy_.with_connected([](const Proxy::State& state) { return state.served().measured_at; });
    }

    // A command, in caller order. While a Disconnect runs, every command but a stop (AbortSlew, MoveAxis(axis, 0)) is
    // refused in its caller, before it queues: the Disconnect's own stops then wait for the commands already queued
    // only, never for a stream of new ones.
    void run(std::function<void(util::OperationContext&)> body, bool stop = false) {
        if (!stop && proxy_.disconnecting()) {
            throw AlpacaException("Device not connected: a Disconnect is in progress", AlpacaError::NotConnected);
        }
        proxy_.run_command([this, body = std::move(body)](util::OperationContext& ctx) {
            seams_.command();
            body(ctx);
        });
    }

    // A setting write: refused while faulted, forwarded, written through on success.
    template <class Apply>
    void write_setting(const char* member, RemoteParams params, Apply apply) {
        require_frame();
        run([this, member, params = std::move(params), apply = std::move(apply)](util::OperationContext& ctx) {
            proxy_.checked_put(member, params);
            store(ctx, apply);
        });
    }

    // A write that changes the offsets the rate-offset model runs on: the model re-anchors before the PUT goes out.
    template <class Apply>
    void write_offset_setting(const char* member, RemoteParams params, Apply apply) {
        require_frame();
        run([this, member, params = std::move(params), apply = std::move(apply)](util::OperationContext& ctx) {
            reanchor_offset_model();
            proxy_.checked_put(member, params);
            store(ctx, apply);
        });
    }

    // Write-through (decision 0010 rule 2): a superseded body writes nothing (decision 0006 rule 6), nor one whose
    // caller passed its check before a Disconnect (decision 0010 rule 8, #2446).
    template <class Apply>
    void write_through(util::OperationContext& ctx, Apply apply) {
        proxy_.with_state([this, &ctx, &apply](Proxy::State& state) {
            if (ctx.stop_reason() == util::StopReason::Superseded || !get_connected()) return;
            apply(state);
        });
    }

    template <class Apply>
    void write_frame(util::OperationContext& ctx, Apply apply) {
        write_through(ctx, [&apply](Proxy::State& state) { state.write(apply); });
    }

    template <class Apply>
    void store(util::OperationContext& ctx, Apply apply) {
        write_through(ctx, [this, &apply](Proxy::State&) { apply(settings_); });
    }

    // A GoTo, Park, FindHome, SideOfPier flip or MoveAxis the upstream took: this server owns the motion (for the
    // relink stop) until a poll measured after it reads Slewing false, the kept cap outcome ends, and Slewing reads
    // true at once. Only the command writes Slewing true; only the poll (or the upstream after a stop) writes it false.
    void started_motion(util::OperationContext& ctx) {
        proxy_.with_state([this](Proxy::State&) {
            motion_error_.clear();
            offset_model_.drop(proxy_.clock().now());  // #2923: a frame read after the motion anchors it again
        });
        write_frame(ctx, [](Frame& frame) { frame.slewing = set_to(true); });
    }

    // A motion PUT (a GoTo, Park, FindHome, flip or MoveAxis): this server owns the motion from before the PUT, so a
    // PUT with no usable reply (the upstream may have acted) still owes the relink stop if the link is lost. Only an
    // upstream error answer (it refused the motion) gives the ownership back as it was.
    void owned_motion(const char* member, const RemoteParams& params = {}) {
        // A Disconnect in progress (its jog stops may already have gone out) or done: the move would run unwatched.
        proxy_.require_sendable();
        const bool before = proxy_.with_state([this](Proxy::State&) {
            ++motion_seq_;
            return std::exchange(driver_motion_, true);
        });
        try {
            proxy_.client().put(member, params);
        } catch (const RemoteTransportError&) {
            throw;
        } catch (const AlpacaException&) {
            proxy_.with_state([this, before](Proxy::State&) { driver_motion_ = before; });
            throw;
        }
    }

    // owned_motion() for a command that replaces a jog (a GoTo, Park, FindHome or flip): each axis this server's
    // MoveAxis still runs is stopped first (#3905). Else its cap, a Disconnect or the destructor would send that axis's
    // stop during the new motion. A stop with no reply fails the command. So does a refused stop, unless the mount
    // then reads Slewing false: an upstream may refuse to stop an axis that no longer moves, and must not refuse every
    // later command for that. No stop is confirmed then, so the jog ends only when the upstream takes the command.
    void replacing_motion(const char* member, const RemoteParams& params = {}, bool sure_to_move = true) {
        proxy_.require_sendable();
        std::exception_ptr refused;
        for (int axis = 0; axis < kAxes; ++axis) {
            if (!axis_moving(axis)) continue;
            try {
                end_jog(axis);
            } catch (const RemoteTransportError&) {
                throw;
            } catch (const AlpacaException&) {
                refused = std::current_exception();
            }
        }
        if (refused) {
            const Answer<bool> slewing = answer_of([this] { return proxy_.client().get_bool("slewing"); });
            if (slewing.value.value_or(true)) std::rethrow_exception(refused);
        }
        owned_motion(member, params);
        if (refused) {
            for (auto& cap : move_axis_cap_) cap->cancel();
        }
        proxy_.with_state([this, &refused, sure_to_move](Proxy::State&) {
            // #4421: the mount runs a new motion, which the old limit's stop is not for.
            if (sure_to_move) limit_stop_unverified_ = {};
            if (!refused) return;
            for (int axis = 0; axis < kAxes; ++axis) end_jog_locked(axis);
        });
    }

    // In a command body: MoveAxis(axis, 0), then the end of its cap and of this server's jog. Throws, with both kept,
    // when the upstream did not take the stop.
    void end_jog(int axis) {
        put_axis_stop(axis);
        end_jog_and_cap(axis);
    }

    void end_jog_and_cap(int axis) {
        move_axis_cap_[static_cast<std::size_t>(axis)]->cancel();
        proxy_.with_state([this, axis](Proxy::State&) { end_jog_locked(axis); });
    }

    // Whether a live AtPark reads true, with no lock held; any other answer, or none, is not parked. Asked after a
    // refused stop: a parked mount runs no MoveAxis, so there is no axis left to stop (#4022).
    bool reads_parked() {
        try {
            return proxy_.client().get_bool("atpark");
        } catch (const AlpacaException&) {
            return false;
        }
    }

    // The one end of this server's jog in a session, in the driver and in the lease book (#2856), under the state lock.
    // Only after the upstream took a stop of the axis or a command that replaces the jog (#3905, #4013), or refused the
    // stop of a relink or a cap and reads AtPark true (#4022): until then a Disconnect, the destructor, a relink and a
    // replacing command must still find an axis to stop. The relink stop ends a jog of the lost session here too.
    // limit_stop_unverified_ stays as it is: an upstream that ignored the limit's stop can ignore this one too (#4421).
    void end_jog_locked(int axis) {
        axis_moving_[static_cast<std::size_t>(axis)] = false;
        relink_axes_[static_cast<std::size_t>(axis)] = false;
        move_axis_leases().note_axis_stopped(axis);
        offset_model_.drop(proxy_.clock().now());
        rest_check_.restart(proxy_.clock().now());  // only a position read after this stop shows that it took
    }

    // #4421: a poll ends the record of an unverified limit stop only once another stop ended the MoveAxis, and only by
    // the test of the stop check: two still positions and no motion. Slewing false alone proves nothing, since an
    // upstream may not count a MoveAxis as a slew. RA and Dec do not show axis 2, so no poll ends its record.
    void settle_limit_stops_locked(const Frame& frame) {
        if (!frame.right_ascension.value || !frame.declination.value) return;
        const util::MountPosition position{*frame.right_ascension.value, *frame.declination.value};
        const bool still = rest_check_.feed(util::PositionReading{position, frame.position_at});
        if (!still || frame.slewing.value.value_or(true)) return;
        for (std::size_t axis = 0; axis < 2; ++axis) {
            if (!axis_moving_[axis]) limit_stop_unverified_[axis] = false;
        }
    }

    static RemoteParams axis_stop_params(int axis) { return {{"Axis", std::to_string(axis)}, {"Rate", "0"}}; }

    void put_axis_stop(int axis) { proxy_.client().put("moveaxis", axis_stop_params(axis)); }

    enum class StopAnswer : std::uint8_t { Taken, Refused, NoReply };

    // MoveAxis(axis, 0) with no lock held, best effort: what the upstream answered. NoReply when no call got a usable
    // reply. One call, or with `tries` that many of put_stop()'s. Logged unless taken; it never throws.
    StopAnswer send_axis_stop(int axis, const char* why, std::optional<int> tries = std::nullopt) {
        try {
            if (tries) {
                proxy_.put_stop("moveaxis", axis_stop_params(axis), *tries);
            } else {
                put_axis_stop(axis);
            }
            return StopAnswer::Taken;
        } catch (const RemoteTransportError& e) {
            ALPACA_LOG_WARN(detail::kComponent,
                            "MoveAxis(" + std::to_string(axis) + ", 0) " + why + " got no reply: " + e.what());
            return StopAnswer::NoReply;
        } catch (const std::exception& e) {
            ALPACA_LOG_INFO(detail::kComponent,
                            "MoveAxis(" + std::to_string(axis) + ", 0) " + why + " answered: " + e.what());
            return StopAnswer::Refused;
        }
    }

    // Disconnect, before the caps are joined: an axis this server's MoveAxis still runs gets its stop, because the
    // caps are about to go and the forwarded Disconnect stops nothing. Not on a lost link (nothing answers there; the
    // loss owes the relink stop already). A stop with no reply owes the relink stop, so the next Connect sends it.
    // Under transition_mutex_ only.
    void stop_jogs_before_disconnect() {
        if (proxy_.lost() || !proxy_.connected()) return;
        try {
            proxy_.run_command([this](util::OperationContext&) { send_disconnect_stops(); });
        } catch (const std::exception& e) {
            // The command did not run (a draining slot) or the link went: the relink stop covers every axis.
            ALPACA_LOG_INFO(detail::kComponent, std::string("Disconnect stops did not run: ") + e.what());
            proxy_.with_state([this](Proxy::State&) {
                if (std::any_of(axis_moving_.begin(), axis_moving_.end(), [](bool m) { return m; })) {
                    relink_stop_.note_link_lost(true);
                }
            });
        }
    }

    // The Disconnect's command body: MoveAxis(axis, 0) for each axis this server moves, read now, after every move
    // queued before it. A stop that is taken ends the jog. The first stop with no reply owes the relink stop, which
    // covers every axis, so the rest are not waited for.
    void send_disconnect_stops() {
        const auto moving = proxy_.with_state([this](Proxy::State&) { return axis_moving_; });
        for (int axis = 0; axis < kAxes; ++axis) {
            if (!moving[static_cast<std::size_t>(axis)]) continue;
            const StopAnswer answer = send_axis_stop(axis, "at Disconnect");
            proxy_.with_state([this, axis, answer](Proxy::State&) {
                if (answer == StopAnswer::Taken) end_jog_locked(axis);
                if (answer == StopAnswer::NoReply) relink_stop_.note_link_lost(true);
            });
            if (answer == StopAnswer::NoReply) break;
        }
    }

    // The destructor, after every thread is joined: a removal and a service shutdown reach this driver only here
    // (#3904). Each axis this server's MoveAxis still runs gets its stop, on this thread. No Connect follows that could
    // send a lost stop again, so it is repeated here. The bound: three tries for the first axis that gets no reply,
    // then one for each axis after it, each of kStopTryTimeout. Not on a lost link: nothing answers there.
    void stop_jogs_at_removal() {
        if (!proxy_.connected()) return;
        int tries = detail::kStopTries;
        for (int axis = 0; axis < kAxes; ++axis) {
            if (axis_moving(axis) && send_axis_stop(axis, "at removal", tries) == StopAnswer::NoReply) tries = 1;
        }
    }

    // The targets the upstream set from a coordinate slew or sync, read back rather than computed. A read with no
    // usable reply leaves them as they were and does not fail the command the upstream took.
    void read_targets(util::OperationContext& ctx) {
        RemoteAlpacaClient& client = proxy_.client();
        try {
            const Answer<double> ra = answer_of([&] { return client.get_double("targetrightascension"); });
            const Answer<double> dec = answer_of([&] { return client.get_double("targetdeclination"); });
            store(ctx, [&ra, &dec](Settings& s) {
                s.target_right_ascension = ra;
                s.target_declination = dec;
            });
        } catch (const RemoteTransportError&) {  // NOLINT(bugprone-empty-catch): the next Connect reads them
        }
    }

    // At the end of a session (a Connect or a Disconnect), with no lock held but transition_mutex_: a link lost while
    // this server's motion ran owes the relink stop (decision 0009, alternative E: a Disconnect leaves it owed). So
    // does a Connect that failed after its relink stop was refused, which left an axis this server's (#4022), and an
    // unverified limit stop, however the session ended (#4421). While one is owed, relink_axes_ keeps which axes were
    // this server's.
    void end_motion_session() {
        proxy_.with_state([this](Proxy::State&) {
            const auto any = [](const std::array<bool, kAxes>& axes) {
                return std::any_of(axes.begin(), axes.end(), [](bool set) { return set; });
            };
            relink_stop_.note_link_lost(any(limit_stop_unverified_) ||
                                        (!proxy_.connected() && (driver_motion_ || any(axis_moving_))));
            for (std::size_t axis = 0; axis < axis_moving_.size(); ++axis) {
                relink_axes_[axis] = relink_stop_.stop_owed() &&
                                     (relink_axes_[axis] || axis_moving_[axis] || limit_stop_unverified_[axis]);
            }
            driver_motion_ = false;
            axis_moving_ = {false, false, false};
            motion_error_.clear();
            offset_model_.reset();
            rest_check_.restart(proxy_.clock().now());  // a poll that still runs settles no stop of the ended session
        });
    }

    // ── The MoveAxis cap (#2651) ─────────────────────────────────────────────────────────────────────────────────
    // A non-zero MoveAxis, or a Connect whose relink stops of an axis were all refused (#4022), starts a body in that
    // axis's own slot: it waits through its context until the 60 s window has passed, then runs
    // util::run_verified_stop() for that axis and keeps the outcome for Slewing. A renewal supersedes it,
    // MoveAxis(axis, 0) and AbortSlew cancel it, a Connect or Disconnect joins it. Its stop runs as a command (caller
    // order), so it never reaches the upstream after a later client command. A stop that a parked mount refuses ends
    // the jog and the cap with no outcome: the mount was stopped and parked by someone else (#4022).

    void stop_move_axis_caps() {
        for (auto& cap : move_axis_cap_) cap->cancel_all_and_join();
    }

    // In the MoveAxis command body after its PUT, or in a Connect after a refused relink stop, with no lock held
    // (decision 0006 rule 4): a body of the command slot may start another slot (async_operation.h forbids only its
    // own). A start the slot refuses leaves the move with no cap, so the axis is stopped and the call fails (fail
    // closed): InvalidOperation ("try again") when a Connect or Disconnect is joining the caps (issue #1713),
    // DriverException otherwise. An axis whose stop fails too stays this server's, so a Disconnect, a removal, a
    // command that replaces the jog or the next Connect's relink stop stops it.
    void start_move_axis_cap(int axis) {
        util::HoldWindow window;
        window.arm(proxy_.clock().now(), util::kMaxMoveAxisDuration);
        try {
            move_axis_cap_[static_cast<std::size_t>(axis)]->start(
                [this, axis, window](util::OperationContext& ctx) { run_move_axis_cap(axis, window, ctx); });
        } catch (const std::exception& e) {
            const auto* refusal = dynamic_cast<const AlpacaException*>(&e);
            const int code = refusal != nullptr && refusal->error_code() == AlpacaError::InvalidOperation
                                 ? AlpacaError::InvalidOperation
                                 : AlpacaError::DriverException;
            if (code == AlpacaError::InvalidOperation) {
                // Decision 0007 rule 9: a racing Disconnect is the client's doing, not a WARNING.
                ALPACA_LOG_INFO(detail::kComponent, "MoveAxis cap could not start: " + std::string(e.what()));
            } else {
                ALPACA_LOG_WARN(detail::kComponent, "MoveAxis cap could not start: " + std::string(e.what()));
            }
            try {
                put_axis_stop(axis);
            } catch (const std::exception& stop_error) {
                ALPACA_LOG_WARN(detail::kComponent,
                                "MoveAxis emergency stop failed: " + std::string(stop_error.what()));
                throw AlpacaException(std::string("MoveAxis: the cap on the move could not start: ") + e.what() +
                                          "; the emergency stop failed: " + stop_error.what(),
                                      code);
            }
            proxy_.with_state([this, axis](Proxy::State&) { end_jog_locked(axis); });
            throw AlpacaException(
                std::string("MoveAxis: the cap on the move could not start, so the axis was stopped: ") + e.what(),
                code);
        }
    }

    void run_move_axis_cap(int axis, util::HoldWindow window, util::OperationContext& ctx) {
        const std::string expired = "MoveAxis ran for " + std::to_string(util::kMaxMoveAxisDuration.count()) +
                                    " s with no new MoveAxis; the axis was stopped";
        try {
            // The stop goes out only for an axis this server still moves: a stop or AbortSlew that ended the move
            // while this body waited leaves nothing to stop and no outcome to keep.
            util::TaskClock& clock = proxy_.clock();
            for (auto now = clock.now(); window.active(now); now = clock.now()) {
                if (!ctx.wait_for(window.until() - now)) return;
            }
            if (!axis_moving(axis)) return;
            if (util::run_verified_stop(ctx, clock, cap_hooks(axis, ctx))) keep_cap_outcome(axis, ctx, expired, true);
        } catch (const AlpacaException& e) {
            keep_cap_outcome(axis, ctx, e.what(), false);
        }
    }

    // A cap's outcome, for Slewing. The jog ends only with a verified stop; otherwise the axis may still run, so it
    // stays this server's and only the error is kept.
    void keep_cap_outcome(int axis, const util::OperationContext& ctx, const std::string& outcome, bool verified) {
        proxy_.with_state([&](Proxy::State&) {
            if (ctx.stop_reason() != util::StopReason::None || !get_connected()) return;
            if (verified) {
                limit_stop_unverified_[static_cast<std::size_t>(axis)] = false;
                end_jog_locked(axis);
            }
            motion_error_ = outcome;
        });
        ALPACA_LOG_INFO(detail::kComponent, "Upstream telescope: " + outcome);
    }

    bool axis_moving(int axis) {
        return proxy_.with_state([this, axis](Proxy::State&) { return axis_moving_[static_cast<std::size_t>(axis)]; });
    }

    // Whether this server's MoveAxis runs on an axis other than `axis` (any of the three).
    bool other_axis_moving(int axis) {
        return proxy_.with_state([this, axis](Proxy::State&) {
            for (int other = 0; other < kAxes; ++other) {
                if (other != axis && axis_moving_[static_cast<std::size_t>(other)]) return true;
            }
            return false;
        });
    }

    // The verified stop of one axis. The stop is MoveAxis(axis, 0) in the command slot; the reads are live GETs in
    // the cap's own thread (the poll's frame may be a poll period old, and the guard needs reads made after its
    // stop). Slewing is the whole mount's, so it reads as stopped while another axis runs this server's MoveAxis,
    // and the coordinate of each such axis is pinned then.

    util::StopVerifyHooks cap_hooks(int axis, util::OperationContext& cap) {
        return {
            .send_stop =
                [this, axis, &cap] {
                    proxy_.run_command([this, axis, &cap](util::OperationContext&) {
                        const auto index = static_cast<std::size_t>(axis);
                        const bool send = proxy_.with_state([this, index, &cap](Proxy::State&) {
                            // Ended by a renewal, a stop, AbortSlew or a disconnect: send nothing (decision 0006
                            // rule 6).
                            if (cap.stop_reason() != util::StopReason::None || !axis_moving_[index]) return false;
                            limit_stop_unverified_[index] = true;  // #4421: until the check verifies this stop
                            return true;
                        });
                        if (!send) return;
                        try {
                            put_axis_stop(axis);
                        } catch (const RemoteTransportError&) {
                            throw;
                        } catch (const AlpacaException&) {
                            if (!reads_parked()) throw;
                            ALPACA_LOG_INFO(detail::kComponent, "MoveAxis cap: the mount is parked, no axis to stop");
                            end_jog_and_cap(axis);
                            proxy_.with_state([this, index](Proxy::State&) { limit_stop_unverified_[index] = false; });
                        }
                    });
                },
            .read_status = [this, axis]() -> std::optional<util::MotionStatusReading> {
                if (!proxy_.connected()) return std::nullopt;
                if (other_axis_moving(axis)) return util::MotionStatusReading{false, proxy_.clock().now()};
                const bool moving = proxy_.client().get_bool("slewing");
                return util::MotionStatusReading{moving, proxy_.clock().now()};
            },
            .read_position = [this, axis]() -> std::optional<util::PositionReading> {
                if (!proxy_.connected()) return std::nullopt;
                RemoteAlpacaClient& client = proxy_.client();
                util::MountPosition position{client.get_double("rightascension"), client.get_double("declination")};
                // Pin the coordinate another axis of this server's moves (0 RA, 1 Dec); axis 2 moves neither.
                if (axis != 0 && axis_moving(0)) position.ra_hours = 0.0;
                if (axis != 1 && axis_moving(1)) position.dec_degrees = 0.0;
                return util::PositionReading{position, proxy_.clock().now()};
            },
        };
    }

    // ── Connect ─────────────────────────────────────────────────────────────────────────────────────────────────

    // At Connect, with no lock held, after the upstream's identity: the Settings, then the relink stop a lost link
    // owes, whatever Slewing reads. Returns what to store under the state lock with the identity.
    std::function<void()> read_settings() {
        const int version = proxy_.upstream_interface_version();
        if (version < kFirstSupportedVersion) {
            const RemoteDeviceConfig& config = proxy_.config();
            throw AlpacaException("Upstream " + config.host + ":" + std::to_string(config.port) + " device " +
                                      std::to_string(config.upstream_device_number) + " is an ITelescopeV" +
                                      std::to_string(version) +
                                      "; a Remote Alpaca telescope needs ITelescopeV3 or later",
                                  AlpacaError::DriverException);
        }
        RemoteAlpacaClient& c = proxy_.client();
        Settings& s = read_settings_;
        const auto flag = [&c](const char* member) { return answer_of([&] { return c.get_bool(member); }); };
        const auto real = [&c](const char* member) { return answer_of([&] { return c.get_double(member); }); };
        const auto whole = [&c](const char* member) { return answer_of([&] { return c.get_int(member); }); };
        s.can_find_home = flag("canfindhome");
        s.can_park = flag("canpark");
        s.can_pulse_guide = flag("canpulseguide");
        s.can_set_declination_rate = flag("cansetdeclinationrate");
        s.can_set_guide_rates = flag("cansetguiderates");
        s.can_set_park = flag("cansetpark");
        s.can_set_pier_side = flag("cansetpierside");
        s.can_set_right_ascension_rate = flag("cansetrightascensionrate");
        s.can_set_tracking = flag("cansettracking");
        s.can_slew_alt_az_async = flag("canslewaltazasync");
        s.can_slew_async = flag("canslewasync");
        s.can_sync = flag("cansync");
        s.can_sync_alt_az = flag("cansyncaltaz");
        s.can_unpark = flag("canunpark");
        for (int axis = 0; axis < kAxes; ++axis) {
            const RemoteParams params{{"Axis", std::to_string(axis)}};
            const auto index = static_cast<std::size_t>(axis);
            s.can_move_axis[index] = answer_of([&] { return c.get_bool("canmoveaxis", params); });
            s.axis_rates[index] = answer_of([&] { return c.get_rate_list("axisrates", params); });
        }
        s.alignment_mode = whole("alignmentmode");
        s.equatorial_system = whole("equatorialsystem");
        s.aperture_area = real("aperturearea");
        s.aperture_diameter = real("aperturediameter");
        s.focal_length = real("focallength");
        s.does_refraction = flag("doesrefraction");
        s.slew_settle_time = whole("slewsettletime");
        s.site_latitude = real("sitelatitude");
        s.site_longitude = real("sitelongitude");
        s.site_elevation = real("siteelevation");
        s.tracking_rate = whole("trackingrate");
        s.tracking_rates = answer_of([&] { return c.get_int_list("trackingrates"); });
        s.right_ascension_rate = real("rightascensionrate");
        s.declination_rate = real("declinationrate");
        s.guide_rate_right_ascension = real("guideraterightascension");
        s.guide_rate_declination = real("guideratedeclination");
        s.target_right_ascension = real("targetrightascension");
        s.target_declination = real("targetdeclination");
        const bool stop_sent = send_relink_stop();
        return [this, stop_sent] {
            settings_ = read_settings_;
            if (!stop_sent) return;
            relink_stop_.stop_sent();
            // Left: each axis whose stops were all refused, with its unverified limit stop if it had one.
            axis_moving_ = std::exchange(relink_axes_, {false, false, false});
        };
    }

    // The relink stop (#2405, #2396 AB-9): a link lost while this server's GoTo or MoveAxis ran, or a limit stop that
    // no check verified (#4421), left the mount moving with nobody in control. AbortSlew and MoveAxis(axis, 0) on every
    // movable axis go out before any client command, whatever the upstream's Slewing says (a stop on a still mount is
    // harmless; a Slewing that reads false may be a MoveAxis the upstream does not count as a slew). An upstream that
    // answers them with an error has heard the stop; a call with no reply fails the Connect, and the stop stays owed
    // for the next one. Returns false when none was owed. Else the stop went out, and the Connect's store marks it
    // sent. A stop that was taken ends the axis's jog and its unverified limit stop. An axis whose stops were all
    // refused is still in relink_axes_. On a parked mount it is no jog any more. Else it may run, so it gets the
    // MoveAxis cap here, before a client command can reach the driver, and the store makes it this server's jog in the
    // new session. A cap that cannot start fails the Connect.
    bool send_relink_stop() {
        if (!proxy_.with_state([this](const Proxy::State&) { return relink_stop_.stop_owed(); })) return false;
        RemoteAlpacaClient& client = proxy_.client();
        const auto taken = [](const std::function<void()>& call) {
            try {
                call();
                return true;
            } catch (const RemoteTransportError&) {
                throw;
            } catch (const AlpacaException& e) {
                ALPACA_LOG_INFO(detail::kComponent, std::string("Relink stop answered: ") + e.what());
                return false;
            }
        };
        ALPACA_LOG_WARN(detail::kComponent,
                        "Relink: this server's motion may still run from the last session; sending AbortSlew and "
                        "MoveAxis(axis, 0)");
        const auto settle = [this](int axis) {
            proxy_.with_state([this, axis](Proxy::State&) {
                end_jog_locked(axis);
                limit_stop_unverified_[static_cast<std::size_t>(axis)] = false;
            });
        };
        if (taken([&] { client.put("abortslew"); })) {
            for (int axis = 0; axis < kAxes; ++axis) settle(axis);
        }
        for (int axis = 0; axis < kAxes; ++axis) {
            const auto& can_move = read_settings_.can_move_axis[static_cast<std::size_t>(axis)];
            if (!can_move.value.value_or(false)) continue;
            if (taken([&] { put_axis_stop(axis); })) {
                settle(axis);
            }
        }
        const auto running = proxy_.with_state([this](const Proxy::State&) { return relink_axes_; });
        if (std::none_of(running.begin(), running.end(), [](bool r) { return r; })) return true;
        const bool parked = reads_parked();
        for (int axis = 0; axis < kAxes; ++axis) {
            if (!running[static_cast<std::size_t>(axis)]) continue;
            if (parked) {
                settle(axis);
            } else {
                start_move_axis_cap(axis);
            }
        }
        return true;
    }

    // One measurement of the upstream, with no lock held (decision 0016 rule 1): twelve GETs, or eleven where the
    // upstream cannot pulse guide (#4022). Throws RemoteTransportError when a call gets no usable reply; an upstream
    // error is kept in the frame. A sample begun after this server's last motion command that reads Slewing false ends
    // this server's ownership of the motion, and one that shows the mount at rest settles a limit stop
    // (settle_limit_stops_locked()).
    Frame sample() {
        RemoteAlpacaClient& c = proxy_.client();
        const std::uint64_t seq = proxy_.with_state([this](const Proxy::State&) { return motion_seq_; });
        const bool no_pulse_guide = proxy_.with_state(
            [this](const Proxy::State&) { return detail::cannot_pulse_guide(settings_.can_pulse_guide); });
        Frame frame;
        frame.right_ascension = answer_of([&] { return c.get_double("rightascension"); });
        frame.position_at = proxy_.clock().now();
        frame.declination = answer_of([&] { return c.get_double("declination"); });
        frame.altitude = answer_of([&] { return c.get_double("altitude"); });
        frame.azimuth = answer_of([&] { return c.get_double("azimuth"); });
        frame.sidereal_time = answer_of([&] { return c.get_double("siderealtime"); });
        const Answer<std::string> utc = answer_of([&] { return c.get_string("utcdate"); });
        const auto utc_read_at = proxy_.clock().now();  // the UTCDate's anchor: when the upstream answered it
        if (!utc.value) {
            frame.utc_date = {std::nullopt, utc.error_number, utc.error_message};
        } else if (const auto parsed = parse_utc(*utc.value)) {
            util::UtcOffset offset;
            offset.set(*parsed, utc_read_at);
            frame.utc_date = set_to(offset);
        } else {
            frame.utc_date = {std::nullopt, AlpacaError::DriverException,
                              "Upstream UTCDate '" + *utc.value + "' is not an ISO 8601 UTC time"};
        }
        frame.slewing = answer_of([&] { return c.get_bool("slewing"); });
        frame.tracking = answer_of([&] { return c.get_bool("tracking"); });
        frame.at_park = answer_of([&] { return c.get_bool("atpark"); });
        frame.at_home = answer_of([&] { return c.get_bool("athome"); });
        frame.side_of_pier = answer_of([&] { return c.get_int("sideofpier"); });
        frame.is_pulse_guiding =
            no_pulse_guide ? detail::no_is_pulse_guiding() : answer_of([&] { return c.get_bool("ispulseguiding"); });
        proxy_.with_state([this, seq, &frame](Proxy::State&) {
            if (!frame.slewing.value.value_or(true) && motion_seq_ == seq) driver_motion_ = false;
            settle_limit_stops_locked(frame);
        });
        return frame;
    }

    const int device_number_;
    RemoteAlpacaTelescopeSeams seams_;  // test seams, bound in the constructor; empty in production

    // Under the proxy's state lock (with_connected(), with_state(), the Connect's store).
    Settings settings_;
    // This server's motion: a GoTo, Park, FindHome, flip or MoveAxis the upstream took and no later poll saw end;
    // motion_seq_ counts them, so a sample begun before the latest one cannot end it.
    bool driver_motion_ = false;
    std::uint64_t motion_seq_ = 0;
    // This server's MoveAxis per axis, until end_jog_locked() or the end of the session.
    std::array<bool, kAxes> axis_moving_{false, false, false};
    std::string motion_error_;  // a MoveAxis cap's outcome, raised by Slewing
    // #4421, per axis: the 60 s limit sent its stop, and no check has verified it. It outlives the jog and the session,
    // since the stop that ends either is only answered, and a session that ends with one owes the relink stop. It ends
    // with a verified check, a capped new MoveAxis of the axis, a GoTo, Park or FindHome the upstream took, a relink
    // stop the upstream took, a stop refused by a parked mount, or a mount at rest (settle_limit_stops_locked()).
    std::array<bool, kAxes> limit_stop_unverified_{false, false, false};
    util::StillnessCheck rest_check_{TaskTime{}};  // the polls since the last stop that ended a jog
    // The rate-offset model's anchor and floor (#2923): dropped by this server's motion, re-anchored before an offset
    // write, cleared at Connect and Disconnect.
    util::RateOffsetModel offset_model_;
    util::RelinkMotionStop relink_stop_;
    // The axes of the session that owes relink_stop_ that moved or kept an unverified limit stop, until the upstream
    // took a stop of the axis or the Connect's store made it axis_moving_ again.
    std::array<bool, kAxes> relink_axes_{false, false, false};
    // The Connect's reads before the store, under transition_mutex_ (only the connect path touches it).
    Settings read_settings_;

    // Guards set_connected() against a concurrent set_connected() only (#528).
    std::mutex transition_mutex_;
    Proxy proxy_;
    // Last, so they are destroyed (their bodies joined) before the members the bodies touch die.
    // One generation per slot: a start on one axis's slot must not supersede another axis's cap.
    std::array<util::OperationGeneration, kAxes> cap_generation_;
    std::array<std::unique_ptr<util::AsyncOperation>, kAxes> move_axis_cap_;
};

}  // namespace

std::unique_ptr<TelescopeDriver> create_remotealpaca_telescope(int device_number, const RemoteDeviceConfig& config,
                                                               ServerAddressSource self) {
    return create_remotealpaca_telescope(device_number, config,
                                         util::make_curl_http_client("AlpacaBridge-remotealpaca/1.0"), std::move(self),
                                         util::default_task_clock());
}

std::unique_ptr<TelescopeDriver> create_remotealpaca_telescope(int device_number, const RemoteDeviceConfig& config,
                                                               std::shared_ptr<util::HttpClient> http,
                                                               ServerAddressSource self, util::TaskClock& clock) {
    return std::make_unique<RemoteAlpacaTelescopeDriver>(device_number, config, std::move(http), std::move(self),
                                                         clock);
}

void set_poll_paused_for_testing(TelescopeDriver& driver, bool paused) {
    if (auto* remote = dynamic_cast<RemoteAlpacaTelescopeDriver*>(&driver)) {
        remote->set_poll_paused(paused);
    }
}

RemoteAlpacaTelescopeSeams& seams_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<RemoteAlpacaTelescopeDriver&>(driver).seams();
}

}  // namespace alpacacore::vendor::remotealpaca
