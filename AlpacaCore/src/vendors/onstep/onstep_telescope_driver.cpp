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
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/host_clock_write_gate.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/lock_gate.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_owner.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/util/move_axis_cap.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/rate_offset_model.h>
#include <alpacacore/util/raw_command_policy.h>
#include <alpacacore/util/slew_settle.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/telescope_command_gate.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <exception>
#include <functional>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::onstep {

namespace {

// OnStep accepts a true arbitrary MoveAxis rate via :RA[n.n]#/:RE[n.n]#
// (real degrees/second, confirmed against Command.ino/Guide.ino) — this is
// a continuous range, not a small set of discrete presets. See
// OnStepProtocolWrapper::move_axis_start().
constexpr double kMaxMoveAxisRateDegPerSec = 4.0;
// Decision 0010, OnStep adoption (#1783, #2495). util::PolledState runs one poll body that samples the mount every
// kStatusPollPeriod, start to start on the task clock (ticks missed behind a slow link are skipped, never made up):
// :GU# and :GRa#/:GDe# on every tick, :GA#/:GZ# on every kSlowPollEvery-th and on the tick that first shows a motion
// ended, so Altitude and Azimuth are never older than the 2 s cache they replace. A full tick is five exchanges, about
// 0.13 s at 9600 baud on the HM-17 (#1242), so the line stays free for commands. kSnapshotMaxAge is the FRESHNESS
// bound: a frame older than it reads `stale` and is still served. Refusal is the link-loss policy of decision 0009 (the
// fault latch and util::kLinkStalenessBound), never staleness.
constexpr auto kStatusPollPeriod = std::chrono::milliseconds(1000);
constexpr int kSlowPollEvery = 2;
constexpr auto kSnapshotMaxAge = std::chrono::milliseconds(3000);
static_assert(kSnapshotMaxAge >= 2 * kStatusPollPeriod, "two poll periods, or a healthy link reads stale");
static_assert(kSnapshotMaxAge < util::kLinkStalenessBound, "freshness must undercut the link-loss bound");
// A pulse guide is measured once it has ended: the poll takes a tick this long after the pulse's end time, and
// IsPulseGuiding reads true until a frame sampled from then on is published (or kPulseMeasureBound after the end, on a
// link that does not answer), so a position read right after IsPulseGuiding goes false is not one taken mid-pulse.
constexpr auto kPulseGuideSettle = std::chrono::milliseconds(50);
constexpr auto kPulseMeasureBound = 2 * kStatusPollPeriod;
constexpr auto kSiteInfoRetryDelay = std::chrono::seconds(2);
// The pier-side settings (#2179) are read at connect and again every kPierSettingsEvery-th regular tick, so a
// preference changed from a handset is followed (a pulse-end tick never lands on it).
constexpr int kPierSettingsEvery = 10;
// Decision 0022: Slewing reads true for this long after a GOTO goes out (slew_hold_), so a getter reads true before
// any :GU# is sampled. Landing never reads the window: it is a :GU# that shows no GOTO, and it clears the window.
// A stale reading cannot end the slew: a reading and the :MS# share the operation lock, and the dispatch
// write-through shows the GOTO until a later reading replaces it. Both firmwares set the GOTO state before :MS#
// replies, so the first :GU# shows it (source and rig evidence: onstep.instructions.md, "A slew while a GOTO runs
// is refused", #1887).
constexpr auto kSlewForceGrace = std::chrono::seconds(2);
// An Alt/Az slew that ended within this of its request on both axes (a fresh :GA#/:GZ# read) gets no correcting GOTO.
// Normal landings are 0-44 arcsec; the first GOTO after a boot misses by 500-600 arcsec on a 52 s slew.
constexpr double kAltAzCorrectionSkipArcsec = 60.0;
// open-astro#1378: how far inside the horizon and overhead limits a MoveAxis
// re-send must stay.
constexpr double kAltitudeLimitMarginDeg = 1.0;
// open-astro#1378: how often a running MoveAxis is re-sent so OnStepX's guide
// time limit (10 s by default) does not end it. Tests advance a FakeTaskClock.
constexpr auto kMoveAxisResendInterval = std::chrono::seconds(7);
// #2406 (motion fails closed, #2396): a GOTO the mount still shows once its bound has passed since its :MS# is
// stopped with AbortSlew's stops, and Slewing raises the failure. The status poll checks it for an async slew, and the
// synchronous slew's wait uses the same bound. The bound follows the base slew rate read at connect (#3755,
// kGotoTravelSeconds) and is never under this floor, which a mount whose rate does not read keeps.
constexpr auto kGotoBoundFloor = std::chrono::seconds(120);
// open-astro#1430: how long Park and FindHome wait for the motion they stopped
// to end, and how long they retry a park or home OnStepX refuses as "in motion"
// (an axis brakes for about 0.4 s at 0.5 deg/s on the HM-17; a home that just
// ended keeps its guide state a moment longer).
constexpr auto kStopSettleTimeout = std::chrono::seconds(6);
constexpr auto kStopSettlePoll = std::chrono::milliseconds(100);
constexpr auto kInMotionRetryWindow = std::chrono::seconds(3);
constexpr auto kInMotionRetryPoll = std::chrono::milliseconds(200);
// OnStepX :GE# codes (docs/reference/commands.md, "Command Error Codes").
constexpr int kCeNone = 0;
// The longest PulseGuide the :Mg[nsew]#### command can carry (#1478).
constexpr int kMaxPulseGuideMs = 9999;
// Rate offsets (OnStepX :SXTR/:SXTD/:GXTR/:GXTD, Mount.command.cpp af1d26bf) are in arcseconds per sidereal second.
// ASCOM RightAscensionRate is seconds of RA per sidereal second (x 15) and DeclinationRate arcseconds per SI second
// (x kSiSecondsPerSiderealSecond). The firmware clamps silently at +/-1800, so a larger request is refused.
constexpr double kRaArcsecPerRaSecond = 15.0;
constexpr double kSiSecondsPerSiderealSecond = 0.9972695663;
constexpr double kRateOffsetLimitArcsecPerSiderealSecond = 1800.0;

// OnStep's limits, orders and argument texts for the telescope command gate (#2258). PulseGuide checks the fault
// before the parked state; MoveAxis and the slews check it after. The :Mg[nsew]#### duration field is 4 digits, so a
// longer pulse is refused instead of pulsing for less than asked (#1478). MoveAxis moves axes 0 and 1; a rate at or
// under 1e-6 is a stop, and a stop is sent on a faulted link (the driver checks the fault once it is sent, #1414).
constexpr util::TelescopeCommandLimits kCommandLimits = [] {
    util::TelescopeCommandLimits limits;
    limits.clock_range = util::MountClockRange::Utc2000To2099;
    limits.pulse_guide_max_ms = kMaxPulseGuideMs;
    static_assert(kMaxPulseGuideMs == 9999, "the PulseGuide duration text names the maximum");
    limits.texts.pulse_duration = "PulseGuide duration must be 0 to 9999 ms";
    limits.texts.move_axis_axis = "MoveAxis axis must be 0 or 1";
    limits.pulse_guide_order = util::ParkedFaultOrder::FaultFirst;
    limits.move_axis_axes = 2;
    limits.move_axis_max_rate = kMaxMoveAxisRateDegPerSec;
    limits.move_axis_stop_epsilon = 1e-6;
    limits.stop_checks_fault = false;
    limits.sync_order = util::ParkedFaultOrder::FaultFirst;
    limits.tracking_rate_max = 3;
    limits.texts.tracking_rate = "TrackingRate must be 0 (sidereal), 1 (lunar), 2 (solar) or 3 (King)";
    limits.rate_offset_ra_scale = kRaArcsecPerRaSecond;
    limits.rate_offset_dec_scale = kSiSecondsPerSiderealSecond;
    limits.rate_offset_max = kRateOffsetLimitArcsecPerSiderealSecond;
    static_assert(kRateOffsetLimitArcsecPerSiderealSecond == 1800.0, "the rate-offset texts name the limit");
    limits.texts.right_ascension_rate_not_finite = limits.texts.right_ascension_rate_range =
        "RightAscensionRate must be within +/-1800 arcseconds per sidereal second at the mount (the firmware clamps "
        "beyond it)";
    limits.texts.declination_rate_not_finite = limits.texts.declination_rate_range =
        "DeclinationRate must be within +/-1800 arcseconds per sidereal second at the mount (the firmware clamps "
        "beyond it)";
    return limits;
}();
constexpr int kCeSlewInMotion = 22;
constexpr int kCeTrue = 25;
// "controller in standby": OnStepX 10.30h Park::request() while the mount is not enabled
constexpr int kCeStandby = 17;
constexpr int kCeNotParked = 11;
constexpr int kCeParked = 9;       // "already parked" (OnStep 4.x answers a park of a parked mount with it)
constexpr int kCeSlewInPark = 18;  // "mount parked or parking" (OnStep 4.x answers a home of a parked mount with it)

std::string describe_onstepx_error(int code) {
    switch (code) {
        case 8:
            return "not parked or at home";
        case 9:
            return "already parked";
        case 10:
            return "park failed";
        case 11:
            return "not parked";
        case 12:
            return "no park position set";
        case 13:
            return "goto failed";
        case 15:
            return "target below the horizon limit";
        case 16:
            return "target above the overhead limit";
        case 17:
            return "controller in standby";
        case 18:
            return "mount parked or parking";
        case 19:
            return "goto already active";
        case 20:
            return "outside configured limits";
        case 21:
            return "hardware fault";
        case 22:
            return "mount still in motion";
        case 23:
            return "slew error";
        default:
            return "error code " + std::to_string(code);
    }
}

// open-astro#1414 (decision 0009): consecutive failed poll probes that latch a link fault in util::PolledState, as on
// SynScan and Celestron; control-path reads do not count (#2495). Each failed probe costs one response timeout, so a
// silent mount latches in about three poll periods plus three timeouts.
constexpr int kLinkFaultThreshold = 3;

// Test seam: the tick number poll_status_tick_for_testing() runs on its own thread through PolledState's probe, which
// takes no argument. Empty on every poll thread.
std::optional<int>& forced_poll_tick() {
    thread_local std::optional<int> tick;
    return tick;
}
// OnStepX numbers its releases from 10 (the HM-17 answers :GVN# with "10.23a"); legacy OnStep is 4.x and older. Only
// OnStepX knows :GXEE#. is_onstepx_version() is in the wrapper, which the focuser shares (#2223).

// What a telescope with no link exchanges through: never connected, so every exchange throws NotConnected ("Not
// connected to mount"), link_alive() is false and no loss is recorded, as the process-wide wrapper answered while
// disconnected before #2223. Never connected, so never closed; never destroyed (exit order).
OnStepProtocolWrapper& no_link() {
    static auto* none = new OnStepProtocolWrapper;  // NOLINT(cppcoreguidelines-owning-memory): never destroyed
    return *none;
}
// Built before main(), so two first exchanges at once never meet in the lazy static's guard, a branch no test can reach
// on purpose (#3371).
[[maybe_unused]] const bool kNoLinkBuilt = (static_cast<void>(no_link()), true);

// Whether the connect asks :GVC# (the product description, decision 0024). A firmware without it sends nothing back
// (an unknown :GV command sets CE_CMD_UNKNOWN with numericReply=false, no "0"), so the read would wait out the whole
// response timeout. OnStepX history: 1b6a020f (2024-05-22) is 10.23a with no 'C' case in the :GV branch; d9de0b8d
// (2024-06-10 06:41:53) adds :GVC# and is still 10.23a, as is 675cd048 (06:44:33); 6cf2e575 (06:44:38, "Upped patch
// level") makes it 10.23b, and every later build answers. 10.24a starts at d09b11af (2024-09-18). So only two
// unreleased 10.23a commits from a three-minute window answer, and the rule is: ask for a major above 10, for 10.24
// and later, and for 10.23 with a patch letter after 'a'; do not ask for 10.23a, 10.23 with no letter, anything older,
// or a version that does not parse.
bool firmware_answers_product_description(const std::string& version) {
    std::size_t pos = 0;
    const auto number = [&](int& out) {
        std::size_t digits = 0;
        while (pos + digits < version.size() && std::isdigit(static_cast<unsigned char>(version[pos + digits]))) {
            ++digits;
        }
        if (digits == 0 || digits > 4) return false;
        out = std::stoi(version.substr(pos, digits));
        pos += digits;
        return true;
    };
    int major = 0;
    int minor = 0;
    if (!number(major) || major < 10) return false;
    if (major > 10) return true;
    if (pos >= version.size() || version[pos] != '.') return false;
    ++pos;
    if (!number(minor)) return false;
    if (minor >= 24) return true;
    if (minor != 23 || pos >= version.size()) return false;
    const char patch = version[pos];
    return patch >= 'b' && patch <= 'z';
}

// Whether an OnStepX version reply is 10.30 with a patch letter of at least `patch_letter`, or 10.31 and later, or a
// major above 10. Requires the whole M.mm reply, optionally followed by one lowercase patch letter. Not 10.30 with no
// letter, an older minor, or a version that does not parse (false, so a caller that wants the other answer for an
// unparseable version negates a check on the same letter).
bool onstepx_version_at_least(const std::string& version, char patch_letter) {
    const char* begin = version.data();
    const char* end = begin + version.size();
    unsigned major = 0;
    unsigned minor = 0;
    const auto [dot, major_error] = std::from_chars(begin, end, major);
    if (major_error != std::errc{} || dot - begin > 4 || dot == end || *dot != '.') return false;
    const auto [suffix, minor_error] = std::from_chars(dot + 1, end, minor);
    if (minor_error != std::errc{} || suffix - (dot + 1) > 4) return false;
    if (suffix != end && (suffix + 1 != end || *suffix < 'a' || *suffix > 'z')) return false;
    return major > 10 || (major == 10 && (minor > 30 || (minor == 30 && suffix != end && *suffix >= patch_letter)));
}

// Whether the firmware takes a client-set RA/Dec rate offset (:SXTR/:SXTD) and applies it at once (#3815). OnStepX
// before the fix eased a small change in over about 20 s (hjd1964/OnStepX#159), so a write could not be verified and
// the driver left the offsets read-only (#3734). OnStepX 79d8e42de makes :SXTR/:SXTD call update(), and a changed
// offset skips the easing. That commit sat for 10 minutes in builds still numbered 10.30c (the patch-level bump to
// 10.30d came 10 minutes later), so those builds stay read-only, which is safe. The rule: 10.30 with a patch letter
// from 'd' on, 10.31 and later, and a major above 10. Not 10.30 with no letter, 10.30c and older, OnStep 4.x, or a
// version that does not parse. No OnStepX command reports the fix, so the version is the only signal.
bool rate_offsets_settable_version(const std::string& version) { return onstepx_version_at_least(version, 'd'); }

// Whether an OnStepX firmware re-zeroes the axes at home when a switch home ends without completing (an abort, a limit
// switch): released 10.30e and earlier. Home::guideDone() calls reset() there (10.27m, 10.30e), setting the instrument
// coordinates to the home position where the axes stopped, and Mount::isHome() is position only, so :GU# shows 'H'.
// Upstream 76a6e0a8 (first released in 10.30f, "Correct homing lifecycle and coordinate trust") drops the coordinate
// trust at the start of the search, no longer resets on an aborted one, and shows 'H' only with trusted coordinates.
// The rule: 10.30 with no patch letter or a letter below 'f', 10.29 and older. Not 10.30f and later, 10.31 and later,
// or a major above 10. A version that does not parse counts as before (the safe answer: AtHome stays false after an
// abort). Only asked of OnStepX firmware (onstepx_).
bool home_rezeroed_on_stop_version(const std::string& version) { return !onstepx_version_at_least(version, 'f'); }

// The sidereal rate in arcseconds per SI second, the unit of :GX90#'s multiple.
constexpr double kSiderealArcsecPerSecond = 15.0410686;

// #2241: while a rate offset runs, RightAscension and Declination (and so DeviceState) serve the commanded model, the
// anchor plus the offsets times the sidereal seconds since it, instead of the frame, which is up to a poll period old
// and moves in the mount's whole steps. Each poll compares its :GRa#/:GDe# with the model at the time of that read and
// re-anchors on the measurement when either axis is more than kOffsetModelGuardArcsec off (four 0.5 arcsec steps of
// the TeSeek HM-17; a mount with larger steps needs at least four of its own), so a stalled axis shows within one poll
// at 40 arcsec/s and within about 40 s at 0.05 arcsec/s, and after kOffsetModelHold without a re-anchor anyway. RA is
// compared in RA-axis arcseconds (hours x kRaAxisArcsecPerHour), the unit the offset and the mount's steps are in.
constexpr double kOffsetModelGuardArcsec = 2.0;
constexpr auto kOffsetModelHold = std::chrono::minutes(30);
constexpr double kRaAxisArcsecPerHour = 15.0 * 3600.0;

// The model's anchor: a position and the task-clock time it holds for (the shared model, util/rate_offset_model.h).
using OffsetAnchor = util::RateOffsetAnchor;

// The anchor plus the offsets (arcseconds per sidereal second, :SXTR/:SXTD; RA in RA-axis arcseconds) times the
// sidereal seconds from the anchor to `at`: the task clock runs in SI seconds, kSiSecondsPerSiderealSecond each, so the
// offsets go to the shared model in hours and degrees per SI second. RA wraps into [0, 24) hours and Dec is clamped to
// +/-90 degrees (util::rate_offset_position()).
Position offset_model_position(const OffsetAnchor& anchor, double ra_offset_arcsec, double dec_offset_arcsec,
                               util::TaskClock::clock::time_point at) {
    const util::RateOffsetRates rates{ra_offset_arcsec / kRaAxisArcsecPerHour / kSiSecondsPerSiderealSecond,
                                      dec_offset_arcsec / 3600.0 / kSiSecondsPerSiderealSecond};
    const OffsetAnchor position = util::rate_offset_position(anchor, rates, at);
    return Position{position.ra_hours, position.dec_degrees};
}

// The guard: a measured position more than kOffsetModelGuardArcsec from the model on either axis (RA the short way
// round, in RA-axis arcseconds).
bool offset_model_disagrees(const Position& model, double ra_hours, double dec_degrees) {
    const double ra_arcsec = std::fabs(util::shortest_ra_delta_hours(ra_hours, model.ra_hours)) * kRaAxisArcsecPerHour;
    const double dec_arcsec = std::fabs(dec_degrees - model.dec_degrees) * 3600.0;
    return ra_arcsec > kOffsetModelGuardArcsec || dec_arcsec > kOffsetModelGuardArcsec;
}

// :GT# in Hz (Mount.command.cpp af1d26bf: 60.164 sidereal, 57.900 lunar, 60.000 solar, 60.136 King) as DriveRates
// 0-3, within 0.01 Hz; nullopt for a rate that is none of them (and for 0, not tracking).
std::optional<int> tracking_rate_for_hz(double hz) {
    constexpr double kRatesHz[] = {60.164, 57.900, 60.000, 60.136};
    for (int rate = 0; rate < 4; ++rate) {
        if (std::fabs(hz - kRatesHz[rate]) <= 0.01) {
            return rate;
        }
    }
    return std::nullopt;
}

// Standard spherical-trig horizontal-to-equatorial transform (azimuth
// measured from North through East). Used to implement SlewToAltAz/
// SlewToAltAzAsync via an ordinary equatorial slew. OnStepX has a native
// Alt/Az GOTO (:Sz/:Sa, then :MA#, Goto.command.cpp); the conversion keeps one
// GOTO path, with its watch, landing judgment and tracking restore.
void alt_az_to_ra_dec(double alt_deg, double az_deg, double lat_deg, double lst_hours, double& ra_hours_out,
                      double& dec_deg_out) {
    const double lat_rad = lat_deg * std::numbers::pi / 180.0;
    const double alt_rad = alt_deg * std::numbers::pi / 180.0;
    const double az_rad = az_deg * std::numbers::pi / 180.0;

    double sin_dec = std::sin(alt_rad) * std::sin(lat_rad) + std::cos(alt_rad) * std::cos(lat_rad) * std::cos(az_rad);
    sin_dec = std::clamp(sin_dec, -1.0, 1.0);
    const double dec_rad = std::asin(sin_dec);

    double cos_ha = (std::sin(alt_rad) - std::sin(lat_rad) * sin_dec) / (std::cos(lat_rad) * std::cos(dec_rad));
    cos_ha = std::clamp(cos_ha, -1.0, 1.0);
    double ha_hours = std::acos(cos_ha) * 180.0 / std::numbers::pi / 15.0;
    if (std::sin(az_rad) > 0.0) {
        ha_hours = 24.0 - ha_hours;
    }

    ra_hours_out = util::wrap_hours(lst_hours - ha_hours);
    dec_deg_out = dec_rad * 180.0 / std::numbers::pi;
}

// One polled frame (decision 0010): what one tick measured, nothing derived. Small and copyable: the snapshot copies
// it under its mutex. `sampled_at` is the task-clock time the tick's first exchange went out; `sample_seq` numbers the
// samples in the order they were taken (each under the operation lock), so two taken at the same task-clock time
// still order.
struct PolledFrame {
    MountStatus status{};
    bool status_known = false;
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
    bool equatorial_known = false;
    // The task-clock time the :GRa#/:GDe# pair stands for (the middle of its exchange), the time the rate-offset
    // model is checked at (#2241).
    util::TaskClock::clock::time_point position_at{};
    double alt_degrees = 0.0;
    double az_degrees = 0.0;
    bool altaz_known = false;
    // A control-path status write ended a motion this frame's Alt/Az were read during; the next poll tick reads them.
    bool altaz_owed = false;
    // The :GA#/:GZ# pair above was read by this sample (not copied from the one before): a motion that ended on this
    // tick leaves it fresh for the Alt/Az correction (send_alt_az_correction_locked()).
    bool altaz_read_now = false;
    util::TaskClock::clock::time_point sampled_at{};
    std::uint64_t sample_seq = 0;
};

// OnStepX's pier-side settings (#2179), read from the mount: the preferred side letter (E, W, B or A), whether the
// meridian flips are on, the meridian limits in minutes past the meridian and the RA-axis limits in degrees.
struct PierSettings {
    char preference = 'B';
    bool flips_enabled = true;
    int east_limit_minutes = 0;
    int west_limit_minutes = 0;
    int axis1_min_degrees = 0;
    int axis1_max_degrees = 0;

    bool operator==(const PierSettings&) const = default;

    util::GemPierPreference model_preference() const {
        switch (preference) {
            case 'E':
                return util::GemPierPreference::East;
            case 'W':
                return util::GemPierPreference::West;
            case 'A':
                return util::GemPierPreference::Auto;
            default:
                return util::GemPierPreference::Best;
        }
    }

    util::GemPierLimits model_limits() const {
        return util::GemPierLimits{east_limit_minutes / 60.0, west_limit_minutes / 60.0,
                                   static_cast<double>(axis1_min_degrees), static_cast<double>(axis1_max_degrees)};
    }

    std::string describe() const {
        return std::string("preferred side ") + preference + (flips_enabled ? ", flips on" : ", flips off") +
               ", meridian limits " + std::to_string(east_limit_minutes) + "/" + std::to_string(west_limit_minutes) +
               " min east/west, RA axis " + std::to_string(axis1_min_degrees) + ".." +
               std::to_string(axis1_max_degrees) + " deg";
    }
};

bool same_status(const MountStatus& a, const MountStatus& b) {
    return a.raw_status == b.raw_status && a.is_tracking == b.is_tracking && a.is_slewing == b.is_slewing &&
           a.is_parked == b.is_parked && a.is_at_home == b.is_at_home && a.is_guide_active == b.is_guide_active &&
           a.is_homing == b.is_homing && a.is_parking == b.is_parking &&
           a.is_pulse_guide_active == b.is_pulse_guide_active && a.side_of_pier == b.side_of_pier;
}

// The :GU# general error a limit switch raises (OnStepX Limits.cpp errorCode(): ERR_LIMIT_SENSE, from
// error.limitSense.axisN.min/max). The only stop code that comes from a switch: the software limits are suspended only
// while a home guides (Limits.cpp poll(), GU_HOME_GUIDE), so the others can stand at a good home.
constexpr int kGeneralErrorLimitSense = 3;

// The :GU# general error of a motor or driver fault (Limits::errorCode(): ERR_MOTOR_FAULT, from the live
// Mount::motorFault(), Mount.brake.cpp). It ranks above the limit switch code, so a switch home stopped by a fault
// that a switch also holds shows this one. A home fails on it (10.30h Home.cpp guideDone(): mount.motorFault()).
constexpr int kGeneralErrorMotorFault = 1;

// The motion a kept error or a watch belongs to (#2296): AtPark raises only a park's, AtHome only a home's.
enum class MotionKind : std::uint8_t { Slew, Park, Home };

// Why the mount stopped, for the :GU# general error codes that stop it (OnStepX Limits::errorCode() and stop()/
// stopAxis1()/stopAxis2(), which abort the GOTO; OnStep 4.x OnStep.ino stopSlewingAndTracking()); nullptr for the
// others: 0 none, 8 sync and 9 park (obsolete), 10 goto sync (4.x ends a slew that does not settle and syncs it),
// 11 unspecified, 13-15 weather, site and NV init.
const char* limit_stop_reason(int code) {
    switch (code) {
        case 1:
            return "on a motor or driver fault";
        case 2:
            return "at the horizon limit";
        case kGeneralErrorLimitSense:
            return "at a limit switch";
        case 4:
            return "at the Dec axis limit";
        case 5:
            return "at the azimuth axis limit";
        case 6:
            return "at the RA axis limit (under the pole)";
        case 7:
            return "at the meridian limit";
        case 12:
            return "at the overhead limit";
        default:
            return nullptr;
    }
}

// #2296: a GOTO whose end frame carries a stop code landed when the mount is this close to its target, unless the
// far-miss judge (#2406) still judges the GOTO: then util::kLandingFarMissArcsec (600 arcsec) decides, as the judge
// fails any GOTO farther off on the same frame. Only a GOTO that judge does not judge (a SideOfPier flip, a GOTO whose
// tracking a Tracking write changed, a GOTO no status showed running) uses this 1 degree. The driver has no landing
// tolerance of its own (landing is a :GU# with no GOTO), so it is generous: 1 degree is 4 minutes of a stopped mount's
// RA drift, far beyond the arcseconds an OnStep GOTO lands within (other drivers here use 3 to 600 arcseconds), so a
// landing is never read as a stop. It is not tightened for those GOTOs: a healthy GOTO can end farther from the target
// the driver sent than the arcseconds it lands within (a Tracking write during the GOTO changes whether the firmware
// holds the target's RA or its hour angle, and a tracking OnStepX GOTO follows the RA and Dec rate offsets on its final
// approach, Goto.cpp poll()), and a stop that ends inside it is still logged with the code (at WARN the first time, its
// repeats at INFO: log_motion_stop_locked()).
constexpr double kStopLandedToleranceDegrees = 1.0;

// Sidereal seconds per SI second: a target held at a fixed hour angle moves this fast in RA (#2296).
constexpr double kSiderealPerSolar = 1.00273790935;

// #2296, #3756: how far in RA (hours) a target held at a fixed hour angle moves from `from` to `to`. Both firmwares
// hold the hour angle of a GOTO that runs with tracking off (OnStepX Goto.cpp moves the target only while tracking;
// OnStep 4.x likewise), so its landing is judged against its target RA advanced by this.
double fixed_hour_angle_ra_drift_hours(util::TaskClock::clock::time_point from, util::TaskClock::clock::time_point to) {
    return std::chrono::duration<double>(to - from).count() * kSiderealPerSolar / 3600.0;
}

// #2296: a park or home the driver started that has not ended within its bound fails. The bound is
// kParkHomeTravelSeconds divided by the mount's base slew rate in deg/s (:GX93# us/step and :GXE4# steps per degree,
// read at connect), clamped to [kParkHomeBoundFloor, kParkHomeBoundCap]. Both firmwares move a park or home at no less
// than a quarter of the base: the slowest preset halves it (OnStepX Goto.cpp, OnStep 4.x Initialize.ino and
// Command.ino clamp the current rate to half the base), and the 4.x switch search halves it again (Home.ino,
// guideRates[8]). A move is at most 180 degrees twice (a visit-home flip, or a search and the offset move), so 1440 s
// at a quarter of 1 deg/s of base, and half again for margin gives 2160 s; the quarter also covers an OnStepX
// AXIS2_SLEW_RATE_PERCENT down to 50 at the slowest preset, which no command reports. A mount whose rate does not read
// keeps the floor, which is never lowered. That is less than the 36 minutes this derivation gives a 1 deg/s base: 20
// minutes covers a 1 deg/s base at half rate with margin (1080 s), not its quarter-rate worst case. The time a
// GOTO waits at home ('w') is not counted.
constexpr auto kParkHomeBoundFloor = std::chrono::minutes(20);
constexpr double kParkHomeTravelSeconds = 2160.0;  // seconds at 1 deg/s of base slew rate
constexpr auto kParkHomeBoundCap = std::chrono::hours(24);
// #3755: the GOTO bound is kGotoTravelSeconds divided by the same base slew rate, clamped to
// [kGotoBoundFloor, kGotoBoundCap]. A GOTO moves each axis about 180 degrees at most (a meridian flip; the meridian
// limits add tens of degrees, inside the margin), once, at no less than a quarter of the base by the reasoning above,
// so half the park and home travel: 1080 s at 1 deg/s of base (a 1 deg/s flip takes 180 s at full rate). The time a
// flip waits at home is not counted, as for the park and home. The cap is the park and home floor: it covers a
// 0.5 deg/s base flipping at the slowest preset (720 s), and a GOTO still running after it is a fault on any mount.
constexpr double kGotoTravelSeconds = kParkHomeTravelSeconds / 2.0;
constexpr auto kGotoBoundCap = std::chrono::minutes(20);
// The verified stop's budget (util::kStopVerifyBudget, 3 s) is too short for a slow mount (a DIY OnStepX 10.30h
// controller at 1.5 deg/s, 2026-12: the MoveAxis cap logged "the stop failed" while the axis was still braking).
// OnStepX keeps the braking distance at every slew-speed preset (Goto.cpp:967-984; 0.5x-2x of the base rate, a user
// setting at run time), so a slower preset brakes longer. A MoveAxis stop brakes over SLEW_ACCELERATION_DIST (5
// degrees, Config.defaults.h:904; Guide.cpp:113/183), so at the 0.5x preset (Goto.command.cpp:572-576) it takes 2 x 5 /
// (0.5 x base) = 20 / base s: 20 s at the 1.0 deg/s default (SLEW_RATE_BASE_DESIRED, :895). The budget adds kStopSpare
// for the stillness check, never under the default, at most kStopBudgetCap. AbortSlew of a GOTO uses the 2 degree rapid
// stop (SLEW_RAPID_STOP_DIST, :907) and is shorter. A base rate under about 0.87 deg/s hits the cap and can still
// report "the stop failed" at the 0.5x preset while it brakes. The stop is sent at 0 s and resent at about 1 s and
// 2 s as for every driver; the longer budget only lets the check keep watching, without more stops, until the mount is
// still or the budget ends.
constexpr double kStopBrakingDegrees = 2.0 * 5.0;
constexpr double kSlowestPresetFactor = 0.5;
constexpr auto kStopSpare = std::chrono::seconds(2);
constexpr auto kStopBudgetCap = std::chrono::seconds(25);

}  // namespace

class OnStepTelescopeDriver : public TelescopeDriver, protected alpacacore::AsyncConnectable {
    // Decision 0016 (#1449): getters never wait on device I/O. Two locks, in this order:
    //   transition_mutex_ -> io_mutex_ (the operation lock) -> mutex_ (the state lock, a leaf)
    // io_mutex_ keeps one command's exchanges and state writes together: every command that reaches the wire
    // holds it for the whole command and releases it wherever it released mutex_ (a sleep, a wait). Some
    // sequences must not be split: :GE# answers for the command right before it, and :Sr#/:Sd# set the target
    // the :MS# or :CM# after them uses. mutex_ is never held ACROSS an exchange: every call through Wire drops
    // it for the call and takes it back after. The protocol wrapper's own lock serialises the wire itself.
    //
    // Decision 0010 (#1783, #2495): the polled getters and DeviceState read polled_ (util::PolledState), whose poll
    // body calls probe() every second, so a getter takes mutex_ alone (StateLock::Mode::State) and never reaches the
    // wire. The probe takes the operation lock for its exchanges, like a command, and publishes the frame itself
    // under mutex_ with the operation lock released. The PolledState mutexes are leaves under mutex_.
    //
    // The gate itself (which locks this thread holds, StateLock's two modes, dropping mutex_ around an exchange)
    // is util::LockGate (lock_gate.h, #1729).

public:
    // The driver's state lock, with the operation lock above it in Mode::Io (util::StateLock). Mode::State
    // is for the getters, the setters that send nothing and the MoveAxis re-send's scheduling read: they take
    // no operation lock and never reach the wire.
    using StateLock = util::StateLock;

private:
    // Every exchange with the mount goes through this gate (the controller's shared link behind it, #2223). The
    // caller holds the operation lock; it gives up the state lock for the call, if it holds it, and takes it
    // back after (also when the call throws). A caller without the operation lock is a defect: it throws
    // DriverException instead of reaching the wire. With no link held the exchange meets no_link(), which throws
    // NotConnected.
    class Wire {
    public:
        explicit Wire(const OnStepTelescopeDriver& driver) : driver_(driver) {}

        template <typename F>
        decltype(auto) call(F&& f) const {
            const util::LockGate& gate = driver_.lock_gate_;
            if (!gate.holds_io()) {
                throw AlpacaException("OnStep: a mount exchange without the operation lock",
                                      AlpacaError::DriverException);
            }
            return gate.exchange([&]() -> decltype(auto) {
                const auto link = driver_.link_.load();  // held for the call: a Disconnect cannot close it under us
                return f(link ? *link : no_link());
            });
        }

        // No I/O, no wrapper lock held across a wait: called directly.
        bool link_alive() const { return driver_.link_alive(); }

        // A command and the :GE# that reads its code, back to back on the shared link (#2223): a sibling device's
        // exchange between them would replace the code. Taken with the state lock released.
        struct Sequence {
            std::shared_ptr<OnStepProtocolWrapper> link;  // first: outlives the lock below
            OnStepProtocolWrapper::Sequence lock;
        };
        Sequence hold_sequence() const {
            return call([this](auto&) {
                Sequence sequence{driver_.link_.load(), {}};
                if (sequence.link) {
                    sequence.lock = sequence.link->hold_sequence();
                }
                return sequence;
            });
        }

        // Lets go of the link (Disconnect, a relink, a failed connect), with the state lock released: the last holder
        // closes the port. Its loss stamps stay with this driver for the next connect (#521).
        void release_link() const {
            call([this](auto&) { driver_.release_link(); });
        }
        void declare_link_lost(const std::string& reason) const {
            call([&](auto& p) { p.declare_link_lost(reason); });
        }
        std::string get_product_name() const {
            return call([](auto& p) { return p.get_product_name(); });
        }
        std::string get_version_number() const {
            return call([](auto& p) { return p.get_version_number(); });
        }
        std::string get_product_description() const {
            return call([](auto& p) { return p.get_product_description(); });
        }
        std::optional<int> get_mount_coords_mode() const {
            return call([](auto& p) { return p.get_mount_coords_mode(); });
        }
        std::optional<char> get_preferred_pier_side() const {
            return call([](auto& p) { return p.get_preferred_pier_side(); });
        }
        std::optional<bool> get_pier_flips_enabled() const {
            return call([](auto& p) { return p.get_pier_flips_enabled(); });
        }
        std::optional<int> get_meridian_limit_minutes(bool east) const {
            return call([&](auto& p) { return p.get_meridian_limit_minutes(east); });
        }
        std::optional<int> get_axis1_limit_degrees(bool maximum) const {
            return call([&](auto& p) { return p.get_axis1_limit_degrees(maximum); });
        }
        std::optional<bool> get_tangent_arm() const {
            return call([](auto& p) { return p.get_tangent_arm(); });
        }
        std::optional<bool> get_sector_gear() const {
            return call([](auto& p) { return p.get_sector_gear(); });
        }
        std::optional<double> get_base_slew_degrees_per_second() const {
            return call([](auto& p) { return p.get_base_slew_degrees_per_second(); });
        }
        Position get_position() const {
            return call([](auto& p) { return p.get_position(); });
        }
        AltAz get_alt_az() const {
            return call([](auto& p) { return p.get_alt_az(); });
        }
        AltitudeLimits get_altitude_limits() const {
            return call([](auto& p) { return p.get_altitude_limits(); });
        }
        MountStatus get_status() const {
            return call([](auto& p) { return p.get_status(); });
        }
        void set_target_ra(double ra_hours) const {
            call([&](auto& p) { p.set_target_ra(ra_hours); });
        }
        void set_target_dec(double dec_degrees) const {
            call([&](auto& p) { p.set_target_dec(dec_degrees); });
        }
        std::string goto_current_position_on_side(char side) const {
            return call([&](auto& p) { return p.goto_current_position_on_side(side); });
        }
        std::string slew_to_target() const {
            return call([](auto& p) { return p.slew_to_target(); });
        }
        std::string sync_to_target() const {
            return call([](auto& p) { return p.sync_to_target(); });
        }
        void abort_slew(bool drain_ack = true) const {
            call([&](auto& p) { p.abort_slew(drain_ack); });
        }
        void start_tracking(bool use_enable_command) const {
            call([&](auto& p) { p.start_tracking(use_enable_command); });
        }
        void stop_tracking() const {
            call([](auto& p) { p.stop_tracking(); });
        }
        bool set_tracking_checked(bool on, bool use_enable_command) const {
            return call([&](auto& p) { return p.set_tracking_checked(on, use_enable_command); });
        }
        void set_tracking_rate(int rate) const {
            call([&](auto& p) { p.set_tracking_rate(rate); });
        }
        std::optional<double> get_tracking_rate_hz() const {
            return call([](auto& p) { return p.get_tracking_rate_hz(); });
        }
        bool set_rate_offset_ra(double arcsec_per_sidereal_second) const {
            return call([&](auto& p) { return p.set_rate_offset_ra(arcsec_per_sidereal_second); });
        }
        bool set_rate_offset_dec(double arcsec_per_sidereal_second) const {
            return call([&](auto& p) { return p.set_rate_offset_dec(arcsec_per_sidereal_second); });
        }
        std::optional<double> get_rate_offset_ra() const {
            return call([](auto& p) { return p.get_rate_offset_ra(); });
        }
        std::optional<double> get_rate_offset_dec() const {
            return call([](auto& p) { return p.get_rate_offset_dec(); });
        }
        std::optional<double> get_pulse_guide_rate() const {
            return call([](auto& p) { return p.get_pulse_guide_rate(); });
        }
        bool park() const {
            return call([](auto& p) { return p.park(); });
        }
        bool set_park() const {
            return call([](auto& p) { return p.set_park(); });
        }
        bool unpark() const {
            return call([](auto& p) { return p.unpark(); });
        }
        void find_home() const {
            call([](auto& p) { p.find_home(); });
        }
        std::optional<int> get_last_command_error() const {
            return call([](auto& p) { return p.get_last_command_error(); });
        }
        void select_max_slew_rate() const {
            call([](auto& p) { p.select_max_slew_rate(); });
        }
        void move_axis_start(int direction, double rate_deg_per_sec) const {
            call([&](auto& p) { p.move_axis_start(direction, rate_deg_per_sec); });
        }
        void move_axis_stop(int direction, bool drain_ack = true) const {
            call([&](auto& p) { p.move_axis_stop(direction, drain_ack); });
        }
        void pulse_guide(int direction, int duration_ms) const {
            call([&](auto& p) { p.pulse_guide(direction, duration_ms); });
        }
        SiteInfo get_site_info() const {
            return call([](auto& p) { return p.get_site_info(); });
        }
        void set_latitude(double latitude_degrees) const {
            call([&](auto& p) { p.set_latitude(latitude_degrees); });
        }
        void set_longitude(double longitude_degrees) const {
            call([&](auto& p) { p.set_longitude(longitude_degrees); });
        }
        TimeInfo get_time() const {
            return call([](auto& p) { return p.get_time(); });
        }
        void set_time(const TimeInfo& info) const {
            call([&](auto& p) { p.set_time(info); });
        }
        std::string send_command(const std::string& command) const {
            return call([&](auto& p) { return p.send_command(command); });
        }
        void send_command_blind(const std::string& command) const {
            call([&](auto& p) { p.send_command_blind(command); });
        }

    private:
        const OnStepTelescopeDriver& driver_;
    };
    Wire wire() const { return Wire(*this); }

    // True when this thread holds the operation lock (a command, or the connect itself).
    bool holds_io_lock() const { return lock_gate_.holds_io(); }

    // A slew or sync to (ra, dec) sets both targets, except one a client wrote
    // while the command ran: the target setters take mutex_ alone (#1728
    // review), so a write can land during any exchange of the command, its
    // checks' :GU# or site reads included. Each entry point takes the snapshot
    // right after its StateLock, before any of them, so that write stands.
    struct TargetWrites {
        std::uint64_t ra;
        std::uint64_t dec;
    };
    TargetWrites target_writes_locked() const { return {target_ra_writes_, target_dec_writes_}; }
    void store_target_locked(double ra, double dec, TargetWrites before) {
        if (target_ra_writes_ == before.ra) {
            target_ra_hours_ = ra;
            target_ra_set_ = true;
        }
        if (target_dec_writes_ == before.dec) {
            target_dec_degrees_ = dec;
            target_dec_set_ = true;
        }
    }

public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    OnStepTelescopeDriver(int device_number, const ConnectionInfo& connection_info,
                          std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
                          std::optional<double> site_elevation_m, std::optional<bool> sync_time_on_connect,
                          util::ConnectionResolver<ConnectionInfo> connection_resolver = {},
                          util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("OnStep"),
          clock_(clock),
          device_number_(device_number),
          connection_info_(connection_info),
          connection_resolver_(std::move(connection_resolver)),
          connected_(false),
          site_elevation_m_(site_elevation_m.value_or(std::numeric_limits<double>::quiet_NaN())),
          pending_site_latitude_(site_latitude_deg),
          pending_site_longitude_(site_longitude_deg),
          pending_site_elevation_(site_elevation_m),
          sync_time_on_connect_(sync_time_on_connect.value_or(false)) {
        seams_.move_axis_resend_spawn.bind(move_axis_resend_);
        seams_.move_axis_cap_spawn.bind(move_axis_cap_);
        seams_.park_home_spawn.bind(park_home_);
        seams_.status_poll_spawn.bind(polled_);
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
        seams_.pulse_measurement_spawn.bind(pulse_measurement_);
        seams_.clock_resync_spawn.bind(clock_resync_);
    }

    ~OnStepTelescopeDriver() override {
        // MUST be first, before members the async connection task touches
        // are destroyed (AsyncConnectable base contract). The other workers,
        // the MoveAxis re-send (#1378) and the Park/FindHome tail (#1430),
        // are joined next without the driver locks (they take them to send).
        shutdown_connection();
        stop_status_poller();
        abort_verify_.cancel_all_and_join();  // after the poll, whose tick may start it (#2698)
        clock_resync_.cancel_all_and_join();  // takes both driver locks to write (#2419)
        move_axis_resend_.cancel_all_and_join();
        move_axis_cap_.join();
        park_home_.cancel_all_and_join();
        if (connected_) {
            try {
                // OnStepTelescopeDriver is the most-derived class (no further
                // override exists to miss), so the analyzer's "bypasses
                // virtual dispatch" warning doesn't apply here.
                set_connected(false);  // NOLINT(clang-analyzer-optin.cplusplus.VirtualCall): most-derived class
            } catch (...) {            // NOLINT(bugprone-empty-catch): best-effort teardown
                // Best-effort teardown during destruction.
            }
        }
        // Last: a link a sibling device still holds must not keep a clock that may die with this driver (a test's
        // FakeTaskClock).
        release_link();
    }

    int get_device_number() const override { return device_number_; }

    // Decision 0024: OnStep is the brand, and the model is OnStepX's :GVC# product description, read at connect;
    // a firmware without :GVC# is "OnStep Telescope". Kept across a disconnect, like the Sky-Watcher model.
    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        return model_cache_.empty() ? "OnStep Telescope" : model_cache_;
    }

    DeviceType get_device_type() const override { return DeviceType::Telescope; }

    std::string fallback_unique_id() const override { return "OnStep_" + std::to_string(device_number_); }

    std::string get_description() const override { return "OnStep LX200-Protocol Telescope Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore OnStep Driver v0.1"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Product name + firmware version captured at connect; web-UI only.
    // The connect no longer holds mutex_ across its exchanges: it holds
    // transition_mutex_ and io_mutex_ for its whole multi-second run and
    // takes mutex_ only between exchanges (decision 0016), so mutex_ would
    // serve here now. firmware_mutex_ is kept anyway, held only for the copy:
    // it is the shared rule's guard (driver-lifecycle, "Device firmware / SDK
    // version"), the configureddevices listing then never queues behind the
    // state writes of a getter or a command, and the connect fills the cache
    // without firmware_mutex_ held across its :GVP#/:GVN# reads.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_cache_.empty()) {
            return std::nullopt;
        }
        return firmware_cache_;
    }

    int get_interface_version() const override { return 4; }

    // Lock-free on purpose (open-astro#910, decision 0016 rule 3): set_connected(true) holds
    // transition_mutex_ and io_mutex_ for the whole connect (port open, handshake, site and time
    // sync, the first frame, and an auto-detect scan when the port is not explicit). The
    // router checks Connecting before most Connected reads, but DeviceState
    // calls this with no such check, and a read that lands just before the
    // connect task shows as running gets past it; with mutex_ taken here those
    // once waited for the whole connect. link_alive() takes no lock a connect holds: the wrapper mutex_
    // only by try_lock, otherwise only short leaf mutexes (a stat(), a few fields).
    // It reads published_connected_, raised only at the end of a connect, so
    // Connected stays false while Connecting is true. Same rule as SynScan
    // (#130); the blocking-driver list lives in async_connectable.h.
    bool get_connected() const override {
        // A removed or re-enumerated adapter reads as not connected (#1241).
        return published_connected_.load() && link_alive();
    }

    // The held link is there and not lost, by the wrapper or by the poll's loss bound (no I/O; decision 0009).
    // Lock-free: the link pointer and the loss latch are atomic.
    bool link_alive() const {
        const auto link = link_.load();
        return link && link->link_alive() && !polled_.link_lost();
    }

    // PolledState's on_lost, on the poll thread with no driver lock held: a fault, or a frame no probe refreshed,
    // standing for util::kLinkStalenessBound. The wrapper records the loss and closes the port, as for a pulled adapter
    // (#1241), so the #521 relink stops time the outage; a sibling device on the link reads it too (#2223).
    // The link is held: the poll is joined before every release_link(), and the relink calls it before its own.
    void declare_poll_loss() const {
        seams_.poll_loss_before_declare();
        const auto link = link_.load();
        const std::string bound =
            std::to_string(std::chrono::duration_cast<std::chrono::seconds>(util::kLinkStalenessBound).count()) + " s";
        const std::string fault = polled_.fault();
        link->declare_link_lost(fault.empty() ? "no state frame for " + bound : "no reply for " + bound + ": " + fault);
    }

    // Why the held link was lost, or "" (no I/O).
    std::string link_lost_reason() const {
        const auto link = link_.load();
        return link ? link->link_lost_reason() : std::string();
    }

    // Drops this driver's hold on the link. Its loss stamps move into the driver first, so the next connect times
    // the #521 outage whichever link it then takes (a re-scan to another port included), as the process-wide
    // wrapper's stamps did before #2223; then its clock is handed back, since a sibling may hold the link on.
    // Under the operation lock, or in the destructor; never under mutex_ (the last holder closes the port).
    void release_link() const {
        std::shared_ptr<OnStepProtocolWrapper> link = link_.exchange(nullptr);
        if (!link) {
            return;
        }
        if (const auto lost_at = link->consume_link_lost_at()) {
            carried_lost_at_ = lost_at;
            carried_alive_at_ = link->consume_last_alive_before_loss();
        }
        link->release_task_clock(clock_);
        link.reset();
    }

    // NotConnected exactly when Connected reads false, without mutex_.
    void check_connected_lock_free() const {
        if (!get_connected()) {
            throw AlpacaException("Not connected to OnStep mount", AlpacaError::NotConnected);
        }
    }

    // The latched fault for the getters that read lock-free, so they never wait behind serial I/O under mutex_
    // (#1449): PolledState keeps it under a leaf mutex of its own. The poll's probes make a standing fault a lost link.
    void throw_if_faulted_lock_free() const {
        const std::string fault = polled_.fault();
        if (!fault.empty()) {
            throw AlpacaException("OnStep mount communications compromised: " + fault, AlpacaError::DriverException);
        }
    }

    // Why the serial link was lost, kept until the next Connect or Disconnect,
    // or else the latched fault of a silent mount (decision 0009). The wrapper's
    // reason and the poll's fault under their own narrow mutexes: never waits on mutex_.
    std::string get_link_fault() const override {
        (void)link_alive();  // notice an unplug the listing would otherwise miss
        const std::string reason = link_lost_reason();
        if (!reason.empty()) {
            return "Link to the mount lost (" + reason + "); reconnect";
        }
        // A latched fault: Connected still true, reads refused (#1414).
        const std::string fault = polled_.fault();
        return fault.empty() ? std::string{} : "Mount not answering (" + fault + ")";
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        const Wire protocol = wire();
        // Decision 0016: the whole call runs under transition_mutex_, which no getter takes. Every exchange
        // below goes through Wire, with mutex_ free; io_mutex_ is held from the first state write to the end.
        // A getter meanwhile reads NotConnected (check_connected()) instead of waiting for the connect.
        // open-astro#2419: declared before the transition lock, so it runs after the lock is released: a host clock
        // change on_host_clock_changed() could not act on while this call held the lock (it never waits for it) is
        // acted on here, with no driver lock held. Checked while the lock was still held, a change that failed its
        // try_lock after the check would stay pending with nobody to start it. A change seen while disconnected is
        // dropped, so a disconnect's leaves nothing for the next connect.
        struct DrainPendingClockResync {
            OnStepTelescopeDriver& self;
            ~DrainPendingClockResync() { self.drain_pending_clock_resync(); }
        } drain_pending_clock_resync_on_exit{*this};
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Test seam: runs as this call returns, after everything below it, just before the transition lock is
        // released.
        struct BeforeTransitionUnlock {
            const OnStepTelescopeDriver& self;
            ~BeforeTransitionUnlock() { self.seams_.connected_before_transition_unlock.run_noexcept(); }
        } before_transition_unlock{*this};
        // The status poll and the pulse-end tick end before a disconnect or a relink closes the port, and are
        // joined with no driver lock held: their bodies take them (decision 0006 rule 4). A fresh connect joins
        // them too: a pulse-end body a PulseGuide started after a Disconnect's join would otherwise live on into
        // the new session. No poll body runs during a connect. The host clock re-sync is drained the same way.
        const auto end_session_bodies = [&] {
            stop_status_poller();
            abort_verify_.cancel_all_and_join();  // after the poll, whose tick may start it (#2698)
            clock_resync_.cancel_all_and_join();  // every reaper holds transition_mutex_ (or is the destructor)
            move_axis_cap_.join();                // a body mid-stop takes the operation lock, so no driver lock is held
        };
        if (!connected || !connected_) {
            end_session_bodies();
        }
        seams_.connect_before_state_lock();  // test seam: transition_mutex_ alone held
        StateLock lock(lock_gate_);
        // Sampled once, under the lock (#3921), so a loss that lands while this call waits for it is a lost link too.
        // The old bodies end before the relink: the poll may still owe declare_poll_loss() the link the relink
        // releases.
        const bool lost = connected && connected_ && !protocol.link_alive();
        if (lost) {
            lock.unlock();
            end_session_bodies();
            lock.lock();
        }
        // #2296: the watch on a GOTO, park or home the driver started, kept through a relink that leaves the motion
        // running (stop_motion_after_link_loss_locked()), so its end is still checked. Its kept failure is not.
        std::optional<WatchedMotion> relink_watch;
        // A Connected=true against a lost link must reconnect, not return as
        // already connected (decision 0009 point 4, #1241).
        if (lost) {
            ALPACA_LOG_WARN("OnStep", "Connect requested on a lost link; reconnecting");
            if (polled_.link_lost()) {
                declare_poll_loss();  // a loss the poll latched and did not close yet: stamped for the #521 stops
            }
            published_connected_ = false;
            connected_ = false;  // before the close: a getter during it reads NotConnected (decision 0016)
            protocol.release_link();
            relink_watch = watched_motion_;
            reset_session_state_locked();
        }
        // Base gates BEFORE the idempotency check: a sync disconnect during
        // an in-flight connect looks idempotent (both sides see
        // disconnected) and would be silently dropped without the record; a
        // connect must honor a newer pending disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(connected_)) {
            return;
        }
        if (connected && consume_pending_disconnect(connected_)) {
            return;
        }
        if (connected == connected_) {
            return;
        }

        if (connected) {
            // An auto-detected mount resolves its port here, not in the factory (#659). The scan and the
            // open go through Wire like every exchange: the state lock is released for them and taken back
            // before the outcome or its exception leaves. The connection members the scan writes are read
            // only under transition_mutex_, which this call holds; io_mutex_ stays held. The link is the
            // controller's shared one (#2223): a sibling device's open link is joined, not opened again.
            protocol.call([&](auto&) {
                util::connect_resolved(
                    connection_info_, connection_resolved_, connection_resolver_,
                    [this](const ConnectionInfo& info) {
                        std::string reason;
                        auto link = OnStepProtocolWrapper::acquire(info, &reason, connect_cancel());
                        if (link) {
                            // The link's loss stamps read this driver's clock (decision 0005).
                            link->set_task_clock(clock_);
                            link_.store(std::move(link));
                        } else {
                            if (const std::string cancelled = connect_cancel_message("OnStep mount");
                                !cancelled.empty()) {
                                throw AlpacaException(cancelled);
                            }
                            // The wrapper's reason (a port another device holds, #1202)
                            // goes to the operator.
                            const std::string message = reason.empty() ? "Failed to connect to OnStep mount"
                                                                       : "Failed to connect to OnStep mount: " + reason;
                            // Refused TCP connect, vanished serial node, or a port another connected
                            // device now holds (#1202): stale, re-scan.
                            if (info.type == ConnectionType::Network || util::serial_endpoint_stale(info.port_path)) {
                                throw util::StaleEndpoint(message);
                            }
                            throw AlpacaException(message);
                        }
                    },
                    "OnStep");
            });
            connected_ = true;
            const std::optional<std::string> relink_stop_error = stop_motion_after_link_loss_locked();
            if (relink_stop_error) {
                relink_watch.reset();  // the driver stopped the motion: its end is the driver's own
            }
            polled_.reset();
            site_latitude_known_ = false;
            site_longitude_known_ = false;
            utc_offset_.clear();
            mount_clock_unreadable_.reset();
            client_disagreement_warned_ = false;
            firmware_reports_guide_move_ = false;
            target_ra_set_ = false;
            target_dec_set_ = false;
            clear_manual_motion_locked();
            slew_hold_.clear();
            clear_pulse_guides_locked();
            tracking_before_slew_ = false;
            untrack_after_slew_ = false;
            alt_az_correction_.reset();
            status_read_since_move_ = false;
            begin_motion_command_locked();  // no stored motion failure or stop check outlives a session (#2406)
            if (relink_stop_error) {        // checked and sent again, as AbortSlew's (#3348)
                request_abort_verify_locked(relink_stop_error->empty());
            }
            synced_this_session_ = false;  // the first sync of a session is not bounded (#2406)
            last_site_info_attempt_ = std::chrono::steady_clock::time_point::min();
            site_read_warned_ = false;

            // These reads run without firmware_mutex_: get_device_firmware()
            // takes only that lock and must not wait for a serial round trip
            // (decision 0016). Only the store is under it.
            std::string firmware_version;
            std::string firmware;
            std::string model;
            try {
                std::string product = protocol.get_product_name();
                firmware_version = protocol.get_version_number();
                firmware = product + (firmware_version.empty() ? "" : (" " + firmware_version));
            } catch (...) {  // NOLINT(bugprone-empty-catch): the firmware name stays empty
                firmware.clear();
            }
            {
                std::lock_guard<std::mutex> fwlock(firmware_mutex_);
                firmware_cache_ = firmware;
            }

            // OnStepX only, and only a release that has :GVC# (firmware_answers_product_description()); the "0"
            // guard below is for a build that answers anyway.
            if (firmware_answers_product_description(firmware_version)) {
                try {
                    // The builder's free text: its qualifiers and anything after a comma leave the name, and an
                    // "OnStepX" description is not branded twice.
                    std::string description = util::without_qualifiers(protocol.get_product_description());
                    if (const auto comma = description.find(','); comma != std::string::npos) description.resize(comma);
                    if (!description.empty() && description != "0") model = util::branded_name("OnStep", description);
                } catch (...) {  // NOLINT(bugprone-empty-catch): the default name stays
                    // Unknown: the name stays "OnStep Telescope".
                }
            }
            // OnStepX applies refraction to the RA/Dec it reports unless it was
            // built for observed-place coordinates; :GXEE# says which (#1216).
            refraction_from_firmware_.reset();
            pier_settings_.reset();
            reset_rate_state_locked();
            onstepx_ = is_onstepx_version(firmware_version);
            rate_offsets_settable_ = rate_offsets_settable_version(firmware_version);
            home_rezeroed_on_stop_ = onstepx_ && home_rezeroed_on_stop_version(firmware_version);
            home_position_untrusted_ = false;  // a reconnect forgets an abort it did not see
            firmware_identified_ = !firmware_version.empty();
            if (onstepx_) {
                try {
                    if (const auto mode = protocol.get_mount_coords_mode()) {
                        refraction_from_firmware_ = (*mode != 0);
                    }
                } catch (...) {  // NOLINT(bugprone-empty-catch): DoesRefraction keeps the local flag
                    // Unknown: DoesRefraction keeps the settable local flag.
                }
                // The pier-side settings (#2179): a mount that does not answer them leaves them unknown, which
                // never fails the connect; SideOfPier then follows the mount's letter and DestinationSideOfPier
                // the hour-angle rule.
                try {
                    refresh_pier_settings_locked(/*at_connect=*/true);
                } catch (const std::exception& ex) {
                    ALPACA_LOG_WARN("OnStep", std::string("Pier-side settings unknown: ") + ex.what());
                }
            }
            // The tangent-arm and sector-gear flags (#3630): read here, with the session state above reset and
            // onstepx_ and firmware_identified_ set, so FindHome sends no bare-digit read of its own. A reply that
            // is neither digit or a failed read leaves them unknown (FindHome reads them again); a lost link is
            // not decided here either, as for the reads above: the link check after the seed fails the connect.
            // The helper logs any other failure at INFO and returns, so this catch sees only a lost link, logged
            // once at WARN.
            try {
                read_home_geometry_locked();
            } catch (const std::exception& ex) {
                ALPACA_LOG_WARN("OnStep", std::string("Tangent-arm and sector-gear flags unknown: ") + ex.what());
            }

            // Each coordinate is known only once its own write landed (or the
            // mount's pair was read): a field whose write failed stays unknown,
            // so its getter throws instead of serving a default 0.0, and the
            // pair counts as known (site_known_locked()) only with both. The
            // :Gt#/:Gg# read below, then the status poll, fetch the mount's
            // pair while it is not (ensure_site_info_cached_locked()).
            //
            // Neither firmware refuses :St#/:Sg# for the mount's state (aligned,
            // parked, slewing): OnStepX (Site.command.cpp) and OnStep 4.x
            // (Command.ino) answer 0 only for a value they cannot parse or that
            // is out of range. A failed write is therefore a bad config value or
            // a link that did not answer. The connect still succeeds, as before,
            // with the mount's own site read back below; the config values stay
            // as they are and are written again at the next connect.
            if (pending_site_latitude_.has_value()) {
                try {
                    protocol.set_latitude(pending_site_latitude_.value());
                    site_latitude_cached_ = pending_site_latitude_.value();
                    site_latitude_known_ = true;
                } catch (const std::exception& ex) {
                    ALPACA_LOG_WARN("OnStep", std::string("Site latitude from the device config not written to the "
                                                          "mount; using the mount's own site: ") +
                                                  ex.what());
                }
            }
            if (pending_site_longitude_.has_value()) {
                try {
                    protocol.set_longitude(pending_site_longitude_.value());
                    site_longitude_cached_ = pending_site_longitude_.value();
                    site_longitude_known_ = true;
                } catch (const std::exception& ex) {
                    ALPACA_LOG_WARN("OnStep", std::string("Site longitude from the device config not written to the "
                                                          "mount; using the mount's own site: ") +
                                                  ex.what());
                }
            }
            if (pending_site_elevation_.has_value()) {
                site_elevation_m_ = pending_site_elevation_.value();
            }
            // A failed time sync (the mount refused :SG#/:SL#/:SC#, or did not
            // answer) leaves the mount on its own clock, which the read below
            // then seeds UTCDate from. The connect still succeeds, as for the
            // site writes above (#1754).
            // open-astro#2419: this connect decides on the host clock here, so a change seen before now needs no
            // re-sync of its own; one seen from here to the end of this call re-syncs as it returns. Untrusted, the
            // gate logs the skip (#2480): a Pi with no RTC boots on the time of its last shutdown, and writing it put
            // RC51's mount 6 h 48 min out (#2419). The site writes above do not depend on it, and the read below
            // seeds UTCDate.
            host_clock_gate_.drop_owed();
            host_clock_gate_.begin_connect();
            if (sync_time_on_connect_ && host_clock_gate_.may_write()) {
                try {
                    set_utc_date_locked(std::chrono::system_clock::now());
                } catch (const std::exception& ex) {
                    ALPACA_LOG_WARN("OnStep", std::string("Time sync on connect failed; the mount keeps its own "
                                                          "clock: ") +
                                                  ex.what());
                }
            }
            // The mount clock is read here, once, so UTCDate (and so DeviceState)
            // performs no serial exchange of its own (#1478); a written UTCDate needs none.
            if (!utc_offset_.valid()) {
                seed_utc_from_mount_locked();
            }
            try {
                // Continuous-motion (:Mn#/:Ms#/:Me#/:Mw#) commands run at
                // whatever slew rate the firmware currently has selected;
                // pin it to max on connect so MoveAxis completes promptly.
                protocol.select_max_slew_rate();
            } catch (...) {  // NOLINT(bugprone-empty-catch): MoveAxis keeps the current rate
            }

            // The first frame, so the first property reads, status flags included,
            // are served from memory the moment Connect returns (ConformU's
            // fast-response targets, #1242), and the mount's site when the
            // config did not set both coordinates.
            seed_snapshot_locked();
            if (relink_watch) {
                // #2296, #2406: the relink left the watched motion running, which only a park still running gets
                // (stop_motion_after_link_loss_locked()). Its first status since the outage decides at once, by the
                // same end rules as any other, else the watch goes on. The park and home bound still runs from the
                // command.
                watched_motion_ = relink_watch;
                const auto seeded = polled_.read();
                if (seeded && seeded->value.status_known) {
                    try {
                        note_motion_end_locked(
                            seeded->value.status,
                            seeded->value.equatorial_known
                                ? std::optional<Position>(Position{seeded->value.ra_hours, seeded->value.dec_degrees})
                                : std::nullopt);
                    } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the link check below decides
                        // Only a lost link escapes it (its position read): the link check below fails the connect as
                        // for any seed read that loses it (#1895).
                    }
                }
            }
            seed_rate_state_locked();
            seed_motion_bounds_locked();
            // The seed takes each failed read as a silent mount's, so a link lost during the connect (decision
            // 0009) shows only here: Connect fails instead of returning while Connected reads false (#1895).
            if (!protocol.link_alive()) {
                const std::string lost = link_lost_reason();
                fail_connect_locked("the link was lost during the connect" +
                                    (lost.empty() ? std::string() : " (" + lost + ")"));
            }
            // Published once the connect can no longer fail on the link, so a failed connect keeps the previous
            // name (decision 0016 item 3).
            if (!model.empty()) {
                std::lock_guard<std::mutex> fwlock(firmware_mutex_);
                model_cache_ = model;
            }
            published_connected_ = true;  // the connect is complete (#910)
            // The poll starts once the connect is complete, with no driver lock held (decision 0006 rule 4). Its
            // first probe is the seed above, so start() sends nothing and the first tick is one period away.
            lock.unlock();
            if (!start_status_poller()) {
                // Nothing would refresh the state for the whole session (#1895): undone as a Disconnect is,
                // the pulse-end body a PulseGuide may have started meanwhile joined first, with no lock held.
                stop_status_poller();
                lock.lock();
                fail_connect_locked("the status poll did not start");
            }
            start_pending_abort_verify();
        } else {
            // Decision 0016, item 4: Connected goes false under mutex_ BEFORE the close, which runs through
            // Wire with mutex_ released; a getter during the close reads NotConnected, not a closing link.
            stop_jogs_before_close_locked();
            published_connected_ = false;
            connected_ = false;
            reset_session_state_locked();
            protocol.call([this](auto&) {
                seams_.disconnect_before_close();
                release_link();
            });
        }
    }

    std::vector<std::string> get_supported_actions() const override {
        if (!get_connected()) return {};  // listed while connected, like every telescope action
        return {std::string(util::kFindHomeSensorSearchAction), std::string(util::kMotionSafetyAction)};
    }

    std::string action(std::string_view action_name, std::string_view action_parameters) override {
        (void)action_parameters;
        if (util::is_findhome_sensor_search_action(action_name)) {
            // FindHome sends :hC#. OnStepX can be built with home switches, but the driver cannot read that build
            // option: until a status this connection read has shown a home search on the switches ('h' with no GOTO,
            // or 'g' with no GOTO during a FindHome this driver watches, note_motion_end_locked()) it reports a slew
            // to the stored home, and a sensor search after. A relink clears it (reset_session_state_locked()).
            if (!get_connected()) throw AlpacaException("Not connected to OnStep mount", AlpacaError::NotConnected);
            StateLock lock(lock_gate_, StateLock::Mode::State);
            check_connected();
            const bool sensor_search = switch_home_seen_;
            return util::format_findhome_sensor_search(
                sensor_search, sensor_search ? util::kFindHomeSwitchSearch : util::kFindHomeGotoStoredHome, "");
        }
        if (util::is_motion_safety_action(action_name)) {
            // #2819: SideOfPier is OnStepX's own :GU# letter or the hour-angle model, never encoders the driver
            // reads; the horizon and meridian limits are the firmware's.
            if (!get_connected()) throw AlpacaException("Not connected to OnStep mount", AlpacaError::NotConnected);
            return util::format_motion_safety(!allow_raw_motion_commands(), util::PierSideSource::HaModel, true);
        }
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }

    bool can_action(std::string_view action_name) const override {
        return get_connected() &&
               (util::is_findhome_sensor_search_action(action_name) || util::is_motion_safety_action(action_name));
    }

    // #2818: each Command* member sends only a read on the OnStep allow-list (util/raw_command_policy.h), whatever
    // `raw` says, unless the device's "Allow raw motion commands" setting is on; anything else is InvalidOperation
    // with nothing sent. The connection check stays first, so a disconnected driver answers NotConnected.
    std::string command_blind(std::string_view command, bool raw) override {
        (void)raw;
        StateLock lock(lock_gate_);
        check_connected();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::OnStep, util::kCommandBlindMember, command, allow_raw_motion_commands());
        if (util::allowed_raw_read(util::RawCommandProtocol::OnStep, checked)) {
            // A read has a reply. Sent blind, a reply later than the drain would answer the next exchange (#2858),
            // so it goes out as an exchange and the reply is dropped.
            (void)wire().send_command(checked);
        } else {
            wire().send_command_blind(checked);
        }
        return "";
    }

    // CommandBool reads its reply whatever `raw` says (#2858).
    bool command_bool(std::string_view command, bool raw) override {
        (void)raw;
        StateLock lock(lock_gate_);
        check_connected();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::OnStep, util::kCommandBoolMember, command, allow_raw_motion_commands());
        return wire().send_command(checked) == "1";
    }

    std::string command_string(std::string_view command, bool raw) override {
        (void)raw;
        StateLock lock(lock_gate_);
        check_connected();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::OnStep, util::kCommandStringMember, command, allow_raw_motion_commands());
        return wire().send_command(checked);
    }

    // Driver state the poll keeps current from the :GU# mount-type letter (decision 0010 OnStep row, #2214), no
    // device I/O (decision 0016). Fork is Polar;
    // alt-az and alt-alt are AltAz (ASCOM has no alt-alt value, and the decisions a client takes from it, pier side
    // and meridian flips, match alt-az). GermanPolar while disconnected, with
    // no throw (#1919 owns the disconnected getter behaviour). Connected, a latched fault, a lost link, no :GU#
    // answer since the connect and a status with no type letter throw as the other frame getters do (decisions 0009,
    // 0010 rule 8).
    AlignmentMode get_alignment_mode() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        return alignment_mode_locked();
    }

    double get_altitude() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return served_altaz_locked().altitude_degrees;
    }

    // The optics and SlewSettleTime are the client's values, not the mount's: lock-free and answered on a faulted
    // link, but NotConnected exactly when Connected reads false, like every other member (ASCOM contract precedence).
    // The optics setters are not ASCOM members: the catalog and updatedevice (#2057) inject the configured values
    // with them, connected or not.
    double get_aperture_diameter() const override {
        check_connected_lock_free();
        return aperture_diameter_m_;
    }

    void set_aperture_diameter(double meters) override {
        if (meters < 0.0) {
            throw AlpacaException("Aperture diameter must be non-negative", AlpacaError::InvalidValue);
        }
        aperture_diameter_m_ = meters;
    }

    double get_aperture_area() const override {
        check_connected_lock_free();
        // Derived from the atomic diameter so a live updatedevice cannot leave a stale area (#2057).
        const double d = aperture_diameter_m_;
        return d > 0.0 ? std::numbers::pi * (d / 2.0) * (d / 2.0) : 0.0;
    }

    bool get_at_home() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        const MountStatus status = served_status_locked();
        raise_motion_error_locked(MotionKind::Home);
        // An aborted or limit-stopped switch home on OnStepX before 10.30f re-zeroed the axes where they stopped, so
        // the 'H' is not at home (home_position_untrusted_).
        return status.is_at_home && !home_position_untrusted_;
    }

    bool get_at_park() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        const MountStatus status = served_status_locked();
        raise_motion_error_locked(MotionKind::Park);
        return status.is_parked;
    }

    double get_azimuth() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return served_altaz_locked().azimuth_degrees;
    }

    bool get_can_find_home() const override { return true; }
    bool get_can_park() const override { return true; }
    bool get_can_pulse_guide() const override { return true; }

    bool get_is_pulse_guiding() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();  // commanded state, not a wire read: refused too (decision 0009 rule 1)
        const auto now = clock_.now();
        const auto reading = polled_.read();
        bool guiding = false;
        for (int axis = 0; axis < 2; ++axis) {  // ASCOM: true while either axis pulses
            if (!pulse_guiding_active_[axis]) {
                continue;
            }
            const util::HoldWindow& hold = pulse_hold_[axis];  // armed for the pulse's duration (decision 0022)
            // Past the pulse's end, until a frame sampled kPulseGuideSettle or more after it is published, the
            // position getters would serve one measured during the pulse, so the pulse still reads as running
            // (bounded by kPulseMeasureBound, for a link that does not answer); the poll takes that sample then.
            // `hold.active(t - d)` is `t < end + d`.
            const bool unmeasured = reading && hold.active(reading->value.sampled_at - kPulseGuideSettle) &&
                                    hold.active(now - kPulseMeasureBound);
            if (hold.active(now) || unmeasured) {
                guiding = true;
            } else {
                pulse_guiding_active_[axis] = false;
            }
        }
        return guiding;
    }

    // The rate offsets (:SXTR/:SXTD) are settable on OnStepX 10.30d and later only, which apply a write at once
    // (rate_offsets_settable_version(), #3815); OnStep 4.x, older OnStepX and unknown firmware keep both false, and so
    // does a driver that is not connected (the firmware is not known). Answers from the driver's state, no I/O.
    bool get_can_set_declination_rate() const override { return can_set_rate_offsets(); }
    bool get_can_set_right_ascension_rate() const override { return can_set_rate_offsets(); }
    bool can_set_rate_offsets() const {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        return rate_offsets_settable_ && get_connected();
    }
    bool get_can_set_guide_rates() const override { return false; }
    bool get_can_set_park() const override { return true; }
    // True only on OnStepX, on a German mount, with the meridian flips on and a preferred-side letter read from
    // the mount (#2179): the flip is :MNe#/:MNw#, and its reach check needs the settings. Answers from the
    // driver's state, no I/O; false while disconnected.
    bool get_can_set_pier_side() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        return can_set_pier_side_locked();
    }
    bool get_can_set_tracking() const override { return true; }
    bool get_can_slew_alt_az() const override { return true; }
    bool get_can_slew_alt_az_async() const override { return true; }
    bool get_can_sync_alt_az() const override { return true; }
    bool get_can_slew() const override { return true; }
    bool get_can_slew_async() const override { return true; }
    bool get_can_sync() const override { return true; }
    bool get_can_unpark() const override { return true; }

    // RightAscension and Declination: the frame, or while a rate offset runs the model (#2241,
    // served_sky_position_locked()); DeviceState calls these getters, so it serves the same value.
    double get_declination() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return served_sky_position_locked().dec_degrees;
    }

    // The rate offsets are driver state, read from the mount at connect, after each write and when the polled
    // frame shows a change (read_rate_offsets_locked()); a getter asks the mount nothing (decision 0016). ITelescopeV4:
    // a read is 0 unless TrackingRate is driveSidereal. A stale frame is served as it is (decision 0010 rule 6); a
    // latched fault throws (decision 0009 rule 1, as Sky-Watcher's rate getters).
    double get_declination_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (tracking_rate_served_locked() != 0 || !onstepx_) {
            return 0.0;
        }
        return rate_offset_dec_arcsec_ / kSiSecondsPerSiderealSecond;
    }

    void set_declination_rate(double rate) override {
        set_rate_offset("DeclinationRate", rate, kSiSecondsPerSiderealSecond, /*ra=*/false);
    }

    bool get_tracking() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return served_status_locked().is_tracking;
    }

    void set_tracking(bool tracking) override {
        StateLock lock(lock_gate_);
        check_connected();
        refuse_while_faulted_locked("Tracking");
        // The write-through below needs a status to land in (#1895). Tracking=false is a stop, so an unread status
        // never holds it up: :ST0 goes out and, if the read failed, the write-through does not land.
        ensure_status_read_locked("Tracking", /*refuse=*/tracking);
        if (tracking) {
            check_not_parked_locked("Tracking");
            refuse_tracking_while_parking_locked();
        }
        // The reply is read, not drained: OnStep 4.x refuses :ST while slewing
        // (#1379); the internal tracking restores stay blind.
        // OnStepX starts tracking with :Te#, which keeps the selected rate; :ST would set it back to sidereal.
        // The reply, then :GE# for its code, with no sibling device's exchange between them (#2223).
        const auto sequence = wire().hold_sequence();
        const bool took = wire().set_tracking_checked(tracking, onstepx_);
        // Whether the write changes the tracking decides what becomes of a GOTO's landing check below. It is read here,
        // after the exchange and before refusal_code_locked() can re-read :GU#: the exchange drops mutex_, and a poll
        // whose :GU# ran before this call took the operation lock publishes its frame meanwhile (decision 0016
        // rule 6). With the operation lock held, the frame now holds the newest sample from before the write.
        const bool changes = frame_status_locked().is_tracking != tracking;
        if (!took) {
            // With no :GE# code, refusal_code_locked() has just re-read :GU#: a
            // mount that now tracks as asked took it (#1379 review).
            if (const auto code = refusal_code_locked("Tracking");
                code && !(*code < 0 && frame_status_locked().is_tracking == tracking)) {
                throw mount_refused("Tracking", *code);
            }
        }
        // Write-through (decision 0010): the next Tracking read sees it before the next poll.
        write_status_locked([tracking](MountStatus& status) { status.is_tracking = tracking; });
        drop_offset_model_locked();  // #2241: a frame measured from here anchors it again
        // The client has said what it wants; a pending GOTO restore must not
        // override it when the slew ends (#1230), nor the stop an untracked one owes.
        tracking_before_slew_ = false;
        untrack_after_slew_ = false;
        alt_az_correction_.reset();
        // A GOTO running now holds its target's hour angle while untracked and its RA while tracked. A write that
        // changes the tracking leaves its end between the two, so its landing is not judged (its GOTO bound still
        // runs). A write that changes nothing leaves what the GOTO holds as it was: its landing is still judged.
        // Clearing goto_seen_slewing_ too: judge_landing_locked() returns early without a target, so it would stay
        // set after the mount stops; goto_running_ still covers a GOTO that runs.
        if (changes) {
            goto_target_.reset();
            goto_first_stop_code_ = 0;  // with the target (#4112)
            goto_seen_slewing_ = false;
        }
    }

    double get_focal_length() const override {
        check_connected_lock_free();
        return focal_length_m_;
    }

    void set_focal_length(double meters) override {
        if (meters < 0.0) {
            throw AlpacaException("Focal length must be non-negative", AlpacaError::InvalidValue);
        }
        focal_length_m_ = meters;
    }

    // The mount's pulse-guide rate (:GX90#, a multiple of sidereal), read at connect and when the pulse-guide digit
    // of :GU# changes; the same on both axes. Until it answers, and on firmware that never does, the rate is unknown
    // and raised (#3921). No I/O. A value read from the mount, so a latched fault throws (decision 0009 rule 1).
    GuideRate get_guide_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();
        if (!guide_rate_multiple_) {
            throw AlpacaException("GuideRate is unknown: the mount did not answer the guide-rate read (:GX90#)",
                                  AlpacaError::DriverException);
        }
        const double rate = *guide_rate_multiple_ * kSiderealArcsecPerSecond / 3600.0;
        return {rate, rate};
    }

    void set_guide_rate(const GuideRate& rate) override {
        (void)rate;
        check_connected_lock_free();
        throw AlpacaException("Guide rate is fixed by OnStep firmware", AlpacaError::PropertyNotImplemented);
    }

    // Not the base's, which read the pair first: an unknown rate would answer in place of PropertyNotImplemented.
    void set_guide_rate_right_ascension(double value) override { set_guide_rate({value, value}); }
    void set_guide_rate_declination(double value) override { set_guide_rate({value, value}); }

    double get_right_ascension() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return served_sky_position_locked().ra_hours;
    }

    double get_right_ascension_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);  // see get_declination_rate()
        check_connected();
        if (tracking_rate_served_locked() != 0 || !onstepx_) {
            return 0.0;
        }
        return rate_offset_ra_arcsec_ / kRaArcsecPerRaSecond;
    }

    void set_right_ascension_rate(double rate) override {
        set_rate_offset("RightAscensionRate", rate, kRaArcsecPerRaSecond, /*ra=*/true);
    }

    // ITelescopeV4 RightAscensionRate / DeclinationRate write (OnStepX 10.30d and later, rate_offsets_settable_):
    // `rate` times `to_firmware` is the offset in arcseconds per sidereal second that :SXTR/:SXTD take. Order: the
    // value (InvalidValue, before the connection check: the firmware clamps silently at +/-1800, so a larger request
    // is refused instead), connected, the firmware (older OnStepX and OnStep 4.x do not apply a write at once),
    // a latched fault, then TrackingRate not sidereal (InvalidOperation, ITelescopeV4), judged after a :GT# read. A
    // refusal throws with the :GE# reason (#1379).
    void set_rate_offset(const char* who, double rate, double to_firmware, bool ra) {
        util::check_rate_offset_arguments(
            kCommandLimits, ra ? util::RateOffsetAxis::RightAscension : util::RateOffsetAxis::Declination, rate);
        const double offset = rate * to_firmware;
        StateLock lock(lock_gate_);
        check_connected();
        if (!rate_offsets_settable_) {
            throw AlpacaException(std::string(who) + " is read-only on this firmware; OnStepX 10.30d or later takes it",
                                  AlpacaError::PropertyNotImplemented);
        }
        refuse_while_faulted_locked(who);
        // The frame never shows King's letter, so a King set at the hand controller or the web page, or a King mount
        // the bridge connected to while it was not tracking, reads as sidereal there: ask :GT# before the check, and
        // let its answer (within 0.01 Hz, 0 keeps the known rate) replace the known rate. Only a lost link ends the
        // write here; any other failure keeps what was known.
        try {
            read_tracking_rate_hz_locked();
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            ALPACA_LOG_INFO("OnStep", std::string("Tracking rate not read before a rate offset write: ") + ex.what());
        }
        if (tracking_rate_served_locked() != 0) {
            throw AlpacaException(std::string(who) + " can only be set while TrackingRate is driveSidereal",
                                  AlpacaError::InvalidOperation);
        }
        const Wire protocol = wire();
        // #2241: the model runs on under the old offset up to the write, which the mount applies as it takes it; a
        // refused write leaves the offsets, and the model with them, as they were.
        reanchor_offset_model_locked();
        // The reply, then :GE# for its code, with no sibling device's exchange between them (#2223).
        const auto sequence = protocol.hold_sequence();
        if (!(ra ? protocol.set_rate_offset_ra(offset) : protocol.set_rate_offset_dec(offset))) {
            if (const auto code = refusal_code_locked(who)) {
                throw mount_refused(who, *code);
            }
        }
        // What the mount took, read back (it may differ by the firmware's float precision); the written value
        // stands until the read answers.
        (ra ? rate_offset_ra_arcsec_ : rate_offset_dec_arcsec_) = offset;
        try {
            read_rate_offsets_locked();
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            ALPACA_LOG_INFO("OnStep",
                            std::string("Rate offset read-back failed; the written value is kept: ") + ex.what());
        }
    }

    int get_side_of_pier() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        // The mount's own side: the pier-side letter of :GU# ('T' east, 'W' west), from the polled frame (decision
        // 0010), so the getter never reaches the mount. OnStepX keeps the side it is on past the meridian, up to
        // its meridian limit, while its preferred side is Best (the default; "BEST stays on current side if
        // possible", Goto.cpp), so the hour-angle sign says the wrong side there and a client skips its meridian
        // flip (#2179). The old reason for computing it from the hour angle, ConformU reading "EE" at HA -9 and
        // +9, was the #1217 misparse: 'E' is the mount-type letter (GEM), not the pier side, and is not read as one.
        // Only on an OnStepX German mount, the firmware and mount type checked on the rig; a fork or alt-az mount
        // and OnStep 4.x keep the hour-angle rule.
        const PolledFrame frame = served_frame_locked();
        if (onstepx_ && frame.status_known && frame.status.is_gem &&
            (frame.status.side_of_pier == 0 || frame.status.side_of_pier == 1)) {
            return frame.status.side_of_pier;
        }
        // 'o' (parked or at home: no side), firmware that sends no letter, or a mount outside the gate above: the
        // hour-angle rule, whose sign
        // tolerates the frame's second of RA staleness. Without a site this refuses, as the site getters do (#1893).
        const double ra = served_position_locked().ra_hours;
        throw_if_site_unknown_locked("SideOfPier");
        const double lst = util::local_sidereal_hours(current_utc_time_locked(), site_longitude_cached_);
        const double hour_angle = util::shortest_ra_delta_hours(lst, ra);
        return util::pier_side_for_hour_angle(hour_angle);
    }

    // The flip (#2179): :MNe#/:MNw# is OnStepX's own GOTO to the current RA/Dec on the east or west side of the
    // pier. It writes nothing to the mount's settings and does not retarget. At home OnStepX's setTarget
    // overrides the requested side with the target's hour angle, so a flip while the mount reports no side is
    // refused here. The call returns once the GOTO is accepted; Slewing reads true until it ends (the ASCOM
    // async rule).
    void set_side_of_pier(int side) override {
        if (side != 0 && side != 1) {  // before the connection check
            throw AlpacaException("SideOfPier must be 0 (east) or 1 (west)", AlpacaError::InvalidValue);
        }
        StateLock lock(lock_gate_);
        check_connected();
        if (!can_set_pier_side_locked()) {
            throw AlpacaException("Pier side is not settable", AlpacaError::PropertyNotImplemented);
        }
        const char* const who = "SideOfPier";
        check_not_parked_locked(who);
        refuse_while_faulted_locked(who);
        if (!tracking_as_served_locked()) {
            throw AlpacaException(tracking_required_text_locked(who), AlpacaError::InvalidOperation);
        }
        refuse_while_goto_running_locked(who);  // reads :GU# now
        const int current = frame_status_locked().side_of_pier;
        if (current == -1) {
            throw AlpacaException(std::string(who) + " cannot be set while the mount reports no pier side (at home)",
                                  AlpacaError::InvalidOperation);
        }
        if (current == side) {
            return;  // already there: nothing to send
        }
        const Position position = wire().get_position();
        ensure_site_info_cached_locked();
        throw_if_site_unknown_locked(who);
        // Still read: can_set_pier_side_locked() above needed it, and only a poll tick or a connect or disconnect
        // writes it, each under the operation lock this call holds across its reads (decision 0016 rule 6).
        const PierSettings settings = *pier_settings_;
        const double lst = util::local_sidereal_hours(current_utc_time_locked(), site_longitude_cached_);
        const double hour_angle = util::shortest_ra_delta_hours(lst, position.ra_hours);
        if (!util::gem_pier_side_reaches(settings.model_limits(), side, hour_angle)) {
            char reason[200];
            std::snprintf(reason, sizeof(reason),
                          "the %s side cannot reach the current position (hour angle %+.2f h; RA-axis and "
                          "meridian limits: %d min east, %d min west; RA axis %d to %d degrees)",
                          side == 0 ? "east" : "west", hour_angle, settings.east_limit_minutes,
                          settings.west_limit_minutes, settings.axis1_min_degrees, settings.axis1_max_degrees);
            throw AlpacaException(std::string(who) + " cannot be set: " + reason, AlpacaError::InvalidOperation);
        }
        // The flip does not retarget: the targets stay as the client set them.
        const char letter = side == 0 ? 'e' : 'w';
        dispatch_goto_locked(
            who, side == 0 ? ":MNe#" : ":MNw#", [](const Wire&) {},
            [letter](const Wire& protocol) { return protocol.goto_current_position_on_side(letter); });
        if (watched_motion_) {
            // #2296: the flip's target is the side and the position it slews back to.
            watched_motion_->target_side = side;
            watched_motion_->target = std::make_pair(position.ra_hours, position.dec_degrees);
        }
    }

    int get_destination_side_of_pier(double ra, double dec) const override {
        // Arguments first, even while disconnected (#1478).
        util::check_destination_side_of_pier_arguments(ra, dec);
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();  // the site and clock the connect read (decision 0009 rule 1)
        throw_if_site_unknown_locked("DestinationSideOfPier");
        const double lst = util::local_sidereal_hours(current_utc_time_locked(), site_longitude_cached_);
        const double hour_angle = util::shortest_ra_delta_hours(lst, ra);
        // The side the firmware would pick, from its settings and the current side (#2179). Anything unknown, or a
        // target no side reaches (the firmware would refuse the GOTO), falls back to the hour-angle rule.
        if (const auto modelled = modelled_destination_side_locked(lst, hour_angle, dec)) {
            return *modelled;
        }
        return util::pier_side_for_hour_angle(hour_angle);
    }

    EquatorialSystem get_equatorial_system() const override { return EquatorialSystem::Topocentric; }

    // OnStepX reports its refraction mode at connect (#1216). It is fixed when
    // the firmware is built, so only the value the firmware already uses can
    // be written. Older firmware keeps the local flag.
    bool get_does_refraction() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();  // the connect's :GXEE# value, a mount read (decision 0009 rule 1)
        return refraction_from_firmware_.value_or(does_refraction_);
    }

    void set_does_refraction(bool does_refraction) override {
        StateLock lock(lock_gate_, StateLock::Mode::State);  // no wire I/O, see set_target_declination()
        check_connected();
        if (refraction_from_firmware_.has_value()) {
            if (does_refraction != *refraction_from_firmware_) {
                throw AlpacaException(std::string("This OnStepX firmware ") +
                                          (*refraction_from_firmware_ ? "always applies" : "never applies") +
                                          " refraction to its coordinates; it is set when the firmware is built",
                                      AlpacaError::PropertyNotImplemented);
            }
            return;
        }
        does_refraction_ = does_refraction;
    }

    int get_slew_settle_time() const override {
        check_connected_lock_free();
        return settle_.seconds();
    }

    void set_slew_settle_time(int seconds) override {
        util::check_slew_settle_time(seconds);
        check_connected_lock_free();  // an ASCOM member: InvalidValue first, then NotConnected
        settle_.set(seconds);
    }

    double get_sidereal_time() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();  // the site and clock the connect read (decision 0009 rule 1)
        throw_if_site_unknown_locked("SiderealTime");
        return util::local_sidereal_hours(current_utc_time_locked(), site_longitude_cached_);
    }

    // Unset (NaN) until the device config or a client sets it: 0 m is a real
    // place (decision 0019, #1478). Lock-free: the protocol has no elevation
    // command, so this never waits on the mount.
    double get_site_elevation() const override {
        check_connected_lock_free();
        const double elevation = site_elevation_m_.load();
        if (std::isnan(elevation)) {
            throw AlpacaException("SiteElevation has not been set", AlpacaError::InvalidOperation);
        }
        return elevation;
    }

    void set_site_elevation(double elevation) override {
        if (!std::isfinite(elevation) || elevation < -300.0 || elevation > 10000.0) {
            throw AlpacaException("SiteElevation must be in range -300 to 10000 meters", AlpacaError::InvalidValue);
        }
        // Client-side only: the LX200/OnStep protocol has no elevation command.
        site_elevation_m_ = elevation;
    }

    // Unknown until the device config, a client write or a :Gt#/:Gg# read set it: InvalidOperation, never a
    // default 0.0 (#1783, decision 0019, the ASCOM time and place FAQ). The poll retries an unread site; the
    // getter never reads the mount.
    double get_site_latitude() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();
        if (!site_latitude_known_) {
            throw AlpacaException(site_unknown_message("SiteLatitude"), AlpacaError::InvalidOperation);
        }
        return site_latitude_cached_;
    }

    void set_site_latitude(double latitude) override {
        util::validate_latitude(latitude);
        StateLock lock(lock_gate_);
        check_connected();
        refuse_while_faulted_locked("SiteLatitude");  // as the other writes (#1626)
        refuse_while_moving_locked("SiteLatitude");
        // Read the mount's pair first while it is not known, so the longitude is
        // the mount's and not a default. A failed read here is logged and leaves
        // it unknown, so the poll asks again; it does not refuse the write, whose
        // own refusal throws (#1754).
        ensure_site_info_cached_locked();
        wire().set_latitude(latitude);
        site_latitude_cached_ = latitude;
        site_latitude_known_ = true;
    }

    double get_site_longitude() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();
        if (!site_longitude_known_) {
            throw AlpacaException(site_unknown_message("SiteLongitude"), AlpacaError::InvalidOperation);
        }
        return site_longitude_cached_;
    }

    void set_site_longitude(double longitude) override {
        util::validate_longitude(longitude);
        StateLock lock(lock_gate_);
        check_connected();
        refuse_while_faulted_locked("SiteLongitude");  // as the other writes (#1626)
        refuse_while_moving_locked("SiteLongitude");
        // See set_site_latitude(): the mount's latitude first, while unknown.
        ensure_site_info_cached_locked();
        wire().set_longitude(longitude);
        site_longitude_cached_ = longitude;
        site_longitude_known_ = true;
    }

    bool get_slewing() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        // The link fault first (decision 0009 rule 1): the answers below ask the mount nothing. A kept failure is
        // raised once the link answers again (#4146). AbortSlew and MoveAxis(axis, 0) still send their stops while
        // faulted, only this read refuses.
        throw_if_faulted_locked();
        if (park_home_request_) {
            return true;  // stopping, settling or retrying a Park or FindHome (#1430)
        }
        raise_motion_error_locked(std::nullopt);
        if (!bound_error_.empty()) {
            throw AlpacaException(bound_error_, AlpacaError::DriverException);
        }
        return get_slewing_locked() || settling_locked();
    }

    // The settle time after a landing. A command's :GU# can show the GOTO ended before the poll tick that lands it and
    // starts the settle time; until that tick the slew is not complete.
    bool settling_locked() const {
        return settle_.active(clock_.now()) || (settle_.seconds() > 0 && goto_unlanded_locked());
    }

    // #2406: the next motion command ends the stored failure and the AbortSlew stop check.
    void begin_motion_command_locked(bool keep_goto_bound = false) const {
        bound_error_.clear();
        settle_.clear();
        alt_az_correction_.reset();  // any other motion command ends the request
        end_abort_verify_locked();
        if (!keep_goto_bound) {
            goto_deadline_.reset();
            goto_target_.reset();
            goto_first_stop_code_ = 0;
            goto_running_ = false;
            goto_seen_slewing_ = false;
        }
    }

    // #2406 (#2396 AB-10): a site or time write changes the firmware's limit and pier maths, so none goes out while
    // a motion of this driver runs: a GOTO until it lands, a MoveAxis, a Park or FindHome being started. Only the
    // driver's own state is read, so a :GU# the driver cannot parse refuses nothing; a motion from a hand
    // controller is not seen. A pulse guide does not count.
    void refuse_while_moving_locked(const char* who) const {
        const bool moving = slew_hold_.active(clock_.now()) || goto_unlanded_locked() || manual_axis_slewing_[0] ||
                            manual_axis_slewing_[1] || park_home_request_;
        if (moving) {
            throw AlpacaException(std::string(who) + " is not allowed while the mount is moving",
                                  AlpacaError::InvalidOperation);
        }
    }

    double get_target_declination() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();  // a commanded value is refused on a faulted link (decision 0009 rule 1)
        if (!target_dec_set_) {
            throw AlpacaException::asked_too_early("Target declination has not been set");
        }
        return target_dec_degrees_;
    }

    void set_target_declination(double dec) override {
        util::check_target_declination_arguments(dec);
        StateLock lock(lock_gate_, StateLock::Mode::State);  // no wire I/O: never waits behind a command (#1728 review)
        target_dec_degrees_ = dec;
        target_dec_set_ = true;
        ++target_dec_writes_;
    }

    double get_target_right_ascension() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();  // a commanded value is refused on a faulted link (decision 0009 rule 1)
        if (!target_ra_set_) {
            throw AlpacaException::asked_too_early("Target right ascension has not been set");
        }
        return target_ra_hours_;
    }

    void set_target_right_ascension(double ra) override {
        util::check_target_right_ascension_arguments(ra);
        StateLock lock(lock_gate_, StateLock::Mode::State);  // see set_target_declination()
        target_ra_hours_ = ra;
        target_ra_set_ = true;
        ++target_ra_writes_;
    }

    // The rate OnStepX tracks at: driver state the poll keeps current from the :GU# letter ('(' lunar, 'O' solar,
    // 'k' King, none sidereal unless King is known; decision 0010 OnStep row, #2214); no I/O. The letters are written
    // only while tracking compensation is off, and OnStepX never writes 'k': with compensation on, or King known and no
    // letter, the driver's own writes and :GT# answer (tracking_rate_served_locked()).
    // Always sidereal on OnStep 4.x. A stale frame keeps the last letter seen (decision 0010 rule 6); a latched fault
    // throws (decision 0009 rule 1).
    int get_tracking_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return tracking_rate_served_locked();
    }

    // DriveRates 0-3 (InvalidValue for anything else, before the connection check), then connected, a latched
    // fault, and a rate the firmware offers (OnStep 4.x: sidereal only). OnStepX: :TQ#/:TL#/:TS#/:TK# (no reply),
    // written through, then the rate offsets are read again. A change of rate with a non-zero offset zeroes
    // both first (:SXTR,0# :SXTD,0#; see below).
    void set_tracking_rate(int rate) override {
        util::check_tracking_rate_arguments(kCommandLimits, rate);
        StateLock lock(lock_gate_);
        util::check_tracking_rate_state(kCommandLimits, GateChecks{*this, "TrackingRate"});
        if (!onstepx_) {
            if (rate != 0) {
                throw AlpacaException("This firmware tracks at the sidereal rate only", AlpacaError::InvalidValue);
            }
            return;
        }
        // OnStepX keeps applying the rate offsets on top of a lunar, solar or King rate (Mount.cpp 476-515, af1d26bf)
        // while the getters read 0 and writes are refused, so a client could never clear them after the switch. As
        // the Sky-Watcher driver does on a rate change, zero them first (ITelescopeV4 does not require it).
        if ((rate_offset_ra_arcsec_ != 0.0 || rate_offset_dec_arcsec_ != 0.0) &&
            rate != tracking_rate_served_locked()) {
            const Wire protocol = wire();
            for (const bool ra : {true, false}) {
                reanchor_offset_model_locked();  // #2241: the position holds where the old offsets took it
                const auto sequence = protocol.hold_sequence();  // the reply and its :GE# together (#2223)
                if (!(ra ? protocol.set_rate_offset_ra(0.0) : protocol.set_rate_offset_dec(0.0))) {
                    if (const auto code = refusal_code_locked("TrackingRate")) {
                        throw mount_refused("TrackingRate", *code);
                    }
                }
                (ra ? rate_offset_ra_arcsec_ : rate_offset_dec_arcsec_) = 0.0;
            }
        }
        wire().set_tracking_rate(rate);
        tracking_rate_known_ = rate;
        // Write-through (decision 0010): the next read sees it before the next poll. The next frame says it too,
        // unless tracking compensation hides the letter.
        write_status_locked([rate](MountStatus& status) { status.tracking_rate = rate; });
        rate_watch_ = rate_watch_of(frame_status_locked());
        try {
            read_rate_offsets_locked();
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            ALPACA_LOG_INFO("OnStep", std::string("Rate offsets not read after the TrackingRate write: ") + ex.what());
        }
    }

    // OnStepX knows the four DriveRates (:TQ# :TL# :TS# :TK#); OnStep 4.x, and a driver that is not connected,
    // sidereal only.
    std::vector<int> get_tracking_rates() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (published_connected_.load() && onstepx_) {
            return {0, 1, 2, 3};
        }
        return {0};
    }

    std::chrono::system_clock::time_point get_utc_date() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_faulted_locked();  // no I/O, but a faulted read throws (decision 0009 rule 1)
        if (!utc_offset_.valid()) {
            // The host clock is not the mount's (ITelescopeV4 UTCDate, #1478). The
            // mount clock is read once at connect, so a getter never waits on it.
            throw AlpacaException("The mount clock could not be read at connect" +
                                      (mount_clock_unreadable_ ? ": " + *mount_clock_unreadable_ : std::string()) +
                                      "; write UTCDate to set it",
                                  AlpacaError::InvalidOperation);
        }
        return current_utc_time_locked();
    }

    // At connect (#1478): seeds utc_offset_ from :GL#/:GC#/:GG#, or keeps why it
    // could not, for UTCDate to report until a UTCDate write or the next connect.
    void seed_utc_from_mount_locked() {
        try {
            TimeInfo info = wire().get_time();
            using namespace std::chrono;
            int year = 2000 + info.year;
            sys_days date = sys_days{std::chrono::year{year} / std::chrono::month{static_cast<unsigned>(info.month)} /
                                     std::chrono::day{static_cast<unsigned>(info.day)}};
            auto local_time = date + hours{info.hour} + minutes{info.minute} + seconds{info.second};
            auto offset = duration_cast<system_clock::duration>(
                std::chrono::duration<double, std::ratio<3600>>(info.utc_offset_hours));
            // OnStepX :GG# is the hours to add to local time to get UTC
            // (Site.command.cpp), so UTC = local + offset (#1626).
            utc_offset_.set(local_time + offset, clock_.now());
            mount_clock_unreadable_.reset();
        } catch (const std::exception& ex) {
            mount_clock_unreadable_ = ex.what();
        } catch (...) {
            mount_clock_unreadable_ = "unknown error";
        }
    }

    void set_utc_date(std::chrono::system_clock::time_point utc) override {
        util::check_utc_date_arguments(kCommandLimits, utc);
        StateLock lock(lock_gate_);
        check_connected();
        // Here, not in set_utc_date_locked(): the connect's own time sync runs
        // right after polled_.reset(), where the check cannot fire (#1626).
        refuse_while_faulted_locked("UTCDate");
        refuse_while_moving_locked("UTCDate");
        set_utc_date_locked(utc);
        // A host clock re-sync decided before this write sends nothing (#2419). Bumped once the write landed, still
        // under the operation lock the re-sync's own write takes, so the two never interleave.
        utc_write_generation_.fetch_add(1);
    }

    // find_home()/park() are fire-and-forget, matching iOptron: send the
    // command and return immediately rather than blocking until the mount
    // physically finishes. ConformU classifies a Park/FindHome call that
    // blocks for the whole physical operation under the STANDARD (1.0s)
    // timing target and fails it outright; a call that returns immediately
    // and lets the client poll AtHome/AtPark afterward is classified
    // EXTENDED (600s) instead — confirmed against this project's iOptron
    // ConformU logs, where the real (tens-of-seconds) physical park/home
    // is entirely absorbed by the client's post-call AtPark/AtHome polling.
    // Not waited for: the physical park or home, nor (#1430) the end of a
    // motion the call had to stop first or a park or home the mount refuses
    // as "in motion": those finish in the park_home_ body, and a refusal it
    // meets is kept and raised by Slewing, AtPark or AtHome (the shared rule
    // "A failed async operation body keeps its error").
    void find_home() override {
        StateLock lock(lock_gate_);
        check_connected();
        refuse_while_faulted_locked("FindHome");
        check_not_parked_locked("FindHome");
        begin_motion_command_locked();
        refresh_status_locked();  // a control-path read, written through (decision 0010)
        // An 'H' that home_position_untrusted_ discounts is no reason to skip the command: FindHome homes again.
        if (const MountStatus status = frame_status_locked();
            (status.is_at_home && !home_position_untrusted_) || status.is_homing) {
            motion_error_.reset();    // a new command: an earlier failure is not this call's
            end_owed_stops_locked();  // nor an earlier stop (#4029)
            return;                   // there, or on its way
        }
        read_home_geometry_locked();
        start_park_or_home_locked(lock, "FindHome", true);
    }

    void park() override {
        StateLock lock(lock_gate_);
        check_connected();
        refuse_while_faulted_locked("Park");
        begin_motion_command_locked();
        refresh_status_locked();  // a control-path read, written through (decision 0010)
        if (const MountStatus status = frame_status_locked(); status.is_parked || status.is_parking) {
            motion_error_.reset();    // a new command: an earlier failure is not this call's
            end_owed_stops_locked();  // nor an earlier stop (#4029)
            return;                   // ASCOM: Park() on an already-parked mount is a no-op; one already parking too.
        }
        start_park_or_home_locked(lock, "Park", false);
    }

    void pulse_guide(int direction, int duration) override {
        // Arguments before the connected, fault and parked checks (#1478), and before the state lock.
        util::check_pulse_guide_arguments(kCommandLimits, direction, duration);
        StateLock lock(lock_gate_);
        util::check_pulse_guide_state(kCommandLimits, PulseGateChecks{{*this, "PulseGuide"}});
        refuse_pulse_during_slew_locked();  // #2504: after the parked and fault checks, before anything is sent
        util::refuse_pulse_in_settle_time(settling_locked());
        alt_az_correction_.reset();
        const int axis = direction >= 2 ? 0 : 1;  // East/West is axis 0, North/South axis 1
        // The owner refuses the pulse during a jog on this axis or a slew, Park or FindHome (#2503, #2522).
        // The operation lock keeps a new jog out through the send.
        (void)motion_owner_.claim(util::MotionCommand::PulseGuide, axis);
        // Hardware pulse guide: the mount times the pulse internally
        // (:Mgn####/:Mgs####/:Mge####/:Mgw####), so unlike a software-timed
        // implementation there is no background stop thread to manage here:
        // IsPulseGuiding reads the axis's hold window. Each axis has its own
        // (OnStepX times each axis on its own), so a shorter pulse on one axis
        // does not end the other's.
        const auto now = clock_.now();
        const auto pulse = std::chrono::milliseconds(duration);
        // The other axis's pulse outlasts this one: its pulse-end body, which measures after the later end, stays.
        const bool other_ends_later = pulse_guiding_active_[1 - axis] && pulse_hold_[1 - axis].active(now + pulse);
        // Decision 0022 rule 2: armed before the command goes out, cleared if it does not.
        pulse_guiding_active_[axis] = true;
        pulse_hold_[axis].arm(now, pulse);
        try {
            wire().pulse_guide(direction, duration);
        } catch (...) {
            pulse_guiding_active_[axis] = false;
            pulse_hold_[axis].clear();
            throw;
        }
        drop_poll_in_flight_locked();  // the position changes: a tick that sampled before the pulse is dropped
        drop_offset_model_locked();    // #2241: the next frame measured after the pulse anchors it again
        if (other_ends_later) {
            return;
        }
        // Supersede the pulse-end body of an earlier pulse here, under the locks (decision 0006 rule 3): a body
        // that wakes or takes the operation lock in the gap before start() replaces it sees the bump when its wait
        // returns or at its next stopped() check and acts on nothing (rule 6), so it sends no tracking restore and
        // publishes no frame. start() bumps again for the new body.
        pulse_measurement_generation_.bump();
        // One extra tick measures the position kPulseGuideSettle after the pulse ends (IsPulseGuiding waits for
        // that frame), in a slot of its own: the 1 s ticks run on through the pulse. Started with no driver lock
        // held (decision 0006 rule 4); a newer pulse that ends last replaces it.
        const auto wait = std::chrono::duration_cast<std::chrono::nanoseconds>(pulse + kPulseGuideSettle);
        lock.unlock();
        seams_.pulse_guide_gap();
        // A Disconnect can land between the unlock and the start: the slot's body is then harmless, because
        // poll_tick() checks the connection under the operation lock, and the next Connect (or the
        // destructor) joins the slot before a new session starts. A start during the Disconnect's join is refused.
        start_pulse_measurement(wait);
    }

    void set_park() override {
        StateLock lock(lock_gate_);
        check_connected();
        refuse_while_faulted_locked("SetPark");
        // As Slewing (#3921). The mount refuses it only while it moves: not in the settle time, and not once it has
        // stopped for a Park that is still to be sent, which would then go to the place where it stopped.
        if (park_home_request_ || get_slewing_locked() || settling_locked()) {
            throw AlpacaException("SetPark is not allowed while the mount is slewing", AlpacaError::InvalidOperation);
        }
        // OnStepX refuses :hQ# while parked, during a GOTO or a guide move, or on a
        // motor fault (Park.cpp set()); a refusal used to read as success (#1379).
        // The reply, then :GE# for its code, with no sibling device's exchange between them (#2223).
        const auto sequence = wire().hold_sequence();
        if (!wire().set_park()) {
            // Unlike Unpark and Tracking, no :GU# letter shows the park position,
            // so a 0 with no :GE# code cannot be confirmed and stays a refusal.
            if (const auto code = refusal_code_locked("SetPark")) {
                throw mount_refused("SetPark", *code);
            }
        }
    }

    void slew_to_coordinates(double ra, double dec) override {
        const AbortVerifyStarter start_abort_verify_after{*this};  // a stop the wait sent is checked (#2698)
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        util::check_equatorial_slew(kCommandLimits, ra, dec, "SlewToCoordinates",
                                    SlewGateChecks{{*this, "SlewToCoordinates"}});
        start_slew_locked(ra, dec, "SlewToCoordinates", targets);
        wait_for_slew_complete_locked(lock);
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        util::check_equatorial_slew(kCommandLimits, ra, dec, "SlewToCoordinatesAsync",
                                    SlewGateChecks{{*this, "SlewToCoordinatesAsync"}});
        start_slew_locked(ra, dec, "SlewToCoordinatesAsync", targets);
    }

    // Under the target slew's own name, so a refusal names the member called (#1379).
    void slew_to_target() override {
        const AbortVerifyStarter start_abort_verify_after{*this};  // a stop the wait sent is checked (#2698)
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        const auto [ra, dec] = target_or_throw_locked();
        util::check_equatorial_slew(kCommandLimits, ra, dec, "SlewToTarget", SlewGateChecks{{*this, "SlewToTarget"}});
        start_slew_locked(ra, dec, "SlewToTarget", targets);
        wait_for_slew_complete_locked(lock);
    }

    void slew_to_target_async() override {
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        const auto [ra, dec] = target_or_throw_locked();
        util::check_equatorial_slew(kCommandLimits, ra, dec, "SlewToTargetAsync",
                                    SlewGateChecks{{*this, "SlewToTargetAsync"}});
        start_slew_locked(ra, dec, "SlewToTargetAsync", targets);
    }

    std::pair<double, double> target_or_throw_locked() const {
        check_connected();  // before the unset target (#2075)
        if (!target_ra_set_ || !target_dec_set_) {
            throw AlpacaException::asked_too_early("Target coordinates have not been set");
        }
        return {target_ra_hours_, target_dec_degrees_};
    }

    void sync_to_coordinates(double ra, double dec) override {
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        sync_locked(ra, dec, "SyncToCoordinates", targets);
    }

    void sync_to_target() override {
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        const auto [ra, dec] = target_or_throw_locked();
        sync_locked(ra, dec, "SyncToTarget", targets);
    }

    // Under the member's own name (#1379). A sync during a GOTO is refused by the
    // mount (Goto.cpp validate(): CE_SLEW_IN_SLEW) and used to read as success, as
    // did every :CM# refusal; the driver refuses first and reads the reply.
    void sync_locked(double ra, double dec, const char* who, TargetWrites targets) {
        // Arguments first, even while disconnected (#1478); then connected, the fault (named, #1414) and parked.
        util::check_sync(kCommandLimits, ra, dec, who, GateChecks{*this, who});
        sync_to_mount_locked(ra, dec, who, targets);
    }

    // The sync itself, after the caller's checks (SyncToCoordinates, SyncToTarget, SyncToAltAz).
    void sync_to_mount_locked(double ra, double dec, const char* who, TargetWrites targets) {
        // #4050: a GOTO that arrived is judged on the next status tick (judge_landing_locked()). A Sync before that
        // would move the position away from the target it is judged against. Only a Sync does: a new GOTO replaces
        // that target.
        if (goto_target_ && goto_seen_slewing_) {
            throw AlpacaException(std::string(who) + " is not allowed while a GOTO is running",
                                  AlpacaError::InvalidOperation);
        }
        refuse_while_goto_running_locked(who);
        alt_az_correction_.reset();
        // The #2406 Decisions (2026-11-24): an OnStep mount has no reference at power-up, so the first sync
        // after each Connect sets it and is not bounded. Every later one may move the pointing by
        // max_sync_offset_degrees() at most, from the position the frame holds.
        if (synced_this_session_) {
            const Position current = served_position_locked();
            util::check_sync_bound(who, {current.ra_hours, current.dec_degrees}, {ra, dec}, max_sync_offset_degrees());
        }
        const Wire protocol = wire();
        // Use the mount's own sync command — do NOT maintain a driver-level
        // offset, which would cause coordinate divergence during subsequent
        // slews (project-wide rule; see the iOptron and Celestron files under .github/instructions/).
        protocol.set_target_ra(ra);
        protocol.set_target_dec(dec);
        const std::string reply = protocol.sync_to_target();
        if (reply.size() >= 2 && reply[0] == 'E' && std::isdigit(static_cast<unsigned char>(reply[1]))) {
            throw digit_refused(who, RefusedCommand::Sync, reply[1], reply);
        }
        synced_this_session_ = true;
        store_target_locked(ra, dec, targets);
        // Write-through (decision 0010): the mount now reports the synced position; a tick that sampled before
        // the sync is dropped. Alt/Az move with it, so the frame is then read afresh (as the synchronous slew's end
        // does), not left to the next full tick; a failed read keeps the RA/Dec above as the fallback.
        polled_.write([ra, dec](PolledFrame& frame) {
            frame.ra_hours = ra;
            frame.dec_degrees = dec;
            frame.equatorial_known = true;
        });
        anchor_offset_model_at_sync_locked(ra, dec);  // #2241: a running offset goes on from the synced position
        publish_measurement_locked("After-sync");
    }

    void unpark() override {
        StateLock lock(lock_gate_);
        check_connected();
        refuse_while_faulted_locked("Unpark");
        ensure_status_read_locked("Unpark");  // the write-through below needs a status to land in (#1895)
        cancel_motion_locked(util::MotionOwner::kBothAxes);  // a stop: also ends a Park or FindHome (#1430, #2522)
        alt_az_correction_.reset();
        // A refusal used to read as success (#1379): OnStepX refuses :hR# before the
        // date and time are set or on a motor fault (Park.cpp restore()). "Not
        // parked" (11) is ASCOM's no-op, not a refusal.
        // The reply, then :GE# for its code, with no sibling device's exchange between them (#2223).
        const auto sequence = wire().hold_sequence();
        // OnStepX's :hR# restores the park with tracking on (Park.cpp Park::restore(true) -> mount.tracking(true)),
        // so an unpark the mount took is written through as tracking too: a `1` reply, or a `0` whose :GE# code is
        // none (00 or 25), which is taken as accepted. Code 11 (nothing was unparked), a `0` with no :GE# code whose
        // :GU# re-read shows the mount unparked (that frame holds the tracking), and OnStep 4.x write only the park:
        // the next poll reads the tracking.
        bool took = wire().unpark();
        if (!took) {
            // 11 (not parked) is ASCOM's no-op; with no :GE# code, the :GU# that
            // refusal_code_locked() has just re-read decides (#1379 review).
            const auto code = refusal_code_locked("Unpark");
            took = !code;
            if (code && *code != kCeNotParked && !(*code < 0 && !frame_status_locked().is_parked)) {
                throw mount_refused("Unpark", *code);
            }
        }
        const bool tracking_on = took && onstepx_;
        write_status_locked([tracking_on](MountStatus& status) {  // decision 0010 write-through
            status.is_parked = false;
            if (tracking_on) status.is_tracking = true;
        });
    }

    bool get_can_move_axis(int axis) const override {
        if (axis != 0 && axis != 1 && axis != 2) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return axis == 0 || axis == 1;
    }

    void move_axis(int axis, double rate) override {
        // #2257: the argument checks run first, before the connected and parked checks.
        util::check_move_axis_arguments(kCommandLimits, axis, rate);
        StateLock lock(lock_gate_);
        // Only a rate at or under the epsilon is a stop, which an unread status does not hold up (#1895) and a faulted
        // link does not refuse before it is sent (#1414). A move checks the fault before it ends a waiting Park or
        // FindHome.
        const bool moving = !util::is_move_axis_stop(kCommandLimits, rate);
        util::check_move_axis_state(kCommandLimits, /*stop=*/!moving, GateChecks{*this, "MoveAxis"});
        // #2522: a move claims its axis, which supersedes a slew, Park or FindHome (they own both); a stop cancels
        // its axis. Either ends a Park or FindHome still to be sent (#1430).
        util::MotionOwner::JogStart jog;
        if (moving) {
            claim_motion_locked(&jog, axis);
        } else {
            cancel_motion_locked(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
        }
        // A MoveAxis is not refused while a GOTO runs, so it keeps that GOTO's bound (and its site-write refusal).
        begin_motion_command_locked(/*keep_goto_bound=*/true);
        const Wire protocol = wire();

        // Direction codes: 0=North(Dec+), 1=South(Dec-), 2=East(RA+), 3=West(RA-).
        const int positive_dir = (axis == 0) ? 2 : 0;
        const int negative_dir = (axis == 0) ? 3 : 1;

        if (!moving) {
            const std::string stop_error = stop_axis_locked(axis);
            if (!stop_error.empty()) {
                throw AlpacaException("MoveAxis stop failed: " + stop_error, AlpacaError::DriverException);
            }
            motion_owner_.set_jogging(axis, false);
            // #2241: a stop that ends a move or a pulse drops the rate-offset model, so a tick that sampled the
            // motion does not anchor it (the pulse's hold, which would have kept it out, is cleared below).
            if (manual_axis_slewing_[axis] || pulse_guiding_active_[axis]) {
                drop_offset_model_locked();
            }
            move_axis_cap_.cancel(axis);  // the stop went out: nothing is left for the cap to stop
            // :Qe#/:Qw# and :Qn#/:Qs# end every guide on that axis, a pulse
            // guide included (OnStepX Guide.command.cpp stopAxis1/stopAxis2).
            pulse_guiding_active_[axis] = false;
            pulse_hold_[axis].clear();
        }
        std::uint64_t generation = 0;
        util::MoveAxisCap::Ticket cap;  // armed below when the move went out
        if (moving) {
            // Drop this axis's earlier move from the re-send first: the new
            // move sets it again only once its own command went out. This
            // only withdraws the old move, under mutex_ where no body runs;
            // decision 0006 rule 3's bump still comes before the new flags.
            manual_axis_resend_[axis] = false;
            const int dir = rate > 0.0 ? positive_dir : negative_dir;
            seams_.move_axis_send();
            protocol.move_axis_start(dir, std::abs(rate));
            jog.confirm();
            // This axis's cap sends no stop from here on (decision 0006 rules 3 and 6; #2651): its stop runs under
            // the operation lock this call holds and checks its stop reason there. A move command that threw never
            // gets here, and leaves the cap that was running.
            cap = move_axis_cap_.arm(axis, move_axis_time_limit());
            // Decision 0006 rule 3: supersede the running re-send under mutex_
            // before this move's flags change; start() below replaces it. Only
            // once the move went out: a failed send must leave the other
            // axis's re-send running.
            generation = move_axis_generation_.bump();
            manual_axis_dir_[axis] = dir;
            manual_axis_rate_[axis] = std::abs(rate);
            manual_axis_resend_[axis] = true;
            manual_axis_resend_due_[axis] = clock_.now() + kMoveAxisResendInterval;
            status_read_since_move_ = false;  // a :GU# from before the move must not end it (#1378)
            drop_poll_in_flight_locked();     // nor a poll tick that sampled before it
            // A backup: the MoveAxis stop's drop and the manual_axis_slewing_ refusal cover the same ground, so no
            // test fails without this one.
            drop_offset_model_locked();  // #2241: a frame measured after the move anchors it again
        }

        if (moving) {
            manual_axis_slewing_[axis] = true;
            limit_stop_unverified_[axis] = false;  // #4408: the new move has a time limit of its own
        } else {
            end_jog_locked(axis);
            if (!manual_axis_slewing_[0] && !manual_axis_slewing_[1]) {
                clear_manual_motion_locked();
            }
            // Sent, but a silent mount may not have heard it (#1414).
            refuse_while_faulted_locked("MoveAxis stop");
            // ITelescopeV4 reports InvalidWhileParked even for a zero rate. Send the physical stops first.
            check_not_parked_locked("MoveAxis stop", /*stop=*/true);
            return;
        }
        // Always a fresh body, never "already running": a body that has just
        // found nothing to re-send may still read as running while it exits.
        // The new one supersedes it.
        lock.unlock();  // start() without mutex_: decision 0006 rule 4, async_operation.h rule 10
        seams_.move_axis_resend_before_start();
        try {
            start_move_axis_resend();
        } catch (const AlpacaException& ex) {
            lock.lock();
            stop_move_without_resend_locked(axis, generation, ex);  // throws
        }
        seams_.move_axis_cap_before_start();
        start_move_axis_cap(axis, cap);  // a refused start stops the axis and throws
    }

    // Stops `axis` as MoveAxis(axis, 0) does and drops its re-send first: a
    // stop asks for none whatever its outcome. Defensive dual-stop, matching
    // the project's convention for fixed-direction (rather than signed-rate)
    // motion protocols. Both stops are always tried. The driver cannot tell
    // which direction the mount needed stopped, so any failed stop may be the
    // one that mattered: the first error is returned, and the caller keeps
    // the axis moving (#742). Empty when both went out.
    std::string stop_axis_locked(int axis) {
        manual_axis_resend_[axis] = false;
        // Direction codes: 0=North(Dec+), 1=South(Dec-), 2=East(RA+), 3=West(RA-).
        return send_stops_locked(false, {axis == 0 ? 2 : 0, axis == 0 ? 3 : 1});
    }

    // #3904: a MoveAxis has no end of its own (the firmware's time limit apart), so a Disconnect (and the destructor,
    // through it) stops it before it lets go of the link, with the per-axis stops: a GOTO runs on. The next Connect
    // owes a stop that failed, or that went to a mount whose poll is failing (the commands are blind). The stop of a
    // cap that is not verified is owed as the jog ends (end_jog_locked(), from reset_session_state_locked(); #4029,
    // #4408).
    void stop_jogs_before_close_locked() {
        std::string error;
        bool jogging = false;
        for (int axis = 0; axis < 2 && error.empty(); ++axis) {
            if (!manual_axis_slewing_[axis]) continue;
            jogging = true;
            error = stop_axis_locked(axis);
        }
        if (jogging && error.empty()) error = polled_.fault();
        if (error.empty()) return;
        ALPACA_LOG_WARN("OnStep", "Disconnect: stopping MoveAxis failed: " + error);
        owe_stop_locked();
    }

    // relink_stop_ (#4029): `sent_at` as in util::RelinkMotionStop::owe(). A record that has ended takes its Park with
    // it: only abort_slew() says that the new one is for a Park.
    void owe_stop_locked(std::optional<util::MotionTime> sent_at = std::nullopt) const {
        if (!relink_stop_.stop_owed()) owed_stop_is_for_park_ = false;
        relink_stop_.owe(sent_at);
    }

    // The stops this driver sends, from AbortSlew, MoveAxis(axis, 0) (stop_axis_locked()), the stops before
    // a Park or FindHome, a refused MoveAxis re-send and the relink after a link loss: :Q# when
    // `abort_goto`, then :Qn#/:Qs#/:Qe#/:Qw# for each direction in `directions`. Each is tried on its own,
    // so one lost command cannot skip the others (#781). They go through Wire: the operation lock keeps
    // them together, and mutex_ is free while they are on the wire (decision 0016, #1449). Returns the
    // first error, empty when every stop went out; `on_failure`, when set, also sees each failure with the
    // command it was. A :Q# is owed until its check verifies it, sent or not (relink_stop_, #4029), but not with
    // `owed` false: the AbortSlew of a mount at rest.
    std::string send_stops_locked(bool abort_goto, std::initializer_list<int> directions,
                                  const std::function<void(const char*, const std::string&)>& on_failure = nullptr,
                                  bool owed = true, std::string stop_error = {}) const {
        const Wire protocol = wire();
        const auto try_stop = [&](const char* what, const std::function<void()>& stop) {
            std::string error;
            try {
                stop();
                return;
            } catch (const std::exception& ex) {
                error = ex.what();
            } catch (...) {
                error = "unknown exception";
            }
            if (stop_error.empty()) {
                stop_error = error;
            }
            if (on_failure) {
                on_failure(what, error);
            }
        };
        // #3062: only the last stop waits for stray acks; over TCP a wait per stop took AbortSlew to 1 s.
        std::size_t left = directions.size() + (abort_goto ? 1 : 0);
        if (abort_goto) {
            const bool last = --left == 0;
            try_stop(":Q#", [&protocol, last]() { protocol.abort_slew(last); });
        }
        for (const int dir : directions) {
            const bool last = --left == 0;
            try_stop("axis stop", [&protocol, dir, last]() { protocol.move_axis_stop(dir, last); });
        }
        if (abort_goto && owed) owe_stop_locked(stop_error.empty() ? std::optional(clock_.now()) : std::nullopt);
        return stop_error;
    }

    // #1458, #2651: the slot refused the re-send body or the cap body (no thread, or replaced bodies
    // still finishing) after the move went out. The bump above has already
    // superseded the running body, so the move would end at the firmware's
    // time limit while Slewing read true: stop this axis and report it, as a
    // MoveAxis that did not happen. Nothing is stopped when a newer MoveAxis
    // went out meanwhile (the generation moved on), or when AbortSlew, a GOTO,
    // Park, FindHome or a disconnect ended the move meanwhile (the axis no
    // longer reads as moving): its stops would end that newer command. After
    // a link drop the stops fail and the message says so. The other axis keeps
    // moving, without a re-send until the next MoveAxis.
    void stop_move_without_resend_locked(int axis, std::uint64_t generation, const AlpacaException& refusal) {
        const std::optional<std::string> stop_error =
            stop_refused_move_locked(axis, move_axis_generation_.current() == generation);
        if (!stop_error) {
            throw refusal;
        }
        std::string message = std::string("MoveAxis could not keep the move going (") + refusal.what() + ")";
        if (stop_error->empty()) {
            message += "; the axis was stopped";
        } else {
            message += "; stopping the axis failed too: " + *stop_error;  // Slewing stays true (#742)
        }
        ALPACA_LOG_WARN("OnStep", message);
        throw AlpacaException(message, AlpacaError::DriverException);
    }

    // The stop of a move whose re-send or cap the slot refused, sent as MoveAxis(axis, 0) sends it. Nothing is sent,
    // and nullopt returned, when the move is no longer the latest or the axis no longer reads as moving: a newer
    // MoveAxis, a stop, AbortSlew or a disconnect owns the axis, and these stops would end that newer command.
    // Otherwise returns the stop error, empty when the axis stopped.
    std::optional<std::string> stop_refused_move_locked(int axis, bool latest) {
        if (!latest || !manual_axis_slewing_[axis]) {
            return std::nullopt;
        }
        std::string stop_error = stop_axis_locked(axis);
        if (stop_error.empty()) {
            motion_owner_.cancel_jog(axis);
            manual_axis_slewing_[axis] = false;
            move_axis_leases().note_axis_stopped(axis);  // the refused call reaches the book as an error, not a stop
            move_axis_cap_.cancel(axis);
        }
        if (!manual_axis_slewing_[0] && !manual_axis_slewing_[1]) {
            clear_manual_motion_locked();
        }
        return stop_error;
    }

    std::pair<double, double> get_axis_rate_range(int axis) const override {
        if (axis == 2) {
            return {0.0, 0.0};
        }
        if (axis != 0 && axis != 1) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        // OnStep's continuous-motion commands run at a single
        // firmware-selected rate (pinned to max at connect — see
        // select_max_slew_rate()), not an arbitrary requested deg/s value.
        // The advertised range therefore covers what MoveAxis will accept
        // without throwing, not a literal achievable-velocity curve.
        return {0.0, kMaxMoveAxisRateDegPerSec};
    }

    std::vector<std::pair<double, double>> get_axis_rate_ranges(int axis) const override {
        if (axis == 2) {
            return {};  // Tertiary axis unsupported.
        }
        if (axis != 0 && axis != 1) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return {{0.0, kMaxMoveAxisRateDegPerSec}};
    }

    void abort_slew() override {
        // The stop check (#2698) starts once the lock below is released: declared first, destroyed last.
        const AbortVerifyStarter start_abort_verify_after{*this};
        StateLock lock(lock_gate_);
        check_connected();
        check_not_parked_locked("AbortSlew", /*stop=*/true);
        // #2296: a watched slew outlives the supersede until the tracking decision below, so a GOTO the mount already
        // stopped at a limit, which this call's :GU# read is the first to see, gets no restore. The abort is a new
        // motion command: on every way out it drops the watch and the failure that read kept. A failed stop drops it
        // too: the driver cannot tell whether a :Q# that failed reached the mount (send_command_blind() writes it and
        // then drains, and a hangup in the drain fails a :Q# the controller took), so a kept watch could judge a GOTO
        // the mount did abort, and on OnStep 4.x an older held stop code would report the client's own abort as a
        // limit stop. A link lost before the call fails check_connected() above, before the watch is touched, so that
        // watch is kept for the relink, which stops the motion and drops the watch unless a park is still running
        // (#2406).
        const std::optional<WatchedMotion> watched_slew =
            watched_motion_ && watched_motion_->motion == MotionKind::Slew ? watched_motion_ : std::nullopt;
        struct DropWatch {  // runs while `lock` (declared first) still holds mutex_
            const OnStepTelescopeDriver* driver;
            ~DropWatch() {
                driver->watched_motion_.reset();
                driver->motion_error_.reset();
            }
        } drop_watch{this};
        const bool started = manual_axis_slewing_[0] || manual_axis_slewing_[1] || slew_hold_.active(clock_.now());
        const MountStatus status = frame_status_locked();
        const bool owed = started || shows_motion(status);  // #4029: nothing for a mount at rest
        const bool parking = status.is_parking || (slew_claim_ && slew_claim_->kind == MotionKind::Park);
        // A switch home this call stops (home_position_untrusted_): a watched home that has shown the search, a frame
        // that shows it ('h' with no GOTO) on a mount that homes on switches.
        // Read before cancel_motion_locked() ends the watch.
        const bool stops_switch_home =
            (watched_motion_ && watched_motion_->motion == MotionKind::Home && watched_motion_->saw_switch_home) ||
            (home_moves_one_axis_ == false && !status.is_slewing && status.is_homing);
        cancel_motion_locked(util::MotionOwner::kBothAxes);  // also ends a Park or FindHome still finishing (#1430)
        watched_motion_ = watched_slew;
        begin_motion_command_locked();
        // Every stop on its own, so one lost command cannot skip the others (#781).
        const std::string stop_error = send_stops_locked(true, {0, 1, 2, 3}, nullptr, owed);
        if (parking) owed_stop_is_for_park_ = true;
        // A :Q# that went out ended the search and re-zeroed the axes (10.30e Home.cpp guideDone() -> reset()). One
        // that failed may still have reached the mount (a lost reply, a write that broke after it left), so the
        // position is distrusted either way: the safe side is a FindHome that sends :hC# again.
        if (stops_switch_home) {
            distrust_home_position_locked("AbortSlew stopped a switch home");
        }
        if (!stop_error.empty()) {
            // The mount may still be moving: leave Slewing as it was, but
            // stop re-sending a MoveAxis the client asked to end.
            manual_axis_resend_[0] = false;
            manual_axis_resend_[1] = false;
            throw AlpacaException("AbortSlew stop failed: " + stop_error, AlpacaError::DriverException);
        }
        // #3907: a :GU# from before the stops may be from before the motion too, so it does not show what they left
        // moving.
        if (started) {
            status_read_since_move_ = false;
        }
        slew_hold_.clear();
        finish_slew_claim_locked();  // #2522: the stops went out, so PulseGuide is accepted again
        clear_manual_motion_locked();
        clear_pulse_guides_locked();  // :Q# ends every guide, a pulse guide included (Guide::stop())
        // #2406 (#2396 AB-4): a stop the mount did not hear counted as done. The stop check verifies it (#2698,
        // run_abort_verify()).
        request_abort_verify_locked();
        drop_poll_in_flight_locked();  // a tick that sampled the motion before the stops is dropped
        // #2241: and the rate-offset model with it.
        drop_offset_model_locked();
        // ASCOM: after AbortSlew, tracking returns to its state before the
        // slew. Decide now instead of at a later slew end the driver may never
        // see (#1230). Only an aborted GOTO costs the extra :GU#. A latched
        // fault gives the restore up without asking (the call refuses below).
        if (tracking_before_slew_ || untrack_after_slew_) {
            try {
                if (link_faulted()) {
                    throw AlpacaException("faulted", AlpacaError::DriverException);
                }
                {
                    judging_abort_ = true;
                    struct EndJudgingAbort {
                        const OnStepTelescopeDriver* driver;
                        ~EndJudgingAbort() { driver->judging_abort_ = false; }
                    } end_judging_abort{this};
                    refresh_status_locked();
                }
                // #2296: OnStepX stops a GOTO at a limit through goTo.abort(), so the GOTO flag stays set while it
                // brakes (GG_READY_ABORT), and turns tracking off; a stop code in this read means no restore, GOTO
                // flag or not (the abort is the client's own stop, so nothing fails).
                if (onstepx_ && limit_stop_reason(frame_status_locked().general_error) != nullptr) {
                    tracking_before_slew_ = false;
                }
                finish_slew_tracking_from_frame_locked();
            } catch (const AlpacaException& ex) {
                tracking_before_slew_ = false;  // status unknown: never restart blind
                untrack_after_slew_ = false;
                alt_az_correction_.reset();
                if (ex.error_code() == AlpacaError::NotConnected) {
                    throw;  // the link is gone: reported, not swallowed (#1783)
                }
            } catch (...) {
                tracking_before_slew_ = false;
                untrack_after_slew_ = false;
                alt_az_correction_.reset();
            }
        }
        // The stops went out, but a silent mount may not have heard them
        // (#1414). Checked after the tracking decision, so a faulted abort
        // still gives up the restore instead of leaving it for a later slew end.
        refuse_while_faulted_locked("AbortSlew");
    }

    // An Alt/Az slew is the opposite of an equatorial one (open-astro#1274): ITelescopeV4
    // refuses it while Tracking is true (#1377), since a tracking mount drifts off the
    // requested Alt/Az. It converts to RA/Dec and runs the same GOTO.
    void slew_to_alt_az(double altitude, double azimuth) override {
        const AbortVerifyStarter start_abort_verify_after{*this};  // a stop the wait sent is checked (#2698)
        double ra = 0.0;
        double dec = 0.0;
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        util::check_alt_az_slew(kCommandLimits, altitude, azimuth, "SlewToAltAz", GateChecks{*this, "SlewToAltAz"});
        alt_az_to_ra_dec_locked(altitude, azimuth, ra, dec);
        start_slew_locked(ra, dec, "SlewToAltAz", targets);
        alt_az_correction_ = AltAzCorrection{altitude, azimuth, "SlewToAltAz"};
        wait_for_slew_complete_locked(lock);
    }

    void slew_to_alt_az_async(double altitude, double azimuth) override {
        double ra = 0.0;
        double dec = 0.0;
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        util::check_alt_az_slew(kCommandLimits, altitude, azimuth, "SlewToAltAzAsync",
                                GateChecks{*this, "SlewToAltAzAsync"});
        alt_az_to_ra_dec_locked(altitude, azimuth, ra, dec);
        start_slew_locked(ra, dec, "SlewToAltAzAsync", targets);
        alt_az_correction_ = AltAzCorrection{altitude, azimuth, "SlewToAltAzAsync"};
    }

    // Converts to RA/Dec as SlewToAltAz does and takes the SyncToCoordinates path. ITelescopeV4 lets a driver refuse
    // it while tracking ("may throw"); a plate-solve sync runs while the mount tracks, so Tracking is not checked.
    void sync_to_alt_az(double altitude, double azimuth) override {
        double ra = 0.0;
        double dec = 0.0;
        StateLock lock(lock_gate_);
        const TargetWrites targets = target_writes_locked();  // before any check reads the mount
        util::check_alt_az_sync(kCommandLimits, altitude, azimuth, "SyncToAltAz", GateChecks{*this, "SyncToAltAz"});
        alt_az_to_ra_dec_locked(altitude, azimuth, ra, dec);
        sync_to_mount_locked(ra, dec, "SyncToAltAz", targets);
    }

    // The hook and spawn seams, for seams_for_testing().
    OnStepTelescopeSeams& seams() { return seams_; }

    // `refusal` by value: no named local whose cleanup only an exception reaches.
    std::string exchange_without_operation_lock_for_testing(std::string refusal = {}) const {
        try {
            (void)wire().get_status();
        } catch (const AlpacaException& ex) {
            refusal = ex.what();
        }
        return refusal;
    }

    bool clock_resync_running_for_testing() const { return clock_resync_.running(); }

    // Stops (true: the poll body is joined, so it parks no waiter on a fake task clock) or resumes (false: its
    // first tick one period away) the status poll. While paused a connect does not start it. Call with no driver
    // lock held.
    void set_status_poll_paused_for_testing(bool paused) {
        status_poll_paused_for_testing_ = paused;
        if (paused) {
            stop_status_poller();
        } else if (published_connected_.load()) {
            polled_.restart_poll_for_testing();
            poll_started_ = true;
        }
    }

    // One PolledState cycle on the calling thread, paused or not (`full`: Alt/Az and the site retry too), the
    // module's fault count and loss close included. False when the connection is gone or lost.
    bool poll_status_now_for_testing(bool full) { return poll_status_tick_for_testing(full ? 0 : 1); }
    bool poll_status_tick_for_testing(int tick) {
        forced_poll_tick() = tick;
        polled_.poll_now_for_testing();
        forced_poll_tick().reset();
        return connected_.load() && published_connected_.load() && link_alive();
    }

    // False once the poll body is cancelled (a disconnect has taken it), while it may still be sampling.
    bool status_poll_running_for_testing() const { return poll_started_.load() && !poll_cancelled_.load(); }

    // PolledState's own loss latch, which Connected (link_alive()) cannot tell from the wrapper's.
    bool status_poll_link_lost_for_testing() const { return polled_.link_lost(); }

    // False once the pulse-end body has returned (or none was started).
    bool pulse_measurement_running_for_testing() const { return pulse_measurement_.running(); }
    // False too once it was told to stop, even while it is still sampling.
    bool pulse_measurement_live_for_testing() const { return pulse_measurement_.live(); }

private:
    void check_connected() const {
        // A connect in progress is not a connection to a client: until it has finished (published_connected_)
        // a getter reads NotConnected instead of waiting for it, as Connected does (#910). The connect's own
        // thread passes on connected_, since it holds the operation lock, which no getter holds (decision 0016).
        if (!connected_ || (!holds_io_lock() && !published_connected_.load())) {
            throw AlpacaException("Not connected to OnStep mount", AlpacaError::NotConnected);
        }
        // A removed or re-enumerated adapter is NotConnected, not a generic
        // send failure while Connected still reads true (#1241).
        if (!link_alive()) {  // no I/O
            const std::string reason = link_lost_reason();
            throw AlpacaException("OnStep link lost" + (reason.empty() ? std::string{} : " (" + reason + ")") +
                                      "; set Connected true to reconnect",
                                  AlpacaError::NotConnected);
        }
    }

    // Ends the driver's record of a MoveAxis and its re-send (#1378).
    // cancel() may be called with mutex_ held (async_operation.h rule 10).
    // Slews, Park, FindHome and AbortSlew end the re-send here with cancel() rather
    // than a supersede (decision 0006 rule 3): safe, because the body checks
    // ctx.stop_reason() under mutex_ before its tick starts, and those commands
    // hold io_mutex_, so none of them lands inside a tick (decision 0016). A
    // Slewing read that finds the move ended in the polled frame calls this
    // with mutex_ alone, which a tick drops for each exchange: the tick
    // re-checks the stop reason and each axis's re-send flag under mutex_
    // right before it re-sends (resend_tick_locked()).
    // Every pulse guide ended (a :Q#, a connect or a disconnect): both axes' windows cleared (decision 0022 rule 2).
    void clear_pulse_guides_locked() const {
        for (int axis = 0; axis < 2; ++axis) {
            pulse_guiding_active_[axis] = false;
            pulse_hold_[axis].clear();
        }
    }

    // #4408: a stop that ends a jog after an unverified time-limit stop is not checked either, so the next Connect owes
    // it. Without a time limit before it, a MoveAxis(axis, 0) owes nothing.
    void end_jog_locked(int axis) const {
        manual_axis_slewing_[axis] = false;
        if (std::exchange(limit_stop_unverified_[axis], false) && !relink_stop_.stop_unanswered()) {
            owe_stop_locked(clock_.now());
        }
    }

    // #4029, #4408: the mount runs a new motion, which an earlier stop is not for.
    void end_owed_stops_locked() const {
        relink_stop_.stop_sent();
        limit_stop_unverified_ = {};
    }

    // Also how a Disconnect owes the stop of a time limit (reset_session_state_locked()).
    void clear_manual_motion_locked() const {
        for (int axis = 0; axis < 2; ++axis) {
            motion_owner_.set_jogging(axis, false);
            end_jog_locked(axis);
            manual_axis_resend_[axis] = false;
        }
        move_axis_resend_.cancel();
        move_axis_cap_.cancel_all();
    }

    // :GU# says the firmware ended the running MoveAxis (#1378): no 'g',
    // from firmware that has shown 'g' since this connect. 'N' covers a GOTO
    // only. Firmware that never sends 'g' never ends it here, and a pulse
    // guide ('G') hides 'g' while it runs, so it is no evidence either. Only
    // a :GU# read after the move was sent counts (the firmware runs commands
    // in order), from the poll or a control path: the write-throughs of the
    // setters (Tracking, park, unpark, FindHome) keep its older 'g'.
    bool manual_move_ended_locked(const MountStatus& status) const {
        if (!status_read_since_move_ || status.is_pulse_guide_active) {
            return false;
        }
        if (status.is_guide_active) {
            firmware_reports_guide_move_ = true;
            return false;
        }
        return firmware_reports_guide_move_;
    }

    // open-astro#1378: OnStepX stops an equatorial mount at the horizon and
    // overhead limits only on the crossing (Limits::poll calls stop() when the
    // error turns on), and Guide::validate skips limits.isError() for a custom
    // rate, so a re-send after that crossing, or during the braking that
    // follows it, would carry the mount past the limit. Re-send only with the
    // altitude at least kAltitudeLimitMarginDeg inside both limits. The margin
    // covers the whole-degree :Gh#/:Go# replies and the pointing model. A
    // failed or out-of-range read sends nothing. The meridian, axis and switch
    // limits need no check here: OnStepX enforces them on every poll and
    // refuses a move further out (Guide::validAxis1/validAxis2).
    bool resend_within_altitude_limits_locked(const Wire& protocol) const {
        double altitude = 0.0;
        AltitudeLimits limits;
        try {
            altitude = protocol.get_alt_az().altitude_degrees;
            limits = protocol.get_altitude_limits();
        } catch (const std::exception& ex) {
            ALPACA_LOG_WARN("OnStep", std::string("MoveAxis re-send skipped, altitude read failed: ") + ex.what());
            return false;
        }
        if (limits.horizon_degrees < -30.0 || limits.horizon_degrees > 30.0 || limits.overhead_degrees < 60.0 ||
            limits.overhead_degrees > 90.0) {
            ALPACA_LOG_WARN("OnStep", "MoveAxis re-send skipped, altitude limits out of range");
            return false;
        }
        const bool overhead_on = limits.overhead_degrees < 90.0;
        if (altitude < limits.horizon_degrees + kAltitudeLimitMarginDeg ||
            (overhead_on && altitude > limits.overhead_degrees - kAltitudeLimitMarginDeg)) {
            char text[160];
            std::snprintf(
                text, sizeof(text),
                "MoveAxis not re-sent: altitude %.2f deg is within %.0f deg of, or past, a limit (horizon %.0f, "
                "overhead %.0f); the firmware ends the move",
                altitude, kAltitudeLimitMarginDeg, limits.horizon_degrees, limits.overhead_degrees);
            ALPACA_LOG_INFO("OnStep", text);  // a client can cause it: decision 0007 rule 9
            return false;
        }
        return true;
    }

    // open-astro#1378: OnStepX ends a :Mn#/:Ms#/:Me#/:Mw# move after
    // GUIDE_TIME_LIMIT (default 10 s, 1-120 s or 0 for none at firmware
    // build; Guide.command.cpp), but ASCOM runs a MoveAxis until the client
    // sends rate 0. Each repeat of the move restarts that timer
    // (Guide::startAxis1), so re-send every running move while one is set,
    // every 7 s by default: inside the 10 s default, and seldom, because a
    // move command that lands while an axis brakes after a stop restarts it
    // (Axis::autoSlew; 'g' stays set for about 0.4 s of braking at 0.5 deg/s
    // on the HM-17). Each tick reads :GU# first and re-sends only while the
    // mount shows the move ('g') in that read, so a stop from a hand
    // controller or another app is undone only when the tick lands in that
    // braking. Near the horizon and overhead limits nothing is re-sent (see
    // resend_within_altitude_limits_locked()). A failed read skips the tick.
    // A lost link ends the re-send; the #1241 path handles the link and the
    // firmware limit stops the mount, as before.
    void start_move_axis_resend() {
        move_axis_resend_.start([this](util::OperationContext& ctx) {
            const auto wants_resend = [this](int axis) {
                return manual_axis_slewing_[axis] && manual_axis_resend_[axis];
            };
            for (;;) {
                // Each axis is due on its own clock, as OnStepX times each
                // axis on its own: a MoveAxis on the other axis replaces this
                // body but must not push this axis's re-send back.
                std::chrono::steady_clock::duration wait{};
                {
                    // Reads the due times only: the state lock, no operation lock.
                    StateLock lock(lock_gate_, StateLock::Mode::State);
                    if (ctx.stop_reason() != util::StopReason::None || !connected_) {
                        return;
                    }
                    if (!wants_resend(0) && !wants_resend(1)) {
                        return;  // stopped or capped, even if the stop failed: nothing left to keep going
                    }
                    auto earliest = std::chrono::steady_clock::time_point::max();
                    for (int axis = 0; axis < 2; ++axis) {
                        if (wants_resend(axis)) {
                            earliest = std::min(earliest, manual_axis_resend_due_[axis]);
                        }
                    }
                    wait = std::max(earliest - clock_.now(), std::chrono::steady_clock::duration::zero());
                }
                if (!ctx.wait_for(wait)) {
                    return;
                }
                // The tick holds the operation lock across its serial exchanges
                // (:GU#, the altitude reads, the re-send) and drops mutex_ for
                // each (decision 0016, #1449), so a getter never waits for it.
                StateLock lock(lock_gate_);
                if (ctx.stop_reason() != util::StopReason::None || !connected_) {
                    return;
                }
                const auto now = clock_.now();
                bool due[2] = {false, false};
                for (int axis = 0; axis < 2; ++axis) {
                    due[axis] = wants_resend(axis) && manual_axis_resend_due_[axis] <= now;
                }
                if (!due[0] && !due[1]) {
                    continue;  // a newer MoveAxis moved the due time
                }
                const bool keep_going = resend_tick_locked(ctx, due);
                // Due again a full interval after this tick ends, whatever it
                // did: a skipped tick never spins, and mutex_ is free between
                // ticks. An axis capped above has left `due` (its re-send
                // flag is off), so its re-send is never waited on again.
                const auto next = clock_.now() + kMoveAxisResendInterval;
                for (int axis = 0; axis < 2; ++axis) {
                    if (due[axis]) {
                        manual_axis_resend_due_[axis] = next;
                    }
                }
                if (!keep_going) {
                    return;
                }
            }
        });
    }

    // ── The MoveAxis cap (#2406, #2651, #3304) ───────────────────────────────────────────────────────────────────
    // util::MoveAxisCap owns the per-axis slots, the start guard and the deadline run; the stop is verified on the
    // axis alone. The re-send body never sees the cap, so a firmware that sends no 'g', a lapsed move or a re-send that
    // ended does not lift it. A renewal supersedes the body, MoveAxis(axis, 0), AbortSlew and every motion command
    // that clears the manual motion cancel it, and a disconnect joins it.
    void start_move_axis_cap(int axis, const util::MoveAxisCap::Ticket& ticket) {
        util::MoveAxisCap::Body body;
        body.hooks = [this, axis](util::OperationContext& ctx) { return move_axis_cap_hooks(axis, ctx); };
        body.outcome = std::bind_front(&OnStepTelescopeDriver::keep_move_axis_cap_outcome, this, axis);
        body.emergency_stop = [this, axis, ticket] { return stop_refused_cap(axis, ticket); };
        body.stop_budget = [this] { return stop_budget(); };
        move_axis_cap_.start(ticket, body);
    }

    // The stop of a move whose cap the slot refused (fail closed): false when a newer command owns the axis (nothing
    // sent), true when stopped; throws when the stop failed, and Slewing stays true (#742).
    bool stop_refused_cap(int axis, const util::MoveAxisCap::Ticket& ticket) {
        StateLock lock(lock_gate_);
        const std::optional<std::string> stop_error = stop_refused_move_locked(axis, move_axis_cap_.latest(ticket));
        if (stop_error && !stop_error->empty()) {
            throw AlpacaException(*stop_error, AlpacaError::DriverException);
        }
        return stop_error.has_value();
    }

    // True while the cap body of `axis` still owns its move: connected, not cancelled or superseded, and the axis
    // still jogging. Caller holds mutex_.
    bool move_axis_cap_owns_locked(int axis, const util::OperationContext& ctx) const {
        return connected_ && ctx.stop_reason() == util::StopReason::None && manual_axis_slewing_[axis];
    }

    // The hooks of one axis's verified stop. Each takes the operation lock for its own exchange and holds none between
    // them (decision 0016). The stop is MoveAxis(axis, 0)'s own (stop_axis_locked()): it drops the axis's re-send
    // first, so a stop the mount ignores is never undone by a re-send. The verification reads that axis alone: :GU#
    // is the whole mount's, so it reads as stopped while the other axis jogs, and the position is the axis's own
    // coordinate (azimuth and altitude on an alt-az mount, RA and Dec otherwise) with the other field pinned.
    util::StopVerifyHooks move_axis_cap_hooks(int axis, util::OperationContext& ctx) {
        // One aggregate in the return statement: no named local to clean up if building a member throws.
        return util::StopVerifyHooks{
            .send_stop =
                [this, axis, &ctx] {
                    StateLock lock(lock_gate_);
                    // A stop that a newer command or a disconnect cancelled sends nothing: the initiator cancels the
                    // slot while it holds this lock (decision 0006 rule 6), so the check inside the lock is the order
                    // on the wire.
                    if (!move_axis_cap_owns_locked(axis, ctx)) {
                        return;
                    }
                    limit_stop_unverified_[axis] = true;
                    const std::string stop_error = stop_axis_locked(axis);
                    if (!stop_error.empty()) {
                        throw AlpacaException(stop_error, AlpacaError::DriverException);
                    }
                },
            .read_status = [this, axis]() -> std::optional<util::MotionStatusReading> {
                StateLock lock(lock_gate_);
                if (!connected_) return std::nullopt;
                if (manual_axis_slewing_[1 - axis]) {
                    return util::MotionStatusReading{false,
                                                     clock_.now()};  // the other axis's jog is not this axis's motion
                }
                const MountStatus status = wire().get_status();
                return util::MotionStatusReading{status.is_guide_active || status.is_slewing, clock_.now()};
            },
            .read_position = [this, axis]() -> std::optional<util::PositionReading> {
                StateLock lock(lock_gate_);
                if (!connected_) return std::nullopt;
                const bool alt_az = mount_type_seen_ &&
                                    (*mount_type_seen_ == MountType::AltAz || *mount_type_seen_ == MountType::AltAlt);
                const Wire protocol = wire();
                // The axis's coordinate: axis 0 reports it as hours (the field axis_movement_arcsec scales back by 15).
                double first = 0.0;
                double second = 0.0;
                if (alt_az) {
                    // TODO: near the zenith the azimuth of a tracking alt-az mount moves faster than StillnessCheck's
                    // tolerance, so an axis-0 cap stop can read as not verified; the check needs a tracking-rate
                    // allowance.
                    const AltAz altaz = protocol.get_alt_az();
                    first = util::wrap_degrees(altaz.azimuth_degrees) / 15.0;
                    second = altaz.altitude_degrees;
                } else {
                    const Position position = protocol.get_position();
                    first = position.ra_hours;
                    second = position.dec_degrees;
                }
                const util::MountPosition position{axis == 0 ? first : 0.0, axis == 0 ? 0.0 : second};
                return util::PositionReading{position, clock_.now()};
            }};
    }

    // What the cap kept, only while the body still owns its move: the stop verified, so the axis stands still and
    // Slewing raises the text until the next motion command (a client can cause it: INFO, decision 0007 rule 9); or
    // the stop did not verify, so the flag stays and Slewing raises the failure while the axis may still move (#742;
    // WARN). The axis is never re-sent afterwards: the stop dropped its re-send flag.
    // Lease book (#2856): note_axis_stopped() stays here, under the state lock beside the flag write.
    void keep_move_axis_cap_outcome(int axis, const util::OperationContext& ctx, util::MoveAxisCap::Outcome outcome,
                                    const std::string& text) {
        seams_.move_axis_cap_before_outcome();
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (!move_axis_cap_owns_locked(axis, ctx)) {
            return;  // a newer command, a stop, AbortSlew or a disconnect owns the axis
        }
        bound_error_ = util::MoveAxisCap::report(outcome, bound_error_, text);
        if (outcome == util::MoveAxisCap::Outcome::StopFailed) {
            ALPACA_LOG_WARN("OnStep", bound_error_);
            return;
        }
        move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jog
        motion_owner_.cancel_jog(axis);
        manual_axis_slewing_[axis] = false;
        limit_stop_unverified_[axis] = false;
        ALPACA_LOG_INFO("OnStep", bound_error_);
        if (!manual_axis_slewing_[0] && !manual_axis_slewing_[1]) {
            clear_manual_motion_locked();  // cancel() from its own body is allowed
        }
    }

    // One re-send tick for the axes in `due` (#1378). False ends the body.
    bool resend_tick_locked(const util::OperationContext& ctx, const bool (&due)[2]) {
        const Wire protocol = wire();
        if (!protocol.link_alive()) {
            return false;
        }
        MountStatus status;
        try {
            status = protocol.get_status();
        } catch (const std::exception& ex) {
            ALPACA_LOG_WARN("OnStep", std::string("MoveAxis re-send skipped, status read failed: ") + ex.what());
            return true;
        }
        note_status_read_locked(status, true);  // a control-path read, written through (decision 0010)
        if (manual_move_ended_locked(status)) {
            clear_manual_motion_locked();  // cancel() from its own body is allowed
            return false;
        }
        // Re-send only a move the mount shows now. A move the firmware let
        // lapse stays ended: its time limit, or the 5 s GUIDE_TIME_NO_LIMITS
        // cap while its soft limits are off (Guide::finalizeTimeLimit), which
        // asks for a fresh command on purpose. Firmware without 'g' gets no
        // re-send, and a pulse guide ('G') skips the tick.
        if (!status.is_guide_active) {
            // No 'g' since this connect and no pulse guide hiding it: firmware
            // without the letter, or a move that lapsed before this tick. The
            // body ends instead of reading :GU# every 7 s for nothing (#1461);
            // Slewing stays true until the client stops.
            // (After 'g' was seen, a read without it and without 'G' already
            // ended the move above.)
            return status.is_pulse_guide_active;
        }
        if (!resend_within_altitude_limits_locked(protocol)) {
            return true;  // the firmware ends the move; 'g' then ends it here
        }
        if (seams_.move_axis_resend_before_send()) {
            clear_manual_motion_locked();  // test seam: a cancel that landed in the gap
        }
        for (int axis = 0; axis < 2; ++axis) {
            // Re-checked under mutex_ after the reads above, which dropped it (decision 0006 rule 3):
            // a cancel, or a stop that cleared this axis's re-send, may have landed meanwhile.
            if (ctx.stop_reason() != util::StopReason::None) {
                return false;
            }
            if (!due[axis] || !manual_axis_resend_[axis]) {
                continue;
            }
            try {
                protocol.move_axis_start(manual_axis_dir_[axis], manual_axis_rate_[axis]);
            } catch (const std::exception& ex) {
                ALPACA_LOG_WARN("OnStep", std::string("MoveAxis re-send failed: ") + ex.what());
            }
        }
        return true;
    }

    // open-astro#1430: OnStepX refuses a park or a home while a guide move
    // (a MoveAxis, or its braking), a pulse guide, a GOTO or a home runs
    // (Park::request, Home::request: CE_SLEW_IN_MOTION). Park and FindHome
    // are asynchronous initiators (the 1 s STANDARD target), so they only do
    // what is quick here: when that motion runs they send AbortSlew's stops
    // (a stop that cannot be sent throws), and on a still mount they send the
    // park or home and read its answer at once, so a refusal a retry cannot
    // change (no park position set, outside limits) throws from the call.
    // The rest runs in park_home_ with both driver locks released between steps: wait
    // until :GU# shows the mount still (no 'g', 'G', GOTO or 'h'; up to
    // kStopSettleTimeout), then send and retry "in motion" refusals (up to
    // kInMotionRetryWindow). A refusal there is kept and raised by Slewing,
    // and by AtPark or AtHome, until the next motion command or a reconnect.
    // A newer motion command's claim or stop (claim_motion_locked(), cancel_motion_locked()) ends the body
    // without sending anything. Park and home end with tracking off, so no
    // tracking restore is kept (#1218). The stops, the :GU# polls, :hP# and
    // :GE# (up to 1 s each without a reply; OnStep 4.x can take that long) and
    // :hC# hold the operation lock, so no other command lands between :hP# and
    // the :GE# that explains it, and run with mutex_ free (decision 0016, #1449):
    // a getter answers meanwhile.
    void start_park_or_home_locked(StateLock& lock, const char* who, bool home) {
        // #2522: both axes, superseding whatever ran on them (an earlier Park or FindHome too, #1430). Given up on
        // the way out unless the mount took it or the body below was handed it.
        const util::MotionClaim claim = claim_motion_locked();
        slew_claim_ = SlewClaim{claim, home ? MotionKind::Home : MotionKind::Park, false};
        UntakenSlewClaim give_up{this, claim};
        const bool stopped = stop_motion_before_park_or_home_locked(who);
        int code = -1;
        if (!stopped) {
            const ParkHomeTry tried = try_park_or_home_locked(who, home, code);
            if (tried == ParkHomeTry::Taken) {
                finish_park_or_home_locked(home);
                return;
            }
            if (tried == ParkHomeTry::AlreadyParked) {
                return;
            }
        }
        // Decision 0006 rule 3: claimed under mutex_ before the unlock, so a
        // newer motion command in the gap before start() still ends this one,
        // and Slewing reads true from here on. The body runs whatever request
        // is current when it starts, so a newer Park or FindHome whose start()
        // lands first is still carried out by the body started last.
        park_home_request_ = ParkHomeRequest{claim, who, home, stopped, code};
        give_up.handed_off = true;        // the body ends it, or the refusal below
        lock.unlock();                    // start() without mutex_: decision 0006 rule 4
        seams_.park_home_before_start();  // test seam: lands a call in the gap
        try {
            park_home_.start([this](util::OperationContext& ctx) { run_park_or_home(ctx); });
        } catch (const AlpacaException&) {
            lock.lock();
            if (park_home_request_ && same_claim(park_home_request_->claim, claim)) {
                park_home_request_.reset();  // no body will finish it
                release_untaken_slew_claim_locked(claim);
            }
            throw;
        }
    }

    bool moving_locked() const {
        const MountStatus status = frame_status_locked();
        return manual_axis_slewing_[0] || manual_axis_slewing_[1] || status.is_slewing || status.is_guide_active ||
               status.is_pulse_guide_active || status.is_homing;
    }

    // Sends AbortSlew's stops when the mount moves: true when it did.
    bool stop_motion_before_park_or_home_locked(const char* who) {
        if (!moving_locked()) {
            return false;
        }
        const std::string stop_error = send_stops_locked(true, {0, 1, 2, 3});
        if (!stop_error.empty()) {
            // The mount may still be moving: leave Slewing as it was, but stop
            // re-sending a MoveAxis, as AbortSlew does (#781).
            manual_axis_resend_[0] = false;
            manual_axis_resend_[1] = false;
            throw AlpacaException(std::string(who) + ": could not stop the running motion first: " + stop_error,
                                  AlpacaError::DriverException);
        }
        clear_manual_motion_locked();
        clear_pulse_guides_locked();  // AbortSlew's stops end every guide, a pulse guide included
        slew_hold_.clear();
        tracking_before_slew_ = false;
        untrack_after_slew_ = false;
        alt_az_correction_.reset();
        return true;
    }

    // One park (:hP#, '1' or '0') or home (:hC#, no reply) try, with :GE#
    // read right after it, before any other command replaces the code
    // (OnStepX and OnStep 4.x have it). True when the mount took it. A
    // refusal a retry may change sets `code` (22 "in motion", or -1 for a
    // park on firmware without :GE#, whose reason is unknown) and returns
    // false; OnStepX's code 17 (standby) on a park goes to park_after_standby_locked() for its retry; any other
    // refusal throws InvalidOperation. Without a code a
    // home counts as started, as before. A park the mount answers "already
    // parked" (9) is ASCOM's no-op and a home it answers "mount parked" (18)
    // is InvalidWhileParked, as when the call's :GU# read shows it parked: OnStep
    // 4.x (Park.ino park(), Home.ino goHome()) gives them when it parked after that read.
    enum class ParkHomeTry : std::uint8_t { Taken, AlreadyParked, Retry };
    ParkHomeTry try_park_or_home_locked(const char* who, bool home, int& code) {
        const Wire protocol = wire();
        // :hP# or :hC#, then :GE#, with no sibling device's exchange between them: it would replace the code (#2223).
        const auto sequence = protocol.hold_sequence();
        try {
            if (home) {
                protocol.find_home();
                code = last_command_error_locked(who).value_or(kCeNone);
            } else {
                if (protocol.park()) {
                    return ParkHomeTry::Taken;
                }
                code = last_command_error_locked(who).value_or(-1);
            }
        } catch (const util::CommandUnanswered&) {
            relink_stop_.stop_sent();  // #4029: the mount may have taken it, and a stop from before is not for it
            throw;
        }
        if (code == kCeNone || code == kCeTrue) {
            return ParkHomeTry::Taken;  // for a park: the reply was lost or garbled, but the mount took it
        }
        if (!home && onstepx_ && code == kCeStandby) {
            return park_after_standby_locked(who, protocol);
        }
        if (!home && code == kCeParked) {
            write_status_locked([](MountStatus& status) {  // the mount says so; AtPark reads it
                status.is_parked = true;
                status.is_slewing = false;
            });
            try {
                refresh_status_locked();  // best-effort: a failed read does not make the no-op a refusal
            } catch (const AlpacaException& ex) {
                // A latched fault is swallowed here too: the mount has just
                // answered "already parked", so the no-op stands (Park's call
                // refuses a fault before it gets here; its background retries
                // can reach this with one latched). Only a lost link is reported.
                if (ex.error_code() == AlpacaError::NotConnected) {
                    throw;  // the link is gone, as for any read
                }
            }
            return ParkHomeTry::AlreadyParked;
        }
        if (home && code == kCeSlewInPark) {
            if (frame_status_locked().is_parking) {
                throw mount_refused(who, code);  // #3018: OnStepX, a park runs on; not parked yet
            }
            throw AlpacaException(std::string(who) + " is not allowed while parked", AlpacaError::InvalidWhileParked);
        }
        if (code != kCeSlewInMotion && !(code < 0 && !home)) {
            throw mount_refused(who, code);
        }
        return ParkHomeTry::Retry;
    }

    // OnStepX 10.30h answers :hP# with code 17 while the mount is not enabled (Park.cpp:111; it enables the mount only
    // at :124, after that check), and the axes are off after a boot (Mount.cpp:109-111, MOUNT_ENABLE_IN_STANDBY OFF,
    // the default). Tracking on enables them (Mount.cpp `tracking()` ~399-406), and the park stops tracking itself
    // (Park.cpp:123), so :Te# and a second :hP# take it, in the caller's sequence. A second refusal puts tracking back
    // off (:Td#) and names the second code. OnStep 4.x never gets here (the caller checks `onstepx_`).
    ParkHomeTry park_after_standby_locked(const char* who, const Wire& protocol) {
        int code = -1;
        try {
            protocol.start_tracking(true);
            if (protocol.park()) {
                return ParkHomeTry::Taken;
            }
            code = last_command_error_locked(who).value_or(-1);
        } catch (const util::CommandUnanswered&) {
            relink_stop_.stop_sent();  // #4029: the mount may have taken it
            throw;
        }
        if (code == kCeNone || code == kCeTrue) {
            return ParkHomeTry::Taken;  // as for the first :hP#: the reply was lost or garbled
        }
        protocol.stop_tracking();  // the :Te# above enabled the mount; leave it as it was
        throw mount_refused(who, code);
    }

    // :GE# with no code is firmware without it, or a mount that stopped
    // answering (#1414): a :GU# read tells them apart. A silent mount fails the
    // park or home (the read feeds no fault latch, #2495)
    // instead of reading as accepted. Unlike refresh_status_locked(), the
    // :GU# read here leaves status_read_since_move_ alone on purpose: the #1378
    // 'g' check then waits for the next status read, the safe side, so do not
    // "fix" it without a test for that check.
    std::optional<int> last_command_error_locked(const char* who) {
        const Wire protocol = wire();
        if (const auto code = protocol.get_last_command_error()) {
            return code;
        }
        try {
            const MountStatus status = protocol.get_status();
            note_status_read_locked(status, false);
        } catch (const std::exception& ex) {
            if (!is_link_lost(ex)) {
                throw_if_faulted_locked();  // a control-path read feeds no latch (#2495), but reports one
            }
            if (const auto* alpaca = dynamic_cast<const AlpacaException*>(&ex);
                alpaca != nullptr && alpaca->error_code() == AlpacaError::NotConnected) {
                throw;  // the link is gone: NotConnected, as for any other call
            }
            throw util::CommandUnanswered(
                AlpacaException(std::string(who) + ": the mount did not answer after the command (" + ex.what() + ")",
                                AlpacaError::DriverException));
        }
        return std::nullopt;
    }

    // A numeric command the mount answered '0' (or garbled): the reason is the :GE#
    // code. As for :hP# (#1430), a :GE# that then says 0 or 25 means it was taken.
    // Returns the refusal code (-1 when :GE# gave none), or nullopt when accepted.
    std::optional<int> refusal_code_locked(const char* who) {
        const int code = last_command_error_locked(who).value_or(-1);
        if (code == kCeNone || code == kCeTrue) {
            return std::nullopt;
        }
        return code;
    }

    static AlpacaException mount_refused(const char* who, int code) {
        return AlpacaException(std::string(who) + " refused by the mount (" +
                                   (code < 0 ? std::string("no reason given") : describe_onstepx_error(code)) + ")",
                               AlpacaError::InvalidOperation);
    }

    // Whether this mount's FindHome centres a tangent arm or a sector gear (:GXEF#, :GXEG#), read at connect (#3630)
    // and kept for the session; FindHome reads it only as the fallback when the connect read left it unknown. Both
    // answer a bare '0'/'1' with no '#', so each read waits out its timeout: over Wi-Fi through the Smart Web Server
    // the two took 0.43 s and 0.32 s, which put the first FindHome at 1.19 s against ConformU's 1 s target. Neither
    // firmware promises 'H' after such a home. OnStep 4.x MoveTo.ino sets atHome only without a tangent arm. OnStepX
    // 10.30h shows 'h' with 'N' while it centres (Home.cpp request() sets state = HS_HOMING for the autoGoto of the
    // sector gear or tangent arm, ~l.137-175, and poll() ~l.334 waits for it "without a goto state"), and 'H'
    // afterwards only if mount.isHome() holds (Mount.h:85, Status.command.cpp:48): trusted coordinates within tolerance
    // of the home position, while the centring targets axisN.getIndexPosition() (Home.cpp ~l.151, ~l.159), so 'H' is
    // possible, not promised. That home is not watched: a watch could wait for an 'H' that never comes until its bound.
    // A '1' from either is enough; otherwise both must answer '0' (a firmware identified as 4.x is not asked :GXEG#;
    // one whose version did not read is). A read that throws, or a reply that is neither digit (a bare read that times
    // out returns what arrived, possibly nothing), leaves it unknown: that home is watched, as before, and the next
    // FindHome reads the flags again. The caller holds the operation lock (the connect and FindHome both do); the reads
    // drop mutex_. The value is written here and by reset_session_state_locked(), whose callers (a connect, a
    // disconnect, a failed connect) all hold the operation lock too, so nothing writes it while the reads run and it
    // needs no re-check after them.
    void read_home_geometry_locked() {
        if (home_moves_one_axis_) {
            return;
        }
        std::optional<bool> arm;
        std::optional<bool> gear = false;  // OnStep 4.x has no sector gear
        try {
            arm = wire().get_tangent_arm();
            if ((onstepx_ || !firmware_identified_) && arm != true) {
                gear = wire().get_sector_gear();
            }
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            ALPACA_LOG_INFO("OnStep", std::string("Tangent-arm and sector-gear flags not read: ") + ex.what());
            return;
        }
        if (arm == true || gear == true) {
            home_moves_one_axis_ = true;
            ALPACA_LOG_INFO("OnStep",
                            "Tangent arm or sector gear: FindHome centres that axis and the mount does not report "
                            "AtHome after it");
        } else if (arm && gear) {
            home_moves_one_axis_ = false;
        } else {
            ALPACA_LOG_INFO("OnStep", "Tangent-arm and sector-gear flags not read: a reply was neither 1 nor 0");
        }
    }

    // The mount took the park or home: it now moves to it with tracking off.
    void finish_park_or_home_locked(bool home) {
        relink_stop_.stop_sent();       // #4029: a stop from before it is not for this motion
        tracking_before_slew_ = false;  // never restart tracking afterwards (#1218)
        untrack_after_slew_ = false;    // the park or home ends with tracking off itself
        alt_az_correction_.reset();
        if (slew_claim_) {
            slew_claim_->taken = true;  // #2522: held until a status shows the park or home ended
        }
        // #2296: a limit can stop it on the way; before the write-through, from the status read. A home on a mount
        // with a tangent arm or a sector gear ends without 'H' (read_home_geometry_locked()), so it is not watched.
        if (!home || !home_moves_one_axis_.value_or(false)) {
            watch_motion_locked(home ? MotionKind::Home : MotionKind::Park, home ? "FindHome" : "Park");
        }
        // #2241: the mount moves away from the rate-offset model.
        drop_offset_model_locked();
        write_status_locked([home](MountStatus& status) {  // decision 0010 write-through
            status.is_at_home = false;
            status.is_slewing = true;
            if (!home) {
                status.is_parked = false;
            }
        });
        if (!home) {
            clear_manual_motion_locked();
        }
    }

    // The park_home_ body: settle (when the call sent stops), then send and
    // retry. Waits on the task clock with both driver locks released (decision
    // 0005); its exchanges hold the operation lock only (decision 0016).
    void run_park_or_home(util::OperationContext& ctx) {
        StateLock lock(lock_gate_);
        // A body stopped before it runs takes no request: a newer Park or
        // FindHome may have stored its own after cancelling this body and
        // before its start() marked this one superseded, and this body must
        // not end that request (#1430). Leaving it is safe because every way
        // this slot is cancelled also clears or replaces the request
        // (end_park_or_home_locked(), a newer start): keep it so, or a
        // request no body runs leaves Slewing true.
        if (!park_home_request_ || ctx.stop_reason() != util::StopReason::None) {
            return;  // superseded or cancelled, or carried out by an earlier body
        }
        const ParkHomeRequest request = *park_home_request_;
        run_park_or_home_locked(lock, ctx, request.who, request.home, request.stopped, request.code, request.claim);
        // Done, unless a newer start() superseded this body: the body it
        // started runs the request. A newer claim already replaced it.
        if (ctx.stop_reason() != util::StopReason::Superseded && park_home_request_ &&
            same_claim(park_home_request_->claim, request.claim)) {
            park_home_request_.reset();
            release_untaken_slew_claim_locked(request.claim);  // #2522: a refusal kept, or a no-op
        }
    }

    // The steps of the body; returns with `lock` held.
    void run_park_or_home_locked(StateLock& lock, util::OperationContext& ctx, const char* who, bool home, bool settle,
                                 int code, const util::MotionClaim& claim) {
        const auto still_ours = [&] {
            return ctx.stop_reason() == util::StopReason::None && connected_ &&
                   motion_owner_.stop_reason(claim) == util::StopReason::None;
        };
        const auto wait = [&](std::chrono::milliseconds d) {
            lock.unlock();
            const bool woke = ctx.wait_for(d);
            lock.lock();
            return woke && still_ours();
        };
        // The caller found the request under the state lock it still holds, and every cancel, supersede and
        // disconnect clears or replaces the request under that lock: the body starts as its owner.
        try {
            if (settle) {
                const auto settle_deadline = clock_.now() + kStopSettleTimeout;
                for (;;) {
                    refresh_status_locked();
                    if (!moving_locked() || clock_.now() >= settle_deadline) {
                        break;  // still moving at the deadline: the refusal reports it
                    }
                    if (!wait(kStopSettlePoll)) {
                        return;
                    }
                }
            }
            const auto deadline = clock_.now() + kInMotionRetryWindow;
            bool try_now = settle;
            for (;;) {
                if (!try_now) {
                    if (clock_.now() >= deadline) {
                        throw mount_refused(who, code);
                    }
                    if (!wait(kInMotionRetryPoll)) {
                        return;
                    }
                }
                try_now = false;
                const ParkHomeTry tried = try_park_or_home_locked(who, home, code);
                if (tried == ParkHomeTry::Taken) {
                    finish_park_or_home_locked(home);
                    return;
                }
                if (tried == ParkHomeTry::AlreadyParked) {
                    return;
                }
            }
        } catch (const AlpacaException& ex) {
            if (still_ours()) {
                motion_error_ = KeptMotionError{home ? MotionKind::Home : MotionKind::Park, ex.what(), ex.error_code()};
            }
        }
    }

    // #2522 (util::MotionOwner, decision 0006 rule 3): a motion command claims the axes it moves and a stop cancels
    // them, under mutex_ before either sets its flags. Either is a new motion command: a Park or FindHome still
    // finishing ends without sending anything, and its kept failure is dropped, as is the watch on a motion the
    // driver started (#1430, #2296). Each call ends the Park or FindHome: a slew, Park or FindHome owns both axes, so
    // any claim or stop reaches it. cancel() never blocks, so mutex_ may be held (rule 10).
    util::MotionClaim claim_motion_locked(util::MotionOwner::JogStart* jog = nullptr, int axis = 0) {
        // A refused slew leaves any jog running. Clear it with the manual flags once the mount takes over.
        const util::MotionClaim claim = jog ? jog->claim(motion_owner_, axis) : motion_owner_.claim_slew_keep_jogs();
        end_park_or_home_locked();
        return claim;
    }

    void cancel_motion_locked(std::uint8_t axes) {
        // A failed stop and an Unpark leave the jog running. Clear it only once the stop goes out.
        motion_owner_.cancel_keep_jogs(axes);
        end_park_or_home_locked();
    }

    void end_park_or_home_locked() {
        motion_error_.reset();
        watched_motion_.reset();
        if (park_home_request_) {
            release_untaken_slew_claim_locked(park_home_request_->claim);  // it was never sent
            park_home_request_.reset();
        }
        park_home_.cancel();
    }

    static bool same_claim(const util::MotionClaim& a, const util::MotionClaim& b) {
        return a.generation == b.generation;
    }

    // #2522: the slew, Park or FindHome claim ends, so a PulseGuide is accepted again.
    void finish_slew_claim_locked() const {
        if (slew_claim_) {
            motion_owner_.finished(slew_claim_->claim);
            slew_claim_.reset();
        }
    }

    // #2522: a slew, Park or FindHome the mount never took (refused, a no-op, given up before it was sent) moved
    // nothing, so its claim ends at once.
    void release_untaken_slew_claim_locked(const util::MotionClaim& claim) const {
        if (slew_claim_ && !slew_claim_->taken && same_claim(slew_claim_->claim, claim)) {
            finish_slew_claim_locked();
        }
    }

    // A switch home that ended without completing on OnStepX before 10.30f (home_rezeroed_on_stop_) left the axes
    // re-zeroed at home where they stopped: AtHome reads false and FindHome sends the command again until a watched
    // home completes, a disconnect or a reconnect (which forget it, as does a hand-controller abort this driver did not
    // see, a limit in the middle of nothing it watched). Logged once, when it turns on.
    void distrust_home_position_locked(const char* why) const {
        if (!home_rezeroed_on_stop_ || home_position_untrusted_) {
            return;
        }
        home_position_untrusted_ = true;
        ALPACA_LOG_INFO("OnStep",
                        std::string(why) +
                            "; this OnStepX (before 10.30f) re-zeroes the axes at home where they stopped, so "
                            "AtHome reads false until a FindHome completes");
    }

    // #2522: the controller runs every GOTO, park and home, so no driver body ends one. Its claim ends at the first
    // status after the mount took it that shows it no longer running, read as note_motion_end_locked() reads it: a
    // GOTO with no GOTO, a park with no GOTO and no 'I', a home with no GOTO, no 'h' and no 'g' (a 4.x switch home
    // shows only 'g'). A stop that went out ends it too (AbortSlew), as does a disconnect or relink.
    void end_slew_claim_if_ended_locked(const MountStatus& status) const {
        if (!slew_claim_ || !slew_claim_->taken) {
            return;
        }
        const MotionKind kind = slew_claim_->kind;
        const bool running = status.is_slewing || (kind == MotionKind::Park && status.is_parking) ||
                             (kind == MotionKind::Home &&
                              (status.is_homing || (status.is_guide_active && !status.is_pulse_guide_active)));
        if (!running) {
            finish_slew_claim_locked();
        }
    }

    // Raises a failure kept for a motion (a refusal the park_home_ body met, or an end note_motion_end_locked()
    // found): any for Slewing, only a park's for AtPark and a home's for AtHome. A park or home past its bound fails
    // here first, so a getter sees the bound without waiting for a poll tick (no I/O: the task clock and mutex_ only).
    // Slewing also names a failure kept beside it: a GOTO stopped at a limit whose tracking stop failed (#3806).
    void raise_motion_error_locked(std::optional<MotionKind> motion) const {
        expire_watched_motion_locked();
        if (motion_error_ && (!motion || *motion == motion_error_->motion)) {
            const bool both = !motion && !bound_error_.empty();
            throw AlpacaException(both ? motion_error_->message + "; " + bound_error_ : motion_error_->message,
                                  motion_error_->code);
        }
    }

    // A GOTO, park or home the mount has taken: watched until a status shows it ended (#2296). Only a motion the
    // driver started is watched; a park or slew from a handset or another program is not.
    void watch_motion_locked(MotionKind motion, const char* who) const {
        const auto now = clock_.now();
        const bool fixed_hour_angle = !frame_status_locked().is_tracking;
        watched_motion_ =
            WatchedMotion{motion, who, now, std::nullopt, -1, false, false, now, fixed_hour_angle, park_home_bound_};
    }

    // Decision 0007 rule 9: a client can repeat a GOTO, park or home into a limit that stands, so a stop with a code is
    // logged at WARN once per `key` while that code stands, and every repeat of a key already logged at INFO, until a
    // status shows another code (reset in note_motion_end_locked()). `key` is what the read decided (the failure's
    // reason, or a landing), not the member that started the motion, so a client alternating SlewToCoordinatesAsync
    // and SlewToTargetAsync into the limit gets one WARN. A landing and a stop with the same code are different keys,
    // so a stop after a landing on a 4.x latched code still warns once; every key seen is kept, so a client
    // alternating a landing GOTO with a stopped one, or a park with a GOTO, gets one WARN for each and no more.
    void log_motion_stop_locked(const std::string& message, const std::string& key, int stop_code) const {
        if (stop_code == 0) {
            ALPACA_LOG_WARN("OnStep", message);
            return;
        }
        if (stop_code != warned_stop_code_) {
            warned_stop_code_ = stop_code;
            warned_stop_keys_.clear();
        }
        if (std::find(warned_stop_keys_.begin(), warned_stop_keys_.end(), key) != warned_stop_keys_.end()) {
            ALPACA_LOG_INFO("OnStep", message + " (repeated; logged at WARN when first seen)");
            return;
        }
        warned_stop_keys_.push_back(key);
        ALPACA_LOG_WARN("OnStep", message);
    }

    // Ends the watch with a kept failure: "<who> failed: <why>". `stop_code` is the :GU# general error that stopped
    // it, 0 for none.
    // Callers hold a watch (each checks watched_motion_ first).
    void fail_watched_motion_locked(const std::string& why, int stop_code = 0) const {
        const std::string message = std::string(watched_motion_->who) + " failed: " + why;
        if (judging_abort_) {
            // Inside AbortSlew the client stopped the slew itself, and a 4.x latched code cannot tell its stop from a
            // limit's: say only what the read decided. The failure is dropped with the watch.
            ALPACA_LOG_INFO("OnStep", "AbortSlew read the slew's end (" + why + "); no tracking restore");
        } else {
            // WARN once per reason and stop code (log_motion_stop_locked()); the client gets the failure from the
            // property.
            log_motion_stop_locked(message, why, stop_code);
        }
        motion_error_ = KeptMotionError{watched_motion_->motion, message, AlpacaError::DriverException};
        watched_motion_.reset();
        alt_az_correction_.reset();  // a stopped GOTO is not corrected toward the same target
    }

    // #2296 (items 5 and 6): a park or home the driver started that has not ended within its bound (WatchedMotion
    // bound, fixed when the command was taken) fails. It only reports: the driver sends no stop, as for its other
    // timed-out waits (the synchronous slew's, the park_home_ settle), so a mount that is still moving is left to the
    // client (AbortSlew) rather than stopped mid-park.
    // The bound relies on the status poll running for as long as the driver is connected, so a park's end frame is
    // read before the bound passes: a change that pauses the poll (while parked, say) must also pause the watch, or a
    // finished park expires as failed.
    void expire_watched_motion_locked() const {
        if (!watched_motion_ || watched_motion_->motion == MotionKind::Slew ||
            clock_.now() - watched_motion_->started_at < watched_motion_->bound) {
            return;
        }
        const bool park = watched_motion_->motion == MotionKind::Park;
        fail_watched_motion_locked(std::string("the mount did not finish the ") + (park ? "park" : "home") +
                                   " within " + std::to_string((watched_motion_->bound.count() + 59) / 60) +
                                   " minutes");
    }

    // " (:GU# general error <n>, <reason>)" for a stop code, else "".
    static std::string stop_code_suffix(int code, const char* reason) {
        return reason == nullptr ? std::string() : " (:GU# general error " + std::to_string(code) + ", " + reason + ")";
    }

    // #2296: the watched motion ends at the first status read after it that shows it ended, and that status decides,
    // the same way on OnStepX and OnStep 4.x:
    // - A slew ends with no GOTO. With no stop code (limit_stop_reason()) it landed, as before. Without a code the end
    //   position is not judged: it would be the only evidence, and a healthy GOTO can end away from the target the
    //   driver sent. A Tracking write during the GOTO (OnStepX takes :Te#/:Td# mid-GOTO) changes whether the firmware
    //   holds the target's RA or its hour angle while the watch keeps the one it had at the command; a tracking
    //   OnStepX GOTO follows the RA and Dec rate offsets on its final approach (Goto.cpp poll()), and the mount moves
    //   on at them until the end frame is read; a relink judges a GOTO the user may have moved on from with the
    //   handset during the outage; and a GOTO another program starts as ours ends extends the watch to its end. So a
    //   handset abort with no code reads as landed. With a code, where the mount is decides, since a stop code alone
    //   is not evidence: OnStepX writes the limits as they stand (a GOTO that lands close to a limit and then tracks
    //   across it shows the code in its first end frame), and OnStep 4.x latches the code until :Te#, an unpark, a
    //   home reset or a reboot (a code from an older stop). Within util::kLandingFarMissArcsec of the target (a
    //   flip: on the requested pier side) it landed; kStopLandedToleranceDegrees instead for a GOTO the far-miss judge
    //   (#2406) does not judge (a flip, a Tracking write that changed tracking, no status showed it running;
    //   watched_goto_landed_locked()), and the log names the code
    //   (log_motion_stop_locked()); away from it the mount stopped short, and the slew fails. Either way the #1230
    //   tracking restore is not sent: the code says a limit stopped tracking or is standing, and OnStepX does not
    //   limit-check :Te#.
    // - A park ends with no GOTO and no 'I' (both firmwares go from parking to parked or failed in one step: OnStepX
    //   Goto.cpp poll() then Park::requestDone(), OnStep 4.x MoveTo.ino). Parked succeeded. Otherwise it failed: 'F',
    //   a stop code, or, once the park was seen running, an end without either (a handset abort, a park that gave up).
    //   An end with no sign that the park ran is left to the bound: both firmwares show 'I' from the :hP# answer.
    // - A home ends with no GOTO, no 'h' and no 'g'. At home ('H') succeeded. A home that ran as a GOTO and ended
    //   elsewhere failed. A home with switches ('h' or 'g' without a GOTO) is left to the bound: after the switches
    //   OnStepX moves the axes on to the sense offset (up to 180 degrees, Home.cpp guideDone(), Home.command.cpp :hC1),
    //   with nothing in :GU# before upstream 76a6e0a8 (first released in 10.30f; 'h' from then on,
    //   get_slewing_locked()), and OnStep 4.x has an idle moment between its fast and slow search (Home.ino FH_IDLE),
    //   which no frame shows on ESP32 and only a board with the timer interrupt (AVR, Teensy, STM32) can show, for
    //   one frame (see get_slewing_locked()).
    //   So is a home not yet seen running. The exception is an OnStepX switch home that ends with a limit switch
    //   code (general error 3, kGeneralErrorLimitSense) or a motor fault (1, kGeneralErrorMotorFault): OnStepX writes
    //   the limit codes as they stand (Limits.cpp poll(): `error.limitSense.axisN.min/max =
    //   axisN.motionErrorSensed()` every pass, errorCode()), so code 3 in the end frame is a switch holding now, not
    //   an older stop, and code 1 is the live Mount::motorFault() (Mount.brake.cpp), which errorCode() ranks above 3
    //   and which fails a home (Home.cpp guideDone()). Either way the home failed at once (the same text as a GOTO
    //   home's, the code suffix names which). Any other code stays as before: OnStepX suspends its software limits only
    //   while a home guides (Limits.cpp ~l.355, GU_HOME_GUIDE), and then works out the horizon, overhead and meridian
    //   codes from the live position, so a good home can end with 'H' and, say, code 2. OnStep 4.x latches its codes
    //   (until :Te#, an unpark, a home reset or a reboot), so there a code says nothing about this home: left to the
    //   bound. 'H' with code 3 or 1 standing after a switch home fails too, though it shows at home. A failed switch
    //   home re-zeroes the axes at home where a limit switch stopped them on OnStepX before upstream 76a6e0a8 (first
    //   released in 10.30f, "Correct homing lifecycle and coordinate trust": Home.cpp guideDone(false) calls
    //   reset(isRequestWithReset), so a limit-stopped home shows 'H'; released 10.30e and earlier, the 10.23a HM-17).
    //   From 76a6e0a8 a failed switch home leaves the axes where they stopped and keeps only `failed` (10.30h
    //   guideDone() does not reset(); `H` needs isHome(), the trusted coordinates at home), so 'H' is not shown there.
    //   Either way code 3, still standing, is open now (not latched), so a switch home that ends with 'H' and code 3
    //   did not reach home on its own; a motor fault standing (1) is a failed home whatever the position shows. A GOTO
    //   home ending 'H' with a code stays reached, and so does OnStep 4.x (latched codes). A failure with no limit code
    //   (the search limit, a handset abort) shows nothing and stays with the bound.
    // Every status read reaches here: the poll's before its restore decision, and the control paths' through
    // note_status_read_locked(). `position` is where the mount was read with the status (the poll's frame); without
    // it a slew that needs it reads :GRa#/:GDe# now (every caller holds the operation lock), and if that fails the
    // watch stays for the next status.
    void note_motion_end_locked(const MountStatus& status, std::optional<Position> position = std::nullopt) const {
        end_slew_claim_if_ended_locked(status);  // #2522
        // The first stop code any status shows while a coordinate GOTO runs: a limit that opens and closes again
        // before the mount has stopped is gone from the end frame (OnStepX rebuilds the code on every poll). OnStep 4.x
        // latches its codes, so its end frame keeps them. Only from a frame that shows this GOTO running, or after one
        // did: a frame read between the :MS# and the mount starting can still carry a code left from before the GOTO.
        // goto_seen_slewing_ alone is not set yet for the first running frame (the poll sets it after this call, once
        // the frame is_slewing), so that frame is told by its own is_slewing.
        if (onstepx_ && goto_target_ && (goto_seen_slewing_ || status.is_slewing) && goto_first_stop_code_ == 0 &&
            limit_stop_reason(status.general_error) != nullptr) {
            goto_first_stop_code_ = status.general_error;
        }
        if (warned_stop_code_ != 0 && status.general_error != warned_stop_code_) {
            // Another code (or none): the next stop with a code is logged at WARN again (log_motion_stop_locked()).
            warned_stop_code_ = 0;
            warned_stop_keys_.clear();
        }
        // findhomeissensorsearch: an 'h' with no GOTO is a home search on the switches, from a FindHome of this
        // driver or of a hand controller. 'g' with no GOTO is also a plain MoveAxis or pulse guide, so on a frame
        // with no watched home only 'h' counts; the watched home below also takes 'g' (it shows 'g' for a home).
        // Not on a tangent-arm or sector-gear mount: OnStepX 10.30h centres that axis with state = HS_HOMING and no
        // goTo state (Home.cpp ~l.137-175, poll() ~l.334), so it shows 'h' with 'N' and searches no switch. A mount
        // whose flags were not read (nullopt) is not counted either: the action claims a sensor search only on
        // evidence, and the next FindHome reads the flags again.
        const bool switches_home = home_moves_one_axis_ == false;
        switch_home_seen_ = switch_home_seen_ || (switches_home && !status.is_slewing && status.is_homing);
        expire_watched_motion_locked();
        if (!watched_motion_) {
            return;
        }
        WatchedMotion& watched = *watched_motion_;
        const bool park = watched.motion == MotionKind::Park;
        const bool home = watched.motion == MotionKind::Home;
        if (status.is_waiting_at_home) {
            watched.started_at = clock_.now();  // waiting for the user: the bound does not run
        }
        // A pulse guide shows 'g' with 'G' (get_slewing_locked()): it is no home.
        const bool switch_home = home && !status.is_slewing &&
                                 (status.is_homing || (status.is_guide_active && !status.is_pulse_guide_active));
        if (status.is_slewing || (park && status.is_parking) || switch_home) {
            watched.saw_motion = true;
            watched.saw_switch_home = watched.saw_switch_home || switch_home;
            switch_home_seen_ = switch_home_seen_ || (switches_home && switch_home);
            return;  // still running
        }
        const char* reason = limit_stop_reason(status.general_error);
        const std::string code = stop_code_suffix(status.general_error, reason);
        const int stop_code = reason != nullptr ? status.general_error : 0;
        if (park) {
            if (status.is_parked) {
                watched_motion_.reset();
            } else if (status.is_park_failed) {
                fail_watched_motion_locked("the mount reports that the park failed (:GU# 'F')" + code, stop_code);
            } else if (reason != nullptr || watched.saw_motion) {
                fail_watched_motion_locked("the mount ended the park without parking" + code, stop_code);
            }
            return;
        }
        if (home) {
            // Only a limit switch (code 3) or a motor fault (code 1, ranked above it) fails an OnStepX switch home; any
            // other code is left as it was. Both also distrust the position: before 10.30f a failed search re-zeroes
            // the axes where it stopped (Home::guideDone() -> reset(), 10.30e Home.cpp), a motor fault's failure
            // included.
            const bool switch_limit =
                onstepx_ && watched.saw_switch_home &&
                (status.general_error == kGeneralErrorLimitSense || status.general_error == kGeneralErrorMotorFault);
            if (switch_limit) {
                distrust_home_position_locked("a limit switch or a motor fault stopped the switch home");
            }
            if (status.is_at_home && !switch_limit) {
                // A home that ran and completed trusts the position again. While the position is untrusted, an 'H'
                // before any status showed the home running is the one the abort left (the first frame after the
                // re-sent :hC# can still be it), not this home's: the watch stays, to its bound like a home not yet
                // seen running, so the home that follows is seen to end.
                if (home_position_untrusted_ && !watched.saw_motion) {
                    return;
                }
                home_position_untrusted_ = false;
                watched_motion_.reset();
            } else if (status.is_at_home) {
                fail_watched_motion_locked("the mount ended the home on a limit stop" + code, stop_code);
            } else if (!watched.saw_switch_home ? (reason != nullptr || watched.saw_motion) : switch_limit) {
                fail_watched_motion_locked("the mount ended the home without reaching home" + code, stop_code);
            }
            return;
        }
        if (reason == nullptr) {
            watched_motion_.reset();  // landed
            return;
        }
        if (onstepx_) {
            // OnStepX stops tracking at the horizon and overhead limits only on the crossing (Limits::poll(),
            // `!lastError.altitude.min && error.altitude.min`), so a restore would track on past them: none, landed
            // or not.
            tracking_before_slew_ = false;
        }
        const std::optional<bool> landed = watched_goto_landed_locked(status, position);
        if (landed && *landed) {
            // OnStep 4.x re-checks its limits on every pass and stops tracking again past one (OnStep.ino safety
            // checks), so its restore stays as before.
            log_motion_stop_locked(std::string(watched_motion_->who) + ": the GOTO reached its target" + code +
                                       (onstepx_ ? ", so tracking is not restarted" : ""),
                                   "the GOTO reached its target", stop_code);
            watched_motion_.reset();
            return;
        }
        // Stopped short, or a stop code whose position could not be read: a stop code is never read as a landing
        // without the position that shows it landed. No restore.
        tracking_before_slew_ = false;
        fail_watched_motion_locked(std::string("OnStep stopped the GOTO ") + reason + " (:GU# general error " +
                                       std::to_string(status.general_error) + ")" +
                                       (landed ? "" : "; its position could not be read"),
                                   stop_code);
    }

    // Whether a watched GOTO that ended with a stop code is at its target: within the tolerance below of it,
    // and a flip also on the requested pier side when the frame reports one (OnStepX derives the side from axis2
    // alone, so a flip stopped part-way can already show it). A GOTO started with tracking off whose end status still
    // shows no tracking held its target's hour angle, so its target RA is advanced by the sidereal time since the
    // command (the Alt/Az slews: the mount sits at the requested Alt/Az while the RA it reports moves on); one whose
    // end status shows tracking held its RA (#3756: OnStepX turns tracking on for the first GOTO after a boot or a
    // home reset, Goto.cpp firstGoto). nullopt when the position cannot be read now.
    // Decision 0016 rule 6: the read drops mutex_, and the watch needs no re-check after it: every caller holds the
    // operation lock across the read, as does every write that starts, replaces or ends a slew's watch
    // (watch_motion_locked(), the target writes after a GOTO dispatch and a flip, the relink, AbortSlew, a disconnect,
    // end_park_or_home_locked()), and the only write a getter makes, expire_watched_motion_locked(), ends a park or
    // home watch, never a slew's. So after the read the watch is the one before it (#2885). The caller,
    // note_motion_end_locked(), holds a slew's watch, and both callers of dispatch_goto_locked() write its target under
    // the lock that started it.
    std::optional<bool> watched_goto_landed_locked(const MountStatus& status, std::optional<Position> position) const {
        const int target_side = watched_motion_->target_side;
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): written with the watch (see above); value() throws if not
        const std::pair<double, double> target = watched_motion_->target.value();
        const bool fixed_hour_angle = watched_motion_->fixed_hour_angle;
        const auto commanded_at = watched_motion_->commanded_at;
        if (target_side >= 0 && status.side_of_pier >= 0 && status.side_of_pier != target_side) {
            return false;  // a flip that ended on the side it started from
        }
        if (!position) {
            try {
                position = wire().get_position();
            } catch (const std::exception& ex) {
                if (is_link_lost(ex)) {
                    throw;
                }
                ALPACA_LOG_WARN("OnStep", std::string("Position read after a GOTO end failed: ") + ex.what());
                return std::nullopt;
            }
        }
        auto [ra, dec] = target;
        if (fixed_hour_angle && !status.is_tracking) {
            ra += fixed_hour_angle_ra_drift_hours(commanded_at, clock_.now());
        }
        // The far-miss judge (#2406) fails a GOTO more than util::kLandingFarMissArcsec off on this same frame, so a
        // stop in that band is not a landing; the 1 degree only decides a GOTO that judge does not judge
        // (a flip, a GOTO whose tracking a Tracking write changed, a GOTO no status showed running).
        const bool far_miss_judged = goto_target_.has_value() && goto_seen_slewing_;
        const double tolerance_arcsec =
            far_miss_judged ? util::kLandingFarMissArcsec : kStopLandedToleranceDegrees * 3600.0;
        return util::landing_miss_arcsec({position->ra_hours, position->dec_degrees}, {ra, dec}) <= tolerance_arcsec;
    }

    // AlignmentMode from the mount type last seen (mount_type_seen_), a mount setting kept in driver state by the
    // poll and the control-path reads (decision 0010 OnStep row, #2214). set_connected(false) clears it, so the
    // published_connected_ gate is defence in depth. Caller holds mutex_.
    AlignmentMode alignment_mode_locked() const {
        if (!published_connected_.load()) {
            return AlignmentMode::GermanPolar;
        }
        check_connected();
        // A latched fault throws it, and no :GU# answer since the connect throws DriverException (decisions 0009
        // rules 1 and 3, 0010 rule 8), never a guessed GermanPolar; a status with no type letter throws too.
        throw_if_faulted_locked();
        if (!mount_type_seen_) {
            throw AlpacaException("OnStep mount status is not available: the mount has not answered :GU#",
                                  AlpacaError::DriverException);
        }
        switch (*mount_type_seen_) {
            case MountType::Fork:
                return AlignmentMode::Polar;
            case MountType::AltAz:
            case MountType::AltAlt:
                return AlignmentMode::AltAz;
            case MountType::GermanEquatorial:
                return AlignmentMode::GermanPolar;
            case MountType::Unknown:
                break;
        }
        // OnStepX always writes one of E/K/A/L and OnStep 4.x one of E/K/A, so a status with no letter is not a
        // supported firmware's answer: the mount's answer lacks the field (decision 0010 rule 8).
        throw AlpacaException("OnStep mount type is not available: the :GU# status carries no mount-type letter",
                              AlpacaError::DriverException);
    }

    // CanSetPierSide: OnStepX, a German mount, the meridian flips on and a read preferred side (#2179). Caller holds
    // mutex_.
    bool can_set_pier_side_locked() const {
        if (!published_connected_.load() || !onstepx_ || !pier_settings_ || !pier_settings_->flips_enabled) {
            return false;
        }
        const auto reading = polled_.read();
        return reading && reading->value.status_known && reading->value.status.is_gem;
    }

    // The side OnStepX would pick for a GOTO to (hour_angle, dec) from the polled frame and the settings read from the
    // mount, or nullopt when any of them is unknown or no side reaches the target. Caller holds mutex_; no I/O.
    std::optional<int> modelled_destination_side_locked(double lst_hours, double target_hour_angle,
                                                        double target_dec) const {
        if (!pier_settings_) {
            return std::nullopt;
        }
        const auto reading = polled_.read();
        if (!reading || !reading->value.status_known || !reading->value.equatorial_known ||
            !reading->value.status.is_gem) {
            return std::nullopt;
        }
        const PolledFrame& frame = reading->value;
        const util::GemPierModel model{pier_settings_->model_preference(), pier_settings_->flips_enabled,
                                       pier_settings_->model_limits(), site_latitude_cached_ < 0.0};
        const util::GemPointing current{frame.status.side_of_pier, frame.status.is_at_home,
                                        util::shortest_ra_delta_hours(lst_hours, frame.ra_hours), frame.dec_degrees};
        const int side = util::gem_destination_pier_side(model, current, target_hour_angle, target_dec);
        if (side != 0 && side != 1) {
            return std::nullopt;
        }
        return side;
    }

    // The six pier-side reads (#2179), :GX96# first: a reply that is not a preferred-side letter ends the read, so
    // a firmware or fake that does not know the commands costs one exchange. Returns the settings, or nullopt with
    // `why` set. A read that gets no reply throws. Caller holds the operation lock.
    std::optional<PierSettings> read_pier_settings_locked(std::string& why) const {
        const Wire protocol = wire();
        PierSettings settings;
        const auto letter = protocol.get_preferred_pier_side();
        if (!letter) {
            why = ":GX96# did not answer E, W, B or A";
            return std::nullopt;
        }
        settings.preference = *letter;
        const auto flips = protocol.get_pier_flips_enabled();
        const auto east = protocol.get_meridian_limit_minutes(true);
        const auto west = protocol.get_meridian_limit_minutes(false);
        const auto axis_min = protocol.get_axis1_limit_degrees(false);
        const auto axis_max = protocol.get_axis1_limit_degrees(true);
        if (!flips) {
            why = ":GX94# did not answer \"<n>\" or \"<n> N\"";
            return std::nullopt;
        }
        if (!east || !west) {
            why = ":GXE9#/:GXEA# did not answer a whole number of minutes";
            return std::nullopt;
        }
        if (!axis_min || !axis_max) {
            why = ":GXEe#/:GXEw# did not answer a whole number of degrees";
            return std::nullopt;
        }
        settings.flips_enabled = *flips;
        settings.east_limit_minutes = *east;
        settings.west_limit_minutes = *west;
        settings.axis1_min_degrees = *axis_min;
        settings.axis1_max_degrees = *axis_max;
        return settings;
    }

    // Reads the settings into pier_settings_. At connect a failed or unparseable read leaves them unknown; later
    // (the poll) it keeps the previous ones, and a changed value is logged. A throw is the caller's to judge (a
    // lost link matters; anything else is "unknown"). Caller holds the operation lock.
    void refresh_pier_settings_locked(bool at_connect) {
        std::string why;
        const auto read = read_pier_settings_locked(why);
        if (!read) {
            if (at_connect) {
                ALPACA_LOG_INFO("OnStep", "Pier-side settings unknown: " + why);
            }
            return;
        }
        if (!pier_settings_ || !(*pier_settings_ == *read)) {
            ALPACA_LOG_INFO("OnStep", "Pier-side settings: " + read->describe());
        }
        pier_settings_ = read;
    }

    // The per-session state a disconnect or a lost link leaves behind.
    void reset_session_state_locked() {
        ++session_;
        cancel_motion_locked(util::MotionOwner::kBothAxes);
        alt_az_correction_.reset();
        finish_slew_claim_locked();
        park_home_bound_ = kParkHomeBoundFloor;
        goto_bound_ = kGotoBoundFloor;
        stop_budget_ms_ = std::chrono::milliseconds(util::kStopVerifyBudget).count();
        home_moves_one_axis_.reset();
        switch_home_seen_ = false;
        warned_stop_code_ = 0;
        warned_stop_keys_.clear();
        polled_.reset();  // decision 0010: also drops a poll tick in flight, the fault and the loss latch
        refraction_from_firmware_.reset();
        pier_settings_.reset();
        onstepx_ = false;
        rate_offsets_settable_ = false;
        home_rezeroed_on_stop_ = false;
        home_position_untrusted_ = false;
        firmware_identified_ = false;
        reset_rate_state_locked();
        {
            std::lock_guard<std::mutex> fwlock(firmware_mutex_);
            firmware_cache_.clear();
        }
        target_ra_set_ = false;
        target_dec_set_ = false;
        clear_manual_motion_locked();
        slew_hold_.clear();
        settle_.clear();
        clear_pulse_guides_locked();
        utc_offset_.clear();  // decision 0014: the written UTCDate lives until the next connect or disconnect
        mount_clock_unreadable_.reset();
    }

    // open-astro#521, #2406: OnStepX keeps running a GOTO while the serial link is out (on the HM-17 a GOTO pulled
    // mid-slew stopped only when this sent the stops, #1241), and a MoveAxis for up to about 10 s before the
    // firmware ends it by itself (#1098). Nobody was in control of that motion, however short the outage, so the
    // connect that follows a loss stops it with the same commands AbortSlew sends, before anything else. So does the
    // connect after a session that left a stop unverified (relink_stop_, #4029). No recorded loss and no such stop
    // (e.g. a fresh start) stops nothing: no stamp is not evidence that anything ran unattended. The outage,
    // from the last time the link was seen alive (an auto-detect re-scan counts), is only logged. Tracking is kept.
    // The first stop error, empty when every stop went out; nullopt when it left the motion running (no loss, a park).
    std::optional<std::string> stop_motion_after_link_loss_locked() {
        // The loss stamps of the link this driver last let go of (release_link()), read and cleared: no I/O.
        const auto lost_at = std::exchange(carried_lost_at_, std::nullopt);
        const auto alive_at = std::exchange(carried_alive_at_, std::nullopt);
        const bool stop_owed = relink_stop_.stop_owed();
        if (!lost_at && !stop_owed) {
            return std::nullopt;
        }
        std::string why = "The last session ended with a stop that was not verified";
        if (lost_at) {
            // The wrapper stamped both times on clock_ (set at connect).
            const auto outage = clock_.now() - (alive_at ? *alive_at : *lost_at);
            char seconds[32];
            std::snprintf(seconds, sizeof(seconds), "%.1f", std::chrono::duration<double>(outage).count());
            why = std::string("The link to the mount was last seen alive ") + seconds + " s ago";
        }
        // A park still running is left to finish (#1289 item 5): :Q# would
        // abort it and leave the mount unparked where it stopped (OnStepX
        // Park::requestAborted()). A status that cannot be read stops anyway.
        // Not the park that the client stopped (#4029): that stop is repeated.
        if (!stop_owed || !owed_stop_is_for_park_) {
            try {
                if (wire().get_status().is_parking) {
                    ALPACA_LOG_INFO("OnStep", why + "; the mount is parking, so the park is left to finish");
                    relink_stop_.stop_sent();
                    return std::nullopt;
                }
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): an unread status stops anyway
                // unknown state: stop, as before
            }
        }
        ALPACA_LOG_WARN("OnStep",
                        why + "; stopping any slew or MoveAxis that runs unattended (open-astro#521, #2406, #4029)");
        // Each stop on its own, as AbortSlew does (#781): a failed :Q# must
        // not skip the per-axis stops that end a MoveAxis.
        return send_stops_locked(true, {0, 1, 2, 3}, [](const char* what, const std::string& error) {
            ALPACA_LOG_ERROR("OnStep", std::string("Stop after a link loss failed (") + what + "): " + error);
        });
    }

    // The command gate's state checks in OnStep's words (#2258): util/telescope_command_gate.h decides the order
    // (connected; parked; the fault, named, #1414; Tracking), and these answer each step with the driver's own texts
    // and reads. One per call, built under the state lock.
    struct GateChecks {
        const OnStepTelescopeDriver& driver;
        const char* who;

        void check_connected() const { driver.check_connected(); }
        // MoveAxis checks parked status after sending a stop. A non-zero move checks before sending.
        void check_not_parked(bool stop) const {
            if (stop) return;
            driver.check_not_parked_locked(who, stop);
        }
        void check_no_fault() const { driver.refuse_while_faulted_locked(who); }
        // ITelescopeV4: an equatorial slew with Tracking false is InvalidOperation (open-astro#1274). Read as the
        // getter does, from the polled frame (a control-path :GU# read only while the frame has no status), so a
        // Tracking=false just written counts as off; before any target or GOTO command is sent.
        void require_tracking() const {
            if (!driver.tracking_as_served_locked()) {
                throw AlpacaException(driver.tracking_required_text_locked(who), AlpacaError::InvalidOperation);
            }
        }
        // The Alt/Az members (the gate runs it after the fault, named before the site read, #1414): the site read is
        // retried first (at most every kSiteInfoRetryDelay); a site still unknown refuses instead of converting at
        // latitude and longitude 0 (#1893).
        void check_site() const {
            driver.ensure_site_info_cached_locked();
            driver.throw_if_site_unknown_locked(who);
        }
        // An Alt/Az slew is refused while Tracking is true, read as the getter reads it, before anything is sent
        // (#1377).
        void check_not_tracking() const {
            if (driver.tracking_as_served_locked()) {
                throw AlpacaException(std::string(who) + " is not allowed while Tracking is true",
                                      AlpacaError::InvalidOperation);
            }
        }
    };

    struct SlewGateChecks : GateChecks {
        void check_tracking() const { require_tracking(); }
    };

    // A PulseGuide's (#3909): the Tracking check asks only the served frame. While a motion of this driver runs, or the
    // Tracking a GOTO dropped is still to be restored, the frame does not say that the client turned Tracking off.
    struct PulseGateChecks : GateChecks {
        void check_tracking() const {
            // Before the Tracking test: with the switch open the cause is the limit, whatever Tracking reads.
            // OnStepX's Axis::poll() sets an axis's base rate to 0 while it senses its switch and is not on an
            // auto-slew (Axis.cpp ~659-661), so the pulse would move nothing. OnStep 4.x is excluded: its code 3 is
            // latched until :Te#.
            if (driver.limit_switch_open_locked()) {
                throw AlpacaException(
                    std::string(who) + " is not allowed while a limit switch is open (:GU# general error 3)",
                    AlpacaError::InvalidOperation);
            }
            const MountStatus status = driver.frame_status_locked();
            if (moving_or_parking(status) || driver.goto_unlanded_locked() || driver.tracking_before_slew_ ||
                driver.manual_axis_slewing_[0] || driver.manual_axis_slewing_[1]) {
                return;
            }
            require_tracking();
        }
    };

    // A GOTO sent while one runs makes OnStepX stop the running one and refuse the
    // new one (Goto.cpp request(): CE_SLEW_IN_SLEW -> abort(), :MS# reply 5), so the
    // driver refuses first and leaves it running (#1379): its own GOTO (also in the
    // grace before :GU# shows it), a park or home already moving, or a handset GOTO.
    // A home with home sensors runs as a guide move, not a GOTO (:GU# shows 'h',
    // not the missing 'N'): it is refused too, or the slew would end the waiting
    // FindHome and the mount would answer "already moving" (reply 8).
    // It reads :GU# itself, never the frame alone: a GOTO the frame has not seen
    // yet would be stopped by the :MS# (#1379).
    void refuse_while_goto_running_locked(const char* who) const {
        bool running = slew_hold_.active(clock_.now());
        if (!running) {
            refresh_status_locked();
            running = frame_status_locked().is_slewing;
        }
        if (running) {
            throw AlpacaException(std::string(who) + " is not allowed while a GOTO is running",
                                  AlpacaError::InvalidOperation);
        }
        if (frame_status_locked().is_homing) {
            throw AlpacaException(std::string(who) + " is not allowed while the mount is homing",
                                  AlpacaError::InvalidOperation);
        }
    }

    // #2504, ITelescopeV4: a guide pulse during a GOTO, a Park or a FindHome changes the motion the mount runs, so a
    // PulseGuide is refused while one runs, before anything is sent. This half reads the frame, the mount's own
    // status: a GOTO (written through at its dispatch), a park or home the mount took (written through as slewing),
    // 'I' parking and 'h' homing, so a handset motion refuses too. The frame is read, not :GU#, so a guide pulse costs
    // no extra exchange. A MoveAxis is not a slew here ('N' covers a GOTO only). The driver's own slew, Park or
    // FindHome is refused by the pulse's claim (util::MotionOwner, #2522), from the command until a status shows it
    // ended.
    void refuse_pulse_during_slew_locked() const {
        const MountStatus status = frame_status_locked();
        if (status.is_slewing || status.is_parking || status.is_homing) {
            throw AlpacaException("PulseGuide is not allowed while a slew, park or home is running",
                                  AlpacaError::InvalidOperation);
        }
    }

    // The :MS# refusal digit (OnStepX Goto.command.cpp) as the error the client sees (#1379).
    // `command`: the GOTO command that was refused (:MS#, or :MNe#/:MNw# for the SideOfPier flip; same digits).
    // `parking`: the frame shows a park running, so a '4' is not InvalidWhileParked (#3018: OnStepX refuses a GOTO
    // during a park and the park runs on).
    // `limit_cause`: appended to the '6' reason. OnStepX answers '6' for any `Limits::isGotoError()` (Goto.cpp:448,
    // Limits.cpp:273: an open limit switch, an NV or init error, no date/time), not only for a target outside the
    // limits.
    static AlpacaException slew_refused(const char* who, const std::string& reply, const char* command = ":MS#",
                                        bool parking = false, const std::string& limit_cause = std::string()) {
        return digit_refused(who, RefusedCommand::Goto, reply.empty() ? '?' : reply[0], reply, command, parking,
                             limit_cause);
    }

    // The :MS# digits, also behind the E of a :CM# refusal (OnStep Command.ino).
    enum class RefusedCommand : std::uint8_t { Goto, Sync };  // :MS# and :CM#

    static AlpacaException digit_refused(const char* who, RefusedCommand refused, char code, const std::string& reply,
                                         const char* goto_command = ":MS#", bool parking = false,
                                         const std::string& limit_cause = std::string()) {
        const bool is_goto = refused == RefusedCommand::Goto;
        const char* what = is_goto ? "GOTO" : "sync";
        const char* command = is_goto ? goto_command : ":CM#";
        std::string why = "an unknown reason";
        switch (code) {
            case '1':
                why = "the target is below the horizon limit";
                break;
            case '2':
                why = "the target is above the overhead limit";
                break;
            case '3':
                why = "the controller is in standby";
                break;
            case '4':
                why = "the mount is parked or parking";
                break;
            case '5':
                why = is_goto ? "a GOTO was already running, and the mount stopped it" : "a GOTO is running";
                break;
            case '6':
                why = "the target is outside the limits" + limit_cause;
                break;
            case '7':
                why = "a hardware fault";
                break;
            case '8':
                why = "the mount is already moving";
                break;
            case '9':
                why = "an unspecified error";
                break;
            default:
                break;
        }
        return AlpacaException(
            std::string(who) + ": the mount refused the " + what + ": " + why + " (" + command + " reply '" + reply +
                "')",
            code == '4' && !parking ? AlpacaError::InvalidWhileParked : AlpacaError::InvalidOperation);
    }

    // Tracking as the getter serves it (the frame, a write-through included). Every caller (SideOfPier and the slew
    // gate's Tracking checks) first runs check_not_parked_locked() for a non-stop, whose ensure_status_read_locked()
    // leaves a frame with a status or throws, and no later write takes the status away (#2885).
    bool tracking_as_served_locked() const { return frame_status_locked().is_tracking; }

    // OnStepX writes :GU# general error 3 only while a limit switch is open (Limits.cpp poll(): the error is rebuilt on
    // every poll, not latched). A pulse guide is refused on it because OnStepX's Axis::poll() sets the base rate of an
    // axis that senses its switch (and is not on an auto-slew) to 0 (Axis.cpp ~659-661): the pulse would move nothing.
    // The code does not say which axis; with the default single LIMIT_SENSE_PIN both axes sense it. Tracking=true is
    // not refused (that axis does not track until the switch closes, but tracking resumes then): OnStepX turns tracking
    // off for a switch only through stopAxis1(GA_FORWARD) or, on a non-equatorial mount, either axis, and the driver
    // cannot read the firmware's LIMIT_SENSE_STRICT. OnStep 4.x latches its codes until :Te#, an unpark, a home reset
    // or a reboot, so a code 3 there can be stale and a refusal on it would block the :Te# that clears it: these limit
    // refusals are OnStepX's only. Reads the served frame.
    bool limit_switch_open_locked() const {
        return onstepx_ && frame_status_locked().general_error == kGeneralErrorLimitSense;
    }

    // The Tracking refusal of a slew or a flip: while a limit switch is open it names that too. OnStepX does not always
    // turn tracking off for a switch, so the text only adds the switch to a refusal Tracking already caused.
    std::string tracking_required_text_locked(const char* who) const {
        return std::string(who) + " requires Tracking to be true" +
               (limit_switch_open_locked()
                    ? stop_code_suffix(kGeneralErrorLimitSense, limit_stop_reason(kGeneralErrorLimitSense))
                    : std::string());
    }

    // ── Rates (OnStepX tracking rate, rate offsets, pulse-guide rate) ──────────

    // TrackingRate as the getters serve it: tracking_rate_known_, driver state, no I/O; a latched fault throws.
    // OnStep 4.x is always sidereal. On OnStepX the :GU# letter updates it from every status the driver sees while
    // tracking compensation is off (none: sidereal, unless King is known); with it on the frame carries 'r' or 't' and
    // no letter, and OnStepX never sends King's 'k', so then the last rate the driver knew answers: its own writes,
    // the letter while it last showed one, and the :GT# reads (connect, a rate offset write, and the slow poll tick
    // while the mount tracks and compensation is on or King is known and the frame shows no letter). On OnStepX with no
    // status seen since the connect it throws DriverException (decision 0010 rule 8), as does everything built on it
    // (the rate offset getters). Caller holds mutex_.
    int tracking_rate_served_locked() const {
        throw_if_faulted_locked();
        if (!onstepx_) {
            return 0;
        }
        // Decision 0010 rule 8: with no :GU# answer since the connect nothing device-sourced is held (the last known
        // rate is the reset default then), so this throws as the Tracking getter does instead of answering sidereal.
        if (!mount_type_seen_) {
            throw AlpacaException("OnStep mount status is not available: the mount has not answered :GU#",
                                  AlpacaError::DriverException);
        }
        return tracking_rate_known_;
    }

    // What decides whether the rate offsets must be read again (OnStepX zeroes them on every home reset: a find
    // home, the home at boot, the unpark path; Home.cpp reset(), af1d26bf): the rate, the compensation, and the
    // tracking, parked and at-home flags.
    struct RateWatch {
        int rate = 0;
        bool compensation = false;
        bool tracking = false;
        bool parked = false;
        bool at_home = false;
        bool operator==(const RateWatch&) const = default;
    };
    RateWatch rate_watch_of(const MountStatus& status) const {
        return RateWatch{tracking_rate_known_, status.tracking_compensation, status.is_tracking, status.is_parked,
                         status.is_at_home};
    }

    // :GXTR# and :GXTD# into the driver's state; a reply that does not parse keeps the previous value. Caller holds
    // the operation lock. A read that gets no reply throws.
    void read_rate_offsets_locked() {
        const Wire protocol = wire();
        const auto ra = protocol.get_rate_offset_ra();
        const auto dec = protocol.get_rate_offset_dec();
        set_rate_offsets_locked(ra.value_or(rate_offset_ra_arcsec_), dec.value_or(rate_offset_dec_arcsec_));
    }

    // Every change of the stored offsets but the write's own (set_rate_offset() re-anchors before its send): the read
    // back, an offset change the poll finds, the connect's read. The model re-anchors under the old offsets first
    // (#2241). Caller holds mutex_.
    void set_rate_offsets_locked(double ra, double dec) {
        if (ra == rate_offset_ra_arcsec_ && dec == rate_offset_dec_arcsec_) {
            return;
        }
        reanchor_offset_model_locked();
        rate_offset_ra_arcsec_ = ra;
        rate_offset_dec_arcsec_ = dec;
    }

    // :GX90# into the pulse-guide rate; no answer or a reply that is not a positive decimal keeps what was known.
    void read_pulse_guide_rate_locked() {
        if (const auto rate = wire().get_pulse_guide_rate()) {
            guide_rate_multiple_ = rate;
        }
    }

    // :GT# mapped to a DriveRate, within 0.01 Hz. "0" (not tracking) and a rate that is none of the four keep the
    // last known one.
    void read_tracking_rate_hz_locked() {
        if (const auto hz = wire().get_tracking_rate_hz()) {
            if (const auto rate = tracking_rate_for_hz(*hz)) {
                tracking_rate_known_ = *rate;
            }
        }
    }

    // The session's rate state, cleared at connect and disconnect. Under mutex_.
    void reset_rate_state_locked() {
        tracking_rate_known_ = 0;
        mount_type_seen_.reset();
        rate_offset_ra_arcsec_ = 0.0;
        rate_offset_dec_arcsec_ = 0.0;
        offset_model_.reset();
        guide_rate_multiple_.reset();
        guide_rate_digit_read_ = -1;
        rate_watch_.reset();
    }

    // At the end of a connect, after the first frame: the pulse-guide rate on any firmware (:GX90# is on OnStep 4.x
    // too, Command.ino), and on OnStepX the tracking rate (:GT#, then the frame's letter when it shows one) and
    // the rate offsets. A read that fails leaves the default (the guide rate: unknown); the connect still succeeds, and
    // the poll follows the frame. Caller holds the operation lock.
    void seed_rate_state_locked() {
        const auto reading = polled_.read();
        const bool have_status = reading && reading->value.status_known;
        const MountStatus status = have_status ? reading->value.status : MountStatus{};
        const auto attempt = [](const char* what, const auto& read) {
            try {
                read();
            } catch (const std::exception& ex) {
                ALPACA_LOG_INFO("OnStep", std::string(what) + " not read at connect: " + ex.what());
            }
        };
        if (have_status) {
            guide_rate_digit_read_ = status.pulse_guide_rate_select;
            note_status_seen_locked(status);
        }
        attempt("Pulse-guide rate", [&] { read_pulse_guide_rate_locked(); });
        if (!onstepx_) {
            return;
        }
        attempt("Tracking rate", [&] { read_tracking_rate_hz_locked(); });
        if (have_status) {
            note_status_seen_locked(status);  // the frame's letter wins over :GT# while it names the rate
        }
        attempt("Rate offsets", [&] { read_rate_offsets_locked(); });
        if (have_status) {
            rate_watch_ = rate_watch_of(status);
        }
    }

    // #2296: the park and home bound from the mount's base slew rate (kParkHomeTravelSeconds / deg/s, clamped to
    // [kParkHomeBoundFloor, kParkHomeBoundCap]), and the GOTO bound from the same rate (#3755, kGotoTravelSeconds /
    // deg/s, clamped to [kGotoBoundFloor, kGotoBoundCap]), and the verified stop's budget (kStopBrakingDegrees /
    // (kSlowestPresetFactor * deg/s) + kStopSpare, never under util::kStopVerifyBudget, at most kStopBudgetCap), read
    // at connect with the operation lock held. A rate that does not read keeps the floors and the default budget; a
    // lost link is left to the connect's link check that follows, as for the other seed reads.
    void seed_motion_bounds_locked() {
        std::optional<double> base;
        try {
            base = wire().get_base_slew_degrees_per_second();
        } catch (const std::exception& ex) {
            ALPACA_LOG_INFO("OnStep", std::string("Base slew rate not read at connect: ") + ex.what());
        }
        if (!base) {
            return;
        }
        const double stop_seconds = std::min(
            kStopBrakingDegrees / (kSlowestPresetFactor * *base) + std::chrono::duration<double>(kStopSpare).count(),
            std::chrono::duration<double>(kStopBudgetCap).count());  // capped in double before the cast
        stop_budget_ms_ = std::max(std::chrono::milliseconds(util::kStopVerifyBudget),
                                   std::chrono::milliseconds(static_cast<long long>(std::ceil(stop_seconds * 1000.0))))
                              .count();
        // Capped in double before the cast, so a tiny rate cannot overflow it; the floor is applied after.
        const auto bound = [&](double travel_seconds, std::chrono::seconds floor, std::chrono::seconds cap) {
            const double travel = std::min(travel_seconds / *base, static_cast<double>(cap.count()));
            return std::max(std::chrono::seconds(static_cast<long long>(std::ceil(travel))), floor);
        };
        park_home_bound_ = bound(kParkHomeTravelSeconds, kParkHomeBoundFloor, kParkHomeBoundCap);
        goto_bound_ = bound(kGotoTravelSeconds, kGotoBoundFloor, kGotoBoundCap);
        if (goto_bound_ > kGotoBoundFloor) {
            char rate[32];
            std::snprintf(rate, sizeof(rate), "%.4g", *base);
            ALPACA_LOG_INFO("OnStep", "GOTO bound: " + std::to_string(goto_bound_.count()) + " s (base slew rate " +
                                          rate + " deg/s)");
        }
        if (park_home_bound_ > kParkHomeBoundFloor) {
            char rate[32];
            std::snprintf(rate, sizeof(rate), "%.4g", *base);
            ALPACA_LOG_INFO("OnStep", "Park and home bound: " + std::to_string((park_home_bound_.count() + 59) / 60) +
                                          " minutes (base slew rate " + rate + " deg/s)");
        }
    }

    // One poll tick's rate bookkeeping, from the frame it sampled (the operation lock is held). The pulse-guide rate
    // is read again when its :GU# digit changes. On OnStepX the frame's letter keeps the last known tracking rate
    // current while it shows one; while tracking compensation hides it, or a known King rate shows none (the firmware
    // never sends 'k'), the slow tick asks :GT# once the mount tracks. The rate offsets are read again when the rate,
    // the compensation or the tracking, parked or at-home flags differ from the previous frame's. Any failure but a
    // lost link keeps what was known (a read that gets no reply is not tried again until the frame changes again).
    void refresh_rate_state_locked(const MountStatus& status, bool full) {
        if (status.pulse_guide_rate_select >= 0 && status.pulse_guide_rate_select != guide_rate_digit_read_) {
            guide_rate_digit_read_ = status.pulse_guide_rate_select;
            try {
                read_pulse_guide_rate_locked();
            } catch (const std::exception& ex) {
                if (is_link_lost(ex)) {
                    throw;
                }
                ALPACA_LOG_INFO("OnStep", std::string("Pulse-guide rate not read: ") + ex.what());
            }
        }
        if (!onstepx_) {
            return;
        }
        // Taken here too, before the watch below compares: this frame publishes only at the end of the tick.
        note_status_seen_locked(status);
        // A frame with no letter while King is known (note_status_seen_locked()) asks :GT# the same way: 60.136 Hz
        // keeps King, 60.164 is sidereal again (a hand controller).
        const bool king_unconfirmed = tracking_rate_known_ == 3 && status.tracking_rate == 0;
        if ((status.tracking_compensation || king_unconfirmed) && full && status.is_tracking) {
            try {
                read_tracking_rate_hz_locked();
            } catch (const std::exception& ex) {
                if (is_link_lost(ex)) {
                    throw;
                }
                ALPACA_LOG_INFO("OnStep", std::string("Tracking rate not read: ") + ex.what());
            }
        }
        const RateWatch watch = rate_watch_of(status);
        if (rate_watch_ && *rate_watch_ == watch) {
            return;
        }
        rate_watch_ = watch;
        try {
            read_rate_offsets_locked();
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            ALPACA_LOG_INFO("OnStep", std::string("Rate offsets not read: ") + ex.what());
        }
    }

    // `stop`: AbortSlew and MoveAxis(axis, 0) refuse only a status that reads parked, so an unread one never holds
    // up a stop. Every other caller first needs a status read since the connect (ensure_status_read_locked()).
    void check_not_parked_locked(const char* operation, bool stop = false) const {
        if (!stop) {
            ensure_status_read_locked(operation);
        }
        if (frame_status_locked().is_parked) {
            throw AlpacaException(std::string(operation) + " is not allowed while parked",
                                  AlpacaError::InvalidWhileParked);
        }
    }

    // #4255: OnStepX takes :Te# during a park (Mount.command.cpp refuses it once parked only), and Park::requestDone()
    // turns tracking off only through mount.enable(false). A servo mount, or MOUNT_ENABLE_IN_STANDBY ON, stays enabled
    // there, so the mount would read parked and track away. As for a GOTO during a park (#3018), the mount is not
    // parked yet, so this is InvalidOperation. The frame can be older than the end of the park, so :GU# is read before
    // a refusal.
    void refuse_tracking_while_parking_locked() const {
        const bool park_waits = park_home_request_ && !park_home_request_->home;  // no :hP# sent yet (#1430)
        if (!park_waits) {
            const bool park_taken = slew_claim_ && slew_claim_->kind == MotionKind::Park;  // the frame has no 'I' yet
            if (!park_taken && !frame_status_locked().is_parking) {
                return;
            }
            refresh_status_locked();
            check_not_parked_locked("Tracking");
            if (!frame_status_locked().is_parking) {
                return;
            }
        }
        throw AlpacaException("Tracking cannot be turned on while the mount is parking", AlpacaError::InvalidOperation);
    }

    // A frame with no status (every :GU# since the connect failed) reads as idle and not parked to the control paths,
    // and a write-through into it is not served (#1895). A command that checks or writes the status reads :GU# now
    // instead, as the Tracking check of a slew does, and refuses when that read fails too: a latched fault and a
    // lost link as they are, anything else as DriverException (a mount that does not answer :GU#).
    // `refuse` false (Tracking=false, a stop) swallows that last case and carries on; a lost link and a latched fault
    // still throw.
    void ensure_status_read_locked(const char* operation, bool refuse = true) const {
        const auto reading = polled_.read();
        if (reading && reading->value.status_known) {
            return;
        }
        refuse_while_faulted_locked(operation);  // a faulted mount is not asked: the read would wait out its timeout
        try {
            refresh_status_locked();
        } catch (const std::exception& ex) {
            if (is_link_lost(ex) || link_faulted()) {
                throw;
            }
            if (!refuse) {
                return;
            }
            throw AlpacaException(std::string(operation) +
                                      " failed: the mount has not answered :GU# since the connect (" + ex.what() + ")",
                                  AlpacaError::DriverException);
        }
    }

    // The RA/Dec an Alt/Az means, at the known site (the gate's site check ran first).
    void alt_az_to_ra_dec_locked(double altitude, double azimuth, double& ra_out, double& dec_out) const {
        const double lst = util::local_sidereal_hours(current_utc_time_locked(), site_longitude_cached_);
        alt_az_to_ra_dec(altitude, azimuth, site_latitude_cached_, lst, ra_out, dec_out);
    }

    // The GOTO dispatch shared by the coordinate slews (:MS#) and the SideOfPier flip (:MNe#/:MNw#): refuses a
    // fault or a running GOTO, supersedes a park or home, runs `prepare` (the :Sr/:Sd target writes), arms the
    // slew hold, and sends `send`, the GOTO command named `command`. A reply other than '0' clears the hold and
    // raises the mount's refusal digit (#1379). Caller holds the operation lock.
    template <typename Prepare, typename Send>
    void dispatch_goto_locked(const char* context, const char* command, Prepare&& prepare, Send&& send) {
        refuse_while_faulted_locked(context);
        refuse_while_goto_running_locked(context);  // before anything is cancelled or sent (#1379)
        // #2522: the GOTO claims both axes, superseding whatever ran on them (a Park or FindHome too, #1430); a GOTO
        // the mount does not take gives the claim up on the way out.
        slew_claim_ = SlewClaim{claim_motion_locked(), MotionKind::Slew, false};
        const UntakenSlewClaim give_up{this, slew_claim_->claim};
        begin_motion_command_locked();
        send_goto_locked(context, command, prepare, send, /*correction=*/false);
    }

    // The part of a GOTO dispatch after the claim: the target writes, the hold, the GOTO command and what follows its
    // answer. `correction`: the Alt/Az correction (send_alt_az_correction_locked()), which keeps the slew's claim,
    // sends with tracking off and leaves the status write to its caller (the poll tick's frame shows it, decision
    // 0010). The slew claim is held by the caller (an untaken one is given up by its UntakenSlewClaim).
    template <typename Prepare, typename Send>
    void send_goto_locked(const char* context, const char* command, Prepare&& prepare, Send&& send,
                          bool correction) const {
        const Wire protocol = wire();
        prepare(protocol);
        // Decision 0022 rule 2: armed before the GOTO goes out, cleared when it does not start.
        slew_hold_.arm(clock_.now(), kSlewForceGrace);
        std::string reply;
        try {
            reply = send(protocol);
        } catch (...) {
            slew_hold_.clear();
            throw;
        }
        if (reply.empty() || reply[0] != '0') {
            slew_hold_.clear();
            if (reply.empty()) {
                stop_unconfirmed_goto_locked(context, command);  // no digit: the mount may have started it
                // A timeout is not a refusal: the correction, the first GOTO and the SideOfPier flip alike fail, not
                // refuse; the text names the command that got no reply (:MS#, or :MNe#/:MNw# for the flip).
                throw AlpacaException(std::string(context) + ": no " + command + " reply before the timeout",
                                      AlpacaError::DriverException);
            }
            // '6' is also what OnStepX answers while a limit switch is open: the text then names it, as the Tracking
            // refusal does (only the '6' reason takes the cause).
            throw slew_refused(context, reply, command, frame_status_locked().is_parking,
                               limit_switch_open_locked() ? stop_code_suffix(kGeneralErrorLimitSense,
                                                                             limit_stop_reason(kGeneralErrorLimitSense))
                                                          : std::string());
        }
        goto_bound_taken_ = goto_bound_;
        goto_deadline_ = clock_.now() + goto_bound_taken_;
        goto_running_ = true;  // a flip too (#4018): its end starts the settle time
        clear_manual_motion_locked();
        // The correction follows a :ST0# the mount took: tracking is off and nothing is owed (the frame is older).
        tracking_before_slew_ = correction ? false : frame_status_locked().is_tracking;
        untrack_after_slew_ = correction ? false : !tracking_before_slew_;
        relink_stop_.stop_sent();                        // #4029: a stop from before it is not for this GOTO
        watch_motion_locked(MotionKind::Slew, context);  // #2296: before the write-through, from the status read
        if (correction && watched_motion_) {
            watched_motion_->fixed_hour_angle = true;
        }
        if (slew_claim_) {              // every caller holds one (a GOTO's claim, or the correction's own)
            slew_claim_->taken = true;  // #2522: held until a status shows the GOTO ended
        }
        if (correction) {
            return;
        }
        // Write-through (decision 0010): Slewing reads true past the grace until a poll sampled after the GOTO
        // says otherwise; a tick that sampled before it is dropped.
        write_status_locked([](MountStatus& status) { status.is_slewing = true; });
        drop_offset_model_locked();  // #2241: a frame measured after the GOTO anchors it again
    }

    void start_slew_locked(double ra, double dec, const char* context, TargetWrites targets) {
        util::validate_ra_dec(ra, dec, context);
        // The targets are written after the refusals and the supersede, before the hold is armed and the :MS#.
        dispatch_goto_locked(
            context, ":MS#",
            [&](const Wire& protocol) {
                protocol.set_target_ra(ra);
                protocol.set_target_dec(dec);
            },
            [](const Wire& protocol) { return protocol.slew_to_target(); });
        goto_target_ = util::MountPosition{ra, dec};  // #2406: its landing is judged against this
        goto_first_stop_code_ = 0;
        goto_seen_slewing_ = false;
        if (watched_motion_) {
            // #3756: a GOTO sent with tracking off (an Alt/Az slew) holds its target's hour angle, so its landing is
            // judged with the target RA advanced by the sidereal time since the :MS#, as the #2296 watch does
            // (watch_motion_locked() just took both from the status before the GOTO).
            goto_commanded_at_ = watched_motion_->commanded_at;
            goto_fixed_hour_angle_ = watched_motion_->fixed_hour_angle;
            watched_motion_->target = std::make_pair(ra, dec);  // #2296: a stop code at the end is judged against it
        }
        store_target_locked(ra, dec, targets);
    }

    // Slewing as the getter serves it, from the polled frame (decision 0010); the synchronous slew's wait reads
    // it after its own :GU# read, which is written through.
    bool get_slewing_locked() const {
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            // Slewing follows the mount once it has shown the move (#1378).
            throw_if_faulted_locked();  // a latched fault is reported, as by every read (#1414)
            const auto reading = polled_.read();
            if (!reading || !reading->value.status_known || !manual_move_ended_locked(reading->value.status)) {
                return true;  // keep reporting the move; an unread status is not a stop
            }
            clear_manual_motion_locked();
        }
        if (slew_hold_.active(clock_.now())) {
            throw_if_faulted_locked();  // the grace asks the mount nothing (decision 0009 rule 1)
            return true;
        }
        // Past the window the frame decides. Landing (a reading after the :MS# answer that shows no GOTO) has
        // cleared the window and written the status; a reading from before the answer is never published over
        // the dispatch's write-through (decision 0010 token).
        const MountStatus status = served_status_locked();
        // A MoveAxis is a guide move, which is_slewing does not show. One that a reconnect's or AbortSlew's stops have
        // not verifiably ended still counts, and so does one no :GU# since the stops has answered for (#3348, #3907).
        if (status.is_slewing || (relink_stop_.stop_owed() && (!status_read_since_move_ || shows_motion(status)))) {
            return true;
        }
        // A home on the switches shows 'h' with no GOTO ('N'), so is_slewing is false for its whole search: Slewing
        // follows 'h', for a FindHome from this driver or from a hand controller or another program alike. After the
        // switches OnStepX moves the axes on to the sense offset. From upstream 76a6e0a8 (first released in 10.30f)
        // that move keeps HS_HOMING, so 'h' shows until 'H' (10.30h Home.cpp guideDone() and poll(); hardware, DIY
        // OnStepX 10.30h at 0.2 s polling: no frame without 'h' before 'H'). Before that commit (released 10.30e and
        // earlier) guideDone() sets HS_NONE before that move (10.30e Home.cpp), so it shows nothing in :GU# and Slewing
        // reads false for it. A failed home with no limit code reads Slewing false at once, not true until the bound.
        // OnStep 4.x has no 'h' in :GU#: its switch home shows 'g' (guideDirAxis1 || guideDirAxis2, Command.ino ~721;
        // the braking 'b' stop of the fast pass reads as 'g' too). checkHome() (Home.ino l.11-45) starts the slow pass
        // in the same call that sees both axes stopped, and sets atHome in the call that sees the slow pass stop, so on
        // ESP32 (timerSupervisor runs in loop2() after checkHome(), OnStep.ino l.445) no frame shows a gap between the
        // passes or before 'H'. On AVR, Teensy and STM32 the timer interrupt (Timer.ino timerSupervisor) can open a
        // sub-millisecond window between those steps, where Slewing can read false for one frame. 'g' with no GOTO is
        // also a plain guide move, so only a frame that shows 'g' while the FindHome this driver started is watched
        // counts, and not a pulse guide ('g' plus 'G', as shows_motion() below).
        return status.is_homing ||
               (!onstepx_ && firmware_identified_ && status.is_guide_active && !status.is_pulse_guide_active &&
                watched_motion_ && watched_motion_->motion == MotionKind::Home);
    }

    static bool shows_motion(const MountStatus& status) {
        return status.is_slewing || status.is_homing || (status.is_guide_active && !status.is_pulse_guide_active);
    }

    // shows_motion(), or a park under way ('I').
    static bool moving_or_parking(const MountStatus& status) { return shows_motion(status) || status.is_parking; }

    // An Alt/Az slew's request, kept until the :ST0# that follows its landing may owe the correcting GOTO.
    struct AltAzCorrection {
        double altitude;
        double azimuth;
        const char* context;  // the member that started the slew
    };

    // Uses and clears the restore flag that start_slew_locked() set: restore
    // tracking once if that slew started with tracking on and `status`, read
    // after its GOTO ended, reports it off. Every path that ends a coordinate
    // slew calls this (the status poll when it sees the GOTO end,
    // wait_for_slew_complete_locked(), abort_slew()), so the flag cannot
    // outlive its slew and fire at an unrelated one (#1230). Per the SynScan
    // tracking-restoration lesson, some LX200-family mounts stop tracking
    // during a GOTO; OnStepX keeps tracking through one (seen on the TeSeek
    // HM-17), so there this normally sends nothing. Park and FindHome clear the
    // flag: they end with tracking off on purpose, and restarting it moved the
    // mount off home (#1218). Every caller holds the operation lock, so no
    // command lands between the status read and the restore.
    //
    // The reverse uses and clears untrack_after_slew_: a slew that started with
    // tracking off and ends with it on gets :ST0#. OnStepX turns tracking on
    // for the first GOTO after a boot or a home reset (Goto.cpp, firstGoto),
    // and an Alt/Az slew is always sent with tracking off (#1377), so without
    // it the mount would track away from the Alt/Az it was sent to. That GOTO also holds the RA converted when its
    // :MS# went out, so it lands where that RA is, not at the requested Alt/Az: after the stop an Alt/Az slew gets one
    // correcting GOTO (send_alt_az_correction_locked()). That flag outlives a stop code and a far miss, which clear the
    // restore: stopping tracking is safe past a limit, and the :Q# of a far miss leaves it on.
    //
    // A restore or stop that fails is given up and kept for the client (#3806,
    // keep_tracking_failure_locked()), except a lost link, which is reported
    // (NotConnected): it is no longer swallowed (#1783).
    // `tracking_now` is what that read says; the tracking state the driver sent is returned (nullopt when it sent
    // nothing, or the mount refused the stop), and the caller writes it through (the poll into the frame it is about
    // to publish, which a write would drop). `correction_started` is set when the correcting GOTO went out: the
    // caller shows it as Slewing, with tracking off, the same way.
    std::optional<bool> finish_slew_tracking_locked(bool tracking_now, bool& correction_started,
                                                    const std::optional<AltAz>& frame_alt_az = std::nullopt) const {
        correction_started = false;
        // One correction per slew: taken here, so no path reaches it twice.
        const auto correction = std::exchange(alt_az_correction_, std::nullopt);
        const bool restore_tracking = tracking_before_slew_ && !tracking_now;
        const bool stop_tracking = untrack_after_slew_ && tracking_now;
        tracking_before_slew_ = false;
        untrack_after_slew_ = false;
        if (!restore_tracking && !stop_tracking) {
            return std::nullopt;
        }
        try {
            if (restore_tracking) {
                wire().start_tracking(onstepx_);
                return true;
            }
            if (!wire().set_tracking_checked(false, onstepx_)) {
                keep_tracking_failure_locked(
                    "Tracking stop after the GOTO (the firmware turned tracking on) was refused; the mount is still "
                    "tracking");
                return std::nullopt;
            }
            ALPACA_LOG_INFO("OnStep",
                            "Tracking stopped after a GOTO sent with tracking off (the firmware turned it on)");
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            keep_tracking_failure_locked(std::string(restore_tracking ? "Tracking restore" : "Tracking stop") +
                                         " after the GOTO failed: " + ex.what());
            return std::nullopt;
        }
        if (correction) {
            correction_started = send_alt_az_correction_locked(*correction, frame_alt_az);
        }
        return false;
    }

    // The one correcting GOTO after the :ST0# of an Alt/Az slew the firmware tracked. Reads the mount's Alt/Az now (not
    // the polled frame, which can be a poll old at the end of a GOTO), except on the poll tick whose own frame read it
    // (`frame_alt_az`, sample_locked(): the tick that first shows the motion ended reads :GA#/:GZ# right after its
    // :GU#, so a second read would only repeat it); a landing within kAltAzCorrectionSkipArcsec
    // of the request on the sky (Az scaled by cos(altitude)) needs none. Otherwise the request is converted again at
    // the current time and sent as a GOTO that keeps the slew's claim, with tracking off, so it holds its hour angle:
    // it covers the miss in a few seconds. A failed read (link up) sends the correction anyway, with a WARN. The hold
    // window, the GOTO bound and the landing check start again for it. A refused or failed correction (a :MS# digit, or
    // no reply) is kept for the client like a stopped GOTO (Slewing raises it); a lost link is rethrown. True when the
    // GOTO went out. Caller holds the operation lock; the caller shows the GOTO in the status it publishes.
    bool send_alt_az_correction_locked(const AltAzCorrection& request, const std::optional<AltAz>& frame_alt_az) const {
        AltAz now = frame_alt_az.value_or(AltAz{});
        bool read_ok = true;
        try {
            if (!frame_alt_az) {
                now = wire().get_alt_az();
            }
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            read_ok = false;
            ALPACA_LOG_WARN("OnStep",
                            std::string(request.context) +
                                ": the Alt/Az read after the GOTO failed, so the correction is sent without the " +
                                std::to_string(static_cast<int>(kAltAzCorrectionSkipArcsec)) +
                                " arcsec check: " + ex.what());
        }
        const double alt_miss = std::fabs(now.altitude_degrees - request.altitude) * 3600.0;
        // Az on the sky: scaled by cos(requested altitude), so near the zenith a normal landing is not a miss. The
        // request's altitude, not the measured one: it is exact, and the measured one is what is being judged.
        const double az_miss = std::fabs(std::remainder(now.azimuth_degrees - request.azimuth, 360.0)) * 3600.0 *
                               std::cos(request.altitude * std::numbers::pi / 180.0);
        char text[160];
        if (read_ok && alt_miss <= kAltAzCorrectionSkipArcsec && az_miss <= kAltAzCorrectionSkipArcsec) {
            std::snprintf(text, sizeof(text),
                          "Alt/Az GOTO ended %.0f arcsec in Alt and %.0f arcsec in Az from the request; no correction",
                          alt_miss, az_miss);
            ALPACA_LOG_DEBUG("OnStep", text);
            return false;
        }
        // The miss as text; unknown when the read failed.
        std::snprintf(text, sizeof(text), "%.0f arcsec", std::hypot(alt_miss, az_miss));
        const std::string miss = read_ok ? std::string(text) : std::string("an unknown distance");
        double ra = 0.0;
        double dec = 0.0;
        alt_az_to_ra_dec_locked(request.altitude, request.azimuth, ra, dec);
        // The slew's claim ended with its GOTO (note_motion_end_locked()); the correction claims again, as that slew.
        // Not claim_motion_locked()/refuse_while_faulted_locked(): that would cancel the watch and park/home state, and
        // the slew already passed the fault checks.
        if (!slew_claim_) {
            slew_claim_ = SlewClaim{motion_owner_.claim(util::MotionCommand::Slew), MotionKind::Slew, false};
        }
        slew_claim_->taken = false;
        const UntakenSlewClaim give_up{this, slew_claim_->claim};
        try {
            send_goto_locked(
                request.context, ":MS#",
                [&](const Wire& protocol) {
                    protocol.set_target_ra(ra);
                    protocol.set_target_dec(dec);
                },
                [](const Wire& protocol) { return protocol.slew_to_target(); }, /*correction=*/true);
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            // A refusal is the mount's digit (slew_refused()); a timeout or any other failure is "failed".
            const auto* alpaca = dynamic_cast<const AlpacaException*>(&ex);
            const bool refused = alpaca && (alpaca->error_code() == AlpacaError::InvalidOperation ||
                                            alpaca->error_code() == AlpacaError::InvalidWhileParked);
            bound_error_ = std::string("Alt/Az GOTO correction ") + (refused ? "refused: " : "failed: ") + ex.what() +
                           "; the mount is " + miss + " from the requested Alt/Az";
            ALPACA_LOG_WARN("OnStep", bound_error_);
            return false;
        }
        goto_target_ = util::MountPosition{ra, dec};  // its landing is judged against the corrected RA/Dec
        goto_first_stop_code_ = 0;                    // a code the first GOTO showed is not this one's
        goto_seen_slewing_ = false;
        if (watched_motion_) {
            goto_commanded_at_ = watched_motion_->commanded_at;
            goto_fixed_hour_angle_ = true;  // tracking is off now
            watched_motion_->target = std::make_pair(ra, dec);
        }
        ALPACA_LOG_INFO("OnStep",
                        "Alt/Az GOTO corrected: the first GOTO after a boot tracked and ended " + miss + " off");
        return true;
    }

    // #3806: the client that sent the GOTO must see that the mount was left in the wrong tracking state, so Slewing
    // (the synchronous slew too) raises it until the next motion command or connect, after a failure already kept for
    // the same GOTO (a far miss). INFO: a client can repeat it (decision 0007 rule 9).
    void keep_tracking_failure_locked(const std::string& text) const {
        bound_error_ = bound_error_.empty() ? text : bound_error_ + "; " + text;
        ALPACA_LOG_INFO("OnStep", text);
    }

    // finish_slew_tracking_locked() on the frame's status, written through. True when it sent the Alt/Az correction.
    bool finish_slew_tracking_from_frame_locked() const {
        if (end_goto_for_other_home_locked(frame_status_locked())) {
            return false;  // a GOTO is refused during a home (Goto.cpp request() ~l.439-443): no correction or tracking
                           // write
        }
        bool correction_started = false;
        if (const auto tracking = finish_slew_tracking_locked(frame_status_locked().is_tracking, correction_started)) {
            write_status_locked([on = *tracking](MountStatus& status) { status.is_tracking = on; });
        }
        if (correction_started) {
            write_status_locked([](MountStatus& status) { status.is_slewing = true; });  // decision 0010
        }
        return correction_started;
    }

    // Sleeps with the driver's locks released. Throws NotConnected when the session ended meanwhile, also when a
    // reconnect has started another one: the caller's motion belonged to the old session (#3921).
    void sleep_in_session_locked(StateLock& lock, std::chrono::nanoseconds duration) const {
        const std::uint64_t session = session_;
        lock.unlock();
        clock_.sleep_for(duration);
        lock.lock();
        check_connected();
        if (session != session_) {
            throw AlpacaException("The connection to the OnStep mount was replaced while the slew was awaited",
                                  AlpacaError::NotConnected);
        }
    }

    // Poll for a status condition, RELEASING the driver mutex around every
    // sleep so a synchronous Park/FindHome/SlewToCoordinates doesn't block
    // all GETs and Disconnect for the whole operation (Bisque/SynScan
    // unlock-sleep-relock pattern). `lock` must be held on entry and is held
    // again on return/throw.
    template <typename Predicate>
    void wait_for_condition_locked(StateLock& lock, Predicate done) const {
        // The bound restarts with each GOTO of the call (the Alt/Az correction), so the limit follows goto_deadline_.
        auto limit = clock_.now() + goto_bound_taken_;
        for (;;) {
            // Before done(): a GOTO the status poll stopped at its bound reads as ended on the next :GU#, and must
            // fail the slew, not land it (#2406).
            if (!bound_error_.empty()) {
                throw AlpacaException(bound_error_, AlpacaError::DriverException);
            }
            if (done()) {
                return;
            }
            if (goto_deadline_ && *goto_deadline_ > limit) {
                limit = *goto_deadline_;
            }
            if (clock_.now() > limit) {
                // #2406: a timeout that sends no stop left the GOTO running. Stop it first; Slewing then raises.
                stop_overdue_goto_locked();
                throw AlpacaException(bound_error_, AlpacaError::DriverException);
            }
            sleep_in_session_locked(lock, std::chrono::milliseconds(250));
            refresh_status_locked();
        }
    }

    // An 'h' in the status of a mount, read as a home someone else started after this driver's GOTO ended, by a hand
    // controller or by a FindHome from another program. 'h' means a home is running; the guard on park_home_request_
    // covers only a home this driver is still starting (the request is set until the body ends). A home this driver
    // took directly (:hC# in start_park_or_home_locked(), which sets no request) reads true here too, and that is
    // safe: begin_motion_command_locked() (FindHome's first step) and finish_park_or_home_locked() already dropped
    // every piece of GOTO state that end_goto_for_other_home_locked() clears, so it finds nothing to end.
    // OnStepX refuses a home while a GOTO runs (10.30h Home.cpp request(): goTo.state != GS_NONE ->
    // CE_SLEW_IN_MOTION), and this driver's own GOTO shows no 'h' (it never sets home.state; Status.command.cpp:49
    // writes 'h' for HS_HOMING alone). The home shows with no GOTO on a mount that homes on switches ('N') and as a
    // GOTO on one without (Home.cpp l.137-139 sets HS_HOMING, then goTo.request()), so 'h' decides, not the GOTO flag.
    bool shows_other_home_locked(const MountStatus& status) const { return status.is_homing && !park_home_request_; }

    // The status shows a home someone else started after this driver's GOTO (shows_other_home_locked()): that ends
    // this GOTO. Its target is dropped (no far-miss judgement, so no :Q#), and with it the Alt/Az correction, the
    // tracking restore or stop and the GOTO bound: OnStepX refuses a GOTO during a home, and the bound would stop a
    // home that is no part of this slew. The home runs on, and Slewing follows its 'h' (get_slewing_locked()). True
    // when the status shows one. A home of this driver's own FindHome finds nothing of a GOTO left to drop
    // (begin_motion_command_locked()).
    bool end_goto_for_other_home_locked(const MountStatus& status) const {
        if (!shows_other_home_locked(status)) {
            return false;
        }
        if (goto_target_ || goto_deadline_ || goto_unlanded_locked() || alt_az_correction_) {
            ALPACA_LOG_INFO("OnStep",
                            "A home that someone else started ended this driver's GOTO: its landing is not judged "
                            "and no correction or tracking write follows");
        }
        alt_az_correction_.reset();
        goto_deadline_.reset();
        goto_target_.reset();
        goto_first_stop_code_ = 0;
        goto_running_ = false;
        goto_seen_slewing_ = false;
        tracking_before_slew_ = false;
        untrack_after_slew_ = false;
        return true;
    }

    // A status with 'h' after this GOTO (shows_other_home_locked(), with or without a GOTO flag): the synchronous wait
    // ends with the GOTO, and the home is left running, not stopped at the GOTO bound. Nothing else that holds Slewing
    // true (a MoveAxis, the grace window, a stop owed) is overridden.
    bool other_home_after_goto_locked() const {
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1] || relink_stop_.stop_owed() ||
            slew_hold_.active(clock_.now())) {
            return false;
        }
        return shows_other_home_locked(served_status_locked());
    }

    void wait_for_slew_complete_locked(StateLock& lock) const {
        for (;;) {
            wait_for_condition_locked(lock, [this] { return !get_slewing_locked() || other_home_after_goto_locked(); });
            // False after an AbortSlew or another motion command, which ended this GOTO: no settle time follows.
            const bool lands = goto_unlanded_locked() || settle_.active(clock_.now());
            goto_deadline_.reset();  // landed on the wait's own :GU#, before the next poll tick sees it (#2406)
            goto_running_ = false;   // the wait's own :GU# showed no GOTO
            // The control path ends the motion: publish where the mount stopped, so the position read right after
            // Slewing goes false is not one the poll took during the GOTO (decision 0010).
            const auto ended_at = clock_.now();
            publish_measurement_locked();
            raise_motion_error_locked(MotionKind::Slew);  // #2296: the read that saw the end, or a poll tick, kept it
            // #2406: that frame judges the landing, before the next poll tick sees it. A failed read leaves it to the
            // next tick's frame. A stop the mount made itself (above) is the reason, not a far miss.
            const auto measured = polled_.read();
            if (measured && measured->value.sampled_at >= ended_at) {
                judge_landing_locked(measured->value);
            }
            if (!bound_error_.empty()) {
                throw AlpacaException(bound_error_, AlpacaError::DriverException);
            }
            // Decide the restore here; the status was just read (#1230). A slew the mount stopped owes none (#2296),
            // and one the driver stopped for a far miss gave it up (#2406). The tracking stop such a slew still owes
            // (it threw above) goes out on the next poll tick's frame. An Alt/Az slew the firmware tracked owes its
            // correcting GOTO: the wait goes on until that lands (its own bound). A failed correction raises from the
            // top, or from the check below when the correction this read tried was refused or got no reply.
            if (!finish_slew_tracking_from_frame_locked()) {
                // A correction that was refused or got no reply (then :Q#) kept bound_error_: raise it before the
                // settle.
                if (!bound_error_.empty()) {
                    throw AlpacaException(bound_error_, AlpacaError::DriverException);
                }
                if (lands) settle_.landed(clock_.now());
                break;
            }
        }
        // An AbortSlew, a motion command or a disconnect ends the settle time and so this wait.
        while (settle_.active(clock_.now())) {
            sleep_in_session_locked(lock, std::chrono::milliseconds(250));
        }
    }

    // open-astro#1414, decision 0009: a mount that stops answering while its adapter stays plugged in (mount
    // unpowered, cable pulled at the mount) latches a fault in util::PolledState after kLinkFaultThreshold failed
    // poll probes in a row: Connected stays true, and reads throw DriverException with the fault instead of serving
    // the frame. A fault, or a frame no probe refreshed, standing for util::kLinkStalenessBound is a lost link:
    // declare_poll_loss() has the wrapper record it and close the port as for a pulled adapter (#1241), so Connected
    // reads false and calls throw NotConnected. Only the client's Connect relinks. The poll keeps asking while
    // faulted, so one good probe clears the fault. Control-path reads (a command's :GU#, the synchronous slew's end
    // read, the connect's seed) feed no latch (#2495): only the probe does. Time is the task clock.
    bool link_faulted() const { return !polled_.fault().empty(); }

    // A read that answers from the frame or the driver's own state (the
    // position and status getters, the site, UTCDate, SiderealTime,
    // DestinationSideOfPier, DoesRefraction, IsPulseGuiding and Slewing's
    // pending Park/FindHome and grace answers) throws the latched fault
    // (decision 0009 rule 1), one text for all of them (#1658 review).
    void throw_if_faulted_locked() const {
        const std::string fault = polled_.fault();
        if (!fault.empty()) {
            throw AlpacaException("OnStep mount communications compromised: " + fault, AlpacaError::DriverException);
        }
    }

    // A read that found the link gone.
    static bool is_link_lost(const std::exception& ex) {
        const auto* alpaca = dynamic_cast<const AlpacaException*>(&ex);
        return alpaca != nullptr && alpaca->error_code() == AlpacaError::NotConnected;
    }

    // Decision 0009 rule 1: while the fault is latched, writes throw as reads
    // do. Blind commands cannot fail on a healthy fd, so without this a
    // Tracking, Unpark or a slew would report success to a mount that is
    // not listening. AbortSlew and MoveAxis(axis, 0) send their stops first
    // and call this after, so the stop is still tried (#1414). The poll's
    // probes, not a write, find the loss bound (#2495).
    void refuse_while_faulted_locked(const char* what) const {
        const std::string fault = polled_.fault();
        if (!fault.empty()) {
            throw AlpacaException(std::string(what) + ": OnStep mount communications compromised: " + fault,
                                  AlpacaError::DriverException);
        }
    }

    // ── Snapshot-served state (decision 0010, OnStep adoption, #1783) ──────────

    // The frame's status, for the control paths: default (idle, not parked) before any :GU# answered. Takes only
    // the snapshot's own mutex.
    MountStatus frame_status_locked() const {
        const auto reading = polled_.read();
        return reading && reading->value.status_known ? reading->value.status : MountStatus{};
    }

    // Write-through of a status the driver now knows (a command's effect). The write drops a poll tick in flight
    // (decision 0010 point 4) and leaves measured_at alone. With no frame held it is not kept: the next tick
    // measures the mount. A write that ends a motion the frame showed owes the next tick an Alt/Az read, as
    // note_status_read_locked() does.
    template <typename Apply>
    void write_status_locked(Apply&& apply) const {
        // Named, not inline: GCC's gcov reports an argument lambda's opening line as never run.
        const auto write = [&apply](PolledFrame& frame) {
            const bool moving = moving_or_parking(frame.status);
            apply(frame.status);
            if (moving && !moving_or_parking(frame.status)) {
                frame.altaz_owed = true;
            }
        };
        polled_.write(write);
    }

    // A write that changed what the mount's position means (a pulse, a MoveAxis start, the stops): the tick in
    // flight sampled before it and is dropped; the next tick measures.
    void drop_poll_in_flight_locked() const {
        polled_.write([](PolledFrame&) {});
    }

    // A :GU# a control path read (decision 0010: control paths keep their direct reads and write through). A
    // status equal to the frame's is not written, so a control loop that re-reads :GU# (the synchronous slew,
    // the Park/FindHome settle) does not drop every poll tick and freeze the position. `counts_for_move`: a read
    // after the last MoveAxis start, which may end it (#1378).
    void note_status_read_locked(const MountStatus& status, bool counts_for_move) const {
        note_status_seen_locked(status);
        note_motion_end_locked(status);  // #2296: a status equal to the frame's can still be the first after a start
        if (counts_for_move) {
            note_status_measured_locked(status);
        }
        const auto held = polled_.read();
        if (held && held->value.status_known && same_status(held->value.status, status)) {
            return;
        }
        polled_.write([&status](PolledFrame& frame) {
            // The write may end a motion this frame's Alt/Az were read during: the poll's own end-of-motion read
            // would no longer see it, so the next tick owes the read.
            if (frame.status_known && moving_or_parking(frame.status) && !moving_or_parking(status)) {
                frame.altaz_owed = true;
            }
            frame.status = status;
            frame.status_known = true;
        });
    }

    // Every status the driver learns, from the poll or a control-path read, updates the mount settings it keeps
    // (decision 0010 OnStep row, #2214): the mount type, and on OnStepX the rate letter while compensation shows it.
    // OnStepX never shows the King letter 'k': Status.command.cpp (10.23a and 10.30e alike) emits it only when
    // fequal(siderealToHz(trackingRate), 60.136F), a difference under SmallestFloat (0.0000005F), but trackingRate is
    // a float and converts back to 60.1359978 Hz, 3.8e-6 off. So a frame with no letter can be sidereal or King, and
    // a known King rate stays until a :GT# read (the poll's, or a rate offset write's) says otherwise. The lunar '('
    // and solar 'O' letters do show, and replace it at once.
    void note_status_seen_locked(const MountStatus& status) const {
        mount_type_seen_ = status.mount_type;
        if (onstepx_ && !status.tracking_compensation && !(status.tracking_rate == 0 && tracking_rate_known_ == 3)) {
            tracking_rate_known_ = status.tracking_rate;
        }
    }

    // A :GU# measured after the last MoveAxis start reached the frame (#1378).
    void note_status_measured_locked(const MountStatus& status) const {
        note_status_seen_locked(status);
        status_read_since_move_ = true;
        if (status.is_guide_active && !status.is_pulse_guide_active) {
            firmware_reports_guide_move_ = true;
        }
    }

    // Control path: :GU# now, written through. A failed read feeds no fault latch (#2495); it throws when the link
    // went, a fault is latched or the frame knows no status, and is otherwise not reported, as the status cache was
    // served before #1783 (#1414). Caller holds the operation lock.
    void refresh_status_locked() const {
        try {
            const MountStatus status = wire().get_status();
            if (!status.is_slewing) {
                slew_hold_.clear();  // landed: a reading with no GOTO (decision 0022 rules 2, 3)
            } else if (goto_target_) {
                goto_seen_slewing_ = true;  // the GOTO ran: its end is judged (#2406)
            }
            note_status_read_locked(status, true);
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            throw_if_faulted_locked();
            const auto reading = polled_.read();
            if (!reading || !reading->value.status_known) {
                throw;
            }
        }
    }

    // The frame a getter serves, or the refusal that applies: NotConnected (the caller checked), a latched fault
    // (DriverException, Connected stays true), or no frame yet (PolledState::served(); a connected driver always has
    // one: the connect publishes its seed before Connected). A frame past kSnapshotMaxAge is served as it is: stale is
    // not lost (decision 0010 rule 6).
    PolledFrame served_frame_locked() const {
        throw_if_faulted_locked();
        return polled_.served().value;  // NotConnected once the frame is util::kLinkStalenessBound old
    }

    MountStatus served_status_locked() const {
        const PolledFrame frame = served_frame_locked();
        if (!frame.status_known) {
            throw AlpacaException("OnStep mount status is not available: the mount has not answered :GU#",
                                  AlpacaError::DriverException);
        }
        return frame.status;
    }

    Position served_position_locked() const {
        const PolledFrame frame = served_frame_locked();
        if (!frame.equatorial_known) {
            throw AlpacaException("OnStep mount position is not available: the mount has not answered :GRa#/:GDe#",
                                  AlpacaError::DriverException);
        }
        return Position{frame.ra_hours, frame.dec_degrees};
    }

    AltAz served_altaz_locked() const {
        const PolledFrame frame = served_frame_locked();
        if (!frame.altaz_known) {
            throw AlpacaException("OnStep mount Alt/Az is not available: the mount has not answered :GA#/:GZ#",
                                  AlpacaError::DriverException);
        }
        return AltAz{frame.alt_degrees, frame.az_degrees};
    }

    // ── The rate-offset position model (#2241) ─────────────────────────────────────────────────────────────────

    bool rate_offsets_set_locked() const { return rate_offset_ra_arcsec_ != 0.0 || rate_offset_dec_arcsec_ != 0.0; }

    // Whether the model may run for `frame` at `now`: firmware that applies a client-set offset at once only
    // (rate_offsets_settable_, #3815); a frame that says the mount tracks and is not
    // slewing, pulse guiding, moving an axis ('g'), homing, parking or parked; none of the driver's own motion the
    // frame may not show yet (a MoveAxis, the slew grace, a pending Park or FindHome, a pulse); and, while an offset is
    // set, TrackingRate sidereal (ITelescopeV4: the offsets read 0 on another rate, and the model has no lunar, solar
    // or King term). Caller holds mutex_.
    bool offset_model_allowed_locked(const PolledFrame& frame, util::TaskClock::clock::time_point now) const {
        if (!rate_offsets_settable_ || !frame.status_known || !frame.equatorial_known) {
            return false;
        }
        const MountStatus& status = frame.status;
        if (!status.is_tracking || status.is_slewing || status.is_pulse_guide_active || status.is_guide_active ||
            status.is_homing || status.is_parking || status.is_parked) {
            return false;
        }
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1] || slew_hold_.active(now) || park_home_request_ ||
            pulse_hold_[0].active(now) || pulse_hold_[1].active(now)) {
            return false;
        }
        return !rate_offsets_set_locked() || tracking_rate_known_ == 0;
    }

    // The model's position now, when it is served: anchored, inside kOffsetModelHold, allowed for the held frame, and
    // that frame no older than kSnapshotMaxAge. Past that bound the link has stalled and the frame is served as it is
    // (decision 0010 rule 6), never a position extrapolated from a dead link. Snapshot data and driver state only, no
    // I/O (decision 0010 rule 1, decision 0016). Caller holds mutex_.
    std::optional<Position> offset_model_position_locked() const {
        const auto& anchor = offset_model_.anchor();
        if (!anchor) {
            return std::nullopt;
        }
        const auto reading = polled_.read();
        const auto now = clock_.now();
        if (!reading || reading->stale || now - anchor->at >= kOffsetModelHold ||
            !offset_model_allowed_locked(reading->value, now)) {
            return std::nullopt;
        }
        return offset_model_position(*anchor, rate_offset_ra_arcsec_, rate_offset_dec_arcsec_, now);
    }

    // What RightAscension and Declination serve: the frame's refusals first (a latched fault, no frame, no position
    // read), then the model while it runs, else the frame as read.
    Position served_sky_position_locked() const {
        const Position frame = served_position_locked();
        return offset_model_position_locked().value_or(frame);
    }

    // Before a stored offset changes: the model re-anchors at now on the position under the old offsets, the model
    // when it is served, else the held frame's measurement carried forward from its read (a frame no older than
    // kSnapshotMaxAge), so a new rate never applies to the time before it. In a state the model does not run in, the
    // anchor is dropped and the next poll's measurement starts it. Caller holds mutex_.
    void reanchor_offset_model_locked() const {
        // Each way out makes now the floor: a tick that sampled before this change never anchors, keeps or drops
        // the model.
        const auto now = clock_.now();
        if (const auto model = offset_model_position_locked()) {
            offset_model_.reanchor(now, OffsetAnchor{model->ra_hours, model->dec_degrees, now});
            return;
        }
        const auto reading = polled_.read();
        if (!reading || reading->stale || !offset_model_allowed_locked(reading->value, now)) {
            offset_model_.reanchor(now, std::nullopt);
            return;
        }
        const PolledFrame& frame = reading->value;
        const OffsetAnchor measured{frame.ra_hours, frame.dec_degrees, frame.position_at};
        const Position position = offset_model_position(measured, rate_offset_ra_arcsec_, rate_offset_dec_arcsec_, now);
        offset_model_.reanchor(now, OffsetAnchor{position.ra_hours, position.dec_degrees, now});
    }

    // A sync: a running offset goes on from the synced position. Caller holds mutex_.
    void anchor_offset_model_at_sync_locked(double ra, double dec) const {
        const auto reading = polled_.read();
        const auto now = clock_.now();
        if (rate_offsets_set_locked() && reading && offset_model_allowed_locked(reading->value, now)) {
            offset_model_.reanchor(now, OffsetAnchor{ra, dec, now});
        } else {
            offset_model_.reanchor(now, std::nullopt);
        }
    }

    // A command that moves the mount on its own (a GOTO, a park or home, a MoveAxis start or stop, a pulse, the
    // stops) or turns Tracking: the model stops, and the next frame measured after the command that it may run for
    // anchors it again (a tick that sampled before it does not). Caller holds mutex_.
    void drop_offset_model_locked() const { offset_model_.drop(clock_.now()); }

    // A frame the poll (or the synchronous slew's end read) has just published: the guard. A frame whose :GRa#/:GDe#
    // read is older than the model's last driver-side change (the model's floor: a re-anchor before an offset
    // change, a sync, a drop) changes nothing: it predates what the driver knows, so it neither ends the hold of a
    // position whose offsets went to zero nor anchors under offsets the mount did not run then. Otherwise, with no
    // offset set, or in a state the model does not run in, or a frame sampled before a pulse was over, the model
    // stops; the first frame in a state it runs in anchors it; one kOffsetModelHold or more after the anchor
    // re-anchors on the measurement; and one that disagrees with the model at its read by more than
    // kOffsetModelGuardArcsec on either axis re-anchors on the measurement. Caller holds mutex_.
    void adopt_offset_model_frame_locked(const PolledFrame& frame) const {
        if (offset_model_.predates(frame.position_at)) {
            return;
        }
        const bool after_pulses = !pulse_hold_[0].active(frame.sampled_at - kPulseGuideSettle) &&
                                  !pulse_hold_[1].active(frame.sampled_at - kPulseGuideSettle);
        if (!rate_offsets_set_locked() || !after_pulses || !offset_model_allowed_locked(frame, clock_.now())) {
            offset_model_.stop();
            return;
        }
        const OffsetAnchor measured{frame.ra_hours, frame.dec_degrees, frame.position_at};
        const auto& anchor = offset_model_.anchor();
        if (!anchor) {
            offset_model_.anchor_on(measured);
            return;
        }
        if (frame.position_at - anchor->at >= kOffsetModelHold) {
            offset_model_.anchor_on(measured);
            return;
        }
        const Position model =
            offset_model_position(*anchor, rate_offset_ra_arcsec_, rate_offset_dec_arcsec_, frame.position_at);
        if (offset_model_disagrees(model, frame.ra_hours, frame.dec_degrees)) {
            ALPACA_LOG_DEBUG("OnStep", "Rate-offset model re-anchored: the mount is more than 2 arcsec from it");
            offset_model_.anchor_on(measured);
        }
    }

    // Decision 0010 rule 5: DeviceState's TimeStamp is when the poll measured. Task-clock age; takes only the
    // snapshot's own mutex.
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return polled_.age(); }

    // One mount sample: :GU# first, so a frame that says "not slewing" carries a position read after the stop,
    // then :GRa#/:GDe#, and with `full`, or when this frame is the first to show a motion ended (or a control path's
    // :GU# showed it first: PolledFrame::altaz_owed), :GA#/:GZ#: a
    // non-full tick that copied Alt/Az from a mid-motion frame would serve "not slewing" beside it until the next full
    // tick (a motion ends while the previous frame showed it and this one does not: a GOTO, park, home, MoveAxis).
    // Throws at the first failed exchange of the mandatory part
    // (a tick on a dead link waits out one timeout); a failed Alt/Az read keeps the previous value. Caller holds
    // the operation lock.
    PolledFrame sample_locked(const PolledFrame& previous, bool full) const {
        const Wire protocol = wire();
        PolledFrame frame = previous;
        frame.altaz_read_now = false;
        frame.sampled_at = clock_.now();
        frame.sample_seq = ++sample_seq_;
        frame.status = protocol.get_status();
        frame.status_known = true;
        const auto position_asked = clock_.now();
        const Position position = protocol.get_position();
        frame.position_at = position_asked + (clock_.now() - position_asked) / 2;
        frame.ra_hours = position.ra_hours;
        frame.dec_degrees = position.dec_degrees;
        frame.equatorial_known = true;
        const bool altaz_due =
            full || previous.altaz_owed || (moving_or_parking(previous.status) && !moving_or_parking(frame.status));
        if (altaz_due) {
            try {
                const AltAz altaz = protocol.get_alt_az();
                frame.alt_degrees = altaz.altitude_degrees;
                frame.az_degrees = altaz.azimuth_degrees;
                frame.altaz_known = true;
                frame.altaz_owed = false;
                frame.altaz_read_now = true;
            } catch (const std::exception& ex) {
                if (is_link_lost(ex)) {
                    throw;
                }
                ALPACA_LOG_WARN("OnStep", std::string("Alt/Az read failed; the last value is kept: ") + ex.what());
            }
        }
        return frame;
    }

    // Where a control path ends a motion (the synchronous slew) or a sync moved the pointing (#3624): reads the mount
    // now and publishes a full frame through the module (PolledState::begin_poll() and publish()), so Slewing false is
    // never served beside a position from mid-motion, and Alt/Az follow a sync at once. A failed read keeps the last
    // values served and feeds no fault latch (#2495): the poll's probes judge the link. Only a lost link is reported.
    // `what` names the read in the log. Caller holds the operation lock.
    void publish_measurement_locked(const char* what = "End-of-slew") const {
        const auto token = polled_.begin_poll();
        const auto previous = polled_.read();
        try {
            const PolledFrame frame = sample_locked(previous ? previous->value : PolledFrame{}, true);
            if (publish_sample_locked(token, frame)) {
                note_status_measured_locked(frame.status);
                adopt_offset_model_frame_locked(frame);
            }
        } catch (const std::exception& ex) {
            if (is_link_lost(ex)) {
                throw;
            }
            ALPACA_LOG_WARN("OnStep", std::string(what) + " read failed; the last values stay served: " + ex.what());
        }
    }

    // The first frame, at the end of a connect, so the getters have an answer, status flags included, the
    // moment Connect returns; PolledState::start() then sends nothing for its first probe. Each read on its own, as
    // the cache warm-up did: a mount that answers none leaves a frame with nothing known (the getters refuse it until
    // a tick answers), and a failure feeds no fault latch (#2495): the poll's probes do. The mount's site is read
    // here too while the config did not set it. A link lost meanwhile is not one of these: the connect checks for it
    // after the seed and fails (#1895).
    void seed_snapshot_locked() {
        const Wire protocol = wire();
        const auto token = polled_.begin_poll();
        PolledFrame frame;
        frame.sampled_at = clock_.now();
        frame.sample_seq = ++sample_seq_;
        const auto read = [](const std::function<void()>& exchange) {
            try {
                exchange();
            } catch (const std::exception& ex) {
                ALPACA_LOG_WARN("OnStep", std::string("Connect read failed; the poll asks again: ") + ex.what());
            }
        };
        read([&] {
            frame.status = protocol.get_status();
            frame.status_known = true;
        });
        read([&] {
            const auto position_asked = clock_.now();
            const Position position = protocol.get_position();
            frame.position_at = position_asked + (clock_.now() - position_asked) / 2;
            frame.ra_hours = position.ra_hours;
            frame.dec_degrees = position.dec_degrees;
            frame.equatorial_known = true;
        });
        try {
            ensure_site_info_cached_locked();
        } catch (...) {  // NOLINT(bugprone-empty-catch): the connect still succeeds; the poll retries it
        }
        read([&] {
            const AltAz altaz = protocol.get_alt_az();
            frame.alt_degrees = altaz.altitude_degrees;
            frame.az_degrees = altaz.azimuth_degrees;
            frame.altaz_known = true;
        });
        polled_.publish(token, frame);
        if (frame.status_known) {
            note_status_measured_locked(frame.status);
        }
    }

    // PolledState's probe (decision 0010 rule 7, #2495), on the poll thread with no driver lock held, or on a test
    // seam's thread. Each tick publishes its own frame (poll_tick()) and returns nullopt, so the module counts the
    // reply and publishes nothing over it; a failed sample throws, which the module counts toward the fault. The
    // first call after a connect is the seed's: the connect already published that frame.
    std::optional<PolledFrame> probe() {
        if (skip_next_probe_.exchange(false)) {
            return std::nullopt;
        }
        const std::optional<int> forced = forced_poll_tick();
        const int tick = forced.value_or(next_poll_tick_);
        if (!forced) {
            ++next_poll_tick_;
        }
        poll_tick([this, seam = forced.has_value()] { return !seam && poll_cancelled_.load(); }, tick);
        return std::nullopt;
    }

    // One poll tick, the probe's or the pulse-end measurement's. Its exchanges hold the operation lock, like a
    // command's, so they never land inside a command's sequence (:hC# then :GE#), and mutex_ is dropped for each one
    // (decision 0016); the frame is published under mutex_ alone through PolledState::publish(), so a client write
    // between the sample and the publish drops it (decision 0010 point 4), and the status note and the rate-offset
    // model take only a frame whose publish took. The tick ends at its first failed exchange, which it throws; a lost
    // link, one its own stops found included (lose_link_if_gone_locked()), is reported to the module first
    // (PolledState::lose_link(), decision 0009 rule 2a). It returns with nothing done when the connection is gone or
    // `stopped()` (a cancel, decision 0006 rule 6).
    template <typename Stopped>
    void poll_tick(const Stopped& stopped, int tick) {
        // A stop a GOTO bound or a far miss sent here is checked (#2698).
        const AbortVerifyStarter start_abort_verify_after{*this};
        const bool full = tick % kSlowPollEvery == 0;
        util::PolledState<PolledFrame>::Token token{};
        PolledFrame frame;
        {
            StateLock lock(lock_gate_);
            if (!connected_.load() || !published_connected_.load() || stopped()) {
                return;
            }
            if (!link_alive()) {
                polled_.lose_link();
                throw AlpacaException("OnStep link lost", AlpacaError::NotConnected);
            }
            token = polled_.begin_poll();
            const auto previous = polled_.read();
            try {
                frame = sample_locked(previous ? previous->value : PolledFrame{}, full);
            } catch (const std::exception& ex) {
                if (stopped()) {
                    return;  // superseded or cancelled mid-sample: no verdict, restore or site read
                }
                if (is_link_lost(ex)) {
                    polled_.lose_link();
                } else {
                    check_goto_bound_unread_locked();  // #2406: a failed :GU# still enforces the GOTO's bound
                    (void)lose_link_if_gone_locked();  // ... and its stops may find the link gone
                }
                throw;
            }
            if (stopped()) {
                return;
            }
            relink_stop_.note_poll(shows_motion(frame.status), {frame.ra_hours, frame.dec_degrees}, frame.sampled_at);
            try {
                finish_slew_if_ended_locked(frame);
                check_motion_bounds_locked(frame.status);
                if (full && !site_known_locked()) {
                    ensure_site_info_cached_locked(/*probe_answered=*/true);  // one the connect could not read (#1783)
                }
            } catch (const std::exception& ex) {
                if (is_link_lost(ex)) {
                    polled_.lose_link();
                    throw;
                }
            }
            if (lose_link_if_gone_locked()) {
                throw AlpacaException("OnStep link lost", AlpacaError::NotConnected);  // no frame past the loss
            }
            if (stopped()) {
                return;  // cancelled: no rate reads
            }
            try {
                refresh_rate_state_locked(frame.status, full);
            } catch (const std::exception& ex) {
                if (is_link_lost(ex)) {
                    polled_.lose_link();
                    throw;
                }
            }
            // The pier-side settings follow a change made at a handset (#2179). Any failure but a lost link keeps
            // the previous ones.
            if (stopped()) {
                return;
            }
            if (onstepx_ && tick > 0 && tick % kPierSettingsEvery == 0) {
                try {
                    refresh_pier_settings_locked(/*at_connect=*/false);
                } catch (const std::exception& ex) {
                    if (is_link_lost(ex)) {
                        polled_.lose_link();
                        throw;
                    }
                }
            }
        }
        seams_.status_poll_after_sample();
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (!connected_.load() || stopped()) {
            return;
        }
        if (publish_sample_locked(token, frame)) {
            note_status_measured_locked(frame.status);
            adopt_offset_model_frame_locked(frame);
        }
    }

    // The stops a tick sends itself (a GOTO past its bound or a far miss, stop_goto_locked()) swallow the NotConnected
    // of a link they find gone: send_stops_locked() only logs each failure. So after them the tick asks the link
    // (no I/O) and reports a loss to the module at once (PolledState::lose_link(), decision 0009 rule 2a): the tick
    // still counts as a failed probe, but the poll ends after it instead of publishing a frame or finding the loss a
    // period later. True when the link is gone.
    bool lose_link_if_gone_locked() {
        if (link_alive()) {
            return false;
        }
        polled_.lose_link();
        return true;
    }

    // The regular tick, the pulse-end tick and the synchronous slew's end read all publish under mutex_, the ticks
    // after the operation lock is released, so they can publish out of the order they sampled in. A sample older
    // than the held frame's is skipped; a newer one in flight is left to publish (decision 0010: a client write
    // after its begin_poll() still drops it).
    bool publish_sample_locked(util::PolledState<PolledFrame>::Token token, const PolledFrame& frame) const {
        const auto held = polled_.read();
        if (held && frame.sample_seq < held->value.sample_seq) {
            return false;
        }
        return polled_.publish(token, frame);
    }

    // The tracking restore a coordinate slew owes (#1230), on the first tick frame that shows no GOTO (inside the
    // hold window too, decision 0022 rule 3): before #1783 a Slewing read sent it, as a single read that waited for the
    // operation lock. It is not decided during a MoveAxis (a 4.x mount refuses :ST mid-move), nor while a Park or
    // FindHome is pending: one refused "in motion" and retried in the park_home_ body ends with tracking off, so a
    // restore sent between its tries would only be undone (#1743 review). The tick holds the operation lock, so no
    // command lands between its :GU# and the restore. A frame that shows no GOTO ends the slew; the hold window is not
    // read (decision 0022 rule 3). A frame cannot predate the :MS# answer: the tick holds the operation lock that :MS#
    // is sent under, and the dispatch write-through shows the GOTO until a later frame replaces it.
    void finish_slew_if_ended_locked(PolledFrame& frame) const {
        // #2296: first, so a slew the mount stopped owes no restore; the frame's position judges a stop code.
        note_motion_end_locked(frame.status, frame.equatorial_known
                                                 ? std::optional<Position>(Position{frame.ra_hours, frame.dec_degrees})
                                                 : std::nullopt);
        if (frame.status.is_slewing) {
            // A home on a mount without switches runs as a GOTO and shows both (10.30h Home.cpp l.137-139): it ends
            // this GOTO (a frame with no GOTO is judged, and so tested, in judge_landing_locked()).
            end_goto_for_other_home_locked(frame.status);
            goto_seen_slewing_ = goto_seen_slewing_ || goto_target_.has_value();  // its end is judged (#2406)
            return;
        }
        slew_hold_.clear();  // landed: a frame with no GOTO (decision 0022 rules 2, 3)
        const bool lands = goto_unlanded_locked();
        goto_running_ = false;
        judge_landing_locked(frame);  // a far miss stops the mount and gives up the restore (#2406)
        finish_slew_tracking_in_frame_locked(frame);
        // Not for a GOTO that failed, one that another motion runs over, or one an Alt/Az correction follows.
        if (lands && !frame.status.is_slewing && bound_error_.empty() && !motion_error_ && !manual_axis_slewing_[0] &&
            !manual_axis_slewing_[1] && !park_home_request_) {
            settle_.landed(clock_.now());
        }
    }

    void finish_slew_tracking_in_frame_locked(PolledFrame& frame) const {
        if ((!tracking_before_slew_ && !untrack_after_slew_) || manual_axis_slewing_[0] || manual_axis_slewing_[1] ||
            park_home_request_) {
            return;
        }
        bool correction_started = false;
        // The poll's end frame read Alt/Az on this tick when it is the first to show the motion ended
        // (sample_locked()).
        const std::optional<AltAz> frame_alt_az =
            frame.altaz_read_now ? std::optional(AltAz{frame.alt_degrees, frame.az_degrees}) : std::nullopt;
        if (const auto tracking =
                finish_slew_tracking_locked(frame.status.is_tracking, correction_started, frame_alt_az)) {
            frame.status.is_tracking = *tracking;
        }
        if (correction_started) {
            // Set in the frame itself: a write-through would drop this frame (decision 0010).
            frame.status.is_slewing = true;
        }
    }

    // #2406: the bound the status poll enforces on each frame, under the operation lock its :GU# took: a GOTO past
    // the GOTO bound is stopped. The bound outlives a frame that shows no GOTO: the mount may start the GOTO only after
    // that frame. It ends at its deadline, or with the next motion command.
    void check_motion_bounds_locked(const MountStatus& status) const {
        if (goto_deadline_ && clock_.now() >= *goto_deadline_) {
            if (status.is_slewing) {
                stop_overdue_goto_locked();
            } else {
                goto_deadline_.reset();
                goto_target_.reset();  // a GOTO never seen running is no longer judged
                goto_first_stop_code_ = 0;
            }
        }
    }

    // #2406: a GOTO of this driver has not landed: no frame has shown it end yet, or a :GU# showed it running and
    // its end is not judged yet.
    bool goto_unlanded_locked() const { return goto_running_ || goto_seen_slewing_; }

    // #2406: a tick whose :GU# failed still enforces the bound of a GOTO not judged landed (one no frame has seen
    // run may start late): the mount may still be running it, so the stops go out.
    void check_goto_bound_unread_locked() const {
        if ((goto_target_ || goto_unlanded_locked()) && goto_deadline_ && clock_.now() >= *goto_deadline_) {
            stop_overdue_goto_locked();
        }
    }

    // #2406 (#2396 AB-7): `frame` shows no GOTO, and its position was read after that :GU#. A GOTO that ended more
    // than util::kLandingFarMissArcsec from its target did not land: it is stopped, and Slewing
    // raises it. One frame is taken as still, without util::LandingGate's stillness pair.
    // Only a GOTO a :GU# has shown running is judged: a frame from before the mount started it holds the position
    // before the slew. A GOTO never seen running is left to the GOTO bound.
    // #3756: a GOTO sent with tracking off (SlewToAltAz) that ends with tracking still off held its target's hour
    // angle, not its RA, so its target RA is advanced by the sidereal time from the :MS# to the frame's sample, as
    // watched_goto_landed_locked() does; otherwise a slew longer than about 40 s reads as a far miss. A frame that
    // shows tracking keeps the RA: OnStepX turns tracking on for the first GOTO after a boot or a home reset
    // (Goto.cpp, firstGoto), and that GOTO lands on its RA, 0.1-0.2 degrees from the Alt/Az on a long slew; the driver
    // stops that tracking afterwards and sends one correcting GOTO (finish_slew_tracking_locked()), so this frame is
    // judged first, and the correction is judged on its own, in hour angle. A Tracking write that changes the tracking
    // during the GOTO leaves it unjudged; one that changes nothing keeps the check (set_tracking()).
    // OnStepX 10.30h: :GU# sends 'N' only at goTo.state == GS_NONE (Status.command.cpp:42), which Goto::poll() sets
    // (Goto.cpp:712) only once !mount.isSlewing() (Goto.cpp:632), and an axis slews while its autoRate is set
    // (Axis.cpp:524). So one frame with no GOTO means both axes have stopped (OnStep 4.x unchecked).
    void judge_landing_locked(const PolledFrame& frame) const {
        if (end_goto_for_other_home_locked(frame.status) || !goto_target_ || !goto_seen_slewing_ ||
            frame.status.is_slewing || !frame.equatorial_known) {
            return;
        }
        util::MountPosition target = *goto_target_;
        if (goto_fixed_hour_angle_ && !frame.status.is_tracking) {
            target.ra_hours += fixed_hour_angle_ra_drift_hours(goto_commanded_at_, frame.sampled_at);
        }
        goto_target_.reset();
        const int first_stop_code = std::exchange(goto_first_stop_code_, 0);
        goto_seen_slewing_ = false;
        const double miss = util::landing_miss_arcsec({frame.ra_hours, frame.dec_degrees}, target);
        if (miss <= util::kLandingFarMissArcsec) {
            return;
        }
        char text[160];
        std::snprintf(text, sizeof(text), "The GOTO ended %.0f arcsec from its target", miss);
        std::string why = text;
        // An end frame with no code, after a status showed one: the stop's cause (a limit that closed before the end).
        if (limit_stop_reason(frame.status.general_error) == nullptr && first_stop_code != 0) {
            why += stop_code_suffix(first_stop_code, limit_stop_reason(first_stop_code));
        }
        stop_goto_locked(why);
    }

    // ── The AbortSlew stop check (#2406, #2698) ─────────────────────────────────────────────────────────────────
    // A stop that went out (AbortSlew's, or the one a GOTO bound or a far miss sent) is not a stopped mount, so the
    // stop check follows it on its own slot (abort_verify_), through util::run_verified_stop(). Under mutex_ a stop
    // only notes the request; the caller starts the check with no driver lock held (AbortVerifyStarter, decision
    // 0006 rule 4). The next motion command, a disconnect or a lost link ends it.

    // `stops_went_out` false (a stop the driver sent itself failed): the check verifies nothing before its resend went
    // out (#3905).
    void request_abort_verify_locked(bool stops_went_out = true) const {
        abort_verify_stops_went_out_ = stops_went_out;
        abort_verify_pending_.store(true);
    }

    // Every motion command (and a connect) ends the check of an older stop (begin_motion_command_locked()): the epoch
    // a body owns moves on, so a body started late, or one cancelled while it waited for the lock, owns nothing.
    // cancel() never blocks, so mutex_ may be held (rule 10). The stop stays unverified (relink_stop_).
    void end_abort_verify_locked() const {
        abort_verify_pending_.store(false);
        ++abort_verify_epoch_;
        abort_verify_.cancel();
    }

    // Under mutex_: keeps why a stop is not verified, behind the failure that is stored: Slewing reports both, the
    // first cause first (#4146).
    void add_stop_check_error_locked(const std::string& text) const {
        bound_error_ = bound_error_.empty() ? text : bound_error_ + "; " + text;
        ALPACA_LOG_ERROR("OnStep", bound_error_);
    }

    // #4146: a check that did not start verified nothing, so Slewing raises it until the next motion command or a
    // reconnect, and the stop stays owed (relink_stop_). Nothing for a stop that a newer command or a disconnect
    // replaced.
    void fail_abort_verify_start(std::uint64_t epoch, const std::string& what) const noexcept {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (!connected_ || abort_verify_epoch_ != epoch) return;
        add_stop_check_error_locked("The stop is not verified, the stop check did not start: " + what);
    }

    // Starts the stop check a locked stop asked for. Call with no driver lock held.
    void start_pending_abort_verify() const noexcept {
        // Held across the pending read and abort_verify_.start() so a newer stop's start cannot run first and then
        // be replaced by this older one (issue #4057).
        const std::lock_guard<std::mutex> start_lock(abort_verify_start_mutex_);
        if (!abort_verify_pending_.load()) return;
        std::uint64_t epoch = 0;
        bool stops_went_out = true;
        {
            // No driver lock is held, so the StateLock cannot find this thread's lock table full (its only throw).
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (!abort_verify_pending_.exchange(false) || !connected_) return;
            epoch = abort_verify_epoch_;
            stops_went_out = abort_verify_stops_went_out_;
        }
        try {
            seams_.abort_verify("before_start");
            abort_verify_.start([this, epoch, stops_went_out](util::OperationContext& ctx) {
                run_abort_verify(ctx, epoch, stops_went_out);
            });
        } catch (const std::exception& ex) {
            fail_abort_verify_start(epoch, ex.what());
        } catch (...) {
            fail_abort_verify_start(epoch, "unknown exception");
        }
    }

    // Starts the pending stop check when a scope that held the driver locks has ended.
    struct AbortVerifyStarter {
        const OnStepTelescopeDriver& driver;
        ~AbortVerifyStarter() { driver.start_pending_abort_verify(); }
    };

    // The body of the stop check: the caller already sent the stops, so the first send_stop is skipped (it counts as
    // failed when one of them was not sent, util::caller_sent_first_stop()). Every
    // util::kStopVerifyPollInterval it reads :GU# and the position; the stop is verified when :GU# shows no GOTO, home
    // search or guide move (a pulse guide is not motion) and two position reads util::kStillSampleSpacing apart agree.
    // AbortSlew's stops go out again when a round ends unverified, util::kStopResendRounds stops in all. One that never
    // verifies appends util::kStopNotVerifiedText to bound_error_, so a GOTO its bound stopped still says so.
    // Every hook takes the operation lock for its own exchange only (decision 0016) and sends nothing once the check
    // is cancelled or its `epoch` is over (decision 0006 rule 6). A body that owns nothing never cancels the slot:
    // cancel() would reach a newer body.
    void run_abort_verify(util::OperationContext& ctx, std::uint64_t epoch, bool stops_went_out) const {
        seams_.abort_verify("body_start");
        const auto owns_locked = [&] {
            return connected_ && link_alive() && ctx.stop_reason() == util::StopReason::None &&
                   abort_verify_epoch_ == epoch;
        };
        bool first_call = true;
        bool seen_moving = false;
        const auto log_resend_failure = [](const char* what, const std::string& error) {
            ALPACA_LOG_ERROR("OnStep", std::string("AbortSlew re-send failed (") + what + "): " + error);
        };
        try {
            // The hooks are built in the call: no named local whose cleanup only an exception reaches (#2885).
            if (util::run_verified_stop(
                    ctx, clock_,
                    util::StopVerifyHooks{
                        .send_stop =
                            [&] {
                                if (util::caller_sent_first_stop(first_call, stops_went_out)) return;
                                StateLock lock(lock_gate_);
                                if (!owns_locked()) return;
                                ALPACA_LOG_WARN("OnStep",
                                                "AbortSlew: the stop is not verified; sending the stops again");
                                const std::string stop_error =
                                    send_stops_locked(true, {0, 1, 2, 3}, log_resend_failure,
                                                      relink_stop_.stop_owed() || seen_moving);  // #4029
                                if (!stop_error.empty()) {
                                    throw AlpacaException(stop_error, AlpacaError::DriverException);
                                }
                            },
                        .read_status = [&]() -> std::optional<util::MotionStatusReading> {
                            seams_.abort_verify("read_status");
                            StateLock lock(lock_gate_);
                            if (!owns_locked()) return std::nullopt;
                            const bool moving = shows_motion(wire().get_status());
                            seen_moving = seen_moving || moving;
                            return util::MotionStatusReading{moving, clock_.now()};
                        },
                        .read_position = [&]() -> std::optional<util::PositionReading> {
                            StateLock lock(lock_gate_);
                            if (!owns_locked()) return std::nullopt;
                            const Position position = wire().get_position();
                            return util::PositionReading{{position.ra_hours, position.dec_degrees}, clock_.now()};
                        }},
                    stop_budget())) {
                ALPACA_LOG_DEBUG("OnStep", "AbortSlew: the stop is verified");
                seams_.abort_verify("verified");
                StateLock lock(lock_gate_, StateLock::Mode::State);
                if (owns_locked()) relink_stop_.stop_sent();
            }
        } catch (const AlpacaException& ex) {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (owns_locked()) add_stop_check_error_locked(ex.what());
        }
    }

    // #2406: a GOTO past its bound (goto_bound_taken_). AbortSlew's stops go out, the stop is checked as after an
    // AbortSlew, and Slewing raises the failure.
    void stop_overdue_goto_locked() const {
        stop_goto_locked("The GOTO did not end within " + std::to_string(goto_bound_taken_.count()) + " s");
    }

    // #2406: a GOTO the driver stops itself (its bound, a far miss): `why` is stored for Slewing with the outcome of
    // the stops. An error is stored before they go out: the exchanges release mutex_, and a reader there must not take
    // the GOTO for landed.
    void stop_goto_locked(const std::string& why) const {
        alt_az_correction_.reset();
        goto_deadline_.reset();
        goto_target_.reset();
        goto_first_stop_code_ = 0;
        goto_running_ = false;
        goto_seen_slewing_ = false;
        slew_hold_.clear();
        tracking_before_slew_ = false;
        const std::string stopped = why + "; the driver stopped it";
        bound_error_ = stopped;
        const std::string stop_error =
            send_stops_locked(true, {0, 1, 2, 3}, [](const char* what, const std::string& error) {
                ALPACA_LOG_ERROR("OnStep", std::string("Stop of a GOTO failed (") + what + "): " + error);
            });
        const std::string outcome = stop_error.empty() ? stopped : why + "; stopping it failed: " + stop_error;
        if (bound_error_ == stopped) bound_error_ = outcome;  // else a disconnect cleared it meanwhile
        ALPACA_LOG_ERROR("OnStep", outcome);
        request_abort_verify_locked(stop_error.empty());
    }

    // #2406: a :MS# (or the SideOfPier flip's :MNe#/:MNw#, `command`) with no digit before its reply timeout may still
    // have started the GOTO, so :Q# goes out (best effort, logged) before the failure is reported. (A thrown exchange
    // gets none: it throws when the command could not be written or the link is lost.)
    void stop_unconfirmed_goto_locked(const char* context, const char* command) const {
        ALPACA_LOG_WARN("OnStep",
                        std::string(context) + ": no " + command + " reply; sending :Q# in case the GOTO started");
        // Named, not inline: GCC's gcov reports an argument lambda's opening line as never run.
        const auto log_stop_failure = [context, command](const char* what, const std::string& error) {
            ALPACA_LOG_ERROR("OnStep", std::string(context) + ": stop after an unanswered " + command + " failed (" +
                                           what + "): " + error);
        };
        (void)send_stops_locked(true, {}, log_stop_failure);
    }

    // Call with no driver lock held (decision 0006 rule 4): the poll and pulse-end bodies take them.
    // poll_cancelled_ stands for the cancel while the bodies are joined, so a probe in its sample gives no verdict.
    void stop_status_poller() {
        poll_cancelled_ = true;
        polled_.stop_and_join();
        pulse_measurement_.cancel_all_and_join();
        poll_started_ = false;
        poll_cancelled_ = false;
    }

    // One tick `wait` from now, the pulse's end plus kPulseGuideSettle, beside the regular cadence: a one-shot
    // measurement slot that publishes through the module (decision 0010 rule 7). It feeds no fault latch: the 1 s
    // probes judge the link. Call with no driver lock held (decision 0006 rule 4).
    void start_pulse_measurement(std::chrono::nanoseconds wait) {
        if (status_poll_paused_for_testing_.load()) {
            return;
        }
        try {
            pulse_measurement_.start([this, wait](util::OperationContext& ctx) {
                if (!ctx.wait_for(wait)) {
                    return;
                }
                try {
                    poll_tick([&ctx] { return ctx.stop_reason() != util::StopReason::None; }, 1);  // :GU#, position
                } catch (const std::exception& ex) {
                    // IsPulseGuiding still ends at kPulseMeasureBound.
                    ALPACA_LOG_DEBUG("OnStep", std::string("Pulse-end measurement failed: ") + ex.what());
                }
            });
        } catch (const std::exception& e) {
            // A burst of PulseGuide calls can cause this (decision 0007 rule 9: INFO); IsPulseGuiding still ends at
            // kPulseMeasureBound and the 1 s ticks go on.
            ALPACA_LOG_INFO("OnStep", std::string("Pulse-end measurement did not start: ") + e.what());
        }
    }

    // Call with no driver lock held (decision 0006 rule 4), at the end of a connect, after the seed. False when the
    // poll did not start (no thread): the connect fails rather than serve its first frame for the whole session
    // (#1895). While the test seam pauses the poll it is not started.
    bool start_status_poller() {
        if (status_poll_paused_for_testing_.load()) {
            return true;
        }
        next_poll_tick_ = 0;
        skip_next_probe_ = true;  // start()'s first probe is the seed the connect published
        const bool started = polled_.start();
        skip_next_probe_ = false;
        poll_started_ = started;
        return started;
    }

    // A connect that cannot finish (#1895) is undone as a Disconnect is: Connected false and the session state
    // cleared under mutex_ before the close, which goes through Wire with mutex_ released (decision 0016 item 4).
    // The caller holds the driver locks and no poll body runs (they were joined with no lock held, decision 0006
    // rule 4). The link's loss stamp stays with the driver (release_link()), so the next Connect still times
    // the outage (#521).
    [[noreturn]] void fail_connect_locked(const std::string& reason) {
        published_connected_ = false;
        connected_ = false;
        reset_session_state_locked();
        wire().release_link();
        throw AlpacaException("Failed to connect to OnStep mount: " + reason);
    }

    // ── Site ───────────────────────────────────────────────────────────────────

    bool site_known_locked() const { return site_latitude_known_ && site_longitude_known_; }

    // `needs_site`: the member is not a site getter but uses the site (#1893).
    std::string site_unknown_message(const char* member, bool needs_site = false) const {
        return std::string(member) + (needs_site ? " needs the site, which" : "") +
               " is not known: the mount's site could not be read" +
               (site_read_error_.empty() ? std::string() : " (" + site_read_error_ + ")") +
               (needs_site ? "; write SiteLatitude and SiteLongitude" : "; write it") +
               ", or set the site in the device config";
    }

    // A member whose answer or motion uses the site (SideOfPier, DestinationSideOfPier, SiderealTime, the Alt/Az
    // slews) refuses while the pair is not known, as the site getters do, instead of using latitude and longitude 0
    // (#1893; decision 0019 rule 2, which this follows for consistency: rule 3 covers controllers that store no site).
    void throw_if_site_unknown_locked(const char* member) const {
        if (!site_known_locked()) {
            throw AlpacaException(site_unknown_message(member, true), AlpacaError::InvalidOperation);
        }
    }

    // Control path (a connect, a site write, the poll): reads :Gt#/:Gg# while
    // the pair is not known, at most every kSiteInfoRetryDelay. Once known it
    // is never read again: the site writes set it themselves. Caller holds the
    // operation lock. `probe_answered`: the poll's probe, whose sample has just
    // answered; PolledState clears a latched fault only once the probe returns,
    // so that fault does not refuse this read (#2495).
    void ensure_site_info_cached_locked(bool probe_answered = false) const {
        if (!connected_) {
            return;
        }
        // While the link fault is latched every read throws it (decision 0009
        // rule 1), and an unread site is not fetched: that fetch would wait out
        // the reply timeout and swallow the failure (#1659).
        if (!probe_answered) {
            throw_if_faulted_locked();
        }
        if (site_known_locked()) {
            return;
        }
        auto now = clock_.now();
        if (last_site_info_attempt_ != std::chrono::steady_clock::time_point::min() &&
            (now - last_site_info_attempt_) < kSiteInfoRetryDelay) {
            return;
        }
        last_site_info_attempt_ = now;
        try {
            SiteInfo info = wire().get_site_info();
            site_latitude_cached_ = info.latitude_degrees;
            site_longitude_cached_ = info.longitude_degrees;
            site_latitude_known_ = true;
            site_longitude_known_ = true;
            site_read_error_.clear();
        } catch (const AlpacaException& ex) {
            if (ex.error_code() == AlpacaError::NotConnected) {
                throw;  // the link is lost: reported, and the state is left alone
            }
            note_site_read_failed_locked(ex.what());
        } catch (const std::exception& ex) {
            note_site_read_failed_locked(ex.what());
        } catch (...) {
            note_site_read_failed_locked("unknown error");
        }
    }

    // A failed :Gt#/:Gg# read is retried by the poll (after
    // kSiteInfoRetryDelay); it is logged once per connect (#1754). Its reason
    // is kept for the site getters' refusal.
    void note_site_read_failed_locked(const char* reason) const {
        site_read_error_ = reason;
        if (!site_read_warned_) {
            site_read_warned_ = true;
            ALPACA_LOG_WARN("OnStep", std::string("Could not read the site from the mount: ") + reason);
        }
    }

    // Body of set_utc_date with the driver locks already held — called from the
    // connect path (sync_time_on_connect_), which holds them; calling the
    // public locking method there would self-deadlock (non-recursive mutex).
    void set_utc_date_locked(std::chrono::system_clock::time_point utc) {
        check_connected();
        const auto client_minus_host = utc - std::chrono::system_clock::now();  // before the write (#409)
        send_mount_time_locked(utc);
        utc_offset_.set(utc, clock_.now());
        mount_clock_unreadable_.reset();
        // The mount now runs on the client's clock and so does the LST above;
        // on a disciplined host say so once (open-astro#409).
        alpacacore::util::ClientUtcWarning::warn_once("OnStep", client_minus_host, client_disagreement_warned_);
    }

    // The :SG#/:SL#/:SC# write of `utc`, with the operation lock held. Publishes nothing.
    void send_mount_time_locked(std::chrono::system_clock::time_point utc) const {
        std::time_t utc_time_t = std::chrono::system_clock::to_time_t(utc);

        // Send UTC itself as the mount's "local" time with a 0 offset: simple, and it skips the firmware's own zone
        // and DST handling. An early hardware run saw a ~85-minute :GS# error with a non-zero offset; it was not
        // reproduced on OnStepX 10.30h (2026-12-28) or on 10.23a (2026-12-29), offset +05 in both write orders, once
        // #4082 made :SG# go first.
        std::tm utc_tm{};
        gmtime_r(&utc_time_t, &utc_tm);  // reentrant: the re-sync body and a client's UTCDate write both land here
        TimeInfo info;
        info.hour = utc_tm.tm_hour;
        info.minute = utc_tm.tm_min;
        info.second = utc_tm.tm_sec;
        info.month = utc_tm.tm_mon + 1;
        info.day = utc_tm.tm_mday;
        info.year = (utc_tm.tm_year + 1900) % 100;
        info.utc_offset_hours = 0.0;
        wire().set_time(info);
    }

    // ── Host clock re-sync (open-astro#2419) ────────────────────────────────────────────────────────────────────

public:
    // The server's timer saw the host clock step or become trusted. With syncTimeOnConnect on, re-syncs the mount
    // clock on the clock_resync_ slot, as the connect would have. The timer thread calls this with no lock held: it
    // does no I/O, joins nothing and never waits for transition_mutex_. It records the change, then starts the
    // re-sync when it can take transition_mutex_ at once; otherwise its holder (set_connected()) starts it after
    // letting go (drain_pending_clock_resync()). AsyncOperation::start() itself can wait up to kStaleReapTimeout
    // (2 s) when three replaced bodies are still running (a blocked link, #2432).
    void on_host_clock_changed(const util::HostClockEvent& event) noexcept override {
        if (!sync_time_on_connect_) {  // fixed at construction
            return;
        }
        host_clock_gate_.owe(event);  // before the try_lock: a holder that lets go after it sees the flag
        drain_pending_clock_resync();
    }

private:
    // Starts the re-sync a host clock change left pending, unless another thread holds transition_mutex_: its one
    // holder, set_connected(), calls this after letting go, so a change recorded while the lock was held is never
    // lost. Call with no driver lock held.
    void drain_pending_clock_resync() noexcept {
        try {
            for (;;) {
                // A holder drains as it lets go. Nothing owed, or a change another drainer took between our owed()
                // and our lock, ends it here too (take_owed() is true for exactly one caller per change).
                std::unique_lock<std::mutex> transition(transition_mutex_, std::try_to_lock);
                if (!transition.owns_lock() || !host_clock_gate_.take_owed()) {
                    return;
                }
                start_clock_resync_transition_locked();
            }
        } catch (...) {  // NOLINT(bugprone-empty-catch): a timer-thread hook must not throw
        }
    }

    // Under transition_mutex_ and no other driver lock: starts a re-sync while the mount is connected (a change seen
    // while disconnected is dropped). The UTCDate write generation is taken here, where the re-sync is decided. A
    // refused start() (a slot still draining, a refused thread, bodies stuck on a blocked link) is logged; the next
    // host clock change tries again.
    void start_clock_resync_transition_locked() noexcept {
        try {
            if (!published_connected_.load()) {
                return;
            }
            std::string why = host_clock_gate_.owed_why();
            const std::uint64_t decided_at = utc_write_generation_.load();
            clock_resync_.start([this, why = std::move(why), decided_at](util::OperationContext& ctx) {
                run_clock_resync(ctx, why, decided_at);
            });
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("OnStep", std::string("Could not start the mount clock re-sync: ") + e.what());
        } catch (...) {
            ALPACA_LOG_WARN("OnStep", "Could not start the mount clock re-sync");
        }
    }

    // Under the operation lock: motion the driver tracks, during which the mount clock is left alone (OnStepX aims a
    // GOTO by it): a GOTO (its grace, or the frame), a MoveAxis, a guide move or pulse guide, a home, a park, a
    // Park/FindHome still to finish, or a GOTO, park or home still watched for its end (#2296: from its dispatch, and
    // through a relink that leaves it running, until a status shows it ended, at a limit stop or not).
    bool clock_resync_blocked_by_motion_locked() const {
        const auto now = clock_.now();
        const bool pulsing = (pulse_guiding_active_[0] && pulse_hold_[0].active(now)) ||
                             (pulse_guiding_active_[1] && pulse_hold_[1].active(now));
        return moving_locked() || slew_hold_.active(now) || park_home_request_.has_value() ||
               watched_motion_.has_value() || frame_status_locked().is_parking || pulsing;
    }

    // The re-sync body. Each attempt holds the operation lock from the motion check through the write and its
    // publication, and every motion command takes that lock, so no motion the driver starts can begin between the
    // check and the write. Under motion it WAITS (util::kHostClockResyncMotionPoll steps on the task clock,
    // cancellable by a disconnect or a newer re-sync) for up to util::kHostClockResyncMotionBound, then gives up and
    // leaves the mount clock to the next host clock change or a client UTCDate write. A client UTCDate write since the
    // re-sync was decided (`decided_at`) wins: nothing is sent. A failed write is logged and leaves the mount clock; it
    // counts toward nothing but what the wire itself records.
    void run_clock_resync(util::OperationContext& ctx, const std::string& why, std::uint64_t decided_at) {
        seams_.clock_resync_before_lock();  // test seam: no driver lock held
        // Asked once, with no driver lock held (the kernel probe); the latch never clears. A step the router did not
        // trust leaves the mount clock as it is.
        if (!util::HostClockTrust::trusted()) {
            return;
        }
        const auto give_up_at = clock_.now() + util::kHostClockResyncMotionBound;
        bool waited = false;
        while (true) {
            {
                StateLock lock(lock_gate_);
                if (!connected_ || ctx.stop_reason() != util::StopReason::None) {
                    return;
                }
                if (utc_write_generation_.load() != decided_at) {
                    ALPACA_LOG_INFO("OnStep", why + "; a client wrote UTCDate since, so the mount keeps that time");
                    return;
                }
                if (link_faulted()) {
                    ALPACA_LOG_WARN("OnStep", why + "; the mount is not answering, so its clock is left alone");
                    return;
                }
                if (!clock_resync_blocked_by_motion_locked()) {
                    const auto host_utc = std::chrono::system_clock::now();
                    const auto sent_at = clock_.now();
                    try {
                        send_mount_time_locked(host_utc);
                    } catch (const std::exception& ex) {
                        ALPACA_LOG_WARN("OnStep", why +
                                                      "; the mount clock re-sync failed, the mount keeps its own "
                                                      "clock: " +
                                                      ex.what());
                        return;
                    }
                    // Checked again where the re-sync publishes: the write above held the operation lock, which a
                    // client's UTCDate write takes too, so it cannot have landed in between.
                    if (utc_write_generation_.load() == decided_at) {
                        utc_offset_.set(host_utc, sent_at);
                        mount_clock_unreadable_.reset();
                    }
                    ALPACA_LOG_INFO("OnStep", why + "; mount clock re-synced to the host clock");
                    return;
                }
            }
            if (clock_.now() >= give_up_at) {
                ALPACA_LOG_WARN("OnStep", why +
                                              "; the mount kept moving, so its clock is left alone: the next host "
                                              "clock change or a client UTCDate write sets the mount clock");
                return;
            }
            if (!waited) {
                ALPACA_LOG_INFO("OnStep", why +
                                              "; the mount is moving, the mount clock re-sync waits for the "
                                              "motion to end");
                waited = true;
            }
            if (!ctx.wait_for(util::kHostClockResyncMotionPoll)) {
                return;
            }
        }
    }

    // The UTC the LST computations use: a written or mount-read UTCDate, else
    // the host clock. The host clock is not stored in utc_offset_, so UTCDate
    // never reports it as the mount's (#1478).
    std::chrono::system_clock::time_point current_utc_time_locked() const {
        if (const auto utc = utc_offset_.current(clock_.now())) {
            return *utc;
        }
        return std::chrono::system_clock::now();
    }

    // Decision 0005: every wait, sleep and deadline of this driver (#1378),
    // and the wrapper's link-loss stamps (set_task_clock() at connect).
    util::TaskClock& clock_;
    int device_number_;
    ConnectionInfo connection_info_;
    // Set by the auto-detect factory; empty for an explicit port or host.
    // connection_resolved_ is true once a connect has run the resolver, so a
    // later connect retries that endpoint before scanning again (#659).
    util::ConnectionResolver<ConnectionInfo> connection_resolver_;
    bool connection_resolved_ = false;
    // Decision 0016: see the lock-order comment at the top of the class. Both are mutable: a const helper
    // that reaches the wire (Wire::call) needs the operation lock already held and drops and retakes mutex_.
    // set_connected() against set_connected(); no getter takes it. Under it, set_connected() joins the
    // status-poll and pulse-end slots (stop_status_poller(), on a connect, a disconnect and a relink) and only cancels
    // the others (cancel() never blocks). No slot body takes it or calls set_connected(), so the join ends.
    std::mutex transition_mutex_;
    mutable std::mutex io_mutex_;
    mutable std::mutex mutex_;
    // Which of the two this thread holds, and the exchanges that drop mutex_ (#1729).
    util::LockGate lock_gate_{io_mutex_, mutex_, "OnStep"};
    // The controller's shared link (#2223), taken at connect and let go at a Disconnect, a relink or a failed
    // connect; a lost one is kept until then, with its reason (decision 0009 rule 5). Atomic, so Connected and the
    // getters read it lock-free; replaced only under transition_mutex_ and io_mutex_.
    mutable std::atomic<std::shared_ptr<OnStepProtocolWrapper>> link_;
    // The loss and last-alive stamps of the link last let go of, on clock_ (#521, #1241): the next connect's outage
    // check reads and clears them. Under io_mutex_ (the connect paths), or the destructor.
    mutable std::optional<std::chrono::steady_clock::time_point> carried_lost_at_;
    mutable std::optional<std::chrono::steady_clock::time_point> carried_alive_at_;
    // Read lock-free by check_connected(); written under io_mutex_ and mutex_.
    std::atomic<bool> connected_;
    // What get_connected() reports, read lock-free (#910). Raised only once a
    // connect has finished, so Connected never reads true while Connecting
    // does; dropped before any disconnect. Written under io_mutex_ and mutex_.
    std::atomic<bool> published_connected_{false};
    bool client_disagreement_warned_ = false;  // open-astro#409, re-armed on connect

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
    // Bumped by each target write (under mutex_); see store_target_locked().
    std::uint64_t target_ra_writes_ = 0;
    std::uint64_t target_dec_writes_ = 0;

    std::atomic<double> aperture_diameter_m_ = 0.0;
    std::atomic<double> focal_length_m_ = 0.0;

    // The site, each coordinate known once the config, a client write or a :Gt#/:Gg# read set it (#1783); the
    // getters throw until then. Under mutex_.
    mutable double site_latitude_cached_ = 0.0;
    mutable double site_longitude_cached_ = 0.0;
    mutable bool site_latitude_known_ = false;
    mutable bool site_longitude_known_ = false;
    mutable std::string site_read_error_;    // why the last :Gt#/:Gg# read failed, for the getters' refusal
    mutable bool site_read_warned_ = false;  // a failed site read was logged (#1754); under mutex_
    mutable std::chrono::steady_clock::time_point last_site_info_attempt_;
    std::atomic<double> site_elevation_m_;  // NaN until set or configured

    // Decision 0014: the UTCDate a client wrote, or the mount clock the connect
    // read (seed_utc_from_mount_locked()), and the task-clock time since.
    // Cleared on connect and disconnect. Under mutex_.
    mutable util::UtcOffset utc_offset_;
    // Why the connect could not read the mount clock (#1478); under mutex_,
    // cleared on connect, disconnect and a UTCDate write.
    std::optional<std::string> mount_clock_unreadable_;

    // Decision 0022: Slewing reads true while it is active, kSlewForceGrace from the :MS#. Under mutex_.
    mutable util::HoldWindow slew_hold_;
    mutable std::array<bool, 2> manual_axis_slewing_{};
    // #4408: an axis's time limit sent its stop, and no check has verified it yet. Under mutex_.
    mutable std::array<bool, 2> limit_stop_unverified_{};
    // The running MoveAxis per axis, for the re-send (#1378). Under mutex_.
    int manual_axis_dir_[2] = {0, 0};
    double manual_axis_rate_[2] = {0.0, 0.0};
    mutable bool manual_axis_resend_[2] = {false, false};
    std::chrono::steady_clock::time_point manual_axis_resend_due_[2]{};
    // :GU# has shown 'g' since this connect, so its absence ends a MoveAxis (#1378).
    mutable bool firmware_reports_guide_move_ = false;
    // A real :GU# read has landed since the last MoveAxis start (#1378) or the last stops with a check (#3907).
    mutable bool status_read_since_move_ = false;
    // Set only by a coordinate slew; consumed when that slew completes (#1218).
    mutable bool tracking_before_slew_ = false;
    // The same slew started with tracking off: if it ends with tracking on, the driver stops it
    // (finish_slew_tracking_locked()). Cleared with tracking_before_slew_ except by a stop code and a far miss.
    mutable bool untrack_after_slew_ = false;
    // The Alt/Az of the slew running with untrack_after_slew_, for the one correcting GOTO after its :ST0#
    // (send_alt_az_correction_locked()). Cleared by every other motion command, a stop code and a far miss; taken by
    // finish_slew_tracking_locked(). Under mutex_.
    mutable std::optional<AltAzCorrection> alt_az_correction_;
    // #2406: the bound (goto_bound_taken_) from the last GOTO's :MS#; kept after it lands, since the mount may start a
    // GOTO only after a frame that shows none, and cleared at the deadline, by the next motion command, an AbortSlew
    // and a connect. A fail-safe timeout, not a hold window: Slewing's hold stays slew_hold_ (decision 0022 rule 1).
    // Under mutex_.
    mutable std::optional<std::chrono::steady_clock::time_point> goto_deadline_;
    // #3755: the GOTO bound the last :MS# took (goto_bound_ then), for its deadline, the synchronous slew's wait and
    // the failure text. Under mutex_.
    mutable std::chrono::seconds goto_bound_taken_{kGotoBoundFloor};
    // #2406: the last GOTO's target, until a frame with no GOTO after one that showed it running judges its landing
    // (judge_landing_locked()); cleared like goto_deadline_ otherwise. Under mutex_.
    mutable std::optional<util::MountPosition> goto_target_;
    // The first limit stop code a status showed while that GOTO ran (note_motion_end_locked()), 0 for none; reset with
    // each target, and cleared wherever the target is (it never outlives its GOTO). Under mutex_.
    mutable int goto_first_stop_code_ = 0;
    // #3756: when the last GOTO's :MS# was answered, and that it was sent with tracking off, so its landing is judged
    // in hour angle (judge_landing_locked()). Written with goto_target_. Under mutex_.
    mutable util::TaskClock::clock::time_point goto_commanded_at_{};
    mutable bool goto_fixed_hour_angle_ = false;
    // #2406: no frame has shown the GOTO end since its :MS#. Under mutex_.
    mutable bool goto_running_ = false;
    // #2406: a :GU# showed the GOTO running since its :MS# (not the write-through), so its end is judged. Under
    // mutex_.
    mutable bool goto_seen_slewing_ = false;
    // #2406: a sync went out since the connect, so the next one is bounded (sync_locked()). Under mutex_.
    bool synced_this_session_ = false;
    std::uint64_t session_ = 0;  // bumped by reset_session_state_locked() (#3921); under mutex_
    // #2406: a motion the driver had to stop itself (a GOTO past its bound, a MoveAxis past its cap, a mount
    // still moving after its stop check, util::kStopNotVerifiedText), or the tracking restore or stop a GOTO owed that
    // failed (#3806). Slewing raises it as DriverException until the
    // next motion command, AbortSlew or connect (an async failure keeps its error, ascom-contract). Under mutex_.
    mutable std::string bound_error_;
    // start_pending_abort_verify() holds it from the read of the request across abort_verify_.start(), so an older
    // start never replaces a newer check (#4057). Taken before mutex_; no body, getter or other lock holder takes it.
    mutable std::mutex abort_verify_start_mutex_;
    // #2698: a stop asked for its check (request_abort_verify_locked()); read without a driver lock by
    // start_pending_abort_verify(), taken under mutex_.
    mutable std::atomic<bool> abort_verify_pending_{false};
    mutable bool abort_verify_stops_went_out_ =
        true;  // false: a stop to check could not be sent (#3905). Under mutex_.
    // #2698: the motion epoch a stop check owns; every motion command and a connect move it on. Under mutex_.
    mutable std::uint64_t abort_verify_epoch_ = 0;
    // A stop is owed: a :Q# that no check has verified (#3348, #3907), or a MoveAxis stop that the Disconnect could not
    // rely on. Polls of a mount at rest or an accepted GOTO, Park or FindHome end it, a Disconnect does not: the next
    // Connect sends the stops first (#4029). Under mutex_.
    mutable util::RelinkMotionStop relink_stop_;
    // #4029: the stop owed in relink_stop_ is the AbortSlew of a Park, so the next Connect stops a mount that reads as
    // parking. Has no meaning while no stop is owed (owe_stop_locked()). Under mutex_.
    mutable bool owed_stop_is_for_park_ = false;

    bool does_refraction_ = false;
    // From :GXEE# at connect on OnStepX; empty when unknown or disconnected.
    std::optional<bool> refraction_from_firmware_;
    // OnStepX's pier-side settings, read at connect and by the poll (#2179); nullopt while unknown. `onstepx_` is
    // whether :GVN# numbered the firmware 10 or later. Both under mutex_, cleared with the session state.
    std::optional<PierSettings> pier_settings_;
    bool onstepx_ = false;
    // Whether :GVN# at connect named a firmware that applies a client-set rate offset at once
    // (rate_offsets_settable_version()); false while disconnected, on OnStep 4.x and on unknown firmware. Under
    // mutex_, cleared with the session state.
    bool rate_offsets_settable_ = false;
    // Whether the firmware re-zeroes the axes at home when a switch home ends without completing
    // (home_rezeroed_on_stop_version(); OnStepX before 10.30f), and whether such a home ended that way this session, so
    // its 'H' is not at home (distrust_home_position_locked()). Under mutex_, cleared with the session state.
    bool home_rezeroed_on_stop_ = false;
    mutable bool home_position_untrusted_ = false;
    // Whether :GVN# gave a version at connect, so a false onstepx_ means OnStep 4.x rather than unknown firmware.
    bool firmware_identified_ = false;
    // The rate state (see tracking_rate_served_locked()), under mutex_, cleared with the session state: the last
    // known DriveRate, the rate offsets as the mount holds them (arcseconds per sidereal second), the pulse-guide
    // rate as a multiple of sidereal (:GX90#; empty while unknown), the :GU# pulse-guide digit it was read for, and
    // the frame fields the offsets were last read for.
    // mount_type_seen_: the :GU# mount type last seen since the connect (empty until a status has been), with
    // tracking_rate_known_ the mount settings the getters serve (decision 0010 OnStep row, #2214).
    mutable int tracking_rate_known_ = 0;
    mutable std::optional<MountType> mount_type_seen_;
    double rate_offset_ra_arcsec_ = 0.0;
    double rate_offset_dec_arcsec_ = 0.0;
    // The rate-offset model (#2241, offset_model_position_locked()): its anchor, empty while no model runs, and its
    // floor, the task-clock time of its last driver-side change (a re-anchor, a sync, a drop), so a frame whose
    // :GRa#/:GDe# read is older never changes the model (adopt_offset_model_frame_locked()). Under mutex_, cleared
    // with the rate state.
    mutable util::RateOffsetModel offset_model_;
    std::optional<double> guide_rate_multiple_;
    int guide_rate_digit_read_ = -1;
    std::optional<RateWatch> rate_watch_;
    // SlewSettleTime and the settle time after a coordinate slew lands (decision 0022 rule 6). The window is under
    // mutex_.
    mutable util::SlewSettle settle_;

    std::optional<double> pending_site_latitude_;
    std::optional<double> pending_site_longitude_;
    std::optional<double> pending_site_elevation_;
    bool sync_time_on_connect_;

    // Per axis (0 East/West, 1 North/South): a pulse is pending, and its hold window for the pulse's duration
    // (decision 0022). IsPulseGuiding is true while either axis's pulse runs or is not yet measured. Under mutex_.
    mutable std::array<bool, 2> pulse_guiding_active_{};
    mutable std::array<util::HoldWindow, 2> pulse_hold_;
    // Numbers each sample (PolledFrame::sample_seq); under mutex_, taken with the operation lock held.
    mutable std::uint64_t sample_seq_ = 0;

    // Web-UI firmware copy, guarded by its own narrow mutex (not mutex_) so
    // the get_device_firmware() poll never blocks on the coarse connect lock.
    mutable std::mutex firmware_mutex_;
    std::string firmware_cache_;
    // The name read at connect ("OnStep " + the :GVC# description), under firmware_mutex_; kept across a disconnect.
    std::string model_cache_;

    // Last, so it is destroyed (and its body joined) before every member the
    // body touches. The destructor joins it explicitly as well.
    util::OperationGeneration move_axis_generation_;
    mutable util::AsyncOperation move_axis_resend_{"OnStep MoveAxis re-send", move_axis_generation_, clock_};
    // Issue #2651, #3304: the MoveAxis cap of each axis; cancelled with the manual motion (a const path).
    mutable util::MoveAxisCap move_axis_cap_{"OnStep", clock_, "the driver stopped it"};

    // A motion's failure: a refusal the park_home_ body met (#1430), or a GOTO, park or home the mount stopped
    // (#2296, note_motion_end_locked()). Raised by Slewing and by AtPark (a park's) or AtHome (a home's) until the
    // next motion command or a reconnect. Under mutex_.
    struct KeptMotionError {
        MotionKind motion;
        std::string message;
        int code;
    };
    mutable std::optional<KeptMotionError> motion_error_;
    // #2296: the GOTO, park or home the driver started that no status has yet shown ended (note_motion_end_locked()).
    // `who` names the member (a string literal); `started_at` starts the park and home bound (`bound`; a 'w'
    // status restarts it); `target` is a coordinate GOTO's RA (hours) and Dec, `target_side` a flip's pier side (-1
    // none); `saw_motion` and `saw_switch_home`: a status has shown it running, and running as a home with switches;
    // `commanded_at` and `fixed_hour_angle`: when the GOTO was sent, and that it started with tracking off, so both
    // firmwares hold its target's hour angle, not its RA (OnStepX Goto.cpp moves the target only while tracking; OnStep
    // 4.x Astro.ino/OnStep.ino likewise), unless the end status shows tracking (#3756: OnStepX's first GOTO after a
    // boot or a home reset turns it on); `bound`: the park and home bound, park_home_bound_ when it was taken.
    // Under mutex_.
    struct WatchedMotion {
        MotionKind motion;
        const char* who;
        util::TaskClock::clock::time_point started_at;
        std::optional<std::pair<double, double>> target;
        int target_side;
        bool saw_motion;
        bool saw_switch_home;
        util::TaskClock::clock::time_point commanded_at;
        bool fixed_hour_angle;
        std::chrono::seconds bound;
    };
    mutable std::optional<WatchedMotion> watched_motion_;
    // #2296: the park and home bound a new watch takes (seed_motion_bounds_locked(), from the base slew rate read at
    // connect; kParkHomeBoundFloor until then). A watch keeps its own, so a relink that resets this one before it
    // judges the carried watch does not shorten it. Under mutex_.
    std::chrono::seconds park_home_bound_{kParkHomeBoundFloor};
    // #3755: the GOTO bound a new :MS# takes (seed_motion_bounds_locked(), from the same base slew rate;
    // kGotoBoundFloor until then). Under mutex_.
    std::chrono::seconds goto_bound_{kGotoBoundFloor};
    // The verified stop's budget (seed_motion_bounds_locked(), from the same base slew rate; util::kStopVerifyBudget
    // until then), in ms. Atomic: the stop check and the MoveAxis cap read it on their own threads.
    std::atomic<std::chrono::milliseconds::rep> stop_budget_ms_{
        std::chrono::milliseconds(util::kStopVerifyBudget).count()};
    std::chrono::milliseconds stop_budget() const { return std::chrono::milliseconds(stop_budget_ms_.load()); }
    // #2296: whether this mount's FindHome centres a tangent arm or a sector gear (read_home_geometry_locked()), so a
    // home is not watched; read at connect (#3630: the bare-digit reads wait out their timeout, which over Wi-Fi put
    // FindHome past its 1 s target), and unknown after a connect that could not read it until a FindHome that sends a
    // home reads both flags. Under mutex_.
    std::optional<bool> home_moves_one_axis_;
    // A status this connection read has shown a switch home running ('h' with no GOTO, or 'g' with no GOTO in a watched
    // FindHome; note_motion_end_locked()), for findhomeissensorsearch. Cleared with the session
    // (reset_session_state_locked()). Under mutex_.
    mutable bool switch_home_seen_ = false;
    // The standing stop code and the keys already logged at WARN with it (log_motion_stop_locked(), decision 0007 rule
    // 9): a repeat of one of those keys while the code stands is logged at INFO. Under mutex_.
    mutable int warned_stop_code_ = 0;
    mutable std::vector<std::string> warned_stop_keys_;
    // True while AbortSlew's own :GU# read judges the watched slew: a failure there is logged at INFO (#2296).
    // Under mutex_.
    mutable bool judging_abort_ = false;
    // #2522: who owns the axes (util::MotionOwner, decision 0006 rule 3), under mutex_. A slew, Park or FindHome
    // claims both axes, a non-zero MoveAxis and a PulseGuide their own; AbortSlew, Unpark, a disconnect or relink and
    // MoveAxis(axis, 0) cancel. The controller runs every GOTO, park and home, so the slew, Park or FindHome claim is
    // kept in slew_claim_ and finished by the driver (end_slew_claim_if_ended_locked() and the paths above it).
    // `taken`: the mount took the command, so a status that shows no motion ends the claim.
    struct SlewClaim {
        util::MotionClaim claim;
        MotionKind kind;
        bool taken;
    };
    mutable util::MotionOwner motion_owner_;
    mutable std::optional<SlewClaim> slew_claim_;
    // Gives up the slew claim `claim` on the way out of a dispatch unless the mount took it or the Park/FindHome body
    // was handed it (handed_off). Destroyed with mutex_ held.
    struct UntakenSlewClaim {
        const OnStepTelescopeDriver* driver = nullptr;
        util::MotionClaim claim;
        bool handed_off = false;
        ~UntakenSlewClaim() {
            if (!handed_off) {
                driver->release_untaken_slew_claim_locked(claim);
            }
        }
    };
    // The current Park/FindHome's request: its claim and what its background part is still to finish. Under mutex_.
    struct ParkHomeRequest {
        util::MotionClaim claim;
        const char* who;
        bool home;
        bool stopped;
        int code;
    };
    std::optional<ParkHomeRequest> park_home_request_;
    // Test seams, bound in the constructor; empty in production. The destructor joins every body that runs a hook
    // before any member dies.
    OnStepTelescopeSeams seams_;
    // The tail of a Park or FindHome that must first wait for motion to end
    // (#1430). Declared last with the re-send slot, for the same reason.
    util::OperationGeneration park_home_generation_;
    mutable util::AsyncOperation park_home_{"OnStep Park/FindHome", park_home_generation_, clock_};
    // Decision 0010 (#1783, #2495): the frame the getters and DeviceState serve, with the status poll, its fault
    // latch and its loss bound, in util::PolledState. One poll body per connection, started at the end of a connect
    // (and by the test pause seam, never after a pulse guide) and joined before a disconnect or relink closes the
    // port. The probe, the pulse-end tick and the synchronous slew's end publish through it, ordered by sample_seq.
    // Its mutexes are leaves under mutex_. Declared after every member the probe touches.
    std::atomic<bool> status_poll_paused_for_testing_{false};
    // The probe's tick number: every second one reads Alt/Az, every tenth the pier settings. Reset before each start
    // and touched by the probe only, on the poll thread.
    int next_poll_tick_ = 0;
    // The seed is start()'s first probe (start_status_poller()).
    std::atomic<bool> skip_next_probe_{false};
    // True while stop_status_poller() joins the bodies: a probe in its sample gives no verdict and publishes nothing.
    std::atomic<bool> poll_cancelled_{false};
    std::atomic<bool> poll_started_{false};  // for status_poll_running_for_testing()
    util::OperationGeneration status_poll_generation_;
    mutable util::PolledState<PolledFrame> polled_{
        clock_,
        status_poll_generation_,
        {kStatusPollPeriod, kLinkFaultThreshold, kSnapshotMaxAge, "OnStep mount"},
        [this] { return probe(); },
        [this] { declare_poll_loss(); }};
    // The extra tick at the end of a pulse guide (#1783); a newer pulse replaces it.
    util::OperationGeneration pulse_measurement_generation_;
    mutable util::AsyncOperation pulse_measurement_{"OnStep pulse-end measurement", pulse_measurement_generation_,
                                                    clock_};
    // open-astro#2419: a host clock change on_host_clock_changed() has not acted on yet (owed), and what it was.
    // Dropped where a connect decides on the host clock; drained by the hook itself, or as set_connected() lets go.
    // Also the connect's untrusted-clock warning (#2480).
    util::HostClockWriteGate host_clock_gate_{"OnStep"};
    // Bumped by each client UTCDate write that landed (under the operation lock); a re-sync decided before it sends
    // nothing. Read lock-free where the re-sync is decided.
    std::atomic<std::uint64_t> utc_write_generation_{0};
    // The host clock re-sync body (#2419), started under transition_mutex_ and joined under it by a disconnect, a
    // relink and every connect, with no other driver lock held. Last: its body touches the members above.
    util::OperationGeneration clock_resync_generation_;
    util::AsyncOperation clock_resync_{"OnStep host clock re-sync", clock_resync_generation_, clock_};
    // #2698: the AbortSlew stop check (run_abort_verify()), on a generation of its own: the next motion command
    // cancels it (end_abort_verify_locked()). Joined with no driver lock held, after the status poll.
    util::OperationGeneration abort_verify_generation_;
    mutable util::AsyncOperation abort_verify_{"OnStep AbortSlew stop check", abort_verify_generation_, clock_};
};

std::unique_ptr<TelescopeDriver> create_onstep_telescope(int device_number, const ConnectionInfo& connection_info,
                                                         util::TaskClock& clock) {
    return create_onstep_telescope_with_site(device_number, connection_info, std::nullopt, std::nullopt, std::nullopt,
                                             std::nullopt, clock);
}

std::unique_ptr<TelescopeDriver> create_onstep_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, util::TaskClock& clock) {
    return std::make_unique<OnStepTelescopeDriver>(device_number, connection_info, site_latitude_deg,
                                                   site_longitude_deg, site_elevation_m, sync_time_on_connect,
                                                   util::ConnectionResolver<ConnectionInfo>{}, clock);
}

std::unique_ptr<TelescopeDriver> create_onstep_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
    std::optional<double> site_elevation_m, std::optional<bool> sync_time_on_connect) {
    if (!connection_resolver) {
        throw AlpacaException("OnStep telescope: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<OnStepTelescopeDriver>(device_number, ConnectionInfo{}, site_latitude_deg,
                                                   site_longitude_deg, site_elevation_m, sync_time_on_connect,
                                                   std::move(connection_resolver));
}

namespace {
std::function<std::vector<OnStepPortInfo>()> scan_for_testing;
}  // namespace

void set_onstep_scan_for_testing(std::function<std::vector<OnStepPortInfo>()> scan) {
    scan_for_testing = std::move(scan);
}

ConnectionInfo resolve_onstep_serial_auto(int mount_index) {
    auto ports = scan_for_testing ? scan_for_testing() : enumerate_onstep_ports();
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("OnStep mount"));
    }
    if (mount_index < 0 || mount_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("Mount index " + std::to_string(mount_index) + " out of range (found " +
                              std::to_string(ports.size()) + " mount(s))");
    }

    const auto& port = ports[static_cast<std::size_t>(mount_index)];
    ALPACA_LOG_INFO("OnStep", "Auto-detected mount on " + port.port_path + " (fw " + port.version_string + ")");

    ConnectionInfo conn;
    conn.type = ConnectionType::Serial;
    conn.port_path = port.port_path;
    return conn;
}

std::unique_ptr<TelescopeDriver> create_onstep_telescope_auto(int device_number, int mount_index,
                                                              std::optional<double> site_latitude_deg,
                                                              std::optional<double> site_longitude_deg,
                                                              std::optional<double> site_elevation_m,
                                                              std::optional<bool> sync_time_on_connect) {
    // The serial scan runs at connect time (#659), not here.
    return create_onstep_telescope_deferred(
        device_number, [mount_index] { return resolve_onstep_serial_auto(mount_index); }, site_latitude_deg,
        site_longitude_deg, site_elevation_m, sync_time_on_connect);
}

OnStepTelescopeSeams& seams_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<OnStepTelescopeDriver&>(driver).seams();
}

std::string exchange_without_operation_lock_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<OnStepTelescopeDriver&>(driver).exchange_without_operation_lock_for_testing();
}

bool clock_resync_running_for_testing(const TelescopeDriver& driver) {
    const auto* onstep = dynamic_cast<const OnStepTelescopeDriver*>(&driver);
    return onstep != nullptr && onstep->clock_resync_running_for_testing();
}

void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused) {
    if (auto* onstep = dynamic_cast<OnStepTelescopeDriver*>(&driver)) {
        onstep->set_status_poll_paused_for_testing(paused);
    }
}

bool poll_status_now_for_testing(TelescopeDriver& driver, bool full) {
    auto* onstep = dynamic_cast<OnStepTelescopeDriver*>(&driver);
    return onstep != nullptr && onstep->poll_status_now_for_testing(full);
}

bool poll_status_tick_for_testing(TelescopeDriver& driver, int tick) {
    auto* onstep = dynamic_cast<OnStepTelescopeDriver*>(&driver);
    return onstep != nullptr && onstep->poll_status_tick_for_testing(tick);
}

bool status_poll_running_for_testing(const TelescopeDriver& driver) {
    const auto* onstep = dynamic_cast<const OnStepTelescopeDriver*>(&driver);
    return onstep != nullptr && onstep->status_poll_running_for_testing();
}

bool status_poll_link_lost_for_testing(const TelescopeDriver& driver) {
    const auto* onstep = dynamic_cast<const OnStepTelescopeDriver*>(&driver);
    return onstep != nullptr && onstep->status_poll_link_lost_for_testing();
}

bool pulse_measurement_running_for_testing(const TelescopeDriver& driver) {
    const auto* onstep = dynamic_cast<const OnStepTelescopeDriver*>(&driver);
    return onstep != nullptr && onstep->pulse_measurement_running_for_testing();
}

bool pulse_measurement_live_for_testing(const TelescopeDriver& driver) {
    const auto* onstep = dynamic_cast<const OnStepTelescopeDriver*>(&driver);
    return onstep != nullptr && onstep->pulse_measurement_live_for_testing();
}

}  // namespace alpacacore::vendor::onstep
