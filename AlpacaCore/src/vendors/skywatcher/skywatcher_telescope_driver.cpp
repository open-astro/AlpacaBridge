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
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/host_clock.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/lock_gate.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_owner.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/util/move_axis_cap.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/raw_command_policy.h>
#include <alpacacore/util/slew_settle.h>
#include <alpacacore/util/state_snapshot.h>
#include <alpacacore/util/telescope_command_gate.h>
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <functional>
#include <mutex>
#include <numbers>
#include <optional>
#include <thread>
#include <tuple>

namespace alpacacore::vendor::skywatcher {

namespace {

constexpr double kHoursToDegrees = 15.0;
// Axis counts value that represents the home position (pointing at the pole,
// counterweight side down). The controller's position register is initialized
// to this offset so signed axis angles fit in the unsigned 24-bit counter.
constexpr uint32_t kHomeCounts = 0x800000;
// Hour angle of the dec-axis sweep at the counterweight-down home: the dec
// axis lies in the meridian plane there, so rotating it alone moves the OTA
// along the HA = +/-6 h circle (see the pointing-model comment in the driver).
constexpr double kHomeHourAngleOffsetHours = 6.0;

// The signed home term itself is `home_term_sign_locked() *
// kHomeHourAngleOffsetHours * branch`, with the branch read back through
// branch_from_axis_locked() (open-astro#459, #458).

// open-astro#458: the dec-axis count sense of a motor board, by its ":e" mount
// code: +1 or -1 where it was MEASURED on hardware (the rows in the
// pointing-model comment), 0 for every other board. The sense is wiring, not
// latitude (the board is never told the latitude), and it decides which side
// of the meridian the tube swings to for a positive dec-axis angle.
// Caveat: indi-eqmod and GSServer apply eps = +1 to every board, and only the
// EQM-35 Pro contradicts that here -- the EQ-AL55i Pro, measured independently
// on a reporter's mount, agrees with them (open-astro#306), so the EQM-35 Pro
// is the outlier among three boards rather than one of two readings. If the
// cause turns out to be a driver-side a2 zero or direction convention rather
// than per-board wiring, this table has to be reworked, not extended
// (open-astro#579).
constexpr int measured_dec_axis_sense(std::uint8_t mount_code) {
    switch (mount_code) {
        case 0x09:  // EQ-AL55i Pro: dovetail west at a2 = +89.4, north (+40), 2026-09-20
            return +1;
        case 0x32:  // EQM-35 Pro: measured at a southern site on 2026-09-12, and at a northern site on 2026-09-19
            return -1;
        case 0x45:  // Wave 150i: the #432 report, +45.45
            return +1;
        default:
            return 0;
    }
}

// open-astro#666: whether a live in-place ":I" on a running axis needs a ":J"
// re-latch before the motor follows it. The EQM-35 Pro (MC 3.39) stores a bare
// ":I" without applying it (2026-09-06), so every board re-latches by default,
// as INDI does. The EQ-AL55i Pro (0x09, MC 3.48) applied 16 of 16 bare ":I"
// writes (sidereal, 0.5x and 1.5x) within the +-2 counts/s a 2 s ":j" window
// resolves (2026-09-26), and on that board the ":J" is not free: each start
// re-anchors the trajectory on the encoder, turning the RA servo's following
// error into a position step whose sign follows the mount's balance (+1.8
// counts per ":J1" with the RA axis at -45 deg, -1.4 at +45 deg, bare mount).
// Two per guide pulse put ConformU's 5 s East/West pulses outside its 0.07 s
// tolerance. Such a board still gets the sampled rate-applied check and its
// ":I"+":J" resend where the caller runs one. Gated on the mount code alone.
// Only MC 3.48 was measured; the same mount ran MC 3.46 before a firmware
// update, and Sky-Watcher's changelog lists 3.48's only change as support for
// updating the Wi-Fi module's firmware, so 3.46 is not expected to differ.
constexpr bool live_rate_change_needs_relatch(std::uint8_t mount_code) { return mount_code != 0x09; }

// open-astro#686: whether the ":i" step-period readback after an ":I" write
// means anything on this board. The EQ-AL55i Pro (0x09, MC 3.48) answers ":i"
// with FFFFFF on both axes whatever ":I" stored, including while ":j" shows the
// axis running at the written rate (2026-09-26), so every compared write
// logged a false mismatch. Every other board keeps the diagnostic, as does a
// board that could not be identified.
constexpr bool step_period_readback_usable(std::uint8_t mount_code) { return mount_code != 0x09; }

constexpr uint32_t kCountsMask = 0xFFFFFF;
constexpr double kSiderealDegPerSec = 360.0 / 86164.0905;
constexpr double kDefaultGuideRateDegPerSec = 0.5 * kSiderealDegPerSec;
// ASCOM DriveRates: 0 = Sidereal, 1 = Lunar, 2 = Solar (3 = King unsupported).
// Standard drive rates (INDI TRACKRATE_* constants), arcsec/s over 3600.
constexpr double kLunarDegPerSec = 14.511415 / 3600.0;
// RightAscensionRate is in seconds of RA per SIDEREAL second (ASCOM):
// 1 s RA = 15 arcsec, scaled sidereal->SI by 86164.1/86400.
constexpr double kRaRateSecondsToDegPerSec = 15.0 / (0.9972695663 * 3600.0);
// Dec rates within this factor of the slow-mode floor are duty-cycled rather
// than run continuously (":I" already pinned at 0xFFFFFF cannot go slower).
constexpr double kSlowModeFloorPad = 1.02;
constexpr double kSolarDegPerSec = 15.0 / 3600.0;
// ~800x sidereal, the classic Sky-Watcher maximum slew rate.
constexpr double kMaxMoveAxisRateDegPerSec = 800.0 * kSiderealDegPerSec;
// The Sky-Watcher argument limits and texts for the telescope command gate (#2258); the guide rate is finite and 0
// to 1x sidereal on both axes, checked before the connection (open-astro#1786).
constexpr util::TelescopeCommandLimits kCommandLimits = [] {
    util::TelescopeCommandLimits limits;
    limits.move_axis_axes = 2;
    limits.move_axis_max_rate = kMaxMoveAxisRateDegPerSec;
    // Sky-Watcher's stop is |rate| <= 1e-9, and the gate's test is <= too, so the epsilon is 1e-9 itself (#2605).
    limits.move_axis_stop_epsilon = 1e-9;
    limits.guide_rate_ra_min = limits.guide_rate_dec_min = 0.0;
    limits.guide_rate_ra_max = limits.guide_rate_dec_max = kSiderealDegPerSec;
    limits.pulse_guide_max_ms = kDefaultMaxPulseGuideMs;  // #2292: the motor controller sets no bound of its own
    limits.texts.pulse_duration = "PulseGuide duration must be 0 to 60000 ms";
    limits.texts.move_axis_axis = "MoveAxis axis must be 0 or 1";
    limits.texts.guide_rate_range = "Guide rate must be between 0 and 1x sidereal";
    limits.tracking_rate_max = 2;
    limits.texts.tracking_rate = "Unsupported tracking rate";
    return limits;
}();
static_assert(kCommandLimits.move_axis_stop_epsilon == 1e-9, "a Sky-Watcher MoveAxis rate of exactly 1e-9 is a stop");
// Above ~128x sidereal the controller needs high-speed (fast) mode.
constexpr double kFastModeThresholdDegPerSec = 128.0 * kSiderealDegPerSec;
constexpr auto kPositionCacheTtl = std::chrono::seconds(2);
// Longest a comms fault may serve last-known position/slewing state.
constexpr auto kStaleCacheLimit = std::chrono::seconds(10);
constexpr auto kOffsetModelHold = std::chrono::minutes(30);  // offset sessions serve the model this long
// Decision 0010, Sky-Watcher adoption. The poller samples both axes every
// kStatusPollPeriod (start to start; ticks missed behind a slow link are
// skipped, never made up). kSnapshotMaxAge is the FRESHNESS bound, two poll
// periods and under the limit guard's 250 ms MoveAxis poll: a frame older than
// it reads `stale`, and the guard then keeps its direct read. It is not the
// bound at which a getter refuses: that is the link-loss policy of decision
// 0009 (util::kLinkStalenessBound of latched fault), because a 200 ms refusal
// would drop Connected on any Wi-Fi hiccup. A link whose transaction takes
// longer than half a period reads stale on every frame and keeps the guard
// on its direct read; the getters still serve the frame.
constexpr auto kStatusPollPeriod = std::chrono::milliseconds(100);
constexpr auto kSnapshotMaxAge = std::chrono::milliseconds(200);
// The live limit guard (open-astro#436) polls a MoveAxis motion every 250 ms;
// a frame must go stale before the guard's next poll or the guard would read
// a frame it never refreshed. run_limit_guard()'s kManualPoll is that period.
constexpr auto kGuardManualPoll = std::chrono::milliseconds(250);
static_assert(kSnapshotMaxAge < kGuardManualPoll, "the snapshot freshness bound must undercut the guard's poll");
static_assert(kSnapshotMaxAge >= 2 * kStatusPollPeriod, "two poll periods, or a healthy link reads stale");
constexpr auto kPulseGuideCompletionDelay = std::chrono::milliseconds(1000);
constexpr auto kAxisStopTimeout = std::chrono::seconds(5);

// How long the CONNECT path may spend confirming that axes it just stopped
// have actually come to rest -- shared across BOTH axes, not per axis.
// Deliberately far shorter than kAxisStopTimeout, for two reasons. The whole
// connect has to fit inside the ~5 s a Platform 7 client (ConformU included)
// allows Connect() before abandoning it, and this phase is only one item in a
// sequence that also does ":e", ":a"/":b"/":g" and ":f" per axis, sometimes
// ":F"/":E", and a position-cache warm. And the confirmation is best effort
// by construction: ":K" is already on the wire before any polling starts, and
// running out of budget logs and continues rather than failing the connect --
// so a tight bound costs a log line, while a loose one costs the connect.
// One deceleration ramp is documented elsewhere here as able to exceed 1 s;
// 2 s covers that with margin and still leaves the rest of the budget free.
constexpr auto kConnectStopConfirmBudget = std::chrono::seconds(2);

// open-astro#521's relink window now lives in util/motion_policy.h,
// alongside open-astro#547's client-silence interval -- the two read as
// one policy (see that header for the full rationale) rather than two
// unrelated numbers.
using alpacacore::util::kRelinkMotionPreserveWindow;
// A goto the controller reports stopped can still be finishing its approach:
// EQM-35 Pro (MC fw 3.39), 2026-09-12, the third landing refinement read 11
// counts short of its target while ":f" already said stopped, and the
// tracking restart sent into that window left the RA axis running at ~2x
// sidereal for the rest of the session (ConformU "PulseGuide +9.0 North:
// East-West movement outside tolerance", RA change -5.68 s). Every clean
// landing in the same log read exactly on target. A slew is therefore
// complete only when the axis is stopped AND its count is unchanged across
// kLandingSettle; the post-slew tracking restart is then rate-checked.
constexpr auto kLandingSettle = std::chrono::milliseconds(60);
constexpr auto kLandingSettleTimeout = std::chrono::seconds(2);
constexpr auto kPostSlewRateWindow = std::chrono::milliseconds(300);
constexpr double kPostSlewRateTolerance = 0.25;
// Below this rate an in-place ":I" pulse adjustment is unreliable (and a
// non-positive rate needs a direction change ":I" cannot deliver).
constexpr double kMinInPlacePulseRateDegPerSec = 0.05 * kSiderealDegPerSec;
// Shortest RA pulse that still gets the sample-based "did the rate actually
// apply" check (see verify_live_rate_or_rekick). The check costs >= ~450 ms
// of wall time DURING the pulse (more at small rate deltas, where the sample
// window stretches to stay resolvable); on a typical 50-500 ms autoguider
// pulse that would dominate the pulse itself, so those rely on the ":J" kick
// alone (or, on a board that skips the re-latch, on the bare ":I" alone --
// see live_rate_change_needs_relatch()).
constexpr int kMinPulseForRateVerifyMs = 1500;
// verify_live_rate_or_rekick timing. kRateVerifyMaxWindow is the ceiling
// used by callers with no duration budget to respect (the RightAscensionRate
// /TrackingRate background task, and the pulse's own end-of-pulse restore
// check, which runs after the axis already stopped and so only adds
// latency, never overshoot). The pulse DISPATCH check is different: it
// samples while the axis is already running at the pulse rate, and its
// result only ever SHRINKS the remaining hold (never extends it -- see the
// call site), so a window bigger than the pulse's own duration would let
// the axis run at the pulse rate for longer than commanded. That call site
// caps its window at (duration - kRateVerifySettle) instead of this ceiling
// (bot review round 1 on open-astro/AlpacaBridge#248: a low-guide-rate pulse
// right at kMinPulseForRateVerifyMs could stretch to ~3.15 s, over 2x its
// commanded duration).
constexpr auto kRateVerifySettle = std::chrono::milliseconds(150);
constexpr auto kRateVerifyMinWindow = std::chrono::milliseconds(300);
constexpr auto kRateVerifyMaxWindow = std::chrono::milliseconds(3000);
// A pulse long enough to verify outlasts the settle: its dispatch window is never negative.
static_assert(std::chrono::milliseconds(kMinPulseForRateVerifyMs) > kRateVerifySettle);
// AutoHome (home index sensor) constants — SynScan/EQMod ":q"/":W" extended
// commands. Indexer reads: 0 = armed below the index, 0xFFFFFF = armed above,
// anything else = the count at which the sensor edge latched.
constexpr uint32_t kFeatureInquiry = 0x000001;
constexpr uint32_t kIndexerInquiry = 0x000000;
constexpr uint32_t kIndexerReset = 0x000008;
constexpr uint32_t kIndexerAbove = 0xFFFFFF;
// Hunt speeds (EQMod uses 800x for the coarse pass, 400x for the detect pass).
constexpr double kAutoHomeCoarseRateDegPerSec = 800.0 * kSiderealDegPerSec;
constexpr double kAutoHomeDetectRateDegPerSec = 400.0 * kSiderealDegPerSec;

// Signed axis angle in degrees from the raw 24-bit counter.
double counts_to_degrees(uint32_t counts, uint32_t cpr) {
    int32_t delta = static_cast<int32_t>(counts) - static_cast<int32_t>(kHomeCounts);
    return static_cast<double>(delta) * 360.0 / static_cast<double>(cpr);
}

uint32_t degrees_to_counts(double degrees, uint32_t cpr) {
    int32_t delta = static_cast<int32_t>(std::lround(degrees / 360.0 * static_cast<double>(cpr)));
    return (kHomeCounts + static_cast<uint32_t>(delta)) & kCountsMask;
}

}  // namespace

namespace detail {
namespace {
// Read by limit_guard_bodies_started() / limit_guard_bodies_running().
std::atomic<std::uint64_t> g_limit_guard_started{0};
std::atomic<int> g_limit_guard_running{0};
}  // namespace
}  // namespace detail

// What one poll measured (decision 0010): the raw axis angles and the
// controller's per-axis status, nothing derived. The dead-reckoned position,
// the commanded rates and every client-set value stay in the driver under
// mutex_, where a setter changes them and the next getter sees them.
struct PolledFrame {
    double ra_axis_deg = 0.0;
    double dec_axis_deg = 0.0;
    bool ra_running = false;
    bool ra_speed_mode = false;
    bool dec_running = false;
    bool dec_speed_mode = false;
    // Both axes report the ":F" initialization the connect made (open-astro#4009).
    bool board_initialised = true;

    // The controller reports a GOTO in progress while either axis runs in
    // GOTO mode; a tracking axis (speed mode) is not slewing.
    bool goto_running() const { return (ra_running && !ra_speed_mode) || (dec_running && !dec_speed_mode); }

    // False once the driver itself changed what the flags describe (a slew,
    // park or home ended, a sync re-framed the axes) after the poll that
    // measured them: the flags then say nothing until the next poll, and the
    // driver's own operation flags are the answer for Slewing meanwhile.
    bool status_current = true;
};

class SkyWatcherTelescopeDriver : public TelescopeDriver, protected alpacacore::AsyncConnectable {
    // Decision 0016: getters never wait on device I/O. Two locks, in this order:
    //   transition_mutex_ -> io_mutex_ (the operation lock) -> mutex_ (the state lock, a leaf)
    // io_mutex_ keeps one command's exchanges and state writes together, as mutex_ alone did before: every
    // command that reaches the wire holds it for the whole command and releases it wherever it released
    // mutex_ (a sleep, a wait); the status poll's sample holds neither lock (see Wire). mutex_ is never held
    // ACROSS an exchange: every call through Wire drops it for the call and takes it back after. A getter
    // takes mutex_ alone, so it waits at most for the few state writes between two exchanges. The wrapper's
    // own per-link lock serialises the wire itself.
    //
    // The gate itself (which locks this thread holds, StateLock's two modes, dropping mutex_ around an exchange)
    // is util::LockGate (lock_gate.h, #1729). A full lock table refuses the StateLock with DriverException
    // before it takes any lock (decision 0016 Rule 6, #1730).
    //
    // duty_transition_mutex_ is not a leaf (it is held across a join): start_duty_worker() and stop_duty_worker() hold
    // it for their whole body, join included, so two callers cannot overlap on the duty_ slot. They are called with no
    // other driver lock held (except set_connected()'s transition_mutex_, which comes first), and no slot body takes
    // it: duty_loop() never calls either, so a join under it cannot wait on a body that waits on it (decision 0006).

public:
    // The driver's state lock, with the operation lock above it in Mode::Io (util::StateLock). Mode::State is
    // for members that touch no wire: the getters, the set_connected() link probe, restart_duty_worker_if_armed().
    using StateLock = util::StateLock;

    // A dispatch that lost its axis to a newer motion command. Distinct from AlpacaException only so a pulse
    // body logs it at INFO: it is an expected outcome, not a failure (#2467).
    struct MotionSupersededError : AlpacaException {
        MotionSupersededError(const std::string& message, util::StopReason reason)
            : AlpacaException(message), reason(reason) {}
        util::StopReason reason;  // Superseded: a newer command owns the axis. Cancelled: a stop took it.
    };

private:
    // Every exchange with the motor board goes through this gate. A caller that holds the state lock
    // gives it up for the call and takes it back after (also when the call throws); the operation lock,
    // if it holds one, stays. A caller holding neither (the status poll, a pulse task between its locked
    // sections) calls straight through: the wrapper serialises it.
    class Wire {
    public:
        explicit Wire(const SkyWatcherTelescopeDriver& driver) : driver_(driver) {}

        template <typename F>
        decltype(auto) call(F&& f) const {
            // Dropping mutex_ is only safe under the operation lock: without it a second command could
            // interleave with this exchange. Every caller that holds mutex_ without io_mutex_ is Mode::State
            // (the getters, the set_connected() link probe, restart_duty_worker_if_armed()), and none of them
            // reaches the wire; the gate asserts it.
            return driver_.lock_gate_.exchange([&]() -> decltype(auto) { return f(*driver_.protocol_); });
        }

        bool connect(const ConnectionInfo& info) const {
            return call([&](auto& p) { return p.connect(info); });
        }
        std::string connect_failure() const { return driver_.protocol_->connect_failure(); }
        void disconnect() const {
            call([](auto& p) { p.disconnect(); });
        }
        std::string send_raw_command(const std::string& frame) const {
            return call([&](auto& p) { return p.send_raw_command(frame); });
        }
        MotorBoardInfo get_motor_board_info() const {
            return call([](auto& p) { return p.get_motor_board_info(); });
        }
        AxisParameters get_axis_parameters(int axis) const {
            return call([&](auto& p) { return p.get_axis_parameters(axis); });
        }
        uint32_t get_steps_per_worm(int axis) const {
            return call([&](auto& p) { return p.get_steps_per_worm(axis); });
        }
        uint32_t inquire_position(int axis) const {
            return call([&](auto& p) { return p.inquire_position(axis); });
        }
        AxisStatus inquire_status(int axis) const {
            return call([&](auto& p) { return p.inquire_status(axis); });
        }
        void set_position(int axis, uint32_t counts) const {
            call([&](auto& p) { p.set_position(axis, counts); });
        }
        void initialization_done(int axis) const {
            call([&](auto& p) { p.initialization_done(axis); });
        }
        void set_motion_mode(int axis, char mode, char direction) const {
            call([&](auto& p) { p.set_motion_mode(axis, mode, direction); });
        }
        void set_goto_target(int axis, uint32_t counts) const {
            call([&](auto& p) { p.set_goto_target(axis, counts); });
        }
        void set_step_period(int axis, uint32_t t1_preset, bool with_readback = true) const {
            call([&](auto& p) { p.set_step_period(axis, t1_preset, with_readback); });
        }
        void disable_step_period_readback() const { driver_.protocol_->disable_step_period_readback(); }
        void start_motion(int axis) const {
            call([&](auto& p) { p.start_motion(axis); });
        }
        void stop_motion(int axis) const {
            call([&](auto& p) { p.stop_motion(axis); });
        }
        void instant_stop(int axis) const {
            call([&](auto& p) { p.instant_stop(axis); });
        }
        // One axis may reject its command while the other still answers. Keep the first failure for the caller.
        using AxisStop = void (Wire::*)(int) const;
        void stop_both(AxisStop stop) const {
            std::exception_ptr failure;
            for (const int axis : {kAxisRa, kAxisDec}) {
                try {
                    (this->*stop)(axis);
                } catch (...) {
                    if (!failure) failure = std::current_exception();
                }
            }
            if (failure) std::rethrow_exception(failure);
        }
        uint32_t get_feature(int axis, uint32_t inquiry) const {
            return call([&](auto& p) { return p.get_feature(axis, inquiry); });
        }
        void set_feature(int axis, uint32_t command) const {
            call([&](auto& p) { p.set_feature(axis, command); });
        }

    private:
        const SkyWatcherTelescopeDriver& driver_;
    };
    Wire wire() const { return Wire(*this); }

public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    SkyWatcherTelescopeDriver(int device_number, const ConnectionInfo& connection_info,
                              std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
                              std::optional<double> site_elevation_m,
                              std::unique_ptr<SkyWatcherProtocolWrapper> protocol,
                              util::ConnectionResolver<ConnectionInfo> connection_resolver = {},
                              util::MotionLimits motion_limits = {},
                              util::TaskClock& clock = util::default_task_clock(),
                              DecAxisSenseSetting dec_axis_sense_setting = DecAxisSenseSetting::Auto,
                              BacklashSettings backlash = {})
        : AsyncConnectable("SkyWatcher"),
          device_number_(device_number),
          connection_info_(connection_info),
          connection_resolver_(std::move(connection_resolver)),
          motion_limits_(motion_limits),
          protocol_(protocol ? std::move(protocol) : std::make_unique<SkyWatcherProtocolWrapper>()),
          clock_(clock),
          site_latitude_(site_latitude_deg.value_or(0.0)),
          site_elevation_m_(site_elevation_m.value_or(0.0)),
          // open-astro#274: survive the .value_or(0.0) collapse. 0.0/0.0 is a
          // real place, so the magic value cannot stand in for "never set";
          // only the optionals know, and only here.
          site_latitude_set_(site_latitude_deg.has_value()),
          site_elevation_set_(site_elevation_m.has_value()),
          dec_axis_sense_setting_(dec_axis_sense_setting),
          backlash_(backlash) {
        guide_rate_.ra = kDefaultGuideRateDegPerSec;
        guide_rate_.dec = kDefaultGuideRateDegPerSec;
        client_clock_.site_longitude = site_longitude_deg.value_or(0.0);
        client_clock_.site_longitude_set = site_longitude_deg.has_value();
        // Decision 0009: the staleness bound and link-lost stamp run on the
        // driver's task clock.
        protocol_->set_task_clock(clock_);
        seams_.slew_spawn.bind(slew_);
        seams_.abort_verify_spawn.bind(abort_verify_);
        seams_.move_axis_cap_spawn.bind(move_axis_cap_);
        seams_.limit_guard_spawn.bind(limit_guard_);
        seams_.status_poll_spawn.bind(status_poll_);
        seams_.rate_verify_spawn.bind(rate_verify_);
        seams_.duty_spawn.bind(duty_);
        seams_.pulse_ra_spawn.bind(pulse_ops_[0]);
        seams_.pulse_dec_spawn.bind(pulse_ops_[1]);
        seams_.move_axis_stop_spawn.bind_sink([this](util::TestSpawn::Spawn spawn) {
            stop_ops_[0].set_spawn_for_testing(spawn);
            stop_ops_[1].set_spawn_for_testing(std::move(spawn));
        });
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~SkyWatcherTelescopeDriver() override {
        // Base contract: block/join the connection task FIRST, then cancel and
        // join the slew/pulse task threads, all before members are destroyed.
        shutdown_connection();
        cancel_async_tasks();
        if (connected_) {
            try {
                // Qualified: virtual dispatch is already gone in a destructor.
                SkyWatcherTelescopeDriver::set_connected(false);
            } catch (...) {  // NOLINT(bugprone-empty-catch): nothing to do in a destructor
                // Destructor: nothing useful to do with a disconnect failure.
            }
        }
    }

    int get_device_number() const override { return device_number_; }

    // mount_code_to_name()'s fallback for a board not in its table, "Mount (code 0xNN)": no model to name.
    static bool is_unknown_board(const std::string& model) { return model.rfind("Mount (code ", 0) == 0; }

    // Model comes from the ":e" mount-code byte captured at connect. Falls back
    // to the generic name while disconnected. Served from the narrow firmware
    // mutex so it stays inside ConformU's 0.1 s FAST target. Brand + model only
    // (decision 0024): the SynScan driver gives the same mount the same name, and
    // the Description below names the EQMOD path.
    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (model_cache_.empty() || is_unknown_board(model_cache_)) {
            return "Sky-Watcher Telescope";
        }
        return "Sky-Watcher " + model_cache_;
    }

    DeviceType get_device_type() const override { return DeviceType::Telescope; }

    std::string fallback_unique_id() const override { return "SkyWatcher_" + std::to_string(device_number_); }

    // "EQMOD" is the ecosystem's name for the direct motor-controller path
    // (INDI "EQMod Mount", ASCOM "EQMOD"); it holds for every transport this
    // driver speaks (built-in USB, EQDIR cable, a handset in PC Direct Mode,
    // Wi-Fi). open-astro#582: the web UI shows the Description, so every
    // connected eps source is named here. It is kept with the model across a
    // disconnect, like the model itself.
    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        std::string source;
        switch (eps_source_) {
            case EpsSource::Measured:
                source = ", eps: measured";
                break;
            case EpsSource::Override:
                source = dec_axis_sense_setting_ == DecAxisSenseSetting::Reversed ? ", eps: override reversed"
                                                                                  : ", eps: override normal";
                break;
            case EpsSource::Unmeasured:
                source = ", eps: unmeasured default";
                break;
            case EpsSource::IdentifyFailed:
                source = ", eps: identify failed";
                break;
            case EpsSource::None:
                break;
        }
        // "Mount (code 0xNN)" -> "unknown board 0xNN", short enough for the 64 characters of a Description with
        // every eps source.
        if (is_unknown_board(model_cache_)) {
            return "Sky-Watcher EQMOD, unknown board " + model_cache_.substr(12, model_cache_.size() - 13) + source;
        }
        return "Sky-Watcher EQMOD direct mount" + source;
    }

    std::string get_driver_info() const override { return "AlpacaCore EQMOD Direct Driver v0.1"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Motor board firmware captured at connect; surfaced in the web UI only,
    // under its own narrow mutex (as a leaf, like the rest of the identity) so a
    // configureddevices poll never waits on the multi-second connect.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_cache_.empty()) {
            return std::nullopt;
        }
        return firmware_cache_;
    }

    int get_interface_version() const override { return 4; }

    // Lock-free (decision 0016 rule 3): connected_ is an atomic, link_alive() takes no I/O lock and the
    // frame age is read from the snapshot, so a poll of Connected never waits on an exchange.
    bool get_connected() const override {
        if (session_connecting_.load()) {
            return false;
        }
        // open-astro#445: connected_ records that a connect succeeded; the
        // link is asked too, so a pulled adapter reads false at once.
        return connected_ && protocol_->link_alive() && !frame_lost_locked();
    }

    // Takes no mutex_, so the management listing never waits on a connect.
    // Not free of side effects: link_alive() closes the stale fd once the
    // adapter is gone (as get_connected() does), so a listing poll can be the
    // call that tears down a pulled link. Three faults, most specific first: the
    // exchange latch, a board that restarted under a recovered link (every
    // read fails until a reconnect), and a link lost while a client still
    // holds the session (a pulled adapter, which drops Connected).
    std::string get_link_fault() const override {
        std::string fault = protocol_->link_fault();
        if (!fault.empty()) {
            return fault;
        }
        {
            std::lock_guard<std::mutex> lock(link_fault_mutex_);
            if (!published_board_reset_fault_.empty()) {
                return published_board_reset_fault_;
            }
        }
        if (session_open_.load() && !protocol_->link_alive()) {
            return "link to the motor controller lost; reconnect";
        }
        return {};
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        const Wire protocol = wire();
        // Decision 0016: the whole call runs under transition_mutex_, which no getter takes. Every exchange
        // below goes through Wire, with mutex_ free; io_mutex_ is held from the first state write to the end.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        bool relink = false;
        // open-astro#2407: what ran before cancel_async_tasks(). A cancelled slew body clears goto_in_progress_ and
        // the Park/FindHome flags on its way out, so the disconnect branch's failed-stop catch reads this sample.
        bool driver_motion_before_cancel = false;
        if (!connected) {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            // A stop still being checked counts: the board may not have obeyed it (#3348).
            driver_motion_before_cancel = connected_ && (driver_motion_active_locked() || abort_braking_locked());
        }
        if (connected) {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            relink = connected_ && link_lost_locked();
            if (relink) {
                note_motion_at_link_loss_locked();  // before cancel_async_tasks() clears the flags
            }
        }
        if (!connected || relink) {
            // Join background task threads BEFORE taking the locks (they take them).
            // A relink tears a session down too: a slew task left over from
            // the lost link must not resume against the new one.
            cancel_async_tasks();
        }
        StateLock lock(lock_gate_);
        if (connected && !relink && connected_ && link_lost_locked()) {
            // The loss became visible after the probe above, so the tasks were
            // not cancelled. A slew task blocked on mutex_ would wake to the
            // reconnected session and resume against the new link: drop the
            // lock and join it first, as the probe path does.
            relink = true;
            note_motion_at_link_loss_locked();
            lock.unlock();
            cancel_async_tasks();
            lock.lock();
        }
        // A probe's verdict stands once the tasks are cancelled: the poll can
        // publish a fresh frame while cancel_async_tasks() joins it, and the
        // idempotency return would then leave the session with no poll.
        if (connected && connected_ && (relink || link_lost_locked())) {
            // open-astro#445: a connect against a dead link used to hit the
            // idempotency return below and report success with no reconnect.
            // Settle the dead session first, then run the gates as for any
            // disconnected device.
            ALPACA_LOG_WARN("SkyWatcher", "Connect requested on a lost link; reconnecting");
            note_motion_at_link_loss_locked();
            session_open_.store(false);
            snapshot_.reset();
            connected_ = false;  // before the close: a getter during it reads NotConnected (decision 0016)
            protocol.disconnect();
            reset_runtime_state_locked();
        }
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
            // Decision 0019 (#1474): no site is needed to connect. The members
            // that point by the site refuse until it is set (require_site_locked()),
            // and the connect sends nothing whose meaning depends on it.
            // An auto-detected mount resolves its port or host here, not in the factory (#659). The scan
            // (serial probe, UDP discovery) goes through Wire like every exchange: the state lock is
            // released for it, so a Slewing, Tracking or AtPark read meanwhile answers NotConnected at once,
            // and is taken back before the outcome or its exception leaves. The connection members the scan
            // writes are read only under transition_mutex_, which this call holds; io_mutex_ stays held.
            protocol.call([&](auto&) {
                util::connect_resolved(
                    connection_info_, connection_resolved_, connection_resolver_,
                    [&protocol](const ConnectionInfo& info) {
                        if (!protocol.connect(info)) {
                            // Every refused connect() names its reason (SkyWatcherProtocolWrapper::connect_failure()).
                            const std::string reason = protocol.connect_failure();
                            const bool serial = info.type == ConnectionType::Serial;
                            const std::string where =
                                serial ? info.port_path : info.host + ":" + std::to_string(info.udp_port);
                            const std::string text =
                                serial ? "Could not open " + where + " for the Sky-Watcher mount: " + reason +
                                             ". Check the Serial Port setting."
                                       : "Could not reach the Sky-Watcher mount at " + where + ": " + reason +
                                             ". Check the Host setting and that the mount is on.";
                            // Unanswered UDP endpoint, vanished serial node, or a port another
                            // connected device now holds (#1202): stale, re-scan.
                            if (!serial || util::serial_endpoint_stale(info.port_path)) {
                                throw util::StaleEndpoint(text);
                            }
                            throw AlpacaException(text);
                        }
                    },
                    "SkyWatcher");
            });
            // The session is open for the connect's own exchanges, but not yet for a client: a getter reads
            // NotConnected until the connect has finished (see check_connected()), as when mutex_ was held
            // across the whole connect.
            session_connecting_.store(true);
            struct ConnectingGuard {
                std::atomic<bool>& flag;
                ~ConnectingGuard() { flag.store(false); }
            } connecting_guard{session_connecting_};
            connected_ = true;
            reset_runtime_state_locked();
            session_open_.store(true);

            try {
                MotorBoardInfo board = protocol.get_motor_board_info();
                {
                    std::lock_guard<std::mutex> fwlock(firmware_mutex_);
                    firmware_cache_ = board.firmware_version;
                    model_cache_ = board.model_name;
                }
                // The code in hex as well: comments, docs and
                // measured_dec_axis_sense() name boards as 0x32, 0x45, ...
                char code_hex[8];
                std::snprintf(code_hex, sizeof(code_hex), "0x%02X", static_cast<unsigned>(board.mount_code));
                ALPACA_LOG_INFO("SkyWatcher", "Motor board: " + board.model_name + " (mount code " + code_hex + ", " +
                                                  std::to_string(static_cast<int>(board.mount_code)) + "), firmware " +
                                                  board.firmware_version);
                resolve_dec_axis_sense_locked(board.mount_code);                        // open-astro#458, #582
                live_rate_relatch_ = live_rate_change_needs_relatch(board.mount_code);  // open-astro#666
                if (!step_period_readback_usable(board.mount_code)) {                   // open-astro#686
                    protocol.disable_step_period_readback();
                    ALPACA_LOG_INFO("SkyWatcher",
                                    "Step-period readback (':i') off for this board: it answers FFFFFF whatever was "
                                    "written (open-astro#686)");
                }
            } catch (...) {
                // A board that will not answer ":e" is still usable, so never
                // fail the connect over it -- but do not keep a previous
                // connection's identity either. Identity is not cosmetic: it
                // picks the measured dec-axis sense, and without it the session
                // runs on the unmeasured model (open-astro#458).
                if (dec_axis_sense_setting_ != DecAxisSenseSetting::Auto) {
                    dec_axis_sense_ = override_dec_axis_sense();
                    ALPACA_LOG_WARN("SkyWatcher", "Motor board not identified; dec-axis sense eps = " +
                                                      std::string(dec_axis_sense_ > 0 ? "+1" : "-1") +
                                                      " from the user override (decAxisSense, open-astro#582)");
                } else {
                    ALPACA_LOG_WARN("SkyWatcher",
                                    "Motor board not identified; dec-axis sense eps from the unmeasured-board default "
                                    "(k = +1), which is 12 h out in hour angle on a board whose measured dec-axis "
                                    "sense differs; set decAxisSense to override it (open-astro#458, #582)");
                }
                std::lock_guard<std::mutex> fwlock(firmware_mutex_);
                firmware_cache_.clear();
                model_cache_.clear();
                eps_source_ = dec_axis_sense_setting_ != DecAxisSenseSetting::Auto ? EpsSource::Override
                                                                                   : EpsSource::IdentifyFailed;
            }

            // open-astro#445: the sequence below is the first thing the board
            // is really asked (":e" above may fail by design). If it throws,
            // the port leads nowhere useful: do not stay latched as connected.
            try {
                axis_params_[0] = protocol.get_axis_parameters(kAxisRa);
                axis_params_[1] = protocol.get_axis_parameters(kAxisDec);
                read_backlash_rates_locked(protocol);

                // Feature inquiry (":q" data 0x000001): bit 0x04 = home index
                // sensor. Wave 100i reports it on both axes (0x100C); older
                // boards reject ":q" entirely, so failure just disables AutoHome.
                has_home_indexer_ = false;
                try {
                    uint32_t ra_features = protocol.get_feature(kAxisRa, kFeatureInquiry);
                    uint32_t dec_features = protocol.get_feature(kAxisDec, kFeatureInquiry);
                    has_home_indexer_ = (ra_features & 0x04) && (dec_features & 0x04);
                } catch (...) {  // NOLINT(bugprone-empty-catch): no :q means no AutoHome
                    // ":q" unsupported on this motor board.
                }

                // First power-up: position registers default to the home offset but
                // the controller reports "not initialized" and rejects motion until
                // ":F" is sent. Only stamp the home position when uninitialized so a
                // reconnect never clobbers an aligned session.
                AxisStatus entry_status[2];
                for (int axis = kAxisRa; axis <= kAxisDec; ++axis) {
                    AxisStatus status = protocol.inquire_status(axis);
                    entry_status[axis - 1] = status;
                    if (!status.init_done) {
                        protocol.set_position(axis, kHomeCounts);
                        protocol.initialization_done(axis);
                    }
                }
                // open-astro#521: the connect sequence used to consume only the
                // init_done bit above and discard `running` in the same reply,
                // so an axis still turning after a cable pull was neither
                // stopped nor reported.
                adopt_surviving_motion_locked(entry_status);
            } catch (...) {
                session_open_.store(false);
                connected_ = false;  // before the close, as in the disconnect branch below
                protocol.disconnect();
                reset_runtime_state_locked();
                // Every exchange above throws AlpacaException; a serial one names the port.
                try {
                    throw;
                } catch (const AlpacaException& e) {
                    if (connection_info_.type == ConnectionType::Serial) {
                        throw AlpacaException(std::string("The Sky-Watcher mount on ") + connection_info_.port_path +
                                                  " did not reply (" + e.what() +
                                                  "). Check the Serial Port setting and that the mount is on.",
                                              e.error_code());
                    }
                    throw;
                }
            }

            // Warm the position cache so first property reads stay inside
            // ConformU fast-response targets.
            try {
                seed_snapshot_locked();
            } catch (...) {  // NOLINT(bugprone-empty-catch): warm-up only, the poll retries
                // Warm-up only; the first poll retries.
            }
        } else {
            stop_axes_before_close_locked(driver_motion_before_cancel);
            session_open_.store(false);
            // Decision 0016, item 4: connected_ goes false under mutex_ BEFORE the close, which runs through
            // Wire with mutex_ released; a getter during the close reads NotConnected, not a closing link.
            // cancel_async_tasks() joined the pulses and then the MoveAxis caps. From here no pulse that cannot stop
            // its axis arms a cap any more (#4328): fail_end_locked() asks for connected_.
            connected_ = false;
            protocol.call([this](auto& p) {
                seams_.disconnect_before_close();
                p.disconnect();
            });
            // Identity (model/firmware) is left as last known-good: a clean
            // disconnect doesn't change what mount this is, and clearing it
            // here made the web UI / configureddevices listing revert to a
            // generic name for any not-currently-connected device even after
            // a successful identify -- unlike the synscan driver, which
            // never clears mount_model_id_ on disconnect. The connect
            // sequence's own ":e" failure handler above still clears both on
            // a failed re-identify, so a genuinely different or unreachable
            // board on reconnect is never shown under a stale name.
            reset_runtime_state_locked();
        }
        if (connected) {
            // One poll body for the life of the connection (decision 0010),
            // started with no mutex held (AsyncOperation rule 10).
            std::optional<util::MotionClaim> relink_watch;
            if (std::exchange(relink_stop_unverified_, false)) {
                relink_watch = motion_owner_.observe(util::MotionOwner::kBothAxes);
                abort_braking_watch_ = relink_watch;  // Slewing reads true until the stop is verified
                leave_axes_to_client_locked(relink_watch->axes);
            }
            lock.unlock();
            try {
                start_status_poller();
                if (relink_watch) start_abort_verify(*relink_watch);
            } catch (...) {
                // open-astro#3011: the poll is the only silence detector while idle, so the connect fails and
                // closes the link, as Bisque and Celestron do. Undone as the disconnect branch does: tasks a
                // client started since the unlock are joined and the axes get a best-effort stop.
                {
                    StateLock sample(lock_gate_, StateLock::Mode::State);
                    driver_motion_before_cancel = driver_motion_active_locked();
                }
                cancel_async_tasks();
                StateLock relock(lock_gate_);
                stop_axes_before_close_locked(driver_motion_before_cancel);
                session_open_.store(false);
                connected_ = false;  // before the close, as in the disconnect branch
                protocol.disconnect();
                reset_runtime_state_locked();
                throw;
            }
        }
    }

    std::vector<std::string> get_supported_actions() const override {
        if (!get_connected()) return {};  // listed while connected, like every telescope action
        return {std::string(util::kFindHomeSensorSearchAction), std::string(util::kMotionSafetyAction)};
    }

    std::string action(std::string_view action_name, std::string_view action_parameters) override {
        (void)action_parameters;
        if (util::is_findhome_sensor_search_action(action_name)) {
            // From the feature inquiry at connect, no device I/O: a board that reports the home index sensor on
            // both axes (Wave) runs AutoHome, which hunts the sensor and re-anchors the count frame. Every other
            // board's FindHome is the count-frame goto to the power-on index, true only if powered on at home.
            if (!get_connected())
                throw AlpacaException("Not connected to Sky-Watcher mount", AlpacaError::NotConnected);
            StateLock lock(lock_gate_, StateLock::Mode::State);
            const bool sensor_search = has_home_indexer_;
            return util::format_findhome_sensor_search(
                sensor_search, sensor_search ? util::kFindHomeIndexSearch : util::kFindHomeGotoStoredHome, "");
        }
        if (util::is_motion_safety_action(action_name)) {
            // #2819: SideOfPier comes from the Dec axis position the board reports. The board has no limits; the
            // driver's own (#436, set at construction) count only when both the altitude and meridian limit are set.
            if (!get_connected())
                throw AlpacaException("Not connected to Sky-Watcher mount", AlpacaError::NotConnected);
            const bool limits = motion_limits_.altitude_limit_enabled() && motion_limits_.meridian_limit_enabled();
            return util::format_motion_safety(!allow_raw_motion_commands(), util::PierSideSource::Mechanical, limits);
        }
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }

    bool can_action(std::string_view action_name) const override {
        return get_connected() &&
               (util::is_findhome_sensor_search_action(action_name) || util::is_motion_safety_action(action_name));
    }

    // #2818: each Command* member sends only an inquiry on the Sky-Watcher allow-list (util/raw_command_policy.h),
    // whatever `raw` says, unless the device's "Allow raw motion commands" setting is on; anything else is
    // InvalidOperation with nothing sent. That also closes the raw path past the #436 motion limits by default; with
    // the setting on it stays raw (no limit check). The writability check stays first (NotConnected, a link fault).
    std::string command_blind(std::string_view command, bool raw) override {
        (void)raw;
        StateLock lock(lock_gate_);
        check_writable_locked();
        const std::string checked =
            util::checked_raw_command(util::RawCommandProtocol::SkyWatcherDirect, util::kCommandBlindMember, command,
                                      allow_raw_motion_commands());
        wire().send_raw_command(checked + "\r");
        return "";
    }

    bool command_bool(std::string_view command, bool raw) override {
        (void)raw;
        StateLock lock(lock_gate_);
        check_writable_locked();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::SkyWatcherDirect, util::kCommandBoolMember, command, allow_raw_motion_commands());
        std::string reply = wire().send_raw_command(checked + "\r");
        return !reply.empty() && reply[0] == '=';
    }

    std::string command_string(std::string_view command, bool raw) override {
        (void)raw;
        StateLock lock(lock_gate_);
        check_writable_locked();
        const std::string checked =
            util::checked_raw_command(util::RawCommandProtocol::SkyWatcherDirect, util::kCommandStringMember, command,
                                      allow_raw_motion_commands());
        return wire().send_raw_command(checked + "\r");
    }

    AlignmentMode get_alignment_mode() const override {
        // The Wave is a strain-wave EQ mount; it points and flips like a GEM
        // (two pier sides), so GermanPolar matches client expectations.
        return AlignmentMode::GermanPolar;
    }

    double get_altitude() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        require_site_locked();
        serve_position_locked();
        auto [alt, az] = compute_alt_az_locked();
        (void)az;
        return alt;
    }

    // The optics and SlewSettleTime are the client's values, not the mount's: the state lock alone and no fault
    // refusal, but NotConnected while disconnected, connecting or lost like every other member (ASCOM contract
    // precedence). The optics setters are not ASCOM members: the catalog and updatedevice (#2057) inject the
    // configured values with them, connected or not.
    double get_aperture_diameter() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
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
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        const double d = aperture_diameter_m_;
        return d > 0.0 ? std::numbers::pi * (d / 2.0) * (d / 2.0) : 0.0;
    }

    bool get_at_home() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // open-astro#882: commanded state, not a wire read
        return at_home_;
    }

    bool get_at_park() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // open-astro#882: commanded state, not a wire read
        return parked_;
    }

    double get_azimuth() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        require_site_locked();
        serve_position_locked();
        auto [alt, az] = compute_alt_az_locked();
        (void)alt;
        return az;
    }

    bool get_can_find_home() const override { return true; }
    bool get_can_park() const override { return true; }
    bool get_can_pulse_guide() const override { return true; }

    bool get_is_pulse_guiding() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // open-astro#882: commanded state, not a wire read
        for (const std::string& error : pulse_errors_) {
            if (!error.empty()) throw AlpacaException(error, AlpacaError::DriverException);
        }
        const auto now = clock_.now();
        for (int i = 0; i < 2; ++i) {
            if (pulse_axis_active_[i] && !pulse_hold_[i].active(now)) {
                pulse_axis_active_[i] = false;
            }
        }
        // open-astro#559: the ASCOM property follows each pulse task's
        // actual end, not the ownership deadline above, which runs a fixed
        // second past the commanded duration and is now only a backstop.
        // open-astro#620: IsPulseGuiding is true while EITHER axis pulses --
        // ASCOM allows RA and Dec PulseGuide to run concurrently.
        return pulse_axis_in_motion_[0] || pulse_axis_in_motion_[1];
    }

    bool get_can_set_declination_rate() const override { return true; }
    bool get_can_set_guide_rates() const override { return true; }
    bool get_can_set_park() const override { return true; }
    bool get_can_set_pier_side() const override { return false; }
    bool get_can_set_right_ascension_rate() const override { return true; }
    bool get_can_set_tracking() const override { return true; }
    bool get_can_slew_alt_az() const override { return false; }
    bool get_can_slew_alt_az_async() const override { return false; }
    bool get_can_sync_alt_az() const override { return false; }
    bool get_can_slew() const override { return true; }
    bool get_can_slew_async() const override { return true; }
    bool get_can_sync() const override { return true; }
    bool get_can_unpark() const override { return true; }

    double get_declination() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        require_site_locked();
        serve_position_locked();
        auto [ra, dec] = compute_ra_dec_locked();
        (void)ra;
        return std::clamp(dec, -90.0, 90.0);
    }

    double get_declination_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // open-astro#882: commanded state, not a wire read
        return dec_rate_arcsec_per_sec_;
    }

    // DeclinationRate (arcsec/s): while tracking, the Dec axis runs a
    // speed-mode motion at the offset rate; rates below the slow-mode floor
    // (~0.26 arcsec/s, ":I" clamps at 0xFFFFFF) are produced by duty-cycling.
    // Issue #214 re-attempt: the previously-suspected hardware anomalies were
    // bench-disproven (axis tracks 5-320 as/s within 0.2%; no ":I" read
    // glitches) — both were artifacts of the pre-#216 refinement-goto races.
    void set_declination_rate(double rate) override {
        // #2287: the argument check runs first; NaN was stored and applied
        util::check_rate_offset_arguments(kCommandLimits, util::RateOffsetAxis::Declination, rate);
        {
            // Idempotence check BEFORE reaping: a same-value rewrite must not
            // tear down a running duty worker it would never restart.
            StateLock lock(lock_gate_);
            check_writable_locked();
            require_site_locked();  // the Dec sign reads the hemisphere
            if (tracking_rate_ != 0) {
                throw AlpacaException("DeclinationRate can only be set at the Sidereal drive rate",
                                      AlpacaError::InvalidOperation);
            }
            if (rate == 0.0) {
                stop_surviving_dec_locked("DeclinationRate=0");
            }
            if (rate == dec_rate_arcsec_per_sec_ && !dec_offset_missing_locked() &&
                !(rate == 0.0 && dec_offset_moves_locked())) {
                return;  // idempotent rewrite: leave the running motion alone (a start or stop that failed goes again)
            }
        }
        stop_duty_worker();
        bool need_duty = false;
        try {
            StateLock lock(lock_gate_);
            check_writable_locked();
            if (tracking_rate_ != 0) {
                throw AlpacaException("DeclinationRate can only be set at the Sidereal drive rate",
                                      AlpacaError::InvalidOperation);
            }
            dec_rate_arcsec_per_sec_ = rate;
            // Per axis, for the same reason set_right_ascension_rate() and
            // set_site_latitude() ask per axis: only an operation that owns
            // the DEC axis re-applies the Dec offset when it releases it. An
            // East/West pulse or an RA MoveAxis made the whole-mount
            // predicate true while owning only RA, and its restore rewrites
            // the RA step period and never calls apply_dec_rate_offset_locked(),
            // so a continuous (at-or-above-floor) offset was stranded until
            // the next DeclinationRate write, tracking toggle or slew --
            // comet or satellite tracking while autoguiding is the way in
            // (round-3 review finding). The sub-floor duty path recovered on
            // its own through the duty worker's start gate; the continuous
            // one did not.
            const bool busy = axis_busy_locked(kAxisDec);
            if (!busy) {
                anchor_model_locked();  // continuous anchor: no position jump on a rate change
            }
            // #4048: a zero stops an offset in any state. While a Tracking=false waits for RA the rate is only stored:
            // that write ends the offset itself, or applies the rate when it fails.
            dec_write_ = motion_owner_.observe(axis_bit(kAxisDec));
            if (tracking_effectively_on_locked() ||
                (rate == 0.0 && tracking_off_pending_ == 0 && dec_offset_moves_locked())) {
                apply_dec_rate_offset_locked(lock, /*defer_motion=*/busy);
            }
            need_duty = ra_duty_rate_deg_s_ != 0.0 || dec_duty_rate_deg_s_ != 0.0;
        } catch (...) {
            restart_duty_worker_if_armed();  // stop_duty_worker() above joined it
            throw;
        }
        if (need_duty) {
            start_duty_worker();
        }
    }

    bool get_tracking() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // open-astro#882: commanded state, not a wire read
        // Kept as a write under the state lock, not moved into the poll's publish (#1600): the settle
        // writes only tracking_, ra_stop_ and restore_tracking_after_slew_, all guarded
        // by mutex_, which this getter holds, and reads the published snapshot, so it touches no wire and
        // needs no io_mutex_. It settles only while its stop still owns RA (its motion claim,
        // axis_busy_locked() and tracking_restart_pending_locked() checks inside). Settling here keeps Tracking exact
        // at the read; a settle in the publish would leave it true until the next poll.
        return read_tracking_locked();
    }

    void set_tracking(bool tracking) override {
        const auto duty_rates = [this] {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            return std::pair{ra_duty_rate_deg_s_, dec_duty_rate_deg_s_};
        };
        const auto before = duty_rates();
        try {
            write_tracking(tracking);
        } catch (...) {
            // A write that failed may have armed a rate under the floor all the same: RA of a Tracking=true whose start
            // of Dec the board refused, or a DeclinationRate in a Tracking=false (apply_dec_write_locked()). With no
            // new rate the worker is left alone: a start that a link fault refuses sends nothing.
            if (duty_rates() != before) restart_duty_worker_if_armed();
            throw;
        }
    }

    void write_tracking(bool tracking) {
        bool need_duty = false;
        bool started = false;
        {
            StateLock lock(lock_gate_);
            if (tracking) {
                check_writable_locked();
                check_not_parked_locked("Tracking");
                require_site_locked();  // the RA drive direction reads the hemisphere
            } else {
                check_stop_allowed_locked();  // open-astro#2068: the stop is sent on a faulted link
            }
            // #4394: a Dec that turns on from before the connect must not turn on under Tracking=true either. Before
            // RA starts, so a stop that fails ends the call with Tracking as it was. A Tracking=false stops RA first.
            if (tracking) {
                stop_surviving_dec_locked("Tracking=true");
            }
            // Tracking=false with tracking already off sends nothing, faulted or not (a no-op stop). The last write
            // holds (#4048), so a write is no no-op while another write or a restore still waits for an axis, nor
            // after a stop of RA that nobody saw the end of. Tracking=false also stops a DeclinationRate offset that
            // runs on with Tracking off, and a Dec that turns on from before the connect (#4394).
            const bool already = tracking ? tracking_effectively_on_locked() && !ra_stop_held_locked()
                                          : !tracking_ && !tracking_write_waits_locked() && !dec_offset_moves_locked();
            const bool start_dec = tracking && dec_offset_missing_locked();
            // The last poll read RA turning with no command that owns it: this is the client's only stop short of
            // AbortSlew (open-astro#4009).
            if (!tracking && !tracking_write_waits_locked() && ra_running_unowned_locked()) {
                ALPACA_LOG_WARN("SkyWatcher", "Tracking=false: RA is turning with tracking off; stopping it");
                static_cast<void>(claim_axis_locked(kAxisRa));
                cancel_rate_verify_locked();
                faulted_stop_locked([&] { wire().stop_motion(kAxisRa); });
                invalidate_position_cache_locked();
            }
            if (already && !start_dec) {
                if (!tracking) {
                    stop_surviving_dec_locked("Tracking=false");
                }
                // Keep-alive reassertion (many clients poll-set Tracking):
                // the requested state already holds — do not stop/restart
                // the axes or churn the duty worker. MoveAxis restore needs
                // the restart and calls set_tracking_locked directly.
                return;
            }
            // From rest: the last guarded motion's sample is no baseline for
            // this one (its body may not have polled since it ended).
            const bool from_rest = !already && !manual_axis_slewing_[0] && !manual_axis_slewing_[1];
            if (tracking && from_rest) {
                seed_limit_guard_baseline_locked();
            }
            // With Tracking off only the offset moves, so RA is left alone: a stop of RA that failed would turn
            // Tracking on, and the next restore would start RA.
            const bool only_dec = !tracking && !tracking_ && !tracking_write_waits_locked();
            if (already) {
                // RA tracks, and the board refused the DeclinationRate offset before: only the offset starts.
                const PendingWrite pending(tracking_on_pending_);
                start_dec_offset_locked(lock, /*defer_motion=*/false);
            } else if (only_dec) {
                faulted_stop_locked([&] { stop_dec_offset_locked(lock); });
            } else if (!tracking && link_faulted_locked()) {
                // Before the goto branch: a stop on a faulted link goes out now, and ends a goto (#2068, #3903).
                faulted_stop_locked([&] { set_tracking_locked(lock, false); });
            } else if (goto_drives_ra_locked() && !(tracking && homing_)) {
                set_tracking_during_goto_locked(lock, tracking);
            } else {
                const PendingWrite pending(tracking_on_pending_, tracking);
                if (tracking && homing_) end_find_home_locked(lock);
                set_tracking_locked(lock, tracking);
            }
            if (!tracking) {
                stop_surviving_dec_locked("Tracking=false");
            }
            need_duty = tracking_ && (ra_duty_rate_deg_s_ != 0.0 || dec_duty_rate_deg_s_ != 0.0);
            started = tracking_;
        }
        if (need_duty) {
            start_duty_worker();
        }
        if (started) {
            start_limit_guard();
        }
    }

    // (Re)start the duty-cycle worker (sub-floor RA and/or Dec offsets) as one
    // long-lived periodic body on the duty_ slot: it ticks every 50 ms until
    // both duty rates return to zero. Call with no mutexes held (AsyncOperation
    // rule 10). The old body is cancelled and joined first, so its safety stop
    // runs before the new body bursts. duty_transition_mutex_ serialises this
    // with stop_duty_worker() and with other callers: a second caller waits for
    // the first one's join (and start), then cancels and joins the body that
    // one started and starts its own, so no start() meets another thread's
    // cancel_all_and_join() (which would refuse it, async_operation.h).
    void start_duty_worker() {
        std::lock_guard<std::mutex> transition(duty_transition_mutex_);
        duty_.cancel_all_and_join();
        duty_.start([this](util::OperationContext& ctx) { duty_loop(ctx); });
    }

    // Stop the duty worker and wait for it (the setters call this before they
    // re-derive the duty rates). Call with no mutexes held; it waits its turn on
    // duty_transition_mutex_ behind a start or stop already joining.
    void stop_duty_worker() {
        std::lock_guard<std::mutex> transition(duty_transition_mutex_);
        duty_.cancel_all_and_join();
    }

    // For a setter that throws after stop_duty_worker() (a refusal on a link
    // that faulted while the mutex was released, or a rate-mode change): put
    // back the worker the join stopped, so a live sub-floor duty rate is not
    // left with no worker. Call with no mutexes held.
    void restart_duty_worker_if_armed() {
        bool need_duty = false;
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            need_duty = ra_duty_rate_deg_s_ != 0.0 || dec_duty_rate_deg_s_ != 0.0;
        }
        if (need_duty) {
            start_duty_worker();
        }
    }

    double get_focal_length() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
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
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();  // never connected, disconnected or lost: NotConnected; faulted: DriverException
        throw_if_link_faulted_locked();  // (decision 0009 rules 1 and 3, open-astro#1786)
        return guide_rate_;
    }

    void set_guide_rate(const GuideRate& rate) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::RightAscension, rate.ra);
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::Declination, rate.dec);
        StateLock lock(lock_gate_);
        check_writable_locked();  // connection, then the fault gate (decision 0009 rule 1)
        guide_rate_ = rate;
    }

    // One axis under one lock: the base default reads the pair and writes it back under a second acquisition, which
    // lets a concurrent write to the other axis be overwritten with the stale value.
    void set_guide_rate_right_ascension(double value) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::RightAscension, value);
        StateLock lock(lock_gate_);
        check_writable_locked();  // connection, then the fault gate (decision 0009 rule 1)
        guide_rate_.ra = value;
    }

    void set_guide_rate_declination(double value) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::Declination, value);
        StateLock lock(lock_gate_);
        check_writable_locked();  // connection, then the fault gate (decision 0009 rule 1)
        guide_rate_.dec = value;
    }

    double get_right_ascension() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        require_site_locked();
        serve_position_locked();
        auto [ra, dec] = compute_ra_dec_locked();
        (void)dec;
        return ra;
    }

    double get_right_ascension_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // open-astro#882: commanded state, not a wire read
        return ra_rate_sec_per_sidereal_sec_;
    }

    // RightAscensionRate (seconds of RA per sidereal second): folded into the
    // RA drive rate. Positive rate = RA increasing = axis advancing SLOWER
    // (RA = LST - HA), so the offset is SUBTRACTED; a large offset reverses
    // the axis, which needs a stop-and-restart (":I" cannot change direction).
    void set_right_ascension_rate(double rate) override {
        // #2287: the argument check runs first; NaN was stored and applied
        util::check_rate_offset_arguments(kCommandLimits, util::RateOffsetAxis::RightAscension, rate);
        StateLock lock(lock_gate_);
        check_writable_locked();
        require_site_locked();  // the RA drive direction reads the hemisphere
        if (tracking_rate_ != 0) {
            throw AlpacaException("RightAscensionRate can only be set at the Sidereal drive rate",
                                  AlpacaError::InvalidOperation);
        }
        if (rate == ra_rate_sec_per_sidereal_sec_) {
            return;  // idempotent rewrite
        }
        if (axis_busy_locked(kAxisRa)) {
            // An operation that owns the RA AXIS is in flight: store the rate
            // only — its restore path re-applies the effective (offset-folded)
            // drive rate when it releases the axis. Per axis, not the
            // whole-mount axes_busy_locked() this used to ask: a Dec pulse or
            // a Dec MoveAxis owns only the Dec axis and its restore never
            // touches RA, so the rate write was stranded with nothing
            // scheduled to apply it (round-2 review note; the same shape as
            // the set_site_latitude() defect fixed in the commit before this).
            ra_rate_sec_per_sidereal_sec_ = rate;
            double eff = effective_ra_rate_locked();
            bool defer_duty = tracking_effectively_on_locked() && eff != 0.0 &&
                              std::abs(eff) < slow_mode_floor_rate_locked(kAxisRa) * kSlowModeFloorPad;
            if (defer_duty) {
                // Pre-arm the duty rate (no hardware touch) so the worker
                // started below takes over once the axes are free; the busy
                // operation's restore re-derives the same regime.
                ra_duty_rate_deg_s_ = eff;
                lock.unlock();
                start_duty_worker();
            }
            return;
        }
        double previous = effective_ra_rate_locked();
        ra_rate_sec_per_sidereal_sec_ = rate;
        anchor_model_locked();  // continuous anchor: no position jump on a rate change
        bool need_duty = false;
        // Not while a Tracking=false waits for RA (#4048): the start would take RA from it and track on.
        if (tracking_effectively_on_locked()) {
            apply_ra_tracking_rate_locked(lock, previous);
            need_duty = ra_duty_rate_deg_s_ != 0.0;
        }
        if (need_duty) {
            lock.unlock();
            start_duty_worker();
        }
    }

    int get_side_of_pier() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // open-astro#882: commanded state, not a wire read
        require_site_locked();           // the home-term sign k = s * eps reads the hemisphere
        serve_position_locked();
        // ASCOM convention derived from the dec-axis branch: the side the goto
        // picks for HA >= 0 targets is pierEast (0), the mirror side
        // pierWest (1). The goto picks the branch with `k * branch` equal to
        // the sign of the hour angle (see ra_dec_to_axis_degrees_locked), so
        // reading `k * branch` back off the axis reproduces the side that
        // get_destination_side_of_pier() computes from hour angle. `k` is +1
        // on every board without a measured sense (open-astro#458). At the
        // pole the axis cannot say which branch it is on; the remembered one
        // answers (open-astro#459).
        return home_term_sign_locked() * branch_from_axis_locked(cached_dec_axis_deg_) > 0 ? 0 : 1;
    }

    void set_side_of_pier(int side) override {
        (void)side;
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException("Pier side not supported", AlpacaError::PropertyNotImplemented);
    }

    int get_destination_side_of_pier(double ra, double dec) const override {
        util::check_destination_side_of_pier_arguments(ra, dec);
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        require_site_locked();
        double lst = local_sidereal_hours();
        double ha = util::wrap_hour_angle(lst - ra);
        return util::pier_side_for_hour_angle(ha);
    }

    EquatorialSystem get_equatorial_system() const override {
        // Coordinates are derived from local sidereal time — topocentric
        // apparent (JNow), not J2000.
        return EquatorialSystem::Topocentric;
    }

    // The driver applies no refraction correction, so it neither knows nor computes the flag (ITelescopeV4).
    bool get_does_refraction() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }
    void set_does_refraction(bool) override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    int get_slew_settle_time() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return slew_settle_time_seconds_;
    }

    void set_slew_settle_time(int seconds) override {
        util::check_slew_settle_time(seconds);
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();  // an ASCOM member: InvalidValue first, then NotConnected
        slew_settle_time_seconds_ = seconds;
    }

    // Lock-free of the driver locks (decision 0016 rule 1): the site flags are atomics and the offset and
    // longitude are read together from one client-clock snapshot, so a UTCDate or SiteLongitude write
    // racing this read gives the old state or the new one, never a mix of the two.
    double get_sidereal_time() const override {
        check_connected();
        require_site_locked();
        return local_sidereal_hours();
    }

    // Decision 0019: a site value never set reads as InvalidOperation (the
    // ASCOM time and place FAQ), not as 0.0, which is a real place.
    // Lock-free (decision 0016 rule 1, #1474), as are the latitude and longitude
    // getters below. The setter writes the value before the flag; the acquire load
    // of the flag here orders the value read after it.
    double get_site_elevation() const override {
        check_connected();
        if (!site_elevation_set_.load(std::memory_order_acquire)) {
            throw AlpacaException("SiteElevation has not been set", AlpacaError::InvalidOperation);
        }
        return site_elevation_m_.load(std::memory_order_relaxed);
    }

    void set_site_elevation(double elevation) override {
        if (!std::isfinite(elevation) || elevation < -300.0 || elevation > 10000.0) {
            throw AlpacaException("SiteElevation must be in range -300 to 10000 meters", AlpacaError::InvalidValue);
        }
        site_elevation_m_.store(elevation, std::memory_order_relaxed);
        site_elevation_set_.store(true, std::memory_order_release);
    }

    // Lock-free (decision 0016 rule 1), like get_site_elevation(): the setter writes the value before the
    // flag, and the acquire load of the flag here orders the value read after it.
    double get_site_latitude() const override {
        check_connected();
        if (!site_latitude_set_.load(std::memory_order_acquire)) {
            throw AlpacaException("SiteLatitude has not been set", AlpacaError::InvalidOperation);
        }
        return site_latitude_.load(std::memory_order_relaxed);
    }

    void set_site_latitude(double latitude) override {
        util::validate_latitude(latitude);
        // A latitude write that crosses the equator reverses the RA drive and
        // flips the Dec offset's sign (effective_ra_rate_locked() and
        // apply_dec_rate_offset_locked() both read hemisphere_south_locked()),
        // so a drive applied under the old latitude is now running backwards.
        // The client pushing its own site after connect is the ordinary way in,
        // and nothing else re-applies until Tracking, TrackingRate,
        // RightAscensionRate or a slew happens to: the axis holds the wrong
        // direction at 1x and the star trails at 2x, which is the #250
        // signature. Re-apply here.
        //
        // The skip is decided PER AXIS (axis_busy_locked()), not from the
        // whole-mount axes_busy_locked(): only an operation that owns a given
        // axis re-derives that axis's drive when it releases it. A goto/park/
        // home/slew owns both and restores both via set_tracking_locked() ->
        // apply_ra_drive_locked(); a pulse or a manual MoveAxis owns only its
        // own, and its restore touches only that one -- the pulse end's
        // stop_axis() re-derives RA through effective_ra_rate_locked() (it
        // used to write the rate captured at dispatch, which made even the
        // RA skip unsafe while autoguiding: PHD2 kept the old whole-mount
        // pulse_guiding_active_ flag (then shared by both axes) true for
        // most of every guide cycle) and decides the direction once more
        // under the lock that releases the axis, and the MoveAxis stop task
        // re-applies the Dec offset for a Dec nudge. So a whole-mount skip
        // let a DEC-axis operation in flight (a North/South pulse, or
        // MoveAxis(Dec, r) -> MoveAxis(Dec, 0)) block the RA re-apply while
        // nothing on the Dec side ever touched RA: the RA axis kept the old
        // hemisphere's direction indefinitely -- the same 2x-trailing
        // signature this setter exists to prevent, reached through the other
        // axis (round-2 review finding). The mirror case (an RA-axis
        // operation blocking the Dec offset flip) is closed the same way.
        bool crossing = false;
        {
            // Io mode: a command in flight reads the hemisphere between its exchanges and must see one value.
            StateLock lock(lock_gate_);
            crossing = connected_ && tracking_effectively_on_locked() &&
                       hemisphere_south_locked() != (latitude < 0.0) &&
                       !(axis_busy_locked(kAxisRa) && axis_busy_locked(kAxisDec));
            if (crossing) {
                check_writable_locked();  // the re-apply below writes to the board
            }
            if (!crossing) {
                if (connected_ && tracking_off_pending_ > 0 && hemisphere_south_locked() != (latitude < 0.0)) {
                    dec_write_ = motion_owner_.observe(axis_bit(kAxisDec));  // the offset turns round, as below
                }
                publish_site_latitude(latitude);
                return;
            }
        }
        stop_duty_worker();
        bool need_duty = false;
        try {
            StateLock lock(lock_gate_);
            // Re-checked under the new lock: another thread may have stopped
            // tracking or taken the axes while the mutex was released.
            const bool ra_busy = axis_busy_locked(kAxisRa);
            const bool dec_busy = axis_busy_locked(kAxisDec);
            const bool still_crossing = connected_ && tracking_effectively_on_locked() &&
                                        hemisphere_south_locked() != (latitude < 0.0) && !(ra_busy && dec_busy);
            if (still_crossing) {
                check_writable_locked();  // the latch may have set while the mutex was released
            }
            const double previous = effective_ra_rate_locked();
            publish_site_latitude(latitude);
            if (still_crossing) {
                anchor_model_locked();  // the counts are unchanged; only their reading flips
                if (!ra_busy) {
                    if (!dec_busy) dec_write_ = motion_owner_.observe(axis_bit(kAxisDec));
                    try {
                        apply_ra_tracking_rate_locked(lock, previous);
                    } catch (...) {
                        apply_dec_write_locked(lock);  // the offset turns round, whatever RA does
                        throw;
                    }
                } else if (ra_duty_rate_deg_s_ != 0.0) {
                    // Sub-floor RA drive: the axis is stopped between bursts,
                    // so the owner's restore only has to stop it -- the duty
                    // worker resumes from this stored rate, which no restore
                    // path re-derives. Pre-arm it (no hardware touch) the way
                    // set_right_ascension_rate()'s busy branch does.
                    ra_duty_rate_deg_s_ = effective_ra_rate_locked();
                }
                if (!dec_busy) {
                    apply_dec_rate_offset_locked(lock);
                }
            }
            // Unconditional, exactly as set_declination_rate() computes it:
            // stop_duty_worker() above JOINED the worker, so a still_crossing
            // that went false in the window (a goto or park taking both axes
            // while the mutex was released) would otherwise leave a live
            // sub-floor rate with no worker until the next rate write or
            // tracking toggle (round-2 review note).
            need_duty = ra_duty_rate_deg_s_ != 0.0 || dec_duty_rate_deg_s_ != 0.0;
        } catch (...) {
            restart_duty_worker_if_armed();  // stop_duty_worker() above joined it
            throw;
        }
        if (need_duty) {
            start_duty_worker();
        }
    }

    // Reads the client-clock snapshot, the one place the longitude is published (decision 0016 rule 1).
    double get_site_longitude() const override {
        check_connected();
        std::lock_guard<std::mutex> lock(client_clock_mutex_);
        if (!client_clock_.site_longitude_set) {
            throw AlpacaException("SiteLongitude has not been set", AlpacaError::InvalidOperation);
        }
        return client_clock_.site_longitude;
    }

    void set_site_longitude(double longitude) override {
        util::validate_longitude(longitude);
        // Io mode: a command in flight reads the longitude between its exchanges and must see one value.
        StateLock lock(lock_gate_);
        refuse_time_base_write_while_moving_locked("SiteLongitude");
        std::lock_guard<std::mutex> clock_lock(client_clock_mutex_);
        client_clock_.site_longitude = longitude;
        client_clock_.site_longitude_set = true;
    }

    bool get_slewing() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        // open-astro#882: commanded state (a park, a MoveAxis, the force
        // window) must not answer for a mount whose link is down.
        throw_if_link_faulted_locked();
        // open-astro#575: surface a stored async-slew failure as an error
        // instead of a silent false, until AbortSlew or a new slew initiator
        // clears it (see last_slew_error_).
        if (!last_slew_error_.empty()) {
            throw AlpacaException(last_slew_error_);
        }
        return get_slewing_locked();
    }

    // open-astro#391: the target pair is written under mutex_ by the slew,
    // sync and reset paths, so the accessors take it too (no I/O behind
    // them), and the getters answer NotConnected before InvalidOperation like
    // every other property here.
    double get_target_declination() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // decision 0009 rule 1: commanded state, not a wire read
        if (!target_dec_set_) {
            throw AlpacaException::asked_too_early("Target declination has not been set");
        }
        return target_dec_degrees_;
    }

    void set_target_declination(double dec) override {
        util::check_target_declination_arguments(dec);
        StateLock lock(lock_gate_);
        check_writable_locked();  // connection, then the fault gate; a refused write keeps the value and its set flag
        target_dec_degrees_ = dec;
        target_dec_set_ = true;
    }

    double get_target_right_ascension() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // decision 0009 rule 1: commanded state, not a wire read
        if (!target_ra_set_) {
            throw AlpacaException::asked_too_early("Target right ascension has not been set");
        }
        return target_ra_hours_;
    }

    void set_target_right_ascension(double ra) override {
        util::check_target_right_ascension_arguments(ra);
        StateLock lock(lock_gate_);
        check_writable_locked();  // connection, then the fault gate; a refused write keeps the value and its set flag
        target_ra_hours_ = ra;
        target_ra_set_ = true;
    }

    int get_tracking_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw_if_link_faulted_locked();  // open-astro#882: commanded state, not a wire read
        return tracking_rate_;
    }

    void set_tracking_rate(int rate) override {
        util::check_tracking_rate_arguments(kCommandLimits, rate);  // #2287: the argument check runs first
        StateLock lock(lock_gate_);
        check_writable_locked();
        double previous = effective_ra_rate_locked();
        tracking_rate_ = rate;
        // ASCOM contract: changing the drive rate zeroes the rate offsets.
        ra_rate_sec_per_sidereal_sec_ = 0.0;
        dec_rate_arcsec_per_sec_ = 0.0;
        ra_duty_rate_deg_s_ = 0.0;
        dec_duty_rate_deg_s_ = 0.0;
        dec_write_ = motion_owner_.observe(axis_bit(kAxisDec));
        if (tracking_effectively_on_locked()) {
            // An operation that owns an axis applies the new rate when it releases it (#3903), as for the offsets.
            if (!axis_busy_locked(kAxisRa)) {
                try {
                    apply_ra_tracking_rate_locked(lock, previous);
                } catch (...) {
                    apply_dec_write_locked(lock);  // the offset is zero now, whatever RA does
                    throw;
                }
            }
            apply_dec_rate_offset_locked(lock, /*defer_motion=*/axis_busy_locked(kAxisDec));
        } else if (tracking_off_pending_ == 0 && dec_offset_moves_locked()) {
            // DeclinationRate reads zero from here (#4048). A Tracking=false that waits for RA stops Dec itself, also
            // when it fails.
            stop_dec_offset_locked(lock);
        }
    }

    std::vector<int> get_tracking_rates() const override { return {0, 1, 2}; }

    // Lock-free of the driver locks (decision 0016 rule 1); see get_sidereal_time().
    std::chrono::system_clock::time_point get_utc_date() const override {
        check_connected();
        // The motor controller has no clock. Decision 0001: UTCDate,
        // SiderealTime and pointing read one time source, so a client can
        // explain SiderealTime from its own UTCDate and SiteLongitude reads.
        return utc_now();
    }

    void set_utc_date(std::chrono::system_clock::time_point utc) override {
        StateLock lock(lock_gate_);
        check_connected();
        // Decision 0001 (#1472): a host the kernel reports as NTP-disciplined
        // has a better clock than the client, and the router has already
        // refused to step it. The ASCOM interface lets a mount with its own
        // time source refuse the write, so it throws and changes nothing.
        if (detail::host_synchronized_probe()) {
            throw AlpacaException(
                "UTCDate cannot be set: the host clock is NTP-synchronized, and the mount takes its time from it",
                AlpacaError::PropertyNotImplemented);
        }
        {
            // One snapshot: the readers never see the new offset with the old anchors.
            std::lock_guard<std::mutex> clock_lock(client_clock_mutex_);
            client_clock_.offset = utc - std::chrono::system_clock::now();
            client_clock_.anchor_system = std::chrono::system_clock::now();
            client_clock_.anchor_steady = std::chrono::steady_clock::now();
            client_clock_.has_offset = true;
            // open-astro#405: undisciplined at the write; resample_host_discipline()
            // re-checks at most once per interval and drops the offset for all
            // three readers once the host is good.
            client_clock_.offset_host_was_synchronized = false;
            client_clock_.next_discipline_resample =
                std::chrono::steady_clock::now() + detail::host_discipline_resample_interval();
        }
        // Unconditional on purpose. The cache holds only the axis angles;
        // compute_ra_dec_locked() recomputes LST from local_sidereal_hours() on
        // every read, so reported RA follows a UTCDate write with or without
        // this call. It stays because it is cheap (one refetch of the counts)
        // and keeps the first read after a time change on fresh hardware
        // state.
        invalidate_position_cache_locked();
    }

    // FindHome is an asynchronous initiator (ITelescopeV4). Boards without a
    // home index (has_home_indexer_ false) treat the controller's power-on
    // index (counts 0x800000, counterweight down pointing at the pole) as the
    // home position, so homing is a goto to axis angles 0,0. AtHome flips true (and Slewing false) in
    // the same locked step when the goto lands.
    void find_home() override {
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        bool displaced = false;
        SlewStart claim;
        {
            // Validate before claiming the slot: a refused FindHome during
            // Park must not cancel the park task.
            StateLock lock(lock_gate_);
            check_writable_locked();
            check_not_parked_locked("FindHome");
            if (homing_) {
                return;  // already homing
            }
            if (at_home_ && !get_hardware_slewing_locked()) {
                // The flag alone is no proof: a sync re-writes the count frame under it (open-astro#3903).
                refresh_position_cache_locked(true);
                if (axes_at_home_locked()) {
                    return;  // already at home
                }
            }
            displaced = claim_slew_slot_locked(claim);
            invalidate_position_cache_locked(false);
            slewing_cached_ = true;
            restore_tracking_after_slew_ = false;
            manual_axis_slewing_[0] = false;
            manual_axis_slewing_[1] = false;
            goto_in_progress_ = false;
            restoring_tracking_ = false;
            homing_ = true;
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that calls FindHome after a failed GOTO must not be told the
            // OLD goto failed while it's homing.
            clear_last_slew_error_locked();
        }

        start_slew_body(
            [this, claim](util::OperationContext& ctx) {
                BodyScope scope(ctx);
                // A fresh slot thread's lock table is empty, so this cannot throw today; a cleanup for a refused lock
                // must store last_slew_error_ and take its locks through the gate (decision 0016 rule 6, #2467).
                StateLock lock(lock_gate_);
                SlewClaimScope claim_scope(*this, lock, claim.axes);
                if (claim.session != session_generation_) {
                    return;  // the slot could start after the connection that accepted it closed
                }
                if (find_home_overtaken_locked(ctx, claim)) {
                    wait_for_jog_end_locked(lock);
                    if (ctx.stop_reason() != util::StopReason::None) {
                        abandon_slew_body_locked(ctx, homing_);
                    } else if (connected_ && homing_) {
                        fail_async_phase_locked(lock, ctx, homing_,
                                                "FindHome failed: another motion command took the mount",
                                                /*by_client=*/true);
                    }
                    return;
                }
                if (ended_before_start_locked(ctx, claim, homing_)) {
                    return;
                }
                bool taken = false;  // a client's motion command took the axes from the goto
                try {
                    if (has_home_indexer_) {
                        // True AutoHome: hunt the home index sensors and re-anchor
                        // the count frame to the physical home mark.
                        run_autohome(lock);
                        // No supersession check: run_autohome() throws "AutoHome cancelled" from every sleep of a
                        // stopped body, and a newer command that takes the axes during the RA stop-wait below makes
                        // it throw too.
                        set_tracking_locked(lock, false);
                        refresh_position_cache_locked(true);
                        at_home_ = true;
                    } else {
                        // No sensors: goto the power-on index (counts kHomeCounts).
                        dispatch_goto_locked(lock, 0.0, 0.0);
                        wait_for_slew_complete(lock);
                        settle_after_slew_locked(lock);
                        wait_for_jog_end_locked(lock);  // #4018: set_tracking_locked() would stop a jog
                        if (ctx.stop_reason() != util::StopReason::None) {
                            abandon_slew_body_locked(ctx, homing_);  // a stop or a newer command owns the axes
                            return;
                        }
                        taken = claim_lost_locked(claim_scope.claim);  // before set_tracking_locked() claims RA again
                        set_tracking_locked(lock, false);
                        // Verify we actually landed at home (an AbortSlew mid-home
                        // stops the axes wherever they are) before claiming AtHome.
                        refresh_position_cache_locked(true);
                        at_home_ = axes_at_home_locked();
                        if (!at_home_) {
                            throw AlpacaException(taken ? "another motion command took the mount"
                                                        : "FindHome count-frame slew did not reach home");
                        }
                    }
                    if (owns_slew_state_locked(ctx)) {
                        homing_ = false;
                        // The goto branch ended the slewing flag in
                        // wait_for_slew_complete(); AutoHome waits on its own
                        // loop. No getter re-reads the board to clear it
                        // (decision 0010), and a flag left set keeps the axes
                        // busy: rate offsets deferred, the limit guard exempt.
                        set_slewing_cached_false_locked();
                    }
                } catch (const SlewTimedOut& ex) {
                    // #2699: the count-frame GOTO past its 180 s deadline gets the verified stop too.
                    fail_phase_at_deadline_locked(lock, ctx, homing_, std::string("FindHome failed: ") + ex.what());
                } catch (const HomeSearchTimedOut& ex) {
                    fail_phase_at_deadline_locked(lock, ctx, homing_,
                                                  std::string("FindHome failed: ") + ex.what() + " after " +
                                                      std::to_string(util::kMaxHomeSearchDuration.count()) + " s");
                } catch (const std::exception& ex) {
                    wait_for_jog_end_locked(lock);
                    if (ctx.stop_reason() != util::StopReason::None) {
                        abandon_slew_body_locked(ctx, homing_);
                    } else {
                        fail_async_phase_locked(lock, ctx, homing_, std::string("FindHome failed: ") + ex.what(),
                                                taken || claim_lost_locked(claim_scope.claim));
                    }
                } catch (...) {
                    wait_for_jog_end_locked(lock);
                    if (ctx.stop_reason() != util::StopReason::None) {
                        abandon_slew_body_locked(ctx, homing_);
                    } else {
                        fail_async_phase_locked(lock, ctx, homing_, "FindHome failed with unknown exception");
                    }
                }
            },
            displaced, claim,
            [this] {
                homing_ = false;
                set_slewing_cached_false_locked();
            });
    }

    // The cached axis angles are the given ones within 0.1 degrees: far wider than a real landing's residual (11
    // counts, 1.5 arc seconds, on the EQM-35 Pro) and far under any stop on the way (#3987). Under mutex_, after a
    // refresh.
    bool axes_at_locked(double ra_axis_deg, double dec_axis_deg) const {
        return std::abs(cached_ra_axis_deg_ - ra_axis_deg) < 0.1 && std::abs(cached_dec_axis_deg_ - dec_axis_deg) < 0.1;
    }

    // The count frame's home (0, 0).
    bool axes_at_home_locked() const { return axes_at_locked(0.0, 0.0); }

    // Park is an asynchronous initiator (ITelescopeV4): dispatch the park slew
    // in the background and return inside the STANDARD response target; AtPark
    // turns true when the slew completes and tracking is stopped.
    void park() override {
        // Serialize against other initiators (SlewToCoordinatesAsync): the
        // check-then-claim-then-spawn sequence must not interleave with
        // another initiator's, or a park could be cancelled and restarted
        // (or a slew could clobber a park) in the gap.
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        double target_ra_axis = 0.0;
        double target_dec_axis = 0.0;
        bool displaced = false;
        SlewStart claim;
        {
            // Check BEFORE claiming the slot: a new start would supersede a
            // park in flight (its body then leaves parking_ to the newer
            // operation), so a second Park would restart the slew instead of
            // being the documented no-op.
            StateLock lock(lock_gate_);
            check_writable_locked();
            if (parked_ || parking_) {
                return;  // calling Park twice (or while parking) is harmless
            }
            if (!park_position_set_) {
                // Default park = the mount's home position (pole, weights down).
                park_ra_axis_deg_ = 0.0;
                park_dec_axis_deg_ = 0.0;
                park_position_set_ = true;
            }
            target_ra_axis = park_ra_axis_deg_;
            target_dec_axis = park_dec_axis_deg_;
            displaced = claim_slew_slot_locked(claim);
            invalidate_position_cache_locked(false);
            slewing_cached_ = true;
            restore_tracking_after_slew_ = false;
            manual_axis_slewing_[0] = false;
            manual_axis_slewing_[1] = false;
            goto_in_progress_ = false;
            restoring_tracking_ = false;
            parking_ = true;
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that calls Park after a failed GOTO must not be told the OLD
            // goto failed while it's parking.
            clear_last_slew_error_locked();
        }

        start_slew_body(
            [this, target_ra_axis, target_dec_axis, claim](util::OperationContext& ctx) {
                BodyScope scope(ctx);
                // A fresh slot thread's lock table is empty, so this cannot throw today; a cleanup for a refused lock
                // must store last_slew_error_ and take its locks through the gate (decision 0016 rule 6, #2467).
                StateLock lock(lock_gate_);
                SlewClaimScope claim_scope(*this, lock, claim.axes);
                if (claim.session != session_generation_) {
                    return;  // the slot could start after the connection that accepted it closed
                }
                if (ended_before_start_locked(ctx, claim, parking_)) {
                    return;
                }
                try {
                    dispatch_goto_locked(lock, target_ra_axis, target_dec_axis);
                    wait_for_slew_complete(lock, nullptr, util::park_time_budget());
                    settle_after_slew_locked(lock);
                    if (ctx.stop_reason() != util::StopReason::None) {
                        abandon_slew_body_locked(ctx, parking_);  // a stop or a newer command owns the axes
                        return;
                    }
                    set_tracking_locked(lock, false);
                    // Two stopped axes are no proof of the park position: a stall or a stop from another controller
                    // ends the GOTO short (#3987).
                    refresh_position_cache_locked(true);
                    if (!axes_at_locked(target_ra_axis, target_dec_axis)) {
                        throw AlpacaException("the axes stopped short of the park position");
                    }
                    // AtPark and Slewing flip in the same locked step: no window
                    // where a poller can see Slewing false with AtPark false.
                    if (owns_slew_state_locked(ctx)) {
                        parked_ = true;
                        parking_ = false;
                        at_home_ = target_ra_axis == 0.0 && target_dec_axis == 0.0;
                    }
                } catch (const SlewTimedOut&) {
                    const auto seconds =
                        std::chrono::duration_cast<std::chrono::seconds>(util::park_time_budget()).count();
                    fail_phase_at_deadline_locked(
                        lock, ctx, parking_,
                        "Park failed: the park did not end within " + std::to_string(seconds) + " s");
                } catch (const std::exception& ex) {
                    if (ctx.stop_reason() != util::StopReason::None) {
                        abandon_slew_body_locked(ctx, parking_);
                    } else {
                        fail_async_phase_locked(lock, ctx, parking_, std::string("Park failed: ") + ex.what());
                    }
                } catch (...) {
                    if (ctx.stop_reason() != util::StopReason::None) {
                        abandon_slew_body_locked(ctx, parking_);
                    } else {
                        fail_async_phase_locked(lock, ctx, parking_, "Park failed with unknown exception");
                    }
                }
            },
            displaced, claim,
            [this] {
                parking_ = false;
                set_slewing_cached_false_locked();
            });
    }

    void pulse_guide(int direction, int duration) override {
        // #2257: the argument checks run first, before the writable gate and the parked check.
        util::check_pulse_guide_arguments(kCommandLimits, direction, duration);
        // open-astro#620: serialize against the other async initiators
        // (Park, SlewToCoordinatesAsync) so PulseGuide's own
        // check -> supersede -> spawn sequence cannot interleave with theirs.
        // Taken BEFORE io_mutex_ and mutex_ (precedent: park(), slew_to_coordinates_async()) --
        // never taken while either is held (see initiator_mutex_'s comment).
        std::lock_guard<std::mutex> ilock(initiator_mutex_);
        int axis = -1;
        bool ra_rate_adjust = false;
        bool ra_pulse_opposes = false;  // pulse opposes the tracking sense: starts and ends with a full stop
        bool ra_pulse_restart = false;  // the start takes a full stop, for that or because RA has no drive rate now
        double dec_rate_deg_per_sec = 0.0;
        double ra_pulse_rate_deg_per_sec = 0.0;
        double ra_restore_rate_deg_per_sec = kSiderealDegPerSec;
        std::uint64_t my_seq = 0;  // this pulse's pulse_seq_[axis-1], taken under the dispatch lock
        {
            StateLock lock(lock_gate_);
            check_writable_locked();
            check_not_parked_locked("PulseGuide");
            require_site_locked();  // the guide signs read the hemisphere
            const auto now = clock_.now();
            // #2263: one rule on every mount. A slew, Park or FindHome owns both axes until it ends; a pulse
            // then is refused and changes nothing. Its dispatch claims the axis in the body, as before. A jog
            // between a goto's or FindHome's start and its body takes an axis from the slew claim, so the
            // driver's own record of that operation refuses too (#2503).
            if (motion_owner_.slew_running() || own_slew_in_flight_locked(now)) {
                throw AlpacaException("PulseGuide is not allowed while a slew, park or home is running",
                                      AlpacaError::InvalidOperation);
            }
            // #2503 (maintainer decision of 2026-11-22): refused on the axis a non-zero MoveAxis drives, from its
            // claim (over its dispatch stop-wait) until its stop is sent; nothing is sent and the
            // jog runs on. The other axis is not checked.
            const int pulse_index = (direction == 0 || direction == 1) ? kAxisDec - 1 : kAxisRa - 1;
            motion_owner_.check_pulse_axis(pulse_index);
            // #3306: refused, with no time window, on the axis a goto or FindHome still drives after a jog took the
            // other one from it.
            if ((leftover_axes_locked() & util::MotionOwner::axes_of(util::MotionCommand::PulseGuide, pulse_index)) !=
                0) {
                throw AlpacaException("PulseGuide is not allowed while a slew, park or home is running",
                                      AlpacaError::InvalidOperation);
            }

            // ITelescopeV4: a PulseGuide with Tracking false is InvalidOperation (#3909), read as the Tracking getter
            // reads it.
            if (!read_tracking_locked()) {
                throw AlpacaException("PulseGuide requires Tracking to be true", AlpacaError::InvalidOperation);
            }

            // Reads are live (dead-reckoned) during pulses — no frozen-target
            // accumulation, and pulses never rewrite the slew Target
            // properties. The pier-side sign for Dec needs a fresh position.
            refresh_position_cache_locked(false);

            if (direction == 0 || direction == 1) {
                // North/South: DEC axis speed-mode nudge. Freeze the RA value —
                // the RA axis keeps tracking, so only DEC accumulates.
                axis = kAxisDec;
                dec_rate_deg_per_sec = direction == 0 ? guide_rate_.dec : -guide_rate_.dec;
                // dec = 90 - a2 on the east-pointing branch (a2 >= 0): guide
                // North (+Dec) is NEGATIVE axis motion there (same sign rule
                // as the DeclinationRate offset, confirmed by ConformU 4.5
                // measured-rate tests) -- in the NORTHERN hemisphere. See the
                // XOR derivation in apply_dec_rate_offset_locked()'s comment;
                // this call site carried the identical bug, and an autoguider
                // below the equator would have pushed every Dec correction the
                // wrong way.
                if ((branch_from_axis_locked(cached_dec_axis_deg_) > 0) != hemisphere_south_locked()) {
                    dec_rate_deg_per_sec = -dec_rate_deg_per_sec;
                }
            } else {
                // East/West: adjust the RA tracking rate for the pulse window
                // (slow speed mode allows a live step-period change). East
                // slows apparent RA drive, west speeds it.
                axis = kAxisRa;
                // In the duty regime the RA axis is stopped between bursts -
                // a live step-period change would not move it. Use the direct
                // nudge path; the worker resumes bursting after the pulse.
                ra_rate_adjust = tracking_ && ra_duty_rate_deg_s_ == 0.0;
                // Sky sense (East = RA increasing = slower in the tracking
                // direction) mapped onto the hemisphere's axis sense, like
                // effective_ra_rate_locked().
                const double axis_sign = ra_axis_sign_locked();
                double adjust = axis_sign * (direction == 2 ? -guide_rate_.ra : guide_rate_.ra);
                ra_restore_rate_deg_per_sec = effective_ra_rate_locked();
                ra_pulse_rate_deg_per_sec = ra_restore_rate_deg_per_sec + adjust;
                // In-place ":I" cannot change direction. A pulse rate that is
                // not (comfortably) in the tracking direction -- guide rate
                // near 1x sidereal under Lunar/Solar drive -- needs a full
                // stop-and-reverse, and a full restart to resume.
                // Nor can it start an RA that stands still or still ends a goto (a commanded rate of zero): that takes
                // the stop-wait and a full start, or the ":J" drives on to the target of the goto a Dec MoveAxis ended
                // (#3903). Not while a Tracking=false waits for RA to stop: the restart would take RA from it. Nor, on
                // a board that gets no ":J" here, while a rate write waits for RA to turn it round: the bare ":I"
                // leaves RA to that write, whose own start follows.
                ra_pulse_opposes = axis_sign * ra_pulse_rate_deg_per_sec <= kMinInPlacePulseRateDegPerSec;
                ra_pulse_restart = ra_pulse_opposes || (tracking_off_pending_ == 0 && cmd_axis_rate_deg_s_[0] == 0.0 &&
                                                        ra_restore_rate_deg_per_sec != 0.0 &&
                                                        (live_rate_relatch_ || ra_drive_pending_ == 0));
            }

            // No read freeze during the pulse: ConformU 4.5 measures the
            // physical pulse displacement (Dec moved, RA unchanged), and the
            // dead-reckoned live reads report exactly that.

            const int ai = axis - 1;  // 0=RA, 1=Dec (open-astro#620)
            // #2416, decision 0006 rule 3: a pulse still running on this axis is superseded, never joined. The
            // sequence bump below makes its body send the axis nothing more; this claim ends a dispatch stop-wait
            // it is parked in, which checks its claim, not the sequence. The other axis's pulse runs on.
            if (pulse_ops_[ai].running()) {
                static_cast<void>(motion_owner_.claim(util::MotionCommand::PulseGuide, ai));
            }
            // #4328: accepted here with no rate commanded, so the new pulse has the axis of a failed one. When it does
            // not start and cannot stop the axis either, the axis gets its error and time limit back. A pulse replaced
            // before it sent anything hands that on.
            axis_unstopped_[ai] = pulse_ran_on_locked(ai) || (axis_unstopped_[ai] && pulse_axis_in_motion_[ai]);
            end_pulse_ran_on_locked(ai);
            pulse_axis_active_[ai] = true;
            pulse_axis_in_motion_[ai] = true;
            my_seq = ++pulse_seq_[ai];
            pulse_errors_[ai].clear();
            pulse_hold_[ai].arm(now, std::chrono::milliseconds(duration) + kPulseGuideCompletionDelay);
            invalidate_position_cache_locked(false);
        }

        const int ai = axis - 1;  // 0=RA, 1=Dec (open-astro#620)
        // Stop-the-pulse timer body: one slot per axis, never detached. The
        // start() below replaces only THIS axis's body, which the dispatch
        // lock has already superseded: a Dec pulse must not end a running RA
        // pulse's body (open-astro#620). mutex_ is not held (AsyncOperation
        // rule 10).
        const bool restore_tracking = ra_rate_adjust;
        const double dec_rate = dec_rate_deg_per_sec;
        const double ra_pulse_rate = ra_pulse_rate_deg_per_sec;
        const bool pulse_restart = ra_pulse_restart;
        const bool pulse_opposes = ra_pulse_opposes;
        // `ran_on` is what this pulse leaves when it cannot stop its axis (#4328): the time limit, which starts once
        // the body has let go of the pulse and of the locks.
        const auto pulse_body = [this, axis, ai, duration, restore_tracking, direction, dec_rate, ra_pulse_rate,
                                 ra_restore_rate_deg_per_sec, pulse_restart, pulse_opposes,
                                 my_seq](util::OperationContext& ctx, std::optional<PulseRunOn>& ran_on) {
            // A body that was cancelled (a reaper, disconnect) or replaced
            // leaves the hardware to whoever stopped it: the reaper stops or
            // re-commands the axes itself.
            const auto stopped_by_other = [&ctx] { return ctx.stop_reason() != util::StopReason::None; };
            const auto may_resend_locked = [&stopped_by_other] { return !stopped_by_other(); };
            // #2263, #2416: a newer pulse or a moving MoveAxis on this axis, or a goto, Park or FindHome, took
            // the pulse over (supersede_pulse_locked()) without waiting for this body. From then on the body
            // sends its axis nothing; checked under mutex_ before every exchange. A reaper's cancel is not this:
            // its join waits for the stop below to finish.
            const auto superseded_locked = [this, ai, my_seq] { return pulse_seq_[ai] != my_seq; };
            // open-astro#559: a task clears pulse state only while its pulse
            // is still the current one. A superseding pulse sets both flags
            // before this task ends, and this task's exit used to clear them
            // from under it.
            auto end_pulse_locked = [this, ai, my_seq]() {
                if (pulse_seq_[ai] == my_seq) {
                    pulse_axis_active_[ai] = false;
                    pulse_axis_in_motion_[ai] = false;
                    pulse_hold_[ai].clear();  // decision 0022: the window ends with its operation
                }
            };
            // Keeps why this pulse was accepted and then not started (#3907) or left RA off its drive rate (#4328),
            // unless the client ended it. Added behind what an earlier step of the pulse kept. See pulse_errors_.
            const auto fail_pulse_locked = [this, ai, &superseded_locked, &stopped_by_other](const std::string& error) {
                if (superseded_locked() || stopped_by_other() || !connected_) return;
                pulse_errors_[ai] += (pulse_errors_[ai].empty() ? "" : "; ") + error;
            };
            // What the Dec stop in stop_axis() below left: the DeclinationRate it read and whether the offset
            // then ran. Set only once that stop has run (#2431).
            struct DecRestore {
                double rate = 0.0;
                bool running = false;
            };
            std::optional<DecRestore> dec_restore;
            // Why RA may not run at the drive rate after this pulse (#4328): the restore after a failed dispatch, or
            // the release, failed. IsPulseGuiding raises what the release leaves. Tracking is on, so this alone gives
            // RA no time limit.
            std::string restore_error;
            // The pulse owns its axis until it lets go here, and the setters
            // skip a busy axis: set_site_latitude() and set_right_ascension_rate()
            // a busy RA axis, set_declination_rate() a busy Dec axis. They
            // store the value for the pulse's restore. A write after the
            // restore's last decision (inside the post-stop rate check, after
            // stop_axis() dropped the lock, or between a dispatch-failure
            // recovery and this release) was never applied (#2431). Decide
            // again under the lock that hands the axis back. The appliers can
            // drop the lock (a stop-wait, the rate check's start), and a write
            // then is deferred again, so each side decides again after its
            // applier, a bounded number of passes. Not for a cancelled pulse
            // (its reaper owns the axes) or a failed stop (nothing was
            // restored).
            auto release_pulse_locked = [this, axis, ai, my_seq, &stopped_by_other, &end_pulse_locked, &dec_restore,
                                         &fail_pulse_locked, &restore_error](StateLock& lock) {
                constexpr int kMaxPasses = 4;
                // Owns its axis, and may start motion on it: on a faulted link or a restarted board the release,
                // like the restore, starts nothing (the restore's `faulted` gate).
                const auto owns = [&] {
                    return pulse_seq_[ai] == my_seq && connected_ && !stopped_by_other() && !link_faulted_locked();
                };
                for (int pass = 0; axis == kAxisRa && pass < kMaxPasses; ++pass) {
                    // The drive RA should run: a continuous rate with no duty rate armed, or (sub-floor or zero)
                    // the duty rate, which the busy setters pre-arm. The restore leaves exactly that, so with no
                    // write in the window nothing is sent. A write that leaves the duty or stopped regime arms
                    // nothing, and the old regime ran on (#2431 review). The exact `running == eff` test holds
                    // because the restore stores exactly effective_ra_rate_locked() in cmd_axis_rate_deg_s_[0], so
                    // equal means nothing changed; a later rounding or clamp of that stored rate must change this
                    // comparison too, or every pulse end re-sends :I.
                    const double eff = effective_ra_rate_locked();
                    const double running = cmd_axis_rate_deg_s_[0];
                    const bool continuous = std::abs(eff) >= slow_mode_floor_rate_locked(kAxisRa) * kSlowModeFloorPad;
                    if (!owns() || !tracking_effectively_on_locked() ||
                        (running == eff && ra_duty_rate_deg_s_ == (continuous ? 0.0 : eff))) {
                        break;
                    }
                    try {
                        if (continuous && ra_duty_rate_deg_s_ == 0.0 && running != 0.0 &&
                            (eff > 0.0) != (running > 0.0)) {
                            restart_ra_in_current_direction_locked(lock);
                        } else {
                            // A RightAscensionRate write: the same applier as the setter's not-busy branch. An armed
                            // duty rate is the previous rate, so a move out of the duty regime stops and restarts RA
                            // (apply_ra_drive_locked()) and clears it. A duty rate this sets was pre-armed by the
                            // write, which started the worker.
                            apply_ra_tracking_rate_locked(lock,
                                                          ra_duty_rate_deg_s_ != 0.0 ? ra_duty_rate_deg_s_ : running);
                        }
                        restore_error.clear();
                    } catch (const std::exception& e) {
                        if (!lock.owns_lock()) {
                            lock.lock();
                        }
                        ALPACA_LOG_WARN("SkyWatcher",
                                        std::string("Pulse end: failed to re-apply the RA drive rate: ") + e.what());
                        // An armed duty rate drives RA: its worker takes over once the pulse lets go.
                        if (dynamic_cast<const MotionSupersededError*>(&e) == nullptr && ra_duty_rate_deg_s_ == 0.0) {
                            restore_error = std::string("PulseGuide could not restore the RA drive rate: ") + e.what();
                        }
                        break;
                    }
                }
                if (axis == kAxisDec && dec_restore) {
                    double applied = dec_restore->rate;
                    bool running = dec_restore->running;
                    for (int pass = 0; pass < kMaxPasses; ++pass) {
                        // Both halves of the state: a write away and back (A, B, A) leaves the rate equal but
                        // dec_offset_running_ cleared while the axis runs A, and a later DeclinationRate = 0 then
                        // skipped its stop (#2431 review). Re-applying A is harmless.
                        if (!owns() || !tracking_effectively_on_locked() ||
                            (dec_rate_arcsec_per_sec_ == applied && dec_offset_running_ == running)) {
                            break;
                        }
                        applied = dec_rate_arcsec_per_sec_;
                        // The deferred write cleared dec_offset_running_ without touching the axis, which still
                        // does what the last applier left: the applier must stop a running offset first.
                        dec_offset_running_ = running;
                        try {
                            // Holds the lock on every throw: it drops it only inside a stop-wait's sleep.
                            apply_dec_rate_offset_locked(lock);
                        } catch (const std::exception& e) {
                            ALPACA_LOG_WARN("SkyWatcher",
                                            std::string("Pulse end: failed to apply the Dec rate offset: ") + e.what());
                            break;
                        }
                        running = dec_offset_running_;
                    }
                }
                if (!restore_error.empty()) fail_pulse_locked(restore_error);
                end_pulse_locked();
            };
            // PulseGuide is an asynchronous initiator (ITelescopeV4): the axis
            // dispatch (which can stop-and-wait a ramping axis, plus UDP
            // retries) runs here so pulse_guide() returns inside the STANDARD
            // response target. IsPulseGuiding is already true.
            bool verify_dispatch_rate = false;
            // Set once the live ":I" at the pulse rate has gone out on a
            // tracking axis. From then on a dispatch failure (the ":J"
            // re-latch below throwing, on a board that sends one; on 0x09
            // only the ":I" itself can throw) leaves the axis running at the
            // pulse rate with nothing scheduled to bring it back: before the
            // ":J" kick a dispatch failure left the axis at its prior, safe
            // drive rate. Give the drive-rate restore the same retried care
            // as the end-of-pulse stop (#249 review).
            bool ra_live_write_sent = false;
            // A later stop of this body that lands ends what an earlier one left (#4328). Caller holds mutex_.
            const auto axis_stopped_locked = [this, ai, &ran_on] {
                if (ran_on) {
                    ran_on.reset();
                    pulse_errors_[ai].clear();
                    end_pulse_ran_on_locked(ai);
                }
            };
            // open-astro#770: Tracking=false landed while a rate check below
            // was sampling RA; the check read the stopped axis as "did not
            // take" and resent ":I"+":J". Stop RA again, unless a reaper owns
            // the axis now. Called with mutex_ held.
            auto stop_ra_if_tracking_off_locked = [this, &stopped_by_other, &axis_stopped_locked, &ran_on]() {
                if (tracking_effectively_on_locked() || !connected_ || stopped_by_other()) {
                    return;
                }
                if (const auto left = stop_ra_with_retries_locked("Tracking=false")) {
                    ran_on = left;
                } else {
                    axis_stopped_locked();
                }
            };
            // Same re-derivation as stop_axis() below, for the same reason:
            // this runs after the pulse, so a SiteLatitude write during it
            // must be honoured rather than the dispatch-time snapshot.
            // Returns true when it left RA stopped for a link fault: the pulse then ends with no restart of RA.
            auto recover_ra_drive_rate = [this, &ra_live_write_sent, &superseded_locked, &stopped_by_other,
                                          &restore_error, &ran_on, &stop_ra_if_tracking_off_locked]() -> bool {
                if (!ra_live_write_sent) {
                    return false;
                }
                detail::run_pulse_dispatch_failure_hook();
                constexpr int kRestoreAttempts = 3;
                std::string last_error;
                for (int attempt = 0; attempt < kRestoreAttempts; ++attempt) {
                    try {
                        StateLock lock(lock_gate_);
                        check_board_survived_recovery_locked();  // may drop the state lock: before every read below
                        if (superseded_locked()) {
                            return false;  // the MoveAxis that took RA re-commanded it
                        }
                        // The restore is a start (#3921): not after Tracking=false, and not on a faulted link.
                        if (!tracking_effectively_on_locked()) {
                            stop_ra_if_tracking_off_locked();
                            return false;
                        }
                        if (link_faulted_locked()) {
                            if (connected_ && !stopped_by_other()) {
                                ran_on = stop_ra_with_retries_locked("a link fault");
                                if (!ran_on) drop_lost_tracking_locked(lock);
                            }
                            return true;
                        }
                        if (ra_drive_needs_duty_locked()) {
                            // A sub-floor rate written since the dispatch: stop RA and leave the drive to the
                            // duty worker, never a floor-clamped ":I" (open-astro#1720).
                            apply_ra_drive_locked(lock);
                            return false;
                        }
                        const double restore_rate = effective_ra_rate_locked();
                        const Wire proto = wire();
                        if ((restore_rate > 0.0) != (cmd_axis_rate_deg_s_[0] > 0.0)) {
                            // A SiteLatitude write crossed the equator since the
                            // ":I" went out: an in-place ":I" cannot turn the axis
                            // round, so stop and restart it in the new direction.
                            restart_ra_in_current_direction_locked(lock);
                            return false;
                        }
                        proto.set_step_period(kAxisRa, tracking_step_period_for(restore_rate),
                                              /*with_readback=*/false);
                        if (live_rate_relatch_) {  // open-astro#666
                            proto.start_motion(kAxisRa);
                        }
                        anchor_model_locked();  // the rate change applies from now, not from the last anchor
                        set_commanded_rate_locked(0, restore_rate);
                        return false;
                    } catch (const std::exception& e) {
                        last_error = e.what();
                    } catch (...) {
                        last_error = "unknown error";
                    }
                    clock_.sleep_for(std::chrono::milliseconds(100));
                }
                ALPACA_LOG_ERROR("SkyWatcher",
                                 "PulseGuide dispatch failed AFTER the RA pulse rate was written and "
                                 "the drive-rate restore failed " +
                                     std::to_string(kRestoreAttempts) +
                                     " times: RA may be running at the guide rate: " + last_error);
                restore_error =
                    "PulseGuide could not restore the RA drive rate; RA may still run at the guide rate: " + last_error;
                return false;
            };
            // The pulse did not start. An axis that took the start all the same and no stop after it, or that runs on
            // from an earlier pulse and took no stop here either, has nobody else to stop it (#4328).
            const auto end_failed_dispatch = [&](const std::string& error) {
                const bool stopped_for_fault = recover_ra_drive_rate();
                StateLock lock(lock_gate_);
                check_board_survived_recovery_locked();  // the release may start RA or a Dec offset (#3921)
                fail_pulse_locked(error);
                const bool unstopped = axis_unstopped_[ai];
                if (stopped_for_fault) {
                    end_pulse_locked();
                } else {
                    release_pulse_locked(lock);  // with Tracking on it stops and starts RA once more
                }
                if (unstopped && axis_unstopped_[ai] && !superseded_locked() && connected_) {
                    ran_on = note_pulse_not_started_locked(ai, error);
                }
            };
            try {
                StateLock lock(lock_gate_);
                if (superseded_locked()) {
                    return;  // superseded before it dispatched: nothing sent, nothing to release
                }
                // An in-place RA pulse never goes through a stop-wait: reap a
                // pending RightAscensionRate check here so it cannot sample
                // the pulse rate and "restore" the tracking rate mid-pulse.
                // RA only: a Dec pulse never touches the RA axis, and reaping
                // here would cancel a pending check with nothing to replace
                // it -- a Dec correction landing inside the check's window
                // (routine while autoguiding) would silently drop the one
                // chance to catch a stalled ":I" (#258 review).
                if (axis == kAxisRa) {
                    cancel_rate_verify_locked();
                }
                const Wire proto = wire();
                if (axis == kAxisDec) {
                    start_speed_motion_locked(lock, kAxisDec, dec_rate);
                } else if (restore_tracking && !pulse_restart && !tracking_effectively_on_locked()) {
                    // A Tracking=false stops RA, or has stopped it, since this pulse was accepted: nothing is sent.
                    // The ":J" below would drive RA on, to the target of the goto that a MoveAxis ended (#3903).
                } else if (restore_tracking && !pulse_restart) {
                    // No ":i" readback here: the axis is already running at
                    // the pulse rate once ":I" is acknowledged, and the pulse
                    // timer only starts after this returns, so an extra
                    // round-trip would lengthen every pulse (#245 review).
                    ra_live_write_sent = true;
                    proto.set_step_period(kAxisRa, tracking_step_period_for(ra_pulse_rate), /*with_readback=*/false);
                    // A bare ":I" on an already-running axis is sometimes
                    // accepted (":i" readback matches) but never applied to
                    // the spinning motor -- ConformU: "PulseGuide East ...
                    // RA change 0.00, expected 2.51s", count-sampled at
                    // exactly sidereal through the whole pulse (2026-09-06).
                    // INDI's skywatcherAPI.cpp always follows an in-place
                    // SetClockTicksPerMicrostep with StartAxisMotion even
                    // when the axis never stopped; do the same, and verify
                    // below in case that alone is not sufficient. Not on a
                    // board where the ":J" itself moves the axis and a bare
                    // ":I" is known to apply (open-astro#666).
                    if (live_rate_relatch_) {
                        proto.start_motion(kAxisRa);
                    }
                    set_commanded_rate_locked(0, ra_pulse_rate);
                    // Only sample-verify when the pulse is long enough to
                    // absorb the sample window. A real autoguider sends
                    // 50-500 ms pulses; there the ~450 ms check would BE the
                    // pulse (the deduction below can only clamp at zero, not
                    // give the time back), so short pulses rely on the ":J"
                    // kick alone (or, on a no-re-latch board, on the bare
                    // ":I"). ConformU's 5 s pulses are always verified.
                    verify_dispatch_rate = duration >= kMinPulseForRateVerifyMs;
                } else if (restore_tracking) {
                    // The pulse runs against the axis's own tracking sense
                    // (the guard is on axis_sign * rate, so this is a rate <= 0
                    // north of the equator and >= 0 south of it): a live ":I"
                    // write cannot reverse the axis — stop and restart in the
                    // pulse direction instead.
                    start_speed_motion_locked(lock, kAxisRa, ra_pulse_rate);
                } else {
                    // No live drive rate to change (the duty regime): nudge the
                    // RA axis directly like DEC, in the hemisphere's axis sense
                    // for East/West.
                    double rate = ra_axis_sign_locked() * (direction == 2 ? -guide_rate_.ra : guide_rate_.ra);
                    start_speed_motion_locked(lock, kAxisRa, rate);
                }
            } catch (const std::exception& e) {
                // A newer motion command taking the axis during the dispatch is expected, not a fault (#2467).
                if (dynamic_cast<const MotionSupersededError*>(&e) != nullptr) {
                    ALPACA_LOG_INFO("SkyWatcher", std::string("PulseGuide dispatch superseded: ") + e.what());
                } else {
                    ALPACA_LOG_WARN("SkyWatcher", std::string("PulseGuide dispatch failed: ") + e.what());
                }
                end_failed_dispatch(std::string("PulseGuide dispatch failed: ") + e.what());
                return;
            } catch (...) {
                ALPACA_LOG_WARN("SkyWatcher", "PulseGuide dispatch failed with unknown exception");
                end_failed_dispatch("PulseGuide dispatch failed with unknown exception");
                return;
            }
            // Time spent verifying counts as pulse time: on this path the axis
            // is ALREADY running at the pulse rate before the check starts, so
            // the hold below must be shortened by however long it took.
            std::chrono::steady_clock::duration verify_elapsed{};
            if (verify_dispatch_rate) {
                // Runs unlocked (samples position across a short window):
                // never hold mutex_ across a sleep -- see stop_axis_and_wait_locked.
                const auto verify_start = clock_.now();
                // Bounded by the pulse's own duration budget, not the full
                // kRateVerifyMaxWindow: this check samples the axis WHILE it
                // is already running at the pulse rate, and its cost below
                // can only shrink the remaining hold, never extend it -- so
                // a window bigger than the pulse itself would let the axis
                // overshoot its commanded on-time (round-1 review finding).
                const auto dispatch_max_window = std::chrono::milliseconds(duration) - kRateVerifySettle;
                verify_live_rate_or_rekick(kAxisRa, ra_restore_rate_deg_per_sec, ra_pulse_rate, ctx, may_resend_locked,
                                           dispatch_max_window);
                verify_elapsed = clock_.now() - verify_start;
                // A West pulse runs faster than the drive rate, so a stopped
                // axis reads nearer the old rate and the check resends.
                StateLock lock(lock_gate_);
                stop_ra_if_tracking_off_locked();
            }
            // What stop_axis() actually restored, for the post-stop verify
            // below. Seeded with the dispatch-time capture so a stop that
            // never ran (or a non-restoring pulse) behaves as before.
            double applied_ra_restore_rate = ra_restore_rate_deg_per_sec;
            // open-astro#770: cleared when Tracking=false landed during the
            // pulse; the end of the pulse then only stops the axis.
            bool restore_still_wanted = restore_tracking;
            // open-astro#1720: set when the restore handed RA to apply_ra_drive_locked() (a sub-floor rate written
            // during the pulse): the axis is stopped for the duty worker, so there is no live rate to verify.
            bool restored_by_drive_applier = false;
            // #2263: set when stop_axis() found the pulse superseded under mutex_ and sent nothing more.
            bool lost_axis = false;
            auto stop_axis = [this, axis, restore_tracking, pulse_opposes, &applied_ra_restore_rate,
                              &restore_still_wanted, &restored_by_drive_applier, &stop_ra_if_tracking_off_locked,
                              &superseded_locked, &lost_axis, &dec_restore, &axis_stopped_locked](StateLock& lock) {
                restored_by_drive_applier = false;  // a retried stop decides afresh
                // Every exchange below that commands the axis runs under `lock`, which first checks the pulse still
                // owns it. Only the board-restart check comes before that, and it reads status alone.
                const auto lost_locked = [&] { return lost_axis = superseded_locked(); };
                const Wire proto = wire();
                // Re-derived here, NOT the value captured at dispatch: since
                // the drive direction became hemisphere-dependent, a
                // SiteLatitude write that crosses the equator during the
                // pulse changes what "restore tracking" means. The setter
                // skips a busy RA axis precisely because this path recomputes;
                // writing the captured pre-write rate would restore the old
                // hemisphere's direction and leave RA running backwards until
                // something else re-applied the drive -- the 2x-trailing
                // failure the setter exists to prevent, reached through the
                // one path that was still using a stale snapshot.
                double ra_restore_rate_deg_per_sec = 0.0;
                bool ra_reverses = false;
                // Same contract as the MoveAxis(0) restore (#535/#630): the
                // restore never restarts an axis the client switched off.
                // A pulse that ends on a faulted link or a restarted board only stops the axis: the stop stays
                // ungated, the tracking-drive restore is a start. The Dec offset re-apply needs no gate here: its
                // position read (refresh_position_cache_locked) already refuses a fault or a restarted board.
                // One lock from the ownership check to the last write: nothing can take the axis between them.
                // It is released only around the pulse-restore hook below, which re-checks after it.
                // #3921: a good reply may have cleared a fault that no status poll has looked into yet. The check may
                // drop the state lock, so it precedes every read below.
                check_board_survived_recovery_locked();
                if (lost_locked()) {
                    return;
                }
                const bool faulted = link_faulted_locked();
                const bool restore = restore_tracking && !faulted && tracking_effectively_on_locked();
                restore_still_wanted = restore;
                // open-astro#821: the mirror case. A pulse dispatched as a
                // nudge (the duty regime) ends with Tracking on; the end of
                // the pulse must leave RA on the drive, not stop it. The drive
                // is re-applied the way set_tracking() applies it, not left
                // alone: the dispatch may have run after the setter and left
                // RA at the pulse rate. Decided and applied under one lock, so
                // a Tracking=false after the read is the setter's stop to make
                // (#770), not undone by this restart.
                if (!restore && axis == kAxisRa && !faulted && tracking_effectively_on_locked()) {
                    apply_ra_drive_locked(lock);
                    return;
                }
                // open-astro#1720: a RightAscensionRate written during the pulse can make the drive sub-floor. The
                // same applier as Tracking=true and the not-restoring branch above stops RA and arms the duty
                // rate; the duty worker the setter started bursts once the pulse releases the axis. Hands the
                // axis to the applier from inside a lock scope (also used by the in-place branch below).
                const auto restore_through_drive_applier = [this, &applied_ra_restore_rate, &restored_by_drive_applier,
                                                            &stop_ra_if_tracking_off_locked](StateLock& lock) {
                    restored_by_drive_applier = true;
                    if (tracking_effectively_on_locked()) {
                        apply_ra_drive_locked(lock);
                    }
                    applied_ra_restore_rate = cmd_axis_rate_deg_s_[0];
                    stop_ra_if_tracking_off_locked();  // a Tracking=false inside the applier's stop-wait
                };
                if (restore) {
                    if (ra_drive_needs_duty_locked()) {
                        restore_through_drive_applier(lock);
                        return;
                    }
                    ra_restore_rate_deg_per_sec = effective_ra_rate_locked();
                    applied_ra_restore_rate = ra_restore_rate_deg_per_sec;
                    // An in-place ":I" changes the PERIOD only; direction is
                    // latched by the ":G" that start_speed_motion_locked()
                    // sends. So a restore whose sign no longer matches what
                    // the axis is running has to take the stop-and-restart
                    // branch, exactly as set_site_latitude() does for the
                    // idle case -- otherwise the axis keeps turning the old
                    // way at the new rate.
                    ra_reverses = (ra_restore_rate_deg_per_sec > 0.0) != (cmd_axis_rate_deg_s_[0] > 0.0);
                }
                if (restore && !pulse_opposes && !ra_reverses) {
                    // RA pulse over a live tracking axis: restore the drive
                    // step period; the axis never stopped. Same ":J" kick as
                    // the dispatch above, for the same reason, and skipped
                    // on the same boards. Each write in a lock that checks the
                    // pulse still owns RA; the hook between them runs unlocked.
                    proto.set_step_period(kAxisRa, tracking_step_period_for(ra_restore_rate_deg_per_sec),
                                          /*with_readback=*/false);
                    lock.unlock();
                    detail::run_pulse_restore_hook();
                    lock.lock();
                    if (lost_locked()) {
                        return;
                    }
                    if (live_rate_relatch_) {
                        proto.start_motion(kAxisRa);
                    }
                    // Fold the pulse rate into the model up to now first: a
                    // rate change applied from an older anchor (one the limit
                    // guard takes mid-pulse) drops the pulse distance driven
                    // since it, and the next hardware read jumps (EQM-35 Pro,
                    // PulseGuide RA change short by up to 1.07 s with a floor
                    // set). No anchor at dispatch: pulse_guide() invalidated
                    // the cache, and a hardware read there would lengthen the
                    // pulse.
                    anchor_model_locked();
                    set_commanded_rate_locked(0, ra_restore_rate_deg_per_sec);
                    // A SiteLatitude write skips the busy RA axis because this
                    // restore re-derives the rate, but the read above and the
                    // ":I" writes ran in separate lock scopes: a crossing in
                    // between left the axis turning the old way. Decide again
                    // under this lock and turn it round if the sense moved.
                    const double fresh_rate = effective_ra_rate_locked();
                    if (ra_drive_needs_duty_locked()) {
                        // A sub-floor RightAscensionRate landed between the read above and these writes.
                        restore_through_drive_applier(lock);
                        return;
                    }
                    if ((fresh_rate > 0.0) != (ra_restore_rate_deg_per_sec > 0.0)) {
                        applied_ra_restore_rate = restart_ra_in_current_direction_locked(lock);
                    }
                    // The ":J" above can land inside a Tracking=false
                    // stop-wait (after its ":K"): stop RA again now, not
                    // after the verify below.
                    stop_ra_if_tracking_off_locked();
                } else if (restore) {
                    // Reversed pulse, or a hemisphere change mid-pulse: full
                    // stop-and-restart back to the drive rate.
                    applied_ra_restore_rate = restart_ra_in_current_direction_locked(lock);
                } else {
                    // Zero the dead-reckoning rate: this direct stop bypasses
                    // stop_axis_and_wait_locked, and a stale rate kept the
                    // reads drifting after the pulse ended (ConformU 4.5 pulse
                    // displacement tests read phantom motion).
                    proto.stop_motion(axis);
                    // Fold the motion since the last anchor into the model first: with the rate
                    // zeroed the getters serve the cached angle until the next status poll, and
                    // an anchor up to the cache TTL old made ConformU's read at the end of the
                    // pulse short by that much motion ("Declination change +30.3, expected
                    // +37.6"). A hardware read here would lengthen the pulse.
                    advance_model_anchor_locked();
                    set_commanded_rate_locked(axis - 1, 0.0);
                    invalidate_position_cache_locked(false);
                    axis_stopped_locked();
                    // A Dec pulse pre-empted any DeclinationRate offset
                    // motion: re-apply it so guiding corrections don't
                    // silently cancel comet/satellite tracking.
                    const double restore_rate = dec_rate_arcsec_per_sec_;  // read before the applier can drop the lock
                    if (axis == kAxisDec && tracking_effectively_on_locked() && dec_rate_arcsec_per_sec_ != 0.0) {
                        try {
                            apply_dec_rate_offset_locked(lock);
                        } catch (const std::exception& e) {
                            ALPACA_LOG_WARN("SkyWatcher",
                                            std::string("Pulse end: failed to restore Dec rate offset: ") + e.what());
                        }
                    }
                    if (axis == kAxisDec) {
                        // The rate this restore read (and applied, with tracking on), and whether the offset runs
                        // now. A write while the applier's stop-wait had the lock released leaves the stored rate
                        // unequal to it, and the release applies it.
                        dec_restore = DecRestore{restore_rate, dec_offset_running_};
                    }
                }
            };
            // Hold for the REMAINDER of the requested duration: the verify
            // window above already ran with the axis at the pulse rate.
            // Found on real hardware (EQM-35 Pro, 2026-09-07): counting it
            // twice overshot a 5 s ConformU pulse by ~9% (RA change 2.74s vs
            // 2.51s expected). Dispatch time on the OTHER paths is not
            // deducted -- there the axis only starts moving once dispatch
            // finishes, so the full duration still applies.
            const auto remaining = std::chrono::milliseconds(duration) > verify_elapsed
                                       ? std::chrono::duration_cast<std::chrono::milliseconds>(
                                             std::chrono::milliseconds(duration) - verify_elapsed)
                                       : std::chrono::milliseconds(0);
            if (!ctx.wait_for(remaining)) {
                // Superseded (a new pulse, a moving MoveAxis, a slew, Park or
                // FindHome) or cancelled by a reaper (MoveAxis(axis, 0), sync,
                // abort, disconnect). DO NOT touch the hardware here: the
                // newer command or the reaper re-commands the axes, and a stop or
                // step-period restore landing mid-goto corrupted the next
                // operation (ConformU: "declination axis did not move" on the
                // first pulse after a slew).
                StateLock lock(lock_gate_);
                end_pulse_locked();
                return;
            }
            // The stop/restore MUST land or the axis runs away at guide rate.
            constexpr int kStopAttempts = 3;
            bool stopped = false;
            std::string last_error;
            // After the last try, in the lock hold of that try: a Tracking write that waited behind it finds the axis
            // noted as running on, and an answered one ends that. Noted later, the time limit stopped the RA that such
            // a write had started.
            const auto fail_end_locked = [&] {
                if (superseded_locked()) {
                    return;  // the newer owner has the axis; it may have cut the retry wait short
                }
                const std::string attempts = std::to_string(kStopAttempts) + " attempts";
                ALPACA_LOG_ERROR("SkyWatcher", "PulseGuide STOP FAILED after " + attempts + " on axis " +
                                                   std::to_string(ai) +
                                                   " — axis may still be moving (mount runaway risk): " + last_error);
                end_pulse_locked();
                if (connected_) {
                    ran_on = note_pulse_ran_on_locked(ai, "PulseGuide on axis " + std::to_string(ai) +
                                                              " could not be stopped after " + attempts +
                                                              "; the axis may still be moving: " + last_error);
                }
            };
            for (int attempt = 0; attempt < kStopAttempts && !stopped; ++attempt) {
                try {
                    detail::run_pulse_stop_hook();
                    StateLock lock(lock_gate_);
                    try {
                        stop_axis(lock);
                    } catch (const std::exception& e) {
                        if (attempt + 1 == kStopAttempts && lock.owns_lock()) {
                            // A Tracking write that took RA in the stop-wait of this try owns it: that stop was
                            // answered.
                            if (dynamic_cast<const MotionSupersededError*>(&e) != nullptr) {
                                end_pulse_locked();
                                return;
                            }
                            last_error = e.what();
                            fail_end_locked();
                            return;
                        }
                        throw;
                    }
                    stopped = true;
                } catch (const std::exception& e) {
                    last_error = e.what();
                } catch (...) {
                    last_error = "unknown error";
                }
                if (!stopped && !ctx.wait_for(std::chrono::milliseconds(100))) {
                    break;
                }
            }
            if (lost_axis) {
                return;  // #2263: superseded; the MoveAxis owns the axis and the pulse's state
            }
            // Same duration guard as the dispatch check: this one runs after
            // the motion, so it costs no pulse distance, but it does hold the
            // pulse task ~450 ms (or more) longer, which a stop path's join
            // must wait out. Not worth that latency on short guide pulses.
            if (stopped && restore_still_wanted && !pulse_opposes && !restored_by_drive_applier &&
                duration >= kMinPulseForRateVerifyMs) {
                // What stop_axis() RE-DERIVED, not the dispatch-time capture.
                // The two differ whenever effective_ra_rate_locked() moved
                // during the pulse -- a RightAscensionRate write (deferred by
                // the RA-axis busy skip precisely so this restore applies it)
                // or a SiteLatitude crossing. Checking against the stale value
                // made live_rate_change_took() classify the correctly restored
                // axis as "did not take" and resend ":I" at the pre-write
                // period, silently dropping the client's offset and leaving
                // cmd_axis_rate_deg_s_[0] describing a rate the axis is not
                // running. Narrow (East pulses, offset > ~0.25 s/s) but it is
                // exactly the contract set_right_ascension_rate()'s skip rests
                // on (round-4 review note).
                verify_live_rate_or_rekick(kAxisRa, ra_pulse_rate, applied_ra_restore_rate, ctx, may_resend_locked);
            }
            if (stopped) {
                detail::run_pulse_release_hook();
                // open-astro#559: the property and the axis are released
                // together, once the restore (and its verify) is done. If the
                // ownership flag outlived IsPulseGuiding, a client that waited
                // for false and then wrote DeclinationRate/RightAscensionRate
                // took the busy-axis deferral and waited on a restore this
                // task had already run: the write was stranded.
                StateLock lock(lock_gate_);
                // #3921: the answered stop above may itself have cleared the fault, and the release then drives RA
                // again: not on a board that restarted.
                check_board_survived_recovery_locked();
                // open-astro#770: Tracking=false after the restore, either
                // during the rate check above or between stop_axis()'s
                // tracking_ read and its unlocked ":I"+":J".
                if (restore_still_wanted) {
                    stop_ra_if_tracking_off_locked();
                }
                release_pulse_locked(lock);
            }
            if (!stopped) {
                StateLock lock(lock_gate_);
                fail_end_locked();
            }
        };
        const auto bounded_body = [this, pulse_body](util::OperationContext& ctx) {
            std::optional<PulseRunOn> ran_on;
            pulse_body(ctx, ran_on);
            if (ran_on) start_pulse_ran_on_limit(*ran_on);
        };
        try {
            pulse_ops_[ai].start(bounded_body);
        } catch (...) {
            // Nothing was dispatched: release the property the dispatch lock
            // published, unless a newer pulse owns it.
            std::optional<PulseRunOn> ran_on;
            {
                StateLock lock(lock_gate_);
                if (pulse_seq_[ai] == my_seq) {
                    pulse_axis_active_[ai] = false;
                    pulse_axis_in_motion_[ai] = false;
                    pulse_hold_[ai].clear();
                    if (axis_unstopped_[ai] && connected_) {
                        ran_on = note_pulse_not_started_locked(ai, "no thread for it");
                    }
                }
            }
            if (ran_on) start_pulse_ran_on_limit(*ran_on);
            throw;
        }
    }

    void set_park() override {
        StateLock lock(lock_gate_);
        check_writable_locked();
        if (driver_motion_active_locked() || get_slewing_locked()) {  // it would store a passing position (#3921)
            throw AlpacaException("SetPark is not allowed while the mount is moving", AlpacaError::InvalidOperation);
        }
        refresh_position_cache_locked(true);
        park_ra_axis_deg_ = cached_ra_axis_deg_;
        park_dec_axis_deg_ = cached_dec_axis_deg_;
        park_position_set_ = true;
    }

    void slew_to_coordinates(double ra, double dec) override {
        std::unique_lock<std::mutex> ilock(initiator_mutex_);
        SlewStart first_claim;
        StateLock lock = start_goto("SlewToCoordinates", ra, dec, nullptr, &first_claim);
        // The goto's claim, followed through its re-dispatches (see "Motion claims").
        SlewClaimScope owner(*this, lock, first_claim.axes);
        // A slew with no slot bumps the slot generation itself: its flags are
        // its own until a newer goto, Park or FindHome claims the slot.
        const uint64_t slew_owner = slew_generation_.bump();
        goto_in_progress_ = false;
        restoring_tracking_ = false;
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that retries a rejected goto (even via the blocking
        // SlewToCoordinates) must not be told the OLD goto failed.
        clear_last_slew_error_locked();
        const uint64_t slew_epoch = slew_error_epoch_;
        bool superseded = false;
        try {
            do_slew_to_ra_dec_locked(lock, ra, dec);
            goto_in_progress_ = true;
            ilock.unlock();
            superseded = !wait_for_slew_complete(lock, &owner.claim) ||
                         !refine_goto_landing(lock, ra, dec, &owner.claim) || claim_lost_locked(owner.claim);
            if (superseded) {
                throw AlpacaException("Slew superseded by a concurrent motion command", AlpacaError::InvalidOperation);
            }
        } catch (...) {
            bool timed_out = false;
            try {
                throw;
            } catch (const SlewTimedOut&) {
                timed_out = true;
            } catch (...) {  // NOLINT(bugprone-empty-catch): only the deadline is told apart; rethrown below
            }
            bool verify_stop = false;
            // open-astro#2407: a goto that timed out, or whose dispatch, wait or
            // landing threw, can leave an axis running: stop both before Slewing
            // drops. Not when superseded, or when a newer command cleared the
            // epoch (MoveAxis, AbortSlew, a reconnect): that command owns the axes.
            const auto failure_owns_axes = [&] {
                return !claim_lost_locked(owner.claim) && slew_generation_.current() == slew_owner &&
                       slew_error_epoch_ == slew_epoch;
            };
            if (connected_ && !superseded && failure_owns_axes()) {
                const std::string stop_error = stop_axes_after_operation_failure_locked();
                if (!stop_error.empty()) {
                    ALPACA_LOG_ERROR("SkyWatcher", "Stop after slew failure failed: " + stop_error +
                                                       "; the mount may still be moving");
                }
                if (failure_owns_axes()) {
                    // The drive is off, and the restart after the landing is not owed.
                    tracking_ = false;
                    restore_tracking_after_slew_ = false;
                    invalidate_position_cache_locked(false);
                    // #2699: the deadline's answered stop is verified. #4395: a failed one is sent again.
                    verify_stop = timed_out || !stop_error.empty();
                }
            }
            // Failed, or superseded by a non-slew command (MoveAxis, Tracking,
            // Sync): no getter clears these flags (decision 0010), and one left
            // set keeps the axes busy and the limit guard exempt.
            if (slew_generation_.current() == slew_owner) {
                goto_in_progress_ = false;
                set_slewing_cached_false_locked();
                // An abandoned goto never reaches the landing that consumes this
                // stamp, and a Park/FindHome landing within the next 30 s would
                // otherwise fold the abandoned interval into goto_overhead_seconds_.
                last_goto_dispatch_time_ = std::chrono::steady_clock::time_point{};
            }
            if (verify_stop) {
                start_stop_check(lock);
            }
            throw;
        }
        // Same order as the async task: Slewing stays true until tracking is
        // running again. restore_tracking_after_slew_locked() now releases
        // mutex_ for the post-slew rate check, so clearing the flag first let
        // a client polling Slewing see the slew finish and fire PulseGuide or
        // MoveAxis into exactly the restart window this check exists to
        // protect. Budget for a synchronous SlewToCoordinates: two sample
        // windows of kRateVerifySettle + kPostSlewRateWindow (~450 ms each),
        // and between them a recovery of kAxisStopTimeout (5 s worst case) +
        // kLandingSettleTimeout (2 s) -- about 7.5 s past the landing if
        // every bound is hit, against ~450 ms when the first sample agrees,
        // which is the ordinary case. Before that budget starts, the landing
        // refinement (refine_goto_landing(): up to three re-gotos, each
        // with its own wait_for_slew_complete, plus a hold of up to
        // kMaxLandingHoldSeconds, 5 s) has already run, so the whole call
        // can take that much longer. SlewSettleTime follows the rate check, once.
        goto_in_progress_ = false;
        restoring_tracking_ = true;
        // A newer goto, Park or FindHome took the generation and owns the flag; AbortSlew and MoveAxis clear it.
        const auto still_owner = [&] { return slew_generation_.current() == slew_owner; };
        try {
            restore_tracking_after_slew_locked(lock);
            if (slew_settle_time_seconds_ > 0 && still_owner() && restoring_tracking_) {
                settle_after_goto_locked(lock);
                if (!still_owner() || !restoring_tracking_) {
                    throw AlpacaException("Slew superseded by a concurrent motion command",
                                          AlpacaError::InvalidOperation);
                }
            }
        } catch (...) {
            if (still_owner()) {
                restoring_tracking_ = false;
            }
            throw;
        }
        if (still_owner()) {
            restoring_tracking_ = false;
        }
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        std::lock_guard<std::mutex> ilock(initiator_mutex_);  // see park()
        start_goto(
            "SlewToCoordinatesAsync", ra, dec,
            [this, ra, dec](util::OperationContext& ctx, uint64_t slew_epoch, const SlewStart& claim) {
                BodyScope scope(ctx);
                // A fresh slot thread's lock table is empty, so this cannot throw today; a cleanup for a refused lock
                // must store last_slew_error_ and take its locks through the gate (decision 0016 rule 6, #2467).
                StateLock lock(lock_gate_);
                SlewClaimScope claim_scope(*this, lock, claim.axes);
                if (claim.session != session_generation_) {
                    return;  // the slot could start after the connection that accepted it closed
                }
                cancel_body_of_stopped_claim_locked(ctx, claim);
                if (!connected_ || ctx.stop_reason() != util::StopReason::None) {
                    // Stopped before it dispatched (a newer Park/FindHome/slew,
                    // AbortSlew, disconnect): drop the initiator's window with it,
                    // or Slewing reads true for the rest of its 8 s after the
                    // other operation has failed or finished. A superseded body
                    // leaves it to the operation that replaced it. The goto this one
                    // displaced sends no stop, so a failed AbortSlew leaves it here (#3921).
                    fail_async_slew_locked(lock, ctx, slew_epoch,
                                           "SlewToCoordinatesAsync was stopped before it started");
                    return;
                }
                // open-astro#3903: a MoveAxis (or a sync) that takes an axis from the goto ends it, before its
                // dispatch, in a wait or between two gotos: no goto follows the jog.
                const auto axes_lost = [&] {
                    return ctx.stop_reason() == util::StopReason::None && claim_lost_locked(claim_scope.claim);
                };
                if (axes_lost()) {
                    end_interrupted_goto_locked();
                    return;
                }
                goto_in_progress_ = true;
                try {
                    dispatch_predicted_goto_locked(lock, ra, dec);
                    // Poll for completion so tracking restarts after the goto --
                    // releasing the mutex between polls so GETs stay responsive.
                    if (wait_for_slew_complete(lock, &claim_scope.claim)) {
                        refine_goto_landing(lock, ra, dec, &claim_scope.claim);
                    }
                    if (!owns_slew_state_locked(ctx)) {
                        return;  // superseded: the newer operation owns the axes
                    }
                    if (axes_lost()) {
                        end_interrupted_goto_locked();
                        return;
                    }
                    if (body_stopped()) {
                        throw AlpacaException("Slew wait cancelled");  // AbortSlew cancels the claim with the body
                    }
                    // Slewing stays true until tracking is running again: a client
                    // that fires motion into the restart window (ConformU's pulse
                    // test polls Slewing at 500 ms) otherwise races the board.
                    goto_in_progress_ = false;
                    restoring_tracking_ = true;
                    restore_tracking_after_slew_locked(lock);
                    if (!body_stopped() && restoring_tracking_) {  // a MoveAxis that took the mount clears the flag
                        settle_after_goto_locked(lock);
                    }
                    if (owns_slew_state_locked(ctx)) {
                        restoring_tracking_ = false;
                    }
                } catch (const SlewTimedOut& ex) {
                    if (fail_async_slew_locked(lock, ctx, slew_epoch,
                                               std::string("SlewToCoordinatesAsync failed: ") + ex.what())) {
                        start_stop_check(lock);
                    }
                    ALPACA_LOG_WARN("SkyWatcher", std::string("Async slew failed: ") + ex.what());
                } catch (const std::exception& ex) {
                    if (axes_lost()) {
                        // Thrown from a dispatch or a read the jog overtook: the jog owns the axes, nothing failed.
                        ALPACA_LOG_DEBUG("SkyWatcher", std::string("Interrupted goto ended: ") + ex.what());
                        end_interrupted_goto_locked();
                        return;
                    }
                    fail_async_slew_locked(lock, ctx, slew_epoch,
                                           std::string("SlewToCoordinatesAsync failed: ") + ex.what());
                    if (ctx.stop_reason() != util::StopReason::None) {
                        // A client's AbortSlew, newer slew or Disconnect ended it (decision 0007 rule 9).
                        ALPACA_LOG_DEBUG("SkyWatcher", std::string("Async slew ended: ") + ex.what());
                    } else {
                        ALPACA_LOG_WARN("SkyWatcher", std::string("Async slew failed: ") + ex.what());
                    }
                } catch (...) {
                    fail_async_slew_locked(lock, ctx, slew_epoch,
                                           "SlewToCoordinatesAsync failed with an unknown error");
                    ALPACA_LOG_WARN("SkyWatcher", "Async slew failed with unknown exception");
                }
            });
    }

    // The end of an async goto whose axes a newer command took (#3903): its flags drop and it sends nothing. The other
    // axis's leg may still run; the end of the jog stops it (stop_leftover_axis_locked()) and restores tracking.
    void end_interrupted_goto_locked() {
        note_ended_legs_locked();
        goto_in_progress_ = false;
        restoring_tracking_ = false;
        restore_tracking_after_slew_ = false;
        // As in fail_async_slew_locked(): no later landing may fold this goto's time into its estimate.
        last_goto_dispatch_time_ = std::chrono::steady_clock::time_point{};
        set_slewing_cached_false_locked();
        slew_hold_.clear();
    }

    // A goto ends while its legs may still move (#3903): Slewing holds true until each axis has been seen out of them.
    void note_ended_legs_locked() {
        if (goto_in_progress_) {
            ended_leg_axes_ = util::MotionOwner::kBothAxes;
            ended_legs_since_ = clock_.now();
        }
    }

    // Snapshot of the target pair, taken under mutex_ and released before the
    // motion call, which takes the same lock itself (open-astro#391).
    std::pair<double, double> target_or_throw() const {
        StateLock lock(lock_gate_);
        check_connected();  // before the unset target (#2075)
        if (!target_ra_set_ || !target_dec_set_) {
            throw AlpacaException::asked_too_early("Target coordinates have not been set");
        }
        return {target_ra_hours_, target_dec_degrees_};
    }

    void slew_to_target() override {
        const auto [ra, dec] = target_or_throw();
        slew_to_coordinates(ra, dec);
    }

    void slew_to_target_async() override {
        const auto [ra, dec] = target_or_throw();
        slew_to_coordinates_async(ra, dec);
    }

    // open-astro#870: ":E" needs the motor stopped and the controller answers
    // "Motor not stopped" for a jogging axis. Refuse instead of cancelling the
    // client's jog as a hidden side effect; callers hold mutex_.
    void refuse_sync_during_move_axis_locked() const {
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            throw AlpacaException(std::string("SyncToCoordinates is not allowed while MoveAxis is running on the ") +
                                      (manual_axis_slewing_[0] ? "primary (RA)" : "secondary (Dec)") +
                                      " axis; stop the axis first",
                                  AlpacaError::InvalidOperation);
        }
    }

    void sync_to_coordinates(double ra, double dec) override {
        util::check_sync_arguments(ra, dec, "SyncToCoordinates");  // #2287: the argument check runs first
        {
            // A refused sync must not cancel a pulse in flight (open-astro#630),
            // so gate BEFORE reaping (the copies below re-check after it).
            StateLock gate(lock_gate_);
            check_writable_locked();
            check_not_parked_locked("SyncToCoordinates");
            require_site_locked();
            refuse_sync_during_move_axis_locked();
            // open-astro#2407: the board has no sky reference at power-up, so the first Sync of a session sets it;
            // every later one is bounded.
            if (sync_reference_set_) {
                serve_position_locked();
                const auto [current_ra, current_dec] = compute_ra_dec_locked();
                util::check_sync_bound("SyncToCoordinates", {current_ra, current_dec}, {ra, dec},
                                       max_sync_offset_degrees());
            }
        }
        stop_pulse_ops();
        StateLock lock(lock_gate_);
        check_writable_locked();
        check_not_parked_locked("SyncToCoordinates");
        refuse_sync_during_move_axis_locked();

        const Wire protocol = wire();

        // ":E" requires the motors fully stopped — pause tracking around the
        // position write, then resume. This is the mount's native sync (the
        // controller's own position register moves), never a driver offset.
        //
        // ORDER MATTERS: the axis frame must be computed AFTER the axis has
        // stopped, aimed at the moment tracking RESUMES — the sky keeps
        // moving while the counts are frozen, and a frame computed before the
        // stop is stale by the whole pause (stop ramp + writes + restart,
        // ~1-3 s = 15-45 arcsec of RA; seen by ConformU as a constant
        // ~79 arcsec return error together with the old post-sync freeze).
        // open-astro#404: published before the hardware write, like the two
        // slew paths, so a sync that fails mid-way still reports the pair the
        // client asked for.
        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        // Not while a Tracking=false waits for RA (#4048): the Sync takes RA from it, and is no Tracking write itself.
        const bool restore_tracking = tracking_effectively_on_locked();
        const bool was_tracking = tracking_;
        // ":E" on EITHER axis needs that motor stopped, and the reap above
        // cancelled any pulse without touching the hardware (open-astro#630):
        // stop every axis: a MoveAxis jog is refused above (open-astro#870), so
        // none is manual here -- RA's drive or pulse, Dec's pulse or rate
        // offset. set_tracking_locked(true) below restarts the drive and the
        // offset; a cancelled pulse is not resumed.
        const bool stop_ra = was_tracking || !manual_axis_slewing_[0];
        const bool stop_dec = !manual_axis_slewing_[1];
        // #4048: a Sync that fails may leave RA at rest with tracking_ true, and a Dec that does not stop.
        const auto note_failure = [&] {
            if (!connected_) return;
            if (was_tracking) {
                ra_stop_ = RaStop{motion_owner_.observe(axis_bit(kAxisRa)), clock_.now(), /*owes_tracking=*/false};
            }
            if (dec_offset_running_) dec_stop_ = motion_owner_.observe(axis_bit(kAxisDec));
        };
        if (stop_ra || stop_dec) {
            const util::MotionClaim claim = claim_both_axes_locked();
            bool ra_stopped = false;
            bool dec_stopped = false;
            try {
                // Both waits run (dispatch_goto_locked()'s rule): a short-circuit
                // would skip Dec.
                ra_stopped = !stop_ra || stop_axis_and_wait_locked(lock, kAxisRa, claim);
                dec_stopped = !stop_dec || stop_axis_and_wait_locked(lock, kAxisDec, claim);
            } catch (...) {
                note_failure();
                throw;
            }
            if (!ra_stopped || !dec_stopped) {
                throw AlpacaException("Sync superseded by a concurrent motion command");
            }
            if (stop_dec) {
                dec_offset_running_ = false;
                dec_stop_.reset();
            }
            if (was_tracking && !restore_tracking) {  // RA rests: the Tracking=false has its way
                tracking_ = false;
                ra_duty_rate_deg_s_ = 0.0;
                dec_duty_rate_deg_s_ = 0.0;
            }
        }
        // Aim the frame at the expected restart moment (two ":E" writes plus
        // the tracking start sequence).
        constexpr double kSyncRestartLatencySeconds = 0.25;
        auto [axis1, axis2] = ra_dec_to_axis_degrees_locked(
            ra, dec, restore_tracking ? kSyncRestartLatencySeconds * kLstHoursPerSecond : 0.0);
        try {
            protocol.set_position(kAxisRa, degrees_to_counts(axis1, axis_params_[0].counts_per_revolution));
            protocol.set_position(kAxisDec, degrees_to_counts(axis2, axis_params_[1].counts_per_revolution));
        } catch (...) {
            note_failure();
            throw;
        }
        sync_reference_set_ = true;
        // After the writes, for the same reason dispatch_goto_locked() records
        // after its motor commands (open-astro#459).
        remember_command_branch_locked(axis2);
        // open-astro#436: the axes did not move, the frame did; the live
        // guard must not read the jump as a crossing. The cache goes first:
        // set_tracking_locked() can release mutex_, and a guard poll in that
        // window must read the new frame, not take the old one as its baseline.
        invalidate_position_cache_locked();
        limit_guard_baseline_.reset();
        if (restore_tracking) {
            set_tracking_locked(lock, true);
        }
        invalidate_position_cache_locked();
        // No post-sync read freeze: live reads land on the synced frame.
    }

    void sync_to_target() override {
        const auto [ra, dec] = target_or_throw();
        sync_to_coordinates(ra, dec);
    }

    void unpark() override {
        // One hold of the operation lock from the cancel to the flags, as in abort_slew(): a motion that another
        // client starts comes after this stop, and the stop cannot reach it (#4018). The cancelled body finds
        // parking_ down and sends nothing more.
        StateLock lock(lock_gate_);
        check_writable_locked();
        const bool was_parking = parking_;
        if (was_parking) {
            slew_.cancel();
            motion_owner_.cancel(util::MotionOwner::kBothAxes);
            stop_axes_and_drive_locked();
            set_slewing_cached_false_locked();
        }
        parking_ = false;
        parked_ = false;
        if (was_parking) {
            // The cancelled body sends no stop, and an answered ":L" is not an axis at rest (open-astro#2407): the stop
            // check holds Slewing until both axes rest, and sends the stop again to one that does not.
            start_stop_check(lock);
        }
    }

    bool get_can_move_axis(int axis) const override {
        if (axis != 0 && axis != 1 && axis != 2) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return axis == 0 || axis == 1;
    }

    // MoveAxis is sky-referenced (INDI indi-eqmod parity, open-astro#297):
    // positive primary = east (RightAscension rises), positive secondary =
    // north (Declination rises), in both hemispheres and on both pier sides,
    // so a client needs no reverse toggle. Maps the ASCOM rate onto the
    // signed AXIS rate the mechanical layer expects. RA: tracking turns the
    // axis in ra_axis_sign_locked() to raise the hour angle, and east lowers
    // it. Dec: same XOR as pulse_guide() North and apply_dec_rate_offset_locked().
    double sky_move_axis_rate_locked(int axis, double rate) const {
        if (axis == 0) {
            return -ra_axis_sign_locked() * rate;
        }
        // No board read: MoveAxis is an asynchronous initiator. The branch flips only across the pole,
        // and the connect and the status poll keep cached_dec_axis_deg_ current.
        return (branch_from_axis_locked(cached_dec_axis_deg_) > 0) != hemisphere_south_locked() ? -rate : rate;
    }

    void move_axis(int axis, double rate) override {
        // #2257: the arguments are checked first, before the gate and the parked check; nothing indexes the
        // per-axis stop slots before they have been.
        util::check_move_axis_arguments(kCommandLimits, axis, rate);
        // A stop is sent on a faulted link, a start is refused (open-astro#2068).
        const bool is_stop = util::is_move_axis_stop(kCommandLimits, rate);
        const auto check_gate = [&] { is_stop ? check_stop_allowed_locked() : check_writable_locked(); };
        {
            // Gate BEFORE reaping the pulse (open-astro#630): a reaped pulse
            // task leaves its axis to the reaper, so a refused MoveAxis, or a
            // MoveAxis(axis, 0) with no manual motion (which commands
            // nothing), must not cancel a pulse it will never stop.
            StateLock lock(lock_gate_);
            check_gate();
            check_not_parked_locked("MoveAxis");
            require_site_locked();  // MoveAxis is sky-referenced (#297)
            if (is_stop && !manual_axis_slewing_[axis]) {
                invalidate_position_cache_locked(false);
                // open-astro#575: a stored failure is cleared. open-astro#2552: no new epoch, since this commands
                // nothing and supersedes nothing: a goto, Park or FindHome in flight still owns its failure.
                last_slew_error_.clear();
                return;  // the no-op described under the lock below
            }
        }
        // Only THIS axis's pulse (open-astro#630): MoveAxis commands only its
        // own channel, so a pulse on the other axis runs on and ends itself
        // (ASCOM allows the axes to move concurrently). A stop is a stop path
        // and reaps it as before; a move supersedes it below, under mutex_,
        // without a join (decision 0006 rule 3, #2263).
        if (is_stop) {
            stop_pulse_op(axis == 0 ? kAxisRa : kAxisDec);
            seams_.move_axis_stop();
        }
        bool need_stop_task = false;
        bool started = false;
        util::MoveAxisCap::Ticket cap;
        std::uint64_t jog = 0;  // jog_serial_[axis] as this call left it
        util::MotionClaim stop_task_claim;
        int channel = kAxisRa;
        {
            StateLock lock(lock_gate_);
            check_gate();
            check_not_parked_locked("MoveAxis");

            channel = axis == 0 ? kAxisRa : kAxisDec;
            const bool moving = !is_stop;
            if (moving) {
                jog = take_over_axis_locked(axis);
                // #3306: a jog takes only its own axis from a goto, Park or FindHome; the board drives the other on.
                const bool takes_slew = motion_owner_.slew_running() || goto_in_progress_ || homing_;
                const util::MotionClaim other_axis =
                    motion_owner_.observe(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, 1 - axis));
                supersede_pulse_locked(axis);
                parked_ = false;
                at_home_ = false;
                end_interrupted_goto_locked();  // #3903: its body, wherever it waits, sends nothing more
                // Command the motion BEFORE publishing the Slewing flag: if the
                // transport throws (seen as UDP timeouts over a flaky Wi-Fi
                // link), a pre-set flag is never cleared and Slewing wedges
                // true forever (ConformU Wi-Fi finding).
                // From rest: as in set_tracking(), no baseline carries over
                // from a guarded motion that has already ended.
                const bool from_rest = !drive_moves_locked() && !manual_axis_slewing_[0] && !manual_axis_slewing_[1];
                if (from_rest) {
                    seed_limit_guard_baseline_locked();
                }
                // #3306: recorded before the claim below, whose stop-wait releases the locks, so a pulse on the other
                // axis is refused there too.
                // An axis that has a jog of its own is the client's to end.
                if (takes_slew && !manual_axis_slewing_[1 - axis] && !motion_owner_.jogging(1 - axis)) {
                    leftover_ = other_axis;
                    leftover_since_ = clock_.now();
                }
                if (axis == 1) dec_offset_running_ = false;  // the start below stops Dec
                const auto recover = [&](util::StopReason lost) {
                    const auto kept = recover_failed_jog_start_locked(lock, axis, jog, lost);
                    lock.unlock();
                    if (kept) start_jog_watches(*kept, jog);
                };
                try {
                    start_speed_motion_locked(lock, channel, sky_move_axis_rate_locked(axis, rate), /*jog=*/true);
                } catch (const MotionSupersededError& e) {
                    recover(e.reason);
                    throw;
                } catch (...) {
                    recover(util::StopReason::None);
                    throw;
                }
                manual_axis_slewing_[axis] = true;
                started = true;
                // open-astro#2407, #2651: the dead-man. This call owns the axis until move_axis_time_limit()
                // passes; its cap body starts below, once the locks are released.
                cap = move_axis_cap_.arm(axis, move_axis_time_limit());
            } else if (manual_axis_slewing_[axis]) {
                // MoveAxis(axis, 0) on a moving axis is an asynchronous
                // initiator: issue the stop and return inside the STANDARD
                // response target. A background task keeps Slewing true until
                // the axis reports fully stopped (the deceleration ramp can
                // exceed 1 s), then restores the previous tracking state per
                // ASCOM.
                faulted_stop_locked([&] { wire().stop_motion(channel); });
                faulted_stop_locked([&] { stop_leftover_axis_locked(&Wire::stop_motion); });  // #3306
                // #3905: a stop that threw never gets here, and leaves the jog and its cap.
                jog = take_over_axis_locked(axis);
                move_axis_leases().note_axis_stopped(axis);  // also when the driver sent the stop, or the call throws
                advance_model_anchor_locked();               // keep the motion up to the stop
                set_commanded_rate_locked(axis, 0.0);
                // The stop is a motion command: take a claim on this axis so
                // the background restore-tracking task can tell
                // whether a newer motion command took over while it polled
                // (PR #216 round-5 finding — the restore otherwise re-starts
                // tracking a concurrent SetTracking(false) just stopped).
                stop_task_claim = claim_axis_locked(channel);
                need_stop_task = true;
            }
            // MoveAxis(axis, 0) on an axis with no manual motion is a no-op:
            // Slewing must read false immediately, and tracking (if running on
            // the RA axis) continues untouched per the ASCOM restore-tracking
            // semantics. Raising the flag here and clearing it via the status
            // poll failed ConformU over Wi-Fi, where the poll round-trip
            // outlasted the checker's window. No board read either: the model
            // was anchored where the rate changed, and the next poll re-measures.
            invalidate_position_cache_locked(false);
            // open-astro#575: a fresh initiator is a clean start -- a client
            // that jogs an axis after a failed GOTO must not be told the OLD
            // goto failed.
            clear_last_slew_error_locked();
        }
        if (started) {
            seams_.move_axis_cap_before_start();
            start_jog_watches(cap, jog);
        }
        if (!need_stop_task) {
            return;
        }

        try {
            // No BodyScope here: the helpers it feeds (body_stopped, body_sleep)
            // serve the goto/park/home waits; this body only polls the status
            // and checks ctx directly under mutex_, so it never reads body_ctx_.
            stop_op(axis).start([this, channel, axis, jog, stop_task_claim](util::OperationContext& ctx) {
                const Wire protocol = wire();
                auto deadline = clock_.now() + kAxisStopTimeout;
                bool stopped = false;
                while (clock_.now() < deadline) {
                    try {
                        if (!protocol.inquire_status(channel).running) {
                            stopped = true;
                            break;
                        }
                    } catch (...) {  // NOLINT(bugprone-empty-catch): transient, retried to the deadline
                        // Transient poll failure; keep trying until the deadline.
                    }
                    if (!ctx.wait_for(std::chrono::milliseconds(50))) {
                        return;  // cancelled by disconnect or AbortSlew, or superseded by a newer command on this axis
                    }
                }
                StateLock lock(lock_gate_);
                // The restore below is a start. A good ':f' reply may have just cleared a latched fault, so the
                // board-reset check runs first; the stop wait above stays ungated. It drops the lock for its
                // probe, so it precedes every read the restore decision uses (decision 0016).
                check_board_survived_recovery_locked();
                // The serial: the start waited for room with the locks free, and a command that took the axis there
                // found no body to cancel (#3921).
                if (!connected_ || ctx.stop_reason() != util::StopReason::None || jog_serial_[axis] != jog) {
                    return;
                }
                manual_axis_slewing_[axis] = false;
                motion_owner_.set_jogging(axis, false);
                if (stopped) {
                    limit_stop_unverified_[axis].reset();
                }
                // A getter may have filled the position cache while the axis still
                // ramped down; the mount coasted on after it. The next motion from
                // rest seeds its limit-guard baseline from the cache, and a stale
                // inside position would read a reverse MoveAxis as a crossing.
                invalidate_position_cache_locked(false);  // lazy: the seed must read the board after the coast
                if (!stopped) {
                    ALPACA_LOG_WARN("SkyWatcher", "MoveAxis stop: axis " + std::to_string(channel) +
                                                      " still reported running at timeout");
                }
                if (homing_ && !goto_drives_ra_locked()) {
                    // The jog interrupted a FindHome, which ends with Tracking off: its body wakes up next, stops both
                    // axes and fails. A drive or an offset started here would run on after that (#4048).
                    tracking_ = false;
                    return;
                }
                // ASCOM: MoveAxis(axis, 0) restores the previous tracking state —
                // but only if no newer command took over THIS axis while the task
                // polled. The stop's claim is on this axis alone, so a command on
                // the OTHER axis does not take it (a driver-wide counter once
                // did, and silently skipped this restore: found via a loopback
                // regression test during EQM-35 Pro bring-up, 2026-09-06). `tracking_`/
                // `dec_rate_arcsec_per_sec_` below guard a COMPLETED
                // SetTracking(false) -- that path publishes tracking_ = false
                // under the SAME mutex_ this task also holds here. One still IN
                // FLIGHT is invisible to them: set_tracking_locked(false) claims
                // RA, then releases mutex_ inside
                // stop_axis_and_wait_locked() and assigns tracking_ only after
                // the wait returns. tracking_off_pending_ covers that window
                // (tracking_effectively_on_locked()), so the restore yields to
                // it instead of making the caller throw "Tracking change
                // superseded" with the mount left tracking (issue #535).
                // What the claim check still needs to catch
                // is a goto/park/home/pulse-guide that took over THIS axis, none
                // of which necessarily touch tracking_/dec_rate_arcsec_per_sec_;
                // a lost claim with no such owner (a Tracking or rate write that
                // re-commanded the axis) still restores -- the same_axis_owner
                // idiom the duty-cycle worker uses. manual_axis_slewing_[axis] is
                // NOT part of this check (unlike the duty-cycle worker's copy):
                // it was just unconditionally cleared under this same lock a few
                // lines above, so it can never be true here (PR #1 review).
                const bool same_axis_owner =
                    goto_in_progress_ || parking_ || homing_ || slewing_cached_ || pulse_axis_active_[channel - 1];
                const bool generation_ok = !claim_lost_locked(stop_task_claim) || !same_axis_owner;
                // After a Dec jog, the drive of a goto it interrupted (#3903), whatever owns Dec by now.
                const bool restore_ra =
                    channel == kAxisRa ? tracking_effectively_on_locked() && generation_ok : ra_drive_missing_locked();
                if (!link_faulted_locked() && restore_ra) {
                    try {
                        set_tracking_locked(lock, true);
                    } catch (const std::exception& e) {
                        fail_tracking_restore_locked(lock, "MoveAxis stop: failed to restore tracking: ", e);
                    }
                } else if (channel == kAxisDec && tracking_effectively_on_locked() && dec_rate_arcsec_per_sec_ != 0.0 &&
                           generation_ok) {
                    // Same restore contract for Dec: a manual nudge must not
                    // silently cancel an active DeclinationRate offset. Not while
                    // a Tracking=false is in flight (the limit guard stops Dec
                    // before tracking): the restore would supersede its stop-wait.
                    try {
                        apply_dec_rate_offset_locked(lock);
                    } catch (const std::exception& e) {
                        fail_tracking_restore_locked(lock, "MoveAxis stop: failed to restore Dec rate offset: ", e);
                    }
                }
            });
        } catch (...) {
            // No body will run the tail: the axis was stopped above, so end the
            // manual motion here and let the caller see why (a slot refusal is
            // an AlpacaException).
            StateLock lock(lock_gate_);
            if (jog_serial_[axis] == jog) {
                manual_axis_slewing_[axis] = false;
                motion_owner_.set_jogging(axis, false);
                if (leaves_ra_stopped_locked(axis)) drop_lost_tracking_locked(lock);  // nothing restarts it (#3903)
            }
            throw;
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
            // Tertiary axis unsupported: empty range set per ASCOM semantics.
            return {};
        }
        if (axis != 0 && axis != 1) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return {{0.0, kMaxMoveAxisRateDegPerSec}};
    }

    void abort_slew() override {
        stop_pulse_ops();
        StateLock lock(lock_gate_);
        // Cancel an in-flight async slew/refinement (the slot joins the body
        // when the next one starts or on disconnect; cancel() wakes its waits
        // and the refine loop exits promptly -- without this, the refinement
        // re-slews after the abort's stop). Under the operation lock
        // (open-astro#2604): a body woken by the cancel takes that lock back
        // only after this call has stopped the axes and ended its Park or
        // FindHome, so it finds nothing left to do and sends nothing.
        slew_.cancel();
        check_stop_allowed_locked();  // open-astro#2068: the stop is sent on a faulted link
        check_not_fully_parked_locked("AbortSlew");
        // ITelescopeV4: an equatorial slew ends with Tracking on, and aborting a
        // MoveAxis returns Tracking to the state it had before the move (#3749,
        // as #2000 on iOptron). A GOTO, a jog and a pulse leave tracking_ as they
        // found it, so that state is still tracking_ here; with nothing moving,
        // AbortSlew changes nothing. Park and FindHome end without tracking.
        const bool restore_tracking = tracking_effectively_on_locked() && !parking_ && !homing_;
        // AbortSlew is a stop: cancel both axes so any stop-wait sleeping in
        // an unlock window loses its claim and its dispatch aborts BEFORE
        // sending new motor commands (the cancel flag alone only catches it
        // after the re-dispatch).
        const std::uint8_t leftover = leftover_axes_locked();
        // A slew that no jog has interrupted, or what an earlier stop left moving, under a jog that took no stop too
        // (#3903). Read before the cancel, which ends that one's stop check. A read that raises (a latched fault) must
        // not keep the stops below from going out (open-astro#2068). Our own slew flags answer before it, so no slew of
        // ours is under way then, though a failed one may have left an axis running.
        const bool was_slewing =
            abort_braking_locked() || (!manual_axis_slewing_[0] && !manual_axis_slewing_[1] && [&] {
                try {
                    return get_slewing_locked();
                } catch (const AlpacaException&) {
                    return false;
                }
            }());
        motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
        cancel_rate_verify_locked();  // AbortSlew stops RA too: no resend into it
        const Wire protocol = wire();
        // Instant stop (":L") rather than the ramped ":K": AbortSlew's contract
        // is to stop NOW, and the ramp-down from an 800x slew otherwise leaves
        // the axes reporting a GOTO in progress for over a second, which the
        // next ConformU test observes as Slewing stuck true.
        // An RA refusal leaves Dec independently reachable. Try both axes before propagating the first refusal.
        // An already faulted link keeps its latched diagnostic (open-astro#2068).
        const bool faulted = link_faulted_locked();
        std::exception_ptr stop_error;
        bool ra_stopped = false;
        bool dec_stopped = false;
        for (const int channel : {kAxisRa, kAxisDec}) {
            try {
                protocol.instant_stop(channel);
                (channel == kAxisRa ? ra_stopped : dec_stopped) = true;
            } catch (...) {
                stop_error = stop_error ? stop_error : std::current_exception();
            }
        }
        if (stop_error) {
            // #3921: an axis may still move with no flag that says so. The next connect owes it a stop, and the axis
            // an interrupted goto still drives stays with the jog, whose end stops it.
            driver_stop_unverified_ = true;
            if (leftover != 0) {
                leftover_ = motion_owner_.observe(leftover);
            }
            if (dec_stop_) {
                dec_stop_ = motion_owner_.observe(axis_bit(kAxisDec));
            }
            if (dec_stopped) end_stopped_dec_offset_locked();
            if (was_slewing) {
                // The slew's body is cancelled, so nobody else ends what still moves: the stop check sends the stop
                // again and holds Slewing. RA is one of the axes to stop, so Tracking goes off.
                tracking_ = false;
                restore_tracking_after_slew_ = false;
                start_stop_check(lock);
            } else if (tracking_) {
                // #4048: the stop of RA may have landed, and nobody starts RA again before the jog ends or a client
                // sends the next command. Tracking reads false from the poll that sees RA at rest.
                ra_stop_ = RaStop{motion_owner_.observe(axis_bit(kAxisRa)), clock_.now(), restore_tracking};
                if (ra_stopped && !manual_axis_slewing_[0]) set_commanded_rate_locked(0, 0.0);
            }
            try {
                std::rethrow_exception(stop_error);
            } catch (const AlpacaException& e) {
                // As faulted_stop_locked(): a lost link (NotConnected) passes through, anything else is the fault.
                if (faulted && e.error_code() != AlpacaError::NotConnected) {
                    throw_if_link_faulted_locked();
                }
                throw;
            }
        }
        // Both axes answered: a stop that an earlier failure or a relink owed is made good (#3921). The stop check
        // below owes it again when the axes do not come to rest.
        relink_stop_.stop_sent();
        driver_stop_unverified_ = false;
        // open-astro#1341: a MoveAxis(axis, 0) stop body still polling would
        // restore tracking a second time after the restore below. cancel() never
        // joins or blocks, so it is safe under mutex_; the body checks its stop
        // reason under the operation lock before its tail and returns without restoring.
        // #3905: only now that both stops were answered. A stop that threw leaves a jog its cap, and a jog that is
        // stopping the body that ends it.
        for (const int axis : {0, 1}) {
            take_over_axis_locked(axis);  // #2651: AbortSlew owns both axes; no cap stop follows its own
        }
        // The jogs end too, one that still waits for its axis to stop included (#4048): it has no end that would put a
        // DeclinationRate offset back, so the restore below does.
        motion_owner_.cancel(util::MotionOwner::kBothAxes);
        set_commanded_rate_locked(0, 0.0);
        set_commanded_rate_locked(1, 0.0);
        goto_in_progress_ = false;
        ended_leg_axes_ = 0;  // abort_braking_watch_ holds Slewing from here
        restoring_tracking_ = false;
        // The restore below waits for RA to stop, and each exchange releases mutex_ (a cancelled body may take it
        // and clear the slew flags): a braking RA axis reads Slewing true until this call ends (#2872, #3749).
        abort_restoring_tracking_ = restore_tracking;
        struct RestoreScope {  // a throw below still clears it, under the lock it holds
            bool* flag;
            ~RestoreScope() {
                if (flag) *flag = false;
            }
        } restore_scope{&abort_restoring_tracking_};
        // open-astro#2604: AbortSlew owns the end of a Park or FindHome it
        // cancelled, as it does a goto's: Slewing reads false and SiteLongitude
        // is accepted once it returns. The cancelled body finds its flag down
        // and leaves the axes alone (abandon_slew_body_locked()): a canceller
        // that clears the flag must have stopped the axes itself, as here.
        parking_ = false;
        homing_ = false;
        set_slewing_cached_false_locked();
        // open-astro#575: AbortSlew is a valid clearing command for a stored
        // slew failure -- the client acted on the error, so the next Slewing
        // read must answer normally again.
        clear_last_slew_error_locked();
        pulse_errors_ = {};
        slew_hold_.clear();
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
        restore_tracking_after_slew_ = false;
        tracking_ = false;
        // Keep this read-back eager (open-astro#2068): its refresh runs the board-restart check, which latches a
        // restarted board before the restore gate below; set_tracking_locked reads no position before its start.
        invalidate_position_cache_locked();
        bool need_duty = false;
        bool restarted = false;
        // What the stop check watches (open-astro#2407). Taken before the restore, which waits with the locks free: a
        // command accepted in that wait takes its axis from the check (#4018), the restore's own claims do not.
        util::MotionClaim abort_watch = motion_owner_.observe(util::MotionOwner::kBothAxes);
        if (restore_tracking && !link_faulted_locked()) {  // the restore is a start (open-astro#2068)
            try {
                const AbortClaimScope own_claims(abort_watch);
                set_tracking_locked(lock, true);
            } catch (const MotionSupersededError& e) {
                // A newer command took RA in the wait and has written Tracking since, or left it false (#4048).
                ALPACA_LOG_DEBUG("SkyWatcher", std::string("AbortSlew: tracking not restored: ") + e.what());
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("SkyWatcher", std::string("AbortSlew: failed to restore tracking: ") + e.what());
                // The stop check ends what the restore started, unless a newer command has RA.
                if ((held_axes_locked(abort_watch) & axis_bit(kAxisRa)) != 0) tracking_ = false;
            }
            need_duty = tracking_ && (ra_duty_rate_deg_s_ != 0.0 || dec_duty_rate_deg_s_ != 0.0);
            restarted = tracking_;
        }
        abort_restoring_tracking_ = false;
        restore_scope.flag = nullptr;  // cleared under the lock: the scope ends after the unlock below
        abort_watch.axes &= abort_axes_at_rest_locked();
        abort_watch.axes = held_axes_locked(abort_watch);
        // A board that brakes on ":L" still reports its axes running here: Slewing reads true until the stop check
        // sees them at rest, so a client never reads a stopped mount that is still moving. A failed read leaves it
        // to the stop check.
        try {
            util::MotionClaim braking = abort_watch;
            for (const int channel : {kAxisRa, kAxisDec}) {
                const std::uint8_t axis = axis_bit(channel);
                if ((abort_watch.axes & axis) != 0 && !protocol.inquire_status(channel).running) {
                    braking.axes &= ~axis;
                }
            }
            // With no axis left, the watch and the stop check may be those of a newer AbortSlew.
            if (abort_watch.axes != 0) abort_braking_watch_ = braking;
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("SkyWatcher", std::string("AbortSlew: status read after the stop failed: ") + e.what());
        }
        lock.unlock();
        if (abort_watch.axes != 0) start_abort_verify(abort_watch);
        // As in set_tracking(): the restore's RA stop-wait releases mutex_
        // while tracking_ reads false, and a limit guard polling in that window
        // exits, so start it (and the duty worker) again for the restored
        // tracking.
        if (need_duty) {
            start_duty_worker();
        }
        if (restarted) {
            start_limit_guard();
        }
    }

    void slew_to_alt_az(double altitude, double azimuth) override {
        (void)altitude;
        (void)azimuth;
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException("SlewToAltAz not supported", AlpacaError::MethodNotImplemented);
    }

    void slew_to_alt_az_async(double altitude, double azimuth) override {
        (void)altitude;
        (void)azimuth;
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException("SlewToAltAzAsync not supported", AlpacaError::MethodNotImplemented);
    }

    void sync_to_alt_az(double altitude, double azimuth) override {
        (void)altitude;
        (void)azimuth;
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException("SyncToAltAz not supported", AlpacaError::MethodNotImplemented);
    }

private:
    void check_connected() const {
        // A connect in progress is not a connection to a client; the connect's own thread (it holds the
        // operation lock, which no getter holds) still passes, since it drives the board before it is done.
        if (session_connecting_.load()) {
            if (!lock_gate_.holds_io()) {
                throw AlpacaException("Not connected to Sky-Watcher mount", AlpacaError::NotConnected);
            }
        }
        // open-astro#445: also refuse on a lost link, so cached position reads
        // cannot keep answering from a mount that is no longer there.
        if (!connected_ || !protocol_->link_alive() || frame_lost_locked()) {
            throw AlpacaException("Not connected to Sky-Watcher mount", AlpacaError::NotConnected);
        }
    }

    // open-astro#882: refuse with the read paths' "communications compromised"
    // DriverException while the fault latch is set (or the board restarted
    // under a recovered link). The status poll or an acked stop (a stop is
    // sent while faulted, #2068) clears the latch (decision 0010), so refusing
    // a start here cannot block recovery.
    void throw_if_link_faulted_locked() const {
        throw_if_board_reset_locked();
        const std::string fault = protocol_->link_fault();
        if (!fault.empty()) {
            throw_comms_compromised_locked(fault);
        }
    }

    // Non-throwing form of the gate above, for the duty worker's burst start,
    // which has no caller to refuse to.
    bool link_faulted_locked() const { return !board_reset_fault_.empty() || !protocol_->link_fault().empty(); }

    // A start that reaches the wire: refused while faulted, nothing sent. The stops use
    // check_stop_allowed_locked() below.
    void check_writable_locked() const {
        check_connected();
        throw_if_link_faulted_locked();
    }

    // A stop (AbortSlew, MoveAxis(axis, 0), Tracking=false, the limit guard's stops) goes out best effort
    // on a faulted link (open-astro#2068): only a lost or absent link refuses it. A stop whose reply fails
    // then throws the fault from the exchange. Every start keeps check_writable_locked().
    void check_stop_allowed_locked() const { check_connected(); }

    // Runs a stop's exchange. When the fault was latched at entry and the reply fails, the call ends with the
    // fault text (as AbortSlew does); NotConnected passes through (the limit guard does not retry it).
    template <typename F>
    void faulted_stop_locked(F&& stop) {
        const bool faulted = link_faulted_locked();
        try {
            stop();
        } catch (const AlpacaException& e) {
            if (faulted && e.error_code() != AlpacaError::NotConnected) {
                throw_if_link_faulted_locked();
            }
            throw;
        }
    }

    // A park in flight (parking_) gates the same members as a completed park
    // so a slew/MoveAxis/sync cannot silently clobber it; AbortSlew and
    // Unpark are allowed through and cancel the park.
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

    // open-astro#521: a Sky-Watcher axis keeps running until something tells it
    // to stop, so motion outlives the link that started it. On the way back in,
    // motion this driver started (a GoTo, Park, FindHome or MoveAxis under way
    // at the loss, an unconfirmed stop, any GOTO-mode axis after a loss) is
    // stopped whatever the outage length (open-astro#2407): its client lost the
    // link with it. Only motion the driver cannot attribute (a speed-mode axis,
    // most likely tracking) is decided from the LENGTH of the outage: a USB
    // re-enumeration or a briefly disturbed connector is a glitch, while a long
    // gap means nobody has been in control of a moving mount.
    //
    // Confirmed on an EQM-35 Pro (2026-09-17): with RA turning at 0.5 deg/s the
    // cable was pulled and replaced, ":f1" then read "=111" (speed mode,
    // running, initialized) while the driver reported Slewing false, and no
    // ":K" was sent anywhere in the relink.
    void adopt_surviving_motion_locked(const AxisStatus (&entry_status)[2]) {
        const auto lost_at = protocol_->consume_link_lost_at();
        const auto now = clock_.now();
        // A stop is only justified when we have POSITIVE evidence of a long,
        // unmonitored outage (a recorded link-loss timestamp old enough to
        // clear the preserve window). No stamp is NOT that evidence: it also
        // covers a driver instance that has never connected before (a
        // process restart while the mount kept tracking under its own
        // power), where "nothing recorded" means nothing happened, not that
        // something did. Treat the no-stamp case the same as a brief,
        // still-supervised outage: preserve rather than stop. Reviewed
        // 2026-09-18: sending ":K" on this branch previously halted a
        // perfectly healthy tracking mount on every fresh connect where the
        // axis was already running.
        //
        // Every loss path stamps link_lost_at on the task clock, serial and
        // UDP alike (decision 0009): the node check, an fd or socket error,
        // and a fault that outlived util::kLinkStalenessBound.
        const bool long_unmonitored_outage =
            lost_at.has_value() && (now - *lost_at) >= detail::relink_motion_preserve_window();
        // open-astro#2407 (the 2026-11-19 relink ruling on #2407): a GoTo, Park, FindHome or MoveAxis this driver had
        // under way when the link dropped, or a failure stop that did not reach the board, is stopped on the way
        // back in, however short the outage: the client that asked for it no longer owns it. The #521 window
        // keeps only motion the driver cannot attribute (tracking, most likely).
        // Cleared only once every axis found running took its stop (#3072 review): a stop that fails stays owed.
        const bool lost_driver_motion = relink_stop_.stop_owed();
        const bool driver_stop_owed = driver_stop_unverified_ || limit_stop_unverified_[0] || limit_stop_unverified_[1];
        const bool driver_motion_owed_stop = lost_driver_motion || driver_stop_owed;
        bool stops_sent = true;
        relink_stop_unverified_ = false;
        bool motion_preserved = false;

        // ONE budget for the whole stop-and-confirm phase, not one per axis.
        // Both axes can take the stopping branch, and this all runs inside
        // the connect, so a per-axis timeout made the worst case two full
        // timeouts of blocking inside set_connected(true), overrunning the
        // client's Connect() budget (review of #553). Whichever
        // axis is confirmed second gets whatever remains; its ":K" is sent
        // regardless, since only the confirmation is bounded here.
        const auto stop_confirm_deadline = clock_.now() + kConnectStopConfirmBudget;

        for (int axis = 0; axis < 2; ++axis) {
            const AxisStatus& status = entry_status[axis];
            if (!status.running) {
                limit_stop_unverified_[axis].reset();
                continue;
            }
            const int channel = axis == 0 ? kAxisRa : kAxisDec;
            std::string where = "axis " + std::to_string(channel) + " (";
            where += status.speed_mode ? "speed mode" : "GOTO mode";
            if (status.fast) {
                where += ", fast";
            }
            if (status.blocked) {
                where += ", blocked";
            }
            where += ")";
            std::string gap;
            if (lost_at) {
                gap = std::to_string(std::chrono::duration_cast<std::chrono::seconds>(now - *lost_at).count());
                gap += " s";
            } else {
                gap = "no recorded link loss";
            }

            // A GOTO-mode axis is never tracking: found running after a link loss, it is a goto the lost session
            // started, and nobody now owns it (open-astro#2407).
            const bool goto_after_loss = lost_at.has_value() && !status.speed_mode;
            if (!long_unmonitored_outage && !driver_motion_owed_stop && !goto_after_loss) {
                motion_preserved = true;
                if (channel == kAxisDec) {
                    dec_survived_ = status.speed_mode;  // for stop_surviving_dec_locked()
                }
                // Preserve the motion and leave every session flag clear.
                //
                // manual_axis_slewing_ means "a MoveAxis THIS driver issued
                // owns this axis": the only other writers set it having just
                // commanded the motion (move_axis) or having failed to stop an
                // axis they know is running away (the pulse-guide stop tail).
                // Here the provenance is unknown -- ":f" reports speed mode
                // and running for a MoveAxis and for ordinary sidereal
                // tracking alike, and tracking is by far the likelier of the
                // two to be found at connect. Setting the flag on that guess
                // wedges Slewing true for the rest of the session on a merely
                // tracking mount (nothing on the ordinary path clears it, so a
                // sequencer waiting for Slewing to drop hangs), contradicts
                // the board semantics this driver documents -- a tracking axis
                // is NOT slewing -- and, through axis_busy_locked(), strands
                // every RightAscensionRate / SiteLatitude write behind a
                // "the busy operation's restore will re-apply this" branch
                // whose restore is never scheduled (review of #553).
                //
                // Not setting it costs one bounded thing instead: a genuine
                // MoveAxis that outlived the link is no longer stoppable
                // through MoveAxis(axis, 0), which consults this flag.
                // AbortSlew still stops it, and Slewing meanwhile reports what
                // the board actually says. Guessing "tracking" degrades one
                // stop route in a rare case; guessing "MoveAxis" silently
                // breaks ordinary operation -- so the tie goes to leaving the
                // flag clear.
                //
                // cmd_axis_rate_deg_s_ stays zero for its own reason: the
                // board reports THAT an axis is running, not at what rate, and
                // inventing one would feed the dead-reckoning model a number
                // nothing measured. Reads re-anchor on hardware counts within
                // kPositionCacheTtl, so the position stays honest; only the
                // between-poll interpolation is flat.
                //
                // GOTO-mode motion reaches this branch only on a first connect (no link-loss stamp), and
                // needs no flag either: the status poll
                // publishes the board's running/goto flags and the Slewing
                // getter serves them (served_hardware_slewing_locked()).
                std::string message = "Link restored after ";
                message += gap;
                message += " with ";
                message += where;
                message += " still running; motion preserved and left under client control (";
                message += !status.speed_mode    ? "AbortSlew stops it"
                           : channel == kAxisDec ? "a Tracking write, DeclinationRate=0 or AbortSlew stops it"
                                                 : "Tracking=false or AbortSlew stops it";
                message += "; MoveAxis(axis, 0) cannot, the session flag is clear)";
                ALPACA_LOG_WARN("SkyWatcher", message);
            } else {
                std::string message = "Link restored after ";
                message += gap;
                message += " with ";
                message += where;
                message += (lost_driver_motion || goto_after_loss)
                               ? " still running after a driver GoTo or MoveAxis lost its link; stopping it"
                           : driver_stop_owed ? " still running after a driver stop that was not confirmed; stopping it"
                                              : " still running and nobody in control; stopping it";
                ALPACA_LOG_WARN("SkyWatcher", message);
                stops_sent = stop_surviving_axis_locked(channel, stop_confirm_deadline) && stops_sent;
            }
        }
        if (stops_sent) {
            relink_stop_.stop_sent();
            driver_stop_unverified_ = false;
        }
        // The stop check stops every running axis, so it must not run beside an axis kept running (tracking).
        if (motion_preserved) relink_stop_unverified_ = false;
    }

    // Stop and CONFIRM: a stop command that was accepted is not an axis at
    // rest, and the caller is about to report the mount connected and idle.
    // @p deadline is the caller's budget for the whole stop-confirm phase and
    // is SHARED with the other axis, so this must never extend it: the stop
    // itself always goes out, only the waiting for rest is bounded.
    //
    // The sleeps between polls run with the state lock released, as an
    // exchange does (decision 0016 rule 1): the connect keeps the transition
    // and I/O locks, so no other mutator can run in the gap, and a getter
    // reads NotConnected (session_connecting_) instead of waiting for up to
    // the whole budget.
    // Returns false when the stop did not go out: the caller keeps it owed (open-astro#2407).
    bool stop_surviving_axis_locked(int channel, std::chrono::steady_clock::time_point deadline) {
        const Wire protocol = wire();
        try {
            protocol.stop_motion(channel);
        } catch (const std::exception& e) {
            ALPACA_LOG_ERROR("SkyWatcher",
                             "Failed to stop surviving motion on axis " + std::to_string(channel) + ": " + e.what());
            relink_stop_unverified_ = true;
            return false;
        }
        while (clock_.now() < deadline) {
            try {
                if (!protocol.inquire_status(channel).running) {
                    set_commanded_rate_locked(channel - 1, 0.0);
                    limit_stop_unverified_[channel - 1].reset();
                    return true;
                }
            } catch (const std::exception& e) {
                // Transient poll failure; keep trying until the deadline.
                std::string message = "stop_surviving_axis_locked: transient poll failure: ";
                message += e.what();
                ALPACA_LOG_TRACE("SkyWatcher", message);
            }
            protocol.call([&](auto&) { clock_.sleep_for(std::chrono::milliseconds(50)); });
        }
        relink_stop_unverified_ = true;  // set_connected() hands it to AbortSlew's stop check (#3348)
        // The stop was sent and accepted; we simply ran out of the shared
        // connect budget before seeing it come to rest. Say both halves, so
        // this is not read as "the axis refused to stop".
        ALPACA_LOG_ERROR("SkyWatcher", "Axis " + std::to_string(channel) +
                                           " was stopped at connect but had not reported at rest within the shared "
                                           "stop-confirm budget; it may still be decelerating");
        return true;
    }

    // open-astro#575: every clear of the stored slew failure (new initiator,
    // AbortSlew, reconnect) starts a new epoch; see slew_error_epoch_.
    void clear_last_slew_error_locked() {
        last_slew_error_.clear();
        ++slew_error_epoch_;
    }

    void reset_runtime_state_locked() {
        ++session_generation_;
        // Invalidate every unlocked stop-wait from the previous connection.
        // `connected_` alone cannot distinguish a reconnect that completed
        // while an older operation was sleeping outside mutex_. It also ends
        // any slew claim, so PulseGuide is accepted on the new connection.
        claim_both_axes_locked();
        ra_burst_left_.reset();
        target_ra_set_ = false;
        target_dec_set_ = false;
        sync_reference_set_ = false;  // open-astro#2407: each session's first Sync is exempt from the bound
        // open-astro#414: the client UTCDate offset and the discipline flag
        // sampled with it are session state; a reconnect starts from the
        // host clock until the client writes UTCDate again.
        {
            std::lock_guard<std::mutex> clock_lock(client_clock_mutex_);
            client_clock_.has_offset = false;
            client_clock_.offset = {};
            client_clock_.offset_host_was_synchronized = false;
        }
        parked_ = false;
        at_home_ = false;
        tracking_ = false;
        ra_stop_.reset();
        restore_tracking_after_slew_ = false;
        pulse_axis_active_[0] = false;
        pulse_axis_active_[1] = false;
        pulse_hold_[0].clear();
        pulse_hold_[1].clear();
        pulse_axis_in_motion_[0] = false;
        pulse_axis_in_motion_[1] = false;
        set_slewing_cached_false_locked();
        clear_last_slew_error_locked();  // open-astro#575: a reconnect starts clean
        pulse_errors_ = {};
        slew_hold_.clear();
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
        // abandon_slew_body_locked() skips a cancelled body's stop once its flag is down, so a canceller that
        // clears these must have stopped the axes itself (open-astro#2604). This runs after the slot is joined.
        parking_ = false;
        homing_ = false;
        goto_in_progress_ = false;
        ended_leg_axes_ = 0;
        restoring_tracking_ = false;
        tracking_rate_ = 0;
        ra_rate_sec_per_sidereal_sec_ = 0.0;
        dec_rate_arcsec_per_sec_ = 0.0;
        ra_duty_rate_deg_s_ = 0.0;
        dec_duty_rate_deg_s_ = 0.0;
        dec_offset_running_ = false;
        dec_survived_ = false;
        dec_stop_.reset();
        dec_write_.reset();
        set_commanded_rate_locked(0, 0.0);
        set_commanded_rate_locked(1, 0.0);
        position_cache_valid_ = false;
        snapshot_.reset();
        // open-astro#505: a reconnect re-runs the ":F" init, which is exactly
        // what clears the board-reset condition, so the fault must not survive
        // into the new session. Re-seed the epoch so the connect's own reads
        // are not mistaken for a recovery that needs validating.
        set_board_reset_fault_locked({});
        seen_recovery_epoch_ = protocol_->link_recovery_epoch();
        board_seen_initialised_ = false;
        board_restart_suspected_ = false;
        pointing_branch_ = 1;  // open-astro#459: the a2 >= 0 branch, the pre-#459 answer at home
        // open-astro#458: a board that will not answer ":e" is an unmeasured
        // one; never carry the previous connection's sense into this one.
        dec_axis_sense_ = 0;
        // open-astro#666: likewise an unidentified board gets the ":J" re-latch.
        live_rate_relatch_ = true;
        // Both are MEASURED off the mount that was connected, so they must not
        // survive into the next one: a driver instance reconnected to
        // different hardware would otherwise aim a goto ahead by the previous
        // mount's numbers (review note on #448).
        resume_latency_seconds_ = kTrackingResumeSeconds;
        goto_overhead_seconds_ = kGotoRampSeconds;
        last_goto_dispatch_time_ = std::chrono::steady_clock::time_point{};
        last_landing_time_ = std::chrono::steady_clock::time_point{};
        limit_guard_baseline_.reset();
    }

    // True once both coordinates have a provenance: either the device config
    // carried both, or a client wrote each through the ASCOM setters
    // (open-astro#274). A client that writes only one leaves the other at its
    // configured value, so the two are tracked separately.
    bool site_coordinates_known_locked() const { return site_latitude_set_.load() && site_longitude_is_set(); }

    // Decision 0019 (#1474): every member whose answer or motion depends on
    // the hemisphere (hemisphere_south_locked()) or the longitude calls this
    // first, after its argument checks. Until both coordinates are known it
    // throws InvalidOperation naming what to set, for an operator at the mount.
    void require_site_locked() const {
        if (site_coordinates_known_locked()) {
            return;
        }
        const bool latitude_set = site_latitude_set_.load();
        const bool longitude_set = site_longitude_is_set();
        const char* missing = !latitude_set && !longitude_set ? "SiteLatitude and SiteLongitude are"
                              : !latitude_set                 ? "SiteLatitude is"
                                                              : "SiteLongitude is";
        throw AlpacaException(std::string(missing) +
                                  " not set: this mount stores no site of its own, and its pointing depends on the "
                                  "site. Set it in the web UI's device configuration, or write it from the client.",
                              AlpacaError::InvalidOperation);
    }

    // The value before the flag, so a lock-free reader that sees the flag sees the value.
    void publish_site_latitude(double latitude) {
        site_latitude_.store(latitude, std::memory_order_relaxed);
        site_latitude_set_.store(true, std::memory_order_release);
    }

    bool hemisphere_south_locked() const { return site_latitude_.load(std::memory_order_relaxed) < 0.0; }

    bool site_longitude_is_set() const {
        std::lock_guard<std::mutex> lock(client_clock_mutex_);
        return client_clock_.site_longitude_set;
    }

    // Direction the RA axis must turn for the SKY hour angle to increase
    // (tracking, RightAscensionRate, East/West guide pulses): increasing
    // counts north of the equator, decreasing south of it, because the mount
    // faces the opposite pole and ha = -ha_mech there (pointing-model
    // comment). Mechanical motion -- goto deltas, AutoHome -- never applies
    // this: a signed axis rate means the same thing everywhere. MoveAxis is
    // sky-referenced and maps its rate through sky_move_axis_rate_locked().
    double ra_axis_sign_locked() const { return hemisphere_south_locked() ? -1.0 : 1.0; }

    int override_dec_axis_sense() const { return dec_axis_sense_setting_ == DecAxisSenseSetting::Reversed ? -1 : +1; }

    // open-astro#582: picks eps at connect and logs where it came from. A user
    // override beats the measured table in both directions; it disagreeing with
    // a measured entry is honoured with a WARN. Only the home term reads eps.
    void resolve_dec_axis_sense_locked(std::uint8_t mount_code) {
        const int measured = measured_dec_axis_sense(mount_code);
        {
            std::lock_guard<std::mutex> fwlock(firmware_mutex_);
            eps_source_ = dec_axis_sense_setting_ != DecAxisSenseSetting::Auto ? EpsSource::Override
                          : measured != 0                                      ? EpsSource::Measured
                                                                               : EpsSource::Unmeasured;
        }
        if (dec_axis_sense_setting_ != DecAxisSenseSetting::Auto) {
            dec_axis_sense_ = override_dec_axis_sense();
            const std::string eps = dec_axis_sense_ > 0 ? "+1" : "-1";
            if (measured != 0 && measured != dec_axis_sense_) {
                ALPACA_LOG_WARN("SkyWatcher", "Dec-axis sense eps = " + eps +
                                                  " from the user override (decAxisSense), which disagrees with the "
                                                  "measured value for this board (" +
                                                  std::string(measured > 0 ? "+1" : "-1") +
                                                  "); the override is honoured (open-astro#582)");
            } else {
                ALPACA_LOG_INFO("SkyWatcher", "Dec-axis sense eps = " + eps +
                                                  " from the user override (decAxisSense, open-astro#582)");
            }
        } else if (measured != 0) {
            dec_axis_sense_ = measured;
            ALPACA_LOG_INFO("SkyWatcher", "Dec-axis sense eps = " + std::string(measured > 0 ? "+1" : "-1") +
                                              " from the measured table for this board (open-astro#458)");
        } else {
            dec_axis_sense_ = 0;
            ALPACA_LOG_INFO("SkyWatcher",
                            "Dec-axis sense eps from the unmeasured-board default (k = +1); set decAxisSense to "
                            "override it (open-astro#458, #582)");
        }
    }

    // open-astro#458: the sign `k` of the 6 h home term, `s * eps` for a board
    // whose dec-axis sense was measured, and +1 for any other board, which
    // keeps the #432 model it was validated on. Every reader of the dec-axis
    // branch that means a SIDE OF THE MERIDIAN (the home term, the goto's
    // branch choice, SideOfPier) goes through `k * branch`; the Dec rate and
    // guide signs do not, because dec = s * (90 - |a2|) holds on every board.
    double home_term_sign_locked() const {
        if (dec_axis_sense_ == 0) {
            return 1.0;
        }
        return ra_axis_sign_locked() * static_cast<double>(dec_axis_sense_);
    }

    // Drops a client offset the host clock has moved out from under. The
    // offset is a snapshot delta against the host clock at the time of the
    // UTCDate write; if the host clock is stepped afterwards (Sync Time, NTP,
    // a manual `date`) the delta no longer describes anything, so it goes
    // rather than being applied on top of the corrected clock (review of
    // #291). Returns true when an offset survives.
    bool client_offset_survives(std::chrono::system_clock::time_point system_now) const {
        if (!client_clock_.has_offset) {
            return false;
        }
        if (detail::host_clock_stepped_since_write(system_now - client_clock_.anchor_system,
                                                   std::chrono::steady_clock::now() - client_clock_.anchor_steady)) {
            client_clock_.has_offset = false;
            client_clock_.offset = {};
            ALPACA_LOG_INFO("SkyWatcher",
                            "Host clock was stepped after the client's UTCDate write; dropping the "
                            "client offset and using the host clock");
            return false;
        }
        return true;
    }

    // The one time source (decision 0001): UTCDate, LST, SiderealTime,
    // DestinationSideOfPier and every goto. Honours the client's offset only
    // while the host clock is undisciplined (open-astro#301, #405); see
    // detail::pointing_uses_client_offset().
    // See docs/decisions/0001-skywatcher-pointing-clock.md for the rationale.
    // The caller holds client_clock_mutex_ (the offset, its anchors and the longitude are one snapshot).
    std::chrono::system_clock::time_point utc_now_in_clock() const {
        const auto system_now = std::chrono::system_clock::now();
        const bool survives = client_offset_survives(system_now);
        resample_host_discipline(survives);
        if (!detail::pointing_uses_client_offset(survives, client_clock_.offset_host_was_synchronized)) {
            return system_now;
        }
        return system_now + client_clock_.offset;
    }

    // Callable with or without mutex_ and io_mutex_: it takes only the leaf snapshot lock.
    std::chrono::system_clock::time_point utc_now() const {
        std::lock_guard<std::mutex> lock(client_clock_mutex_);
        return utc_now_in_clock();
    }

    // Local sidereal time now, in hours: the time source and the longitude read from one snapshot.
    // Does not throw: a caller checks the site first (require_site_locked()).
    double local_sidereal_hours() const {
        std::lock_guard<std::mutex> lock(client_clock_mutex_);
        const auto utc = utc_now_in_clock();
        return util::local_sidereal_hours(utc, client_clock_.site_longitude);
    }

    // open-astro#405: a host that was undisciplined at the write and acquires
    // NTP discipline by slewing (no step, so client_offset_survives()
    // never notices) would keep pointing by the client's offset for the whole
    // session. Re-sample the discipline probe at most once per interval, off
    // the write path, and stop applying the offset once the host is good.
    // The mirror direction (disciplined then lost) is left alone: ignoring
    // the offset is the safe side. Only ever moves the flag false -> true.
    void resample_host_discipline(bool offset_survives) const {
        if (!offset_survives || client_clock_.offset_host_was_synchronized) {
            return;
        }
        const auto interval = detail::host_discipline_resample_interval();
        if (interval.count() <= 0) {
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now < client_clock_.next_discipline_resample) {
            return;
        }
        client_clock_.next_discipline_resample = now + interval;
        if (detail::host_synchronized_probe()) {
            client_clock_.offset_host_was_synchronized = true;
            ALPACA_LOG_INFO("SkyWatcher",
                            "Host clock became NTP-disciplined after the client's UTCDate write; UTCDate, "
                            "SiderealTime and pointing use the host clock from now on");
        }
    }

    // ── Pointing model ──────────────────────────────────────────────────────
    // Home (counts == kHomeCounts on both axes): counterweight down, OTA at
    // the visible celestial pole. Axis angles are signed degrees from home,
    // positive in the board's increasing-count direction.
    //
    // MECHANICAL frame (the geometry of a German equatorial, written here
    // with the northern sense of the RA axis):
    //   Branch A (dec axis angle >= 0): dec_mech = 90 - a2, ha_mech = a1/15 + 6.
    //   Branch B (dec axis angle <  0): dec_mech = 90 + a2, ha_mech = a1/15 - 6.
    // The code carries the two terms separately: `ha_mech_hours` below holds
    // the a1 term alone, and the signed 6 h term is added after the
    // hemisphere sign, which is what the SKY frame paragraph describes. The
    // branch is read off the axis angle except at the pole, where both
    // branches sit on the same encoder count and the one the command path
    // last chose is remembered instead (branch_from_axis_locked, #459).
    // The 6 h term is the counterweight-down home: with the counterweight bar
    // vertical the dec axis lies IN the meridian plane, so a pure dec
    // rotation sweeps the OTA along the HA = +/-6 h great circle, and the
    // meridian is reached only with the bar horizontal (a1 = +/-90). Both
    // branches therefore keep a1 inside +/-90 for every reachable target,
    // which is the counterweight-never-above-horizontal rule every GEM
    // driver enforces. North of the equator this is exactly indi-eqmod's
    // EncoderToHours() (`range24(result + 6.0)`) once its DE zero is
    // re-expressed relative to its home (DEStepHome = DEStepInit + steps/4);
    // south of it the two differ by 12 h, see the SKY frame note below.
    //
    // SKY frame: the mount faces the visible pole, so south of the equator
    // the same RA-axis rotation runs the sky's hour angle the other way, and
    // so does the 6 h home term, because a mount facing the other pole is
    // the same mount turned half a turn about the vertical:
    //   HA = s * (a1/15) + k * (a2 >= 0 ? +6 : -6),  dec = s * (90 - |a2|),
    //   with s = +1 north, -1 south, and k = s * eps (home_term_sign_locked()).
    //   eps is the board's dec-axis count sense, which is wiring, not
    //   latitude: the board is never told the latitude. Tracking DEcreases a1
    //   south of the equator, which ra_axis_sign_locked() applies to the
    //   drive rate. With eps = +1, k = s is exactly indi-eqmod in both
    //   hemispheres.
    //
    // open-astro#458: eps is MEASURED for three boards only, -1 on the EQM-35
    // Pro (0x32) and +1 on the Wave 150i (0x45) and the EQ-AL55i Pro (0x09);
    // see measured_dec_axis_sense(). Every other board keeps k = +1, the model it
    // shipped with, which is right wherever s * eps = +1 and 12 h out in hour
    // angle wherever s * eps = -1; which of the two applies to an unmeasured
    // board takes one reading on that board (drive to a1 = 0, a2 = +90 and
    // see whether the tube ends level east or level west).
    //   The ASCOM pier side is (k * branch > 0) -> pierEast in both
    //   hemispheres: the goto chooses the branch from the sky hour angle, so
    //   the two agree by construction (open-astro#261).
    //
    // History: until open-astro#432 the model read HA = a1/15 (branch A) and
    // a1/15 - 12 (branch B). That is six hours out in the north and, away
    // from a1 = 45 deg, wrong in the south too, so gotos landed on the wrong
    // sky position while the driver reported the target back. It passed
    // ConformU because the driver reports the same model it commands.
    //
    // MEASURED ON HARDWARE, 2026-09-12, EQM-35 Pro at a southern site
    // with the shipped 3.5.1 build, tube position read off the mount by hand.
    // Each row is an axis position the driver was commanded to, and where the
    // OTA physically ended up:
    //
    //   a1     a2     observed                     this model        shipped
    //   +1.6   -90    level, pointing east         HA -6.1 h, lvl    -52.8 deg
    //   +60.0  -90    down about 45 deg            HA -10.0 h, -44   -23.5 deg
    //   +45.1  -70    down, azimuth about 136      HA -9.0 h, -19    -18.8 deg
    //
    // The first row is the decisive one and needs no instrument: with the
    // counterweight straight down and the dec axis at 90 deg the OTA is
    // perpendicular to both the polar axis and the counterweight bar, which
    // both lie in one vertical plane, so the tube MUST come out level -- and
    // level, square to the meridian, is six hours of hour angle from it. The
    // shipped model puts that same position 53 deg below the horizon.
    //
    // The fourth data point is northern and comes from the Wave 150i report
    // that opened #432: commanded a1 = +62.0, a2 = +71.0 for a target at
    // HA +4.12 h, dec +19.05; this model puts those axes at HA +10.13 h,
    // altitude -20.7, and the reporter photographed the tube about 20 deg
    // below the horizon. The shipped model claims altitude +33.
    //
    // The fifth (open-astro#458), 2026-09-19, the same EQM-35 Pro with the
    // 4.0.0 build, still set up facing the south pole but with the driver's
    // latitude set to a northern value, which is a northern mount turned half a turn
    // about the vertical. For HA -3 h, dec +30 the driver sent a1 = +45, a2 = -60
    // and reported alt 52, az 87; the saddle ended front-left and slightly
    // down (SE, about -8 deg), which is HA +9 h, alt -10.7: 12 h out, the k
    // this build now applies to 0x32 in the north.
    //
    // Note for anyone tempted to re-derive this from indi-eqmod: its
    // EncoderToHours() is written against its own encoder zero and step
    // direction, and transcribing it cost this fix a wrong sign that only
    // the rig caught. The table above is the reference.

    // The axis angles {a1, a2} in degrees from home, extrapolated from the
    // cache as described in compute_ra_dec_locked().
    std::pair<double, double> dead_reckoned_axes_locked() const {
        double dt = std::chrono::duration<double>(clock_.now() - last_position_update_).count();
        // Offsets hold the model anchor for the whole offset session; without
        // offsets the cache re-anchors within seconds, so clamp tight.
        dt = std::clamp(dt, 0.0, rate_offsets_active_locked() && tracking_ ? 3600.0 : 5.0);
        return {cached_ra_axis_deg_ + cmd_axis_rate_deg_s_[0] * dt,
                cached_dec_axis_deg_ + cmd_axis_rate_deg_s_[1] * dt};
    }

    std::pair<double, double> compute_ra_dec_locked() const {
        // Dead-reckon between hardware reads: while an axis runs at a
        // commanded speed rate, extrapolate the cached angle by rate x
        // elapsed. Raw counts quantize at ~0.31 arcsec and the cache is up to
        // kPositionCacheTtl stale -- reporting the commanded model keeps RA
        // steady under tracking (no LST-vs-stale-HA sawtooth) and resolves
        // sub-count offset rates. Goto/stop paths zero the commanded rates,
        // so a slewing or idle axis reports the raw cached angle.
        auto [a1, a2] = dead_reckoned_axes_locked();
        // dec_mech = 90 - |a2| on both branches; the branch decides only the
        // sign of the 6 h home term, and at the pole it is the remembered one
        // (see branch_from_axis_locked, open-astro#459).
        const double dec_mech = 90.0 - std::abs(a2);
        const double ha_mech_hours = a1 / kHoursToDegrees;
        const double sky_sign = hemisphere_south_locked() ? -1.0 : 1.0;
        const double dec = sky_sign * dec_mech;
        const double ha_hours =
            util::wrap_hour_angle(sky_sign * ha_mech_hours +
                                  home_term_sign_locked() * kHomeHourAngleOffsetHours * branch_from_axis_locked(a2));
        double lst = local_sidereal_hours();
        double ra = util::wrap_hours(lst - ha_hours);
        return {ra, std::clamp(dec, -90.0, 90.0)};
    }

    // forced_branch: the dec-axis branch (+1/-1, pointing_branch_) to aim at
    // instead of the one the hour angle picks. The landing check passes the
    // branch the goto was dispatched on: the dispatch picks it at LST + aim
    // ahead, so a target within the aim-ahead of HA = 0 would otherwise read
    // as the other branch at the current LST and draw futile re-gotos.
    std::pair<double, double> ra_dec_to_axis_degrees_locked(double ra, double dec, double lst_advance_hours = 0.0,
                                                            int forced_branch = 0) const {
        double lst = local_sidereal_hours() + lst_advance_hours;
        double ha = util::wrap_hour_angle(lst - ra);
        const double sky_sign = hemisphere_south_locked() ? -1.0 : 1.0;
        const double dec_mech = sky_sign * dec;
        // The side is chosen from the SKY hour angle in both hemispheres:
        // HA >= 0 (target west of the meridian) puts the OTA on the east side
        // of the pier, which is the branch with k * branch > 0 (the a2 >= 0
        // branch on a board with k = +1, open-astro#458). get_side_of_pier()
        // reads the same rule back off the axis, and
        // get_destination_side_of_pier() states it directly, so all three
        // agree by construction.
        const double k = home_term_sign_locked();
        const double side = forced_branch != 0 ? k * static_cast<double>(forced_branch) : (ha >= 0.0 ? 1.0 : -1.0);
        const double branch = k * side;
        const double a2 = branch * (90.0 - dec_mech);
        // HA = sky_sign * a1/15 + k * 6 * branch, inverted. k * branch is the
        // side, so a1 does not depend on k. |a1| <= 90 for every reachable
        // target, which is the counterweight-never-above-horizontal rule
        // falling out of the geometry rather than being enforced.
        const double a1 = sky_sign * (ha - kHomeHourAngleOffsetHours * side) * kHoursToDegrees;
        return {a1, a2};
    }

    // open-astro#459: which dec-axis branch the mount is on, read back from
    // the axis angle. Away from a2 = 0 the sign of the angle IS the branch.
    // At the exact pole both branches command the same count (a2 =
    // branch * (90 - 90) rounds to the home count either way), so nothing
    // read back from the encoder can tell them apart: the -0.0 the command
    // path produces on the negative branch never survives the int32 counts
    // it is stored as. Inside a deadband of two encoder counts (one count of
    // rounding on the way out, one on the way back) the answer is the branch
    // the command path last committed, pointing_branch_. Every site that
    // branches on the dec-axis sign (the 6 h home term, SideOfPier, the Dec
    // guide and rate signs) goes through here so they agree by construction.
    int branch_from_axis_locked(double a2) const {
        const auto cpr = axis_params_[1].counts_per_revolution;
        const double deadband = cpr > 0 ? 2.0 * 360.0 / static_cast<double>(cpr) : 0.0;
        if (std::abs(a2) <= deadband) {
            return pointing_branch_;
        }
        return a2 >= 0.0 ? 1 : -1;
    }

    // Record the branch a commanded dec-axis angle sits on. Called wherever
    // a dec-axis angle reaches the hardware (dispatch_goto_locked() for every
    // goto, sync after its position writes), never for a mere
    // DestinationSideOfPier computation. A goto to home (a2 = +0.0: the
    // no-indexer FindHome, the default Park) therefore lands on the positive
    // branch, the same answer AutoHome's re-anchor and connect give. The
    // command-path angle keeps its sign bit at the pole (-0.0 on the
    // negative branch), so std::signbit is the right reader here, and only
    // here.
    void remember_command_branch_locked(double commanded_a2) { pointing_branch_ = std::signbit(commanded_a2) ? -1 : 1; }

    std::pair<double, double> compute_alt_az_locked() const {
        auto [ra, dec] = compute_ra_dec_locked();
        double lst = local_sidereal_hours();
        return util::alt_az_from_ra_dec(ra, dec, lst, site_latitude_);
    }

    // open-astro#436: refuse a goto whose target sits below the configured
    // altitude floor. InvalidOperation, not InvalidValue: the coordinates are valid,
    // the slew would fail at a limit (ITelescopeV4). Goto entry points only; Park,
    // FindHome, MoveAxis and Sync are exempt.
    void check_target_altitude_locked(double ra, double dec, const char* context) const {
        if (!motion_limits_.altitude_limit_enabled()) return;
        double lst = local_sidereal_hours();
        auto [alt, az] = util::alt_az_from_ra_dec(ra, dec, lst, site_latitude_);
        if (auto refusal = util::check_target(motion_limits_, alt, az)) {
            throw AlpacaException(std::string(context) + ": " + *refusal, AlpacaError::InvalidOperation);
        }
    }

    // ── Position cache ──────────────────────────────────────────────────────

    // Best-effort forced read of the position after an operation that moved,
    // re-framed or re-ratioed the axes, so the first getter after it sees the
    // result: getters no longer read the board themselves (decision 0010), and
    // the read they used to make lazily after an invalidation happens here
    // instead. A failure is left to the poll and the link latch.
    void read_back_position_locked() const {
        try {
            refresh_position_cache_locked(true);
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG("SkyWatcher", std::string("Position read-back failed: ") + e.what());
        }
    }

    // `read_back` is false where the caller must not wait on the board: the
    // asynchronous initiators (Park, FindHome, SlewToCoordinatesAsync, MoveAxis)
    // and what they reach (FindHome's status check, the stop after a refused
    // start), which return inside ConformU's STANDARD target and whose read a
    // quiet link would stretch to seconds, and the pulse-guide dispatch and
    // restore paths, whose timing is the guide pulse itself. The next poll
    // re-anchors there.
    void invalidate_position_cache_locked(bool read_back = true) const {
        position_cache_valid_ = false;
        note_model_write_locked();
        if (read_back) {
            read_back_position_locked();
        }
    }

    // Re-anchor the dead-reckoning model at "now" WITHOUT a hardware read.
    // Rate setters need a fresh anchor time for the new rate, but a hardware
    // re-anchor on a moving axis shifts the reported position by up to one
    // encoder count (~0.31 arcsec) plus the axis start latency. ConformU
    // samples RA before the rate write and 10 s after it: at the 0.05
    // arcsec/s test rate that jump alone is a 25% "rate" error (measured on
    // the Wave 100i). Advancing the cached angle by the commanded rate keeps
    // the reported position continuous across the rate change; a cache that
    // is invalid or stale for the current regime falls back to hardware.
    void anchor_model_locked() const {
        auto now = clock_.now();
        auto age = now - last_position_update_;
        bool fresh = position_cache_valid_ &&
                     (age < kPositionCacheTtl || (rate_offsets_active_locked() && tracking_ && age < kOffsetModelHold));
        if (!fresh) {
            refresh_position_cache_locked(true);
            return;
        }
        double dt = std::chrono::duration<double>(age).count();
        cached_ra_axis_deg_ += cmd_axis_rate_deg_s_[0] * dt;
        cached_dec_axis_deg_ += cmd_axis_rate_deg_s_[1] * dt;
        last_position_update_ = now;
        drop_poll_in_flight_locked();  // a poll that sampled before the new anchor must not undo it
    }

    // Moves the model anchor to now with no board read: the angles advance by
    // the commanded rates (what the getters were serving), so a rate change
    // made next applies from now, not from the last poll. For MoveAxis, an
    // asynchronous initiator; its caller invalidates, so the next poll
    // re-measures.
    void advance_model_anchor_locked() const {
        const auto [a1, a2] = dead_reckoned_axes_locked();
        cached_ra_axis_deg_ = a1;
        cached_dec_axis_deg_ = a2;
        last_position_update_ = clock_.now();
    }

    // True while a goto/park/home/pulse/manual motion owns THIS axis.
    // Ownership is per axis: a goto/park/home/slew takes both, a pulse or a
    // manual MoveAxis takes only its own -- the same idiom the duty worker
    // and the MoveAxis stop task already use.
    bool axis_busy_locked(int channel) const {
        // An axis an interrupted goto still drives (#3306) is busy until it lands or the jog ends (#3903).
        // A jog has its axis from its claim on, while it still waits for the axis to stop (#4048).
        return goto_in_progress_ || parking_ || homing_ || slewing_cached_ || manual_axis_slewing_[channel - 1] ||
               motion_owner_.jogging(channel - 1) || pulse_axis_active_[channel - 1] ||
               (leftover_axes_locked() & (1U << (channel - 1))) != 0;
    }

    // True when Tracking is on but nothing drives RA: a goto that a Dec jog interrupted stopped the drive and never
    // got to restart it (#3903). A drive the RightAscensionRate offset cancels is a tracking rate of zero, not a loss.
    bool ra_drive_missing_locked() const {
        return tracking_effectively_on_locked() && cmd_axis_rate_deg_s_[0] == 0.0 && ra_drive_pending_ == 0 &&
               effective_ra_rate_locked() != 0.0 && !axis_busy_locked(kAxisRa) && !tracking_restart_pending_locked();
    }

    // The last poll read RA turning at a speed while the driver commands none and nothing owns the axis.
    bool ra_running_unowned_locked() const {
        if (tracking_ || restoring_tracking_ || axis_busy_locked(kAxisRa) || cmd_axis_rate_deg_s_[0] != 0.0) {
            return false;
        }
        const auto reading = snapshot_.read();
        return reading && reading->value.status_current && reading->value.ra_running && reading->value.ra_speed_mode;
    }

    // #4394: a DeclinationRate offset runs on over a short link loss or a killed service. The new session reads
    // DeclinationRate 0 and Tracking false, so `command` has to stop that Dec. Nothing is sent unless the connect left
    // Dec running, or a stop check has or had it (#4395), it has not been read at rest since and no command has it. The
    // board is asked first: a polled frame may be old, and Dec may run a goto of another controller by now. When it
    // gives no answer, no stop is sent: the call fails, and the next one asks again. No claim on Dec, which would take
    // the axis from the stop check of an AbortSlew. The last frame stays current, because Tracking=false looks for RA
    // in it (ra_running_unowned_locked()).
    void stop_surviving_dec_locked(const char* command) {
        const auto unowned = [this] { return dec_survived_ && !axis_busy_locked(kAxisDec); };
        if (!unowned()) {
            return;
        }
        faulted_stop_locked([&] {
            const AxisStatus status = wire().inquire_status(kAxisDec);
            if (status.running && status.speed_mode && unowned()) {
                ALPACA_LOG_WARN("SkyWatcher",
                                std::string(command) + ": Dec still turns with no command that owns it; stopping it");
                wire().stop_motion(kAxisDec);
            }
        });
    }

    // True while a goto/park/home/pulse/manual motion owns EITHER axis: rate
    // setters must not issue motion then (they would hijack the axis and
    // make get_hardware_slewing_locked read "not slewing" mid-goto); the
    // stored rates are applied by the post-slew/pulse/MoveAxis restores.
    bool axes_busy_locked() const { return axis_busy_locked(kAxisRa) || axis_busy_locked(kAxisDec); }

    bool rate_offsets_active_locked() const {
        return ra_rate_sec_per_sidereal_sec_ != 0.0 || dec_rate_arcsec_per_sec_ != 0.0;
    }

    // open-astro#505: refuse to serve the cache — or the dead-reckoned model —
    // while the link fault is latched, and surface the board-reset case the
    // latch alone cannot catch. Callers are the read paths and, through
    // throw_if_link_faulted_locked(), the write gate check_writable_locked()
    // (open-astro#882); a faulted link is NOT a disconnection, so this is
    // DriverException and Connected stays true.
    void throw_comms_compromised_locked(const std::string& reason) const {
        throw AlpacaException("Sky-Watcher mount communications compromised: " + reason, AlpacaError::DriverException);
    }

    // Terminal until reconnect, so it is checked BEFORE any hardware attempt —
    // unlike a link fault, which must not short-circuit the read that would
    // clear it.
    void set_board_reset_fault_locked(const std::string& fault) const {
        board_reset_fault_ = fault;
        std::lock_guard<std::mutex> lock(link_fault_mutex_);
        published_board_reset_fault_ = fault;
    }

    void throw_if_board_reset_locked() const {
        if (!board_reset_fault_.empty()) {
            throw_comms_compromised_locked(board_reset_fault_);
        }
    }

    // Run after a good reply cleared a latched fault, or after a poll read the initialization cleared. A board that
    // merely went quiet comes back with its session intact; one that power-cycled answers just as well while reporting
    // init_done false with its position registers reset to the home count, and the driver only ever sends ":F" at
    // connect. Serving coordinates from those reset registers is silent mispointing, so latch it and make the client
    // reconnect (which re-initialises the board). Confirmed on an EQM-35 Pro 2026-09-17: ":f1" read "=100" after a
    // mains power cycle mid-session, ":j2" read the bare home count.
    void check_board_survived_recovery_locked() const {
        const std::uint64_t epoch = protocol_->link_recovery_epoch();
        const bool recovered = epoch != seen_recovery_epoch_;
        if (!recovered && !board_restart_suspected_) {
            return;
        }
        // The epoch is consumed only once BOTH probes have answered, below.
        // Consuming it up front looked equivalent but was not: the link has
        // just come back, so a single mis-paired straggler surviving the
        // dirty/settle machinery turns one ":f" into an exception, and nothing
        // mints a new epoch unless the link faults AND recovers all over
        // again. The check would then never run, the fault would stay unset,
        // and a power-cycled board's reset home-count registers would be
        // served as a position for the rest of the session -- the exact silent
        // mispointing this check exists to catch (review of #553).
        try {
            const AxisStatus ra = wire().inquire_status(kAxisRa);
            const AxisStatus dec = wire().inquire_status(kAxisDec);
            seen_recovery_epoch_ = epoch;  // both probes answered: this recovery is now checked
            board_restart_suspected_ = false;
            if (ra.init_done && dec.init_done) {
                if (recovered) {
                    ALPACA_LOG_INFO("SkyWatcher", "Link recovered with the board's session intact");
                }
                return;
            }
            set_board_reset_fault_locked(
                "the motor controller restarted during the session (initialization cleared), so its "
                "position registers no longer describe where the mount is pointing; reconnect to re-initialise");
            position_cache_valid_ = false;
            ALPACA_LOG_ERROR("SkyWatcher", "The board restarted during the session: RA init_done=" +
                                               std::string(ra.init_done ? "true" : "false") +
                                               ", Dec init_done=" + std::string(dec.init_done ? "true" : "false"));
        } catch (const std::exception& e) {
            // Link trouble mid-check: leave the epoch UNCONSUMED so the next
            // read retries this recovery rather than skipping it forever.
            std::string message = "check_board_survived_recovery_locked: probe failed, will retry this recovery: ";
            message += e.what();
            ALPACA_LOG_TRACE("SkyWatcher", message);
        }
    }

    // ── Snapshot-served state (decision 0010, Sky-Watcher adoption) ─────────

    // The frame a getter serves, or the refusal that applies. Order: a board
    // that restarted under a recovered link; a latched fault (DriverException
    // with the fault text, Connected stays true, decision 0009 point 1); no
    // frame yet; a frame older than the link-loss bound with no latch (a poll
    // that stopped answering the clock), which is a lost link. A merely stale
    // frame (past kSnapshotMaxAge) is served: stale is not lost.
    util::StateSnapshot<PolledFrame>::Reading served_frame_locked() const {
        throw_if_board_reset_locked();
        const std::string fault = protocol_->link_fault();
        if (!fault.empty()) {
            throw_comms_compromised_locked(fault);
        }
        auto reading = snapshot_.read();
        if (!reading) {
            throw AlpacaException(
                "Sky-Watcher mount position is not available yet: the first status poll has not been answered",
                AlpacaError::DriverException);
        }
        if (clock_.now() - reading->measured_at >= util::kLinkStalenessBound) {
            throw AlpacaException("Not connected to Sky-Watcher mount", AlpacaError::NotConnected);
        }
        return *reading;
    }

    // The link is lost: the transport is gone, or the frame aged out with no
    // latch. Either takes the same cancel, teardown and reconnect on Connected=true.
    // A stale-frame loss stamps link_lost_at at the moment the frame crossed
    // the bound, so the relink's outage-length decision (#521) sees it.
    bool link_lost_locked() const {
        if (!protocol_->link_alive()) {
            return true;
        }
        if (!frame_lost_locked()) {
            return false;
        }
        if (const auto reading = snapshot_.read()) {
            protocol_->note_link_lost_at(reading->measured_at + util::kLinkStalenessBound);
        }
        return true;
    }

    // A frame older than the link-loss bound with no latch: the poll stopped
    // answering the clock. Lost like a pulled adapter: Connected false, every
    // getter and setter NotConnected, DeviceState empty (decision 0010).
    // Any publish moves measured_at, a control-path read's too: a stopped poll
    // shows once those reads stop. Writes dropping every poll age the frame out.
    bool frame_lost_locked() const {
        // A latched fault is decision 0009's own clock (the poll cannot publish
        // while it lasts), so only an unlatched link ages the frame out.
        if (!protocol_->link_fault().empty()) {
            return false;
        }
        const auto reading = snapshot_.read();
        return reading && clock_.now() - reading->measured_at >= util::kLinkStalenessBound;
    }

    // What the position getters call instead of refresh_position_cache_locked():
    // the dead-reckoned model is already anchored on the last poll, so serving
    // it needs only the refusals above.
    void serve_position_locked() const { (void)served_frame_locked(); }

    // The age of the state DeviceState serves: how long ago the poll measured
    // it, on the task clock. Takes only the snapshot's own mutex.
    std::optional<std::chrono::nanoseconds> device_state_age() const override {
        const auto reading = snapshot_.read();
        if (!reading) {
            return std::nullopt;
        }
        return clock_.now() - reading->measured_at;
    }

    // A model re-anchor (a rate setter's, PR #221) the poll in flight must not
    // undo: drops that poll's frame; the next one publishes. The board did not
    // change, so the last frame's status flags stay current.
    void drop_poll_in_flight_locked() const {
        snapshot_.write([](PolledFrame&) {});
    }

    // A write that changed what the board's registers or motion mean (an
    // invalidation, a sync included, or the end of a slew): drops the poll in
    // flight and marks the last frame's status flags not current.
    void note_model_write_locked() const {
        snapshot_.write([](PolledFrame& frame) { frame.status_current = false; });
    }

    // Where the driver ends an operation that owned the axes: Slewing must not
    // keep reading true from a poll that sampled before the end.
    void set_slewing_cached_false_locked() const {
        slewing_cached_ = false;
        note_model_write_locked();
    }

    // Both axes' positions and status, from the board, with the counts per
    // revolution the caller read under mutex_. `sampled_at` is taken before
    // the reads, as refresh_position_cache_locked() takes its anchor, so a
    // sample never claims to be newer than a direct read made after it began.
    // Throws what the protocol throws; the wrapper has counted a failure
    // toward the link latch.
    PolledFrame sample_frame(uint32_t ra_cpr, uint32_t dec_cpr, std::chrono::steady_clock::time_point& sampled_at) {
        const Wire protocol = wire();
        sampled_at = clock_.now();
        const uint32_t ra_counts = protocol.inquire_position(kAxisRa);
        const uint32_t dec_counts = protocol.inquire_position(kAxisDec);
        const AxisStatus ra_status = protocol.inquire_status(kAxisRa);
        const AxisStatus dec_status = protocol.inquire_status(kAxisDec);
        PolledFrame frame;
        frame.ra_axis_deg = counts_to_degrees(ra_counts, ra_cpr);
        frame.dec_axis_deg = counts_to_degrees(dec_counts, dec_cpr);
        frame.ra_running = ra_status.running;
        frame.ra_speed_mode = ra_status.speed_mode;
        frame.dec_running = dec_status.running;
        frame.dec_speed_mode = dec_status.speed_mode;
        frame.board_initialised = ra_status.init_done && dec_status.init_done;
        return frame;
    }

    // After a frame was published: re-anchor the dead-reckoning model on it,
    // under the regime the direct read used. While rate offsets run the model
    // holds (raw counts jitter around the commanded average, PR #221); while
    // an axis runs at a commanded speed the TTL decides, since the model is
    // the steadier answer; at rest or in a goto the commanded rates are zero
    // and the raw angle is the truth. `force` is the connect: take the sample.
    // Also finds out whether a link that just recovered still reaches the board
    // we set up. Caller holds mutex_.
    void adopt_frame_locked(const PolledFrame& frame, std::chrono::steady_clock::time_point sampled_at, bool force) {
        // open-astro#4009: a power cut shorter than the fault latch leaves no recovery to check, so the frame's own
        // initialization bits ask for the check. Only once this session has read them set: a board that never
        // reports them must not fault on every connect.
        if (frame.board_initialised) {
            board_seen_initialised_ = true;
        } else if (board_seen_initialised_ && board_reset_fault_.empty()) {
            board_restart_suspected_ = true;
        }
        // These reads just cleared a latched fault if anything did.
        check_board_survived_recovery_locked();
        if (!board_reset_fault_.empty()) {
            return;
        }
        // A direct read or a model anchor made after this poll began sampling
        // is the newer measurement: the older sample must not replace it.
        if (!force && sampled_at <= last_position_update_) {
            return;
        }
        const bool offset_hold = position_cache_valid_ && rate_offsets_active_locked() && tracking_ &&
                                 (sampled_at - last_position_update_) < kOffsetModelHold;
        const bool follows_raw = cmd_axis_rate_deg_s_[0] == 0.0 && cmd_axis_rate_deg_s_[1] == 0.0;
        const bool ttl_lapsed = !position_cache_valid_ || (sampled_at - last_position_update_) >= kPositionCacheTtl;
        if (force || (!offset_hold && (follows_raw || ttl_lapsed))) {
            cached_ra_axis_deg_ = frame.ra_axis_deg;
            cached_dec_axis_deg_ = frame.dec_axis_deg;
            position_cache_valid_ = true;
            last_position_update_ = sampled_at;
        }
    }

    // The first frame, at the end of a connect (the operation lock held, mutex_
    // dropped for the exchanges), so the getters have an answer, status flags
    // included, the moment Connect returns (ConformU's first reads are held to its
    // fast-response target).
    void seed_snapshot_locked() {
        const auto token = snapshot_.begin_poll();
        std::chrono::steady_clock::time_point sampled_at;
        const PolledFrame frame =
            sample_frame(axis_params_[0].counts_per_revolution, axis_params_[1].counts_per_revolution, sampled_at);
        if (snapshot_.publish(token, frame)) {
            adopt_frame_locked(frame, sampled_at, /*force=*/true);
        }
    }

    // One poll: sample both axes, then publish and adopt under the operation lock and
    // mutex_. The exchanges run with neither (the protocol wrapper serialises
    // them), so a getter never waits behind a slow link and the snapshot mutex is never
    // held across I/O. Returns false when the connection is gone or a newer
    // body replaced this one, and the poll body should end.
    bool poll_status_once(util::OperationContext& ctx) {
        if (status_poll_paused_for_testing_.load()) {
            return true;
        }
        uint32_t ra_cpr = 0;
        uint32_t dec_cpr = 0;
        {
            // A body started after a connect released mutex_ can outlive a
            // disconnect landing in that gap and run on into the next session,
            // which no cancel reaches until that session starts its own body.
            // It reads the axis parameters here, under the operation lock and
            // mutex_, so never while a connect writes them. The publish below
            // takes both too: a frame is adopted between two commands, never
            // inside one (a getter takes mutex_ alone and is never behind it).
            StateLock lock(lock_gate_);
            if (!connected_ || ctx.stop_reason() != util::StopReason::None) {
                return false;
            }
            ra_cpr = axis_params_[0].counts_per_revolution;
            dec_cpr = axis_params_[1].counts_per_revolution;
        }
        if (!protocol_->link_alive()) {
            // Lost (decision 0009): the wrapper has closed the transport and
            // stamped link_lost_at. Drop the frame; only a Connect relinks.
            snapshot_.reset();
            // The loss may have been seen while an exchange held the I/O lock,
            // which left the close pending; this body holds no I/O lock.
            protocol_->finish_lost_close();
            return false;
        }
        const auto token = snapshot_.begin_poll();
        std::chrono::steady_clock::time_point sampled_at;
        PolledFrame frame;
        try {
            frame = sample_frame(ra_cpr, dec_cpr, sampled_at);
        } catch (const std::exception& e) {
            // The wrapper counts the failure toward the link latch; the frame
            // simply ages. This is the only silence detector while idle.
            ALPACA_LOG_TRACE("SkyWatcher", std::string("Status poll failed: ") + e.what());
            return true;
        }
        seams_.status_poll_after_sample();
        StateLock lock(lock_gate_);
        if (!connected_ || ctx.stop_reason() != util::StopReason::None) {
            return false;
        }
        // #3306: a leftover goto axis that this sample, begun after the jog, reads at rest has ended. Checked before
        // the publish, which a model write since the sample refuses: the running bit is the board's either way.
        const std::uint8_t leftover = leftover_axes_locked();
        if (leftover != 0 && sampled_at > leftover_since_ &&
            !(leftover == util::MotionOwner::kPrimaryAxis ? frame.ra_running : frame.dec_running)) {
            leftover_.reset();
        }
        if (!frame.dec_running) dec_survived_ = false;
        if (sampled_at > ended_legs_since_) {  // #3903: the same for the legs of an interrupted goto
            if (!frame.ra_running || frame.ra_speed_mode) end_leg_locked(kAxisRa);
            if (!frame.dec_running || frame.dec_speed_mode) end_leg_locked(kAxisDec);
        }
        for (const int axis : {0, 1}) {
            // #4408: not while the MoveAxis runs, whose failure Slewing still raises.
            if (!(axis == 0 ? frame.ra_running : frame.dec_running) && !manual_axis_slewing_[axis] &&
                limit_stop_unverified_[axis] < sampled_at) {
                limit_stop_unverified_[axis].reset();
            }
        }
        if (snapshot_.publish(token, frame)) {  // false: a write landed since the sample
            adopt_frame_locked(frame, sampled_at, /*force=*/false);
        }
        return true;
    }

    void run_status_poller(util::OperationContext& ctx) {
        for (;;) {
            const auto started = clock_.now();
            if (!poll_status_once(ctx)) {
                return;
            }
            // Start to start: wait for the next tick, skipping any a slow
            // poll ran over (no catch-up).
            const auto spent = clock_.now() - started;
            const auto ticks = spent / kStatusPollPeriod + 1;
            if (!ctx.wait_for(ticks * kStatusPollPeriod - spent)) {
                return;
            }
        }
    }

    // Call without mutex_ held (AsyncOperation rule 10), after a connect.
    // Throws DriverException when the poll cannot start (open-astro#3011).
    void start_status_poller() {
        try {
            status_poll_.start([this](util::OperationContext& ctx) { run_status_poller(ctx); });
        } catch (const std::exception& e) {
            const std::string why = std::string("Status poll did not start: ") + e.what();
            ALPACA_LOG_ERROR("SkyWatcher", why);
            throw AlpacaException(why, AlpacaError::DriverException);
        }
    }

    void refresh_position_cache_locked(bool force) const {
        auto now = clock_.now();
        throw_if_board_reset_locked();
        // A latched fault must not be short-circuited by a fresh-enough cache
        // or by the offset model: on a polled link these reads are the only
        // traffic that can clear the latch, so fall through to the hardware
        // attempt instead of serving a value the board has not confirmed.
        const bool faulted = protocol_->link_faulted();
        if (!faulted && !force && position_cache_valid_ && (now - last_position_update_) < kPositionCacheTtl) {
            return;
        }
        // While rate offsets run, serve the dead-reckoned model instead of
        // re-anchoring on hardware counts: duty-cycled Dec bursts and the
        // offset RA rate make raw reads jitter around the commanded average.
        // Offset entry points and motion commands force a fresh anchor, and
        // the hold is bounded: past kOffsetModelHold the model would pin at
        // the dt clamp and the reported position would silently freeze, so
        // fall through and take a fresh hardware anchor instead.
        // open-astro#505: the 30-minute hold is the longest-lived stale window
        // in this driver and the one the hardware run caught — a board powered
        // off mid-offset-session is not noticed for the whole of it. A latched
        // fault ends the hold.
        if (!faulted && !force && position_cache_valid_ && rate_offsets_active_locked() && tracking_ &&
            (now - last_position_update_) < kOffsetModelHold) {
            return;
        }
        const Wire protocol = wire();
        bool succeeded = false;
        const auto snapshot_token = snapshot_.begin_poll();
        try {
            uint32_t ra_counts = protocol.inquire_position(kAxisRa);
            uint32_t dec_counts = protocol.inquire_position(kAxisDec);
            cached_ra_axis_deg_ = counts_to_degrees(ra_counts, axis_params_[0].counts_per_revolution);
            cached_dec_axis_deg_ = counts_to_degrees(dec_counts, axis_params_[1].counts_per_revolution);
            position_cache_valid_ = true;
            last_position_update_ = now;
            succeeded = true;
            // A control-path read measures position only; the status flags
            // stay those of the last poll (decision 0010).
            auto previous = snapshot_.read();
            PolledFrame frame = previous ? previous->value : PolledFrame{};
            frame.ra_axis_deg = cached_ra_axis_deg_;
            frame.dec_axis_deg = cached_dec_axis_deg_;
            snapshot_.publish(snapshot_token, frame);
        } catch (...) {
            // Once latched, the cache is not an answer at any age: the values
            // are as unreachable as the board. This supersedes the ad-hoc
            // stale window below, which on its own let a powered-off mount
            // keep reporting a plausible sidereal-advancing RA.
            const std::string fault = protocol_->link_fault();
            if (!fault.empty()) {
                position_cache_valid_ = false;
                throw_comms_compromised_locked(fault);
            }
            if (!position_cache_valid_) {
                throw;
            }
            // Serve last-known values only briefly: a sustained comms fault
            // must surface as an error, not as a frozen position.
            if ((now - last_position_update_) > kStaleCacheLimit) {
                position_cache_valid_ = false;
                throw;
            }
        }
        if (succeeded) {
            // Those reads just cleared a latched fault if anything did; find
            // out whether the board behind them is still the one we set up.
            check_board_survived_recovery_locked();
            throw_if_board_reset_locked();
        }
    }

    // ── Motion primitives ───────────────────────────────────────────────────

    uint32_t step_period_for_locked(int channel, double rate_deg_per_sec, bool fast) const {
        const AxisParameters& params = axis_params_[channel - 1];
        double counts_per_sec = std::abs(rate_deg_per_sec) * params.counts_per_revolution / 360.0;
        if (counts_per_sec <= 0.0) {
            return kCountsMask;
        }
        double preset = static_cast<double>(params.timer_frequency) / counts_per_sec;
        if (fast) {
            preset *= static_cast<double>(params.high_speed_ratio);
        }
        preset = std::clamp(preset, 1.0, static_cast<double>(kCountsMask));
        return static_cast<uint32_t>(std::lround(preset));
    }

    uint32_t tracking_step_period_for(double rate_deg_per_sec) const {
        // Callers hold mutex_ (a connect rewrites axis_params_ under it).
        const AxisParameters& params = axis_params_[0];
        double counts_per_sec = std::abs(rate_deg_per_sec) * params.counts_per_revolution / 360.0;
        double preset = static_cast<double>(params.timer_frequency) / counts_per_sec;
        preset = std::clamp(preset, 1.0, static_cast<double>(kCountsMask));
        return static_cast<uint32_t>(std::lround(preset));
    }

    // Confirm a live ":I" step-period change on a RUNNING axis actually took
    // effect, and re-kick with ":I" + ":J" if not. Found 2026-09-06: ConformU
    // "PulseGuide East ... RA change 0.00, expected 2.51s" with the ":i"
    // readback matching what was written (6b4988b's fix did not help) and
    // count-sampling showing the axis held exactly sidereal through the
    // whole pulse — the board stored the preset but never applied it to the
    // spinning motor. Not reproducible in isolation; a bare ":I" is the
    // common thread across the three live-rate-change call sites (PulseGuide
    // dispatch/restore, RightAscensionRate). Must run with mutex_ NOT held
    // (see stop_axis_and_wait_locked) — it sleeps across the sample window,
    // via the OWNING body's slot context (pulse or the one-shot
    // rate-verify body) so a cancel aborts it promptly instead of
    // stalling teardown.
    // Did a live step-period change take? Classify the observed rate by which
    // of the two commanded rates it is closer to, so the check stays
    // discriminating however small the change: a guide rate of 0.1x sidereal
    // moves the RA rate by only 10%, well inside any fixed fractional
    // tolerance (fork PR #6 review). Strict "closer to the new rate" -- a tie
    // or a tiny delta falls on the "did not take" side, because a spurious
    // re-kick costs one redundant ":I"+":J" at the rate the axis is already
    // meant to run at, while a missed stall costs the whole pulse.
    static bool live_rate_change_took(double observed_cps, double previous_cps, double expected_cps) {
        const double o = std::abs(observed_cps);
        return std::abs(o - std::abs(expected_cps)) < std::abs(o - std::abs(previous_cps));
    }

    // max_window bounds how far the sample window may stretch to resolve a
    // small rate delta (see kRateVerifyMaxWindow above for why the pulse
    // dispatch call passes something tighter than the default).
    // `ctx` is the owning body's slot context (pulse or rate-verify), so a
    // cancel or a replacement ends the sampling at once. The resend takes
    // mutex_ and goes out only while `may_resend_locked()` still holds: a
    // reaper cancels with mutex_ held and does not join, so without that gate
    // a body past its last wait could resend into an axis the reaper now owns.
    void verify_live_rate_or_rekick(int channel, double previous_rate_deg_per_sec, double expected_rate_deg_per_sec,
                                    util::OperationContext& ctx, const std::function<bool()>& may_resend_locked,
                                    std::chrono::milliseconds max_window = kRateVerifyMaxWindow) {
        if (previous_rate_deg_per_sec == expected_rate_deg_per_sec) {
            return;  // nothing changed, nothing to verify
        }
        const Wire protocol = wire();
        // A body can start in spawn_rate_verify_task_locked()'s unlocked start() gap after a concurrent
        // disconnect already joined the slot, so the next connect may rewrite axis_params_ (under mutex_)
        // while this runs: copy the one value it needs under the state lock rather than reading the array bare.
        uint32_t counts_per_revolution = 0;
        {
            std::lock_guard<std::mutex> state(mutex_);
            counts_per_revolution = axis_params_[static_cast<std::size_t>(channel - 1)].counts_per_revolution;
        }
        const double expected_counts_per_sec = std::abs(expected_rate_deg_per_sec) * counts_per_revolution / 360.0;
        const double previous_counts_per_sec = std::abs(previous_rate_deg_per_sec) * counts_per_revolution / 360.0;
        // ":j" is whole counts, and each of the two reads truncates, so the
        // sampled delta carries up to ~2 counts of error. The window must be
        // long enough for the two candidate rates to sit at least
        // kMinResolvableDeltaCounts apart, or the nearest-rate verdict is a
        // coin flip: on the EQM-35 Pro (~107 counts/s sidereal) a 300 ms
        // window resolves a 0.5 s/s RA offset (16 counts) fine, but Lunar is
        // 3.5% off sidereal (1.1 counts) and Solar 0.27% (0.09) -- seen on
        // hardware 2026-09-10 as a spurious "did not take" + resend on a
        // TrackingRate=Lunar write. Stretch the window as far as needed, up
        // to max_window; past that the change is below what this check can
        // resolve within its budget, so leave it to the ":J" kick alone (the
        // bare ":I" alone on a board that skips the re-latch).
        const auto effective_max_window = std::min(max_window, kRateVerifyMaxWindow);
        constexpr double kMinResolvableDeltaCounts = 4.0;
        const double delta_counts_per_sec = std::abs(expected_counts_per_sec - previous_counts_per_sec);
        const double needed_s = delta_counts_per_sec > 0.0 ? kMinResolvableDeltaCounts / delta_counts_per_sec : 1e9;
        if (needed_s > std::chrono::duration<double>(effective_max_window).count()) {
            ALPACA_LOG_INFO(
                "SkyWatcher",
                "Axis " + std::to_string(channel) + " rate change of " + std::to_string(delta_counts_per_sec) +
                    " counts/s is below the rate-applied check's resolution; relying "
                    "on " +
                    (live_rate_relatch_ ? std::string("the :J re-latch") : std::string("the bare :I")) + " alone");
            return;
        }
        const auto window =
            std::clamp(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::duration<double>(needed_s)),
                       kRateVerifyMinWindow, effective_max_window);
        uint32_t before = 0;
        uint32_t after = 0;
        try {
            if (!ctx.wait_for(kRateVerifySettle)) {
                return;  // cancelled by a reaper — it owns the axis now
            }
            before = protocol.inquire_position(channel);
            if (!ctx.wait_for(window)) {
                return;
            }
            after = protocol.inquire_position(channel);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("SkyWatcher", "Rate-applied check on axis " + std::to_string(channel) +
                                              " could not read position: " + e.what());
            return;
        }
        const double window_s = std::chrono::duration<double>(window).count();
        // ":j" is a 24-bit counter: take the delta modulo 2^24 and re-sign it
        // so a wrap inside the sample window reads as the few hundred counts
        // it was, not as +/-16 million (fork PR #6 review).
        int32_t delta = static_cast<int32_t>((after - before) & kCountsMask);
        if (delta > static_cast<int32_t>(kCountsMask >> 1)) {
            delta -= static_cast<int32_t>(kCountsMask) + 1;
        }
        const double observed_counts_per_sec = static_cast<double>(delta) / window_s;
        // Not a rate measurement: this only has to tell "changed speed" from
        // "still at the old rate". Nearest-of-the-two keeps that distinction
        // sharp at small guide rates, where a fixed fraction of the expected
        // rate would swallow the whole difference (see live_rate_change_took).
        if (live_rate_change_took(observed_counts_per_sec, previous_counts_per_sec, expected_counts_per_sec)) {
            return;
        }
        // Board state is diagnostics only: if ":f" itself fails, still emit the
        // warning (with the reason in place of the flags) and still re-kick --
        // the axis running at the wrong rate is the thing that matters.
        std::string board_state;
        try {
            const AxisStatus status = protocol.inquire_status(channel);
            board_state =
                "running=" + std::to_string(status.running) + ", speed_mode=" + std::to_string(status.speed_mode);
        } catch (const std::exception& e) {
            board_state = std::string("status read failed: ") + e.what();
        }
        ALPACA_LOG_WARN("SkyWatcher",
                        "Axis " + std::to_string(channel) + " step-period change did not take: observed " +
                            std::to_string(observed_counts_per_sec) + " counts/s, expected " +
                            std::to_string(expected_counts_per_sec) + " (was " +
                            std::to_string(previous_counts_per_sec) + "; " + board_state + "); resending :I and :J");
        try {
            // Same preset the dispatch computed (slow mode: a live change never
            // switches speed mode). step_period_for_locked reads axis_params_
            // under the state lock taken just below.
            StateLock lock(lock_gate_);
            if (!may_resend_locked()) {
                return;  // a reaper owns the axis now
            }
            // A re-kick is a start the driver makes by itself: refused on a faulted link or a restarted board.
            throw_if_link_faulted_locked();
            protocol.set_step_period(channel, step_period_for_locked(channel, expected_rate_deg_per_sec, false));
            protocol.start_motion(channel);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("SkyWatcher", "Resend after rate-applied check failed on axis " + std::to_string(channel) +
                                              ": " + e.what());
        }
    }

    // One-shot background rate-applied check for a live in-place RA
    // step-period change made from a PROPERTY setter (RightAscensionRate,
    // TrackingRate -> apply_ra_tracking_rate_locked). The pulse path runs the
    // check inside its own task; a setter has no task and must answer inside
    // the property response target, so it cannot sit in the ~450 ms sample
    // window itself. Unlike a pulse, a stall here has no natural end point: a
    // silently unapplied RightAscensionRate leaves RA tracking at the wrong
    // rate until the next rate change (open-astro/AlpacaBridge#248).
    //
    // Ownership: the check's waits and reads run without mutex_, but its
    // resend takes mutex_ and goes out only while may_resend_locked() holds.
    // Every path that takes the RA axis -- the setters themselves, Tracking
    // off, stop_axis_and_wait_locked (goto/park/home/MoveAxis/duty bursts),
    // the pulse dispatch and AbortSlew -- ends the check WITH mutex_ held
    // through cancel_rate_verify_locked(): cancel() (which never joins) plus
    // a rate_verify_epoch_ bump. The epoch closes the window between the
    // check's last wait and a reaper, so a check past its last wait cannot
    // re-kick a stopped or pulsing axis. Only cancel_async_tasks()
    // (disconnect, destructor) joins, and it does so without mutex_.
    // Two setters racing each other start their checks in best-effort order:
    // the later epoch wins and the earlier check is cancelled.
    // Called with mutex_ held (through `lock`), after cancel_rate_verify_locked()
    // on the same lock hold; releases it around start() and returns with it held.
    void spawn_rate_verify_task_locked(StateLock& lock, double previous_rate_deg_per_sec,
                                       double expected_rate_deg_per_sec) {
        const std::uint64_t epoch = ++rate_verify_epoch_;
        // start() is called without mutex_ (AsyncOperation rule 10). The epoch
        // is what a reaper in the unlocked window invalidates: it bumps it
        // under mutex_, and the body's resend checks it under mutex_.
        lock.unlock();
        seams_.rate_verify_before_start();
        try {
            rate_verify_.start(
                [this, previous_rate_deg_per_sec, expected_rate_deg_per_sec, epoch](util::OperationContext& ctx) {
                    try {
                        verify_live_rate_or_rekick(
                            kAxisRa, previous_rate_deg_per_sec, expected_rate_deg_per_sec, ctx, [this, &ctx, epoch] {
                                return rate_verify_epoch_ == epoch && ctx.stop_reason() == util::StopReason::None;
                            });
                    } catch (const std::exception& e) {
                        ALPACA_LOG_WARN("SkyWatcher", std::string("RA rate-applied check failed: ") + e.what());
                    } catch (...) {
                        ALPACA_LOG_WARN("SkyWatcher", "RA rate-applied check failed with unknown exception");
                    }
                });
        } catch (const std::exception& e) {
            // Best effort: the rate itself is already written.
            ALPACA_LOG_WARN("SkyWatcher", std::string("RA rate-applied check did not start: ") + e.what());
        }
        lock.lock();
    }

    // Direction char for ":G": '0' = increasing counts, '1' = decreasing.
    // Positive axis rates (increasing axis angle) map to increasing counts.
    static char direction_char(double signed_rate) { return signed_rate >= 0.0 ? '0' : '1'; }

    // Stop one axis and poll until the controller reports it stationary,
    // RELEASING the mutex around every sleep (issue #212): the ramp-down can
    // take over a second, and holding mutex_ through it blocked every
    // concurrent Alpaca GET. The motion claim guards the unlock windows:
    // if another command claims the axes while we slept, the wait is no
    // longer ours to finish.
    //
    // ── Motion claims (#2263, util::MotionOwner) ──────────────────────────────
    //
    // A command claims the axes it moves under mutex_ before it touches them; a claim is lost once a newer
    // command claimed one of its axes or a stop cancelled one. Inside a slew, Park or FindHome (the slew body,
    // or a synchronous SlewToCoordinates on its own thread: slew_claim_ is set) every claim is a both-axes
    // claim that replaces the operation's own, because the operation owns both axes until it ends: its
    // re-dispatches, AutoHome hunt and tracking restart keep slew_running() true, and its post-slew rate check
    // compares against the operation's newest claim.

    [[nodiscard]] bool claim_lost_locked(const util::MotionClaim& claim) const {
        return motion_owner_.stop_reason(claim) != util::StopReason::None;
    }

    static constexpr std::uint8_t axis_bit(int channel) {
        return channel == kAxisRa ? util::MotionOwner::kPrimaryAxis : util::MotionOwner::kSecondaryAxis;
    }

    // The axes of `watch` that no newer motion command and no stop has reached (#4018).
    std::uint8_t held_axes_locked(const util::MotionClaim& watch) const {
        std::uint8_t held = 0;
        for (const int channel : {kAxisRa, kAxisDec}) {
            util::MotionClaim one = watch;
            one.axes &= axis_bit(channel);
            if (!claim_lost_locked(one)) held |= one.axes;
        }
        return held;
    }

    // #3306: the axis (a util::MotionOwner axis bit) a goto, Park or FindHome still drives after a jog took the other
    // one, or 0. A PulseGuide there is refused, and the end of the jog stops it too. Under mutex_.
    std::uint8_t leftover_axes_locked() const {
        return leftover_ && !claim_lost_locked(*leftover_) ? leftover_->axes : std::uint8_t{0};
    }

    // #3306: ends the jog's leftover goto, FindHome or Park motion with the jog: stops that axis with `stop` and
    // cancels it, so the refusal ends. Nothing when there is none. Under mutex_; throws what the stop throws.
    // A goto that the jog ended before its first dispatch had not stopped the drive, so the axis may still have a
    // commanded rate: it ends here, or ra_drive_missing_locked() reads the stopped RA as driven (#3903).
    void stop_leftover_axis_locked(Wire::AxisStop stop) {
        const std::uint8_t axes = leftover_axes_locked();
        if (axes == 0) {
            return;
        }
        const int channel = axes == util::MotionOwner::kPrimaryAxis ? kAxisRa : kAxisDec;
        (wire().*stop)(channel);
        advance_model_anchor_locked();
        set_commanded_rate_locked(channel - 1, 0.0);
        if (channel == kAxisDec) dec_offset_running_ = false;  // the start of its goto may not have got this far
        motion_owner_.cancel(axes);
    }

    // Slewing stays true while a stopped jog coasts. A zero rate ends the owner's live jog then,
    // and a tracking restart can set it again before the manual flag drops. A pending start is independent.
    // Every speed-mode motion (tracking, a rate offset, a pulse, a jog) passes here, so AtHome ends here (#3903).
    void set_commanded_rate_locked(int axis, double rate) {
        cmd_axis_rate_deg_s_[axis] = rate;
        if (rate != 0.0) at_home_ = false;
        if (manual_axis_slewing_[axis]) motion_owner_.set_jogging(axis, rate != 0.0);
    }

    // A command on `channel` (kAxisRa or kAxisDec) alone: a one-axis claim, which a command on the other axis
    // alone does not take (#1706, #2067).
    util::MotionClaim claim_axis_locked(int channel) {
        if (slew_claim_) {
            // abort_claims_ does not follow a both-axes claim: AbortSlew's stop check would take it for a newer
            // command's and drop both axes. AbortSlew runs on a client's thread, never in a slew operation.
            assert(!abort_claims_ && "AbortSlew restores Tracking outside a slew operation");
            return claim_both_axes_locked();
        }
        const util::MotionClaim claim = motion_owner_.claim(util::MotionCommand::AxisUpdate, channel - 1);
        if (abort_claims_) {
            const auto axis = static_cast<std::size_t>(channel - 1);
            abort_claims_->generation[axis] = claim.generation[axis];
            abort_claims_->cancels[axis] = claim.cancels[axis];
        }
        return claim;
    }

    // A command on both axes. Outside a slew operation (sync, reconnect) it ends at once, so it leaves a
    // PulseGuide accepted after it.
    util::MotionClaim claim_both_axes_locked() {
        const util::MotionClaim claim = motion_owner_.claim(util::MotionCommand::Slew);
        if (slew_claim_) {
            *slew_claim_ = claim;
        } else {
            motion_owner_.finished(claim);
        }
        return claim;
    }

    // Returns true when the axis stopped and the caller's motion command is
    // still the current one; false when the wait lost its claim (a newer
    // motion command claimed one of its axes, or AbortSlew cancelled them) —
    // the caller MUST NOT issue further motor commands for its now-stale
    // operation (PR #216 review: an AbortSlew landing in the unlock window
    // otherwise saw its goto re-dispatched). A one-axis claim (a pulse's or a
    // MoveAxis's dispatch, #1706, #2067) is not lost to a command on the other
    // axis alone; a claim on both axes (goto, Park, sync, home, reconnect)
    // takes every one.
    [[nodiscard]] bool stop_axis_and_wait_locked(StateLock& lock, int channel, const util::MotionClaim& claim) {
        // Never emit a stop for a STALE claim (PR #216 round-6): when a
        // dispatch's first axis wait was superseded, a newer command may have
        // legitimately started motion on the second axis — a stale stop here
        // would silently kill it while its bookkeeping says it is running.
        // The newer claim owns the axes now, whatever their state.
        if (claim_lost_locked(claim)) {
            return false;
        }
        if (channel == kAxisRa) {
            // Whoever stops RA owns it from here: a rate-applied check still
            // sampling the tracking rate must not resend it after the stop.
            cancel_rate_verify_locked();
        }
        const Wire protocol = wire();
        set_commanded_rate_locked(channel - 1, 0.0);
        protocol.stop_motion(channel);
        axis_unstopped_[channel - 1] = false;
        auto deadline = clock_.now() + kAxisStopTimeout;
        while (clock_.now() < deadline) {
            // The claim only: a slot cancellation must not poison unrelated
            // commands (ConformU: Tracking Write failed "Motion superseded").
            // AbortSlew cancels both axes, which is the supersession signal.
            if (claim_lost_locked(claim)) {
                return false;
            }
            AxisStatus status = protocol.inquire_status(channel);
            if (!status.running) {
                if (channel == kAxisDec) dec_survived_ = false;
                end_leg_locked(channel);
                limit_stop_unverified_[channel - 1].reset();
                return true;
            }
            lock.unlock();
            clock_.sleep_for(std::chrono::milliseconds(50));
            lock.lock();
            check_connected();
        }
        if (claim_lost_locked(claim)) {
            return false;  // lost in the last sleep (#3921): the axis still running is the newer command's
        }
        throw AlpacaException("Timed out waiting for axis " + std::to_string(channel) + " to stop");
    }

    // A ":J" that failed may still have started the axis: a board that had restarted answered "!4" (not initialized)
    // and ran RA at the tracking rate (EQM-35 Pro, open-astro#4009), and a lost reply says nothing. The caller
    // reports the start's own error, so a stop that fails too is only logged and noted in axis_unstopped_.
    void stop_after_failed_start_locked(int channel) {
        try {
            wire().stop_motion(channel);
        } catch (const std::exception& e) {
            axis_unstopped_[channel - 1] = true;
            ALPACA_LOG_ERROR("SkyWatcher",
                             "Axis " + std::to_string(channel) +
                                 " did not take a stop after a failed start; it may be moving: " + e.what());
        }
    }

    // Start speed-mode motion at a signed rate on one axis (assumes the caller
    // wants the axis re-commanded from stopped). A jog (MoveAxis, which
    // reads no position back) anchors the model before the stop drops
    // the old rate and again once the new one starts, so neither rate is
    // applied over the other's time.
    // Returns the command's claim on `channel`. `at_rest`, if given, is set once the stop-wait ended: a throw after it
    // is a refused start, not a stop that may have failed.
    util::MotionClaim start_speed_motion_locked(StateLock& lock, int channel, double signed_rate_deg_per_sec,
                                                bool jog = false, bool* at_rest = nullptr) {
        const Wire protocol = wire();
        util::MotionOwner::JogStart start;
        const util::MotionClaim claim = jog ? start.claim(motion_owner_, channel - 1) : claim_axis_locked(channel);
        if (jog) {
            advance_model_anchor_locked();
        }
        const bool kept = stop_axis_and_wait_locked(lock, channel, claim);
        if (!kept) {
            throw MotionSupersededError("Motion superseded before dispatch", motion_owner_.stop_reason(claim));
        }
        if (at_rest != nullptr) *at_rest = true;
        const bool fast = std::abs(signed_rate_deg_per_sec) > kFastModeThresholdDegPerSec;
        // Motion mode: '1' = speed slow, '3' = speed fast.
        // No hemisphere handling HERE: this is the mechanical layer, and a
        // signed axis rate means the same thing everywhere (AutoHome and
        // the goto deltas depend on that; MoveAxis maps its sky-referenced
        // rate onto it first, sky_move_axis_rate_locked()). The hemisphere's RA sense for tracking,
        // RightAscensionRate and East/West pulses is applied by the callers
        // through ra_axis_sign_locked() -- see effective_ra_rate_locked() and
        // the pointing-model comment. (#250 had removed a flip from this
        // function on the strength of the old model's reported RA; #432 put
        // the southern reversal back where the sky frame is built.)
        const double rate = signed_rate_deg_per_sec;
        protocol.set_motion_mode(channel, fast ? '3' : '1', direction_char(rate));
        protocol.set_step_period(channel, step_period_for_locked(channel, rate, fast));
        try {
            protocol.start_motion(channel);
        } catch (...) {
            stop_after_failed_start_locked(channel);
            throw;
        }
        if (channel == kAxisDec) dec_stop_.reset();  // Dec stopped, and moves for this command now
        if (jog) {
            start.confirm();
            advance_model_anchor_locked();
        }
        set_commanded_rate_locked(channel - 1, rate);
        return claim;
    }

    // Stop-and-restart RA at the drive rate, re-deriving the rate after every
    // unlock. start_speed_motion_locked() releases `mutex_` while it waits for
    // the stop, and a pulse holding the RA axis makes set_site_latitude() skip
    // it, so an equator crossing inside that wait would otherwise leave RA
    // latched in the old hemisphere's direction. Bounded: each pass needs a
    // further crossing to repeat. Returns the rate actually applied.
    double restart_ra_in_current_direction_locked(StateLock& lock) {
        constexpr int kMaxPasses = 4;
        double applied = effective_ra_rate_locked();
        for (int pass = 0; pass < kMaxPasses; ++pass) {
            applied = effective_ra_rate_locked();
            start_speed_motion_locked(lock, kAxisRa, applied);
            if ((effective_ra_rate_locked() > 0.0) == (cmd_axis_rate_deg_s_[0] > 0.0)) {
                break;
            }
        }
        return applied;
    }

    // Base drive rate for the selected ASCOM DriveRate.
    double base_tracking_rate_locked() const {
        switch (tracking_rate_) {
            case 1:
                return kLunarDegPerSec;
            case 2:
                return kSolarDegPerSec;
            default:
                return kSiderealDegPerSec;
        }
    }

    // RA drive rate with the RightAscensionRate offset folded in, as a SIGNED
    // AXIS rate. Positive offset = RA increasing = the axis advancing SLOWER
    // in the tracking direction (RA = LST - HA) -> subtract, then apply the
    // hemisphere's axis sense so the sky hour angle increases (south of the
    // equator tracking runs the counts DOWN).
    double effective_ra_rate_locked() const {
        return ra_axis_sign_locked() *
               (base_tracking_rate_locked() - ra_rate_sec_per_sidereal_sec_ * kRaRateSecondsToDegPerSec);
    }

    // Slowest achievable slow-mode rate (":I" clamps at 0xFFFFFF): ~0.26
    // arcsec/s on the Wave 100i. Sub-floor Dec offsets are duty-cycled.
    double slow_mode_floor_rate_locked(int channel) const {
        const AxisParameters& params = axis_params_[channel - 1];
        return static_cast<double>(params.timer_frequency) * 360.0 /
               (static_cast<double>(params.counts_per_revolution) * static_cast<double>(kCountsMask));
    }

    // Start/stop/duty the Dec-axis offset motion for DeclinationRate. Sign:
    // dec = 90 - a2 on the east-pointing branch (a2 >= 0) -> +Dec is NEGATIVE
    // axis motion there (ConformU 4.5 measured-rate confirmed). That is the
    // NORTHERN-hemisphere formula: compute_ra_dec_locked() negates dec below
    // the equator (dec_sky = -(90 - a2) = a2 - 90 on the same branch), which
    // flips the sign of d(dec_sky)/d(a2) as well. The plain `a2 >= 0` rule
    // never consulted hemisphere_south_locked(), so south of the equator it
    // drove the axis backwards on BOTH branches -- the same class of bug
    // already found and fixed for RA tracking (48afe0d,
    // start_speed_motion_locked). Found by static review 2026-09-06 and
    // pinned by a loopback regression that asserts the driver's own reported
    // Dec rises under +DeclinationRate / a North pulse; not yet measured on
    // hardware below the equator (a guiding session or plate-solved drift
    // run would do it). XOR-ing the branch test with the hemisphere is the
    // full fix: MoveAxis, which then applied no sign transform at all (since #297 it does), is the
    // hardware-observed reference for which way a raw axis rate moves reported Dec
    // (.github/instructions/skywatcher.instructions.md, EQM-35 Pro at a southern site). The sign is evaluated once
    // at (re)apply time and held: it is NOT re-evaluated as this offset's own motion carries the axis across the branch
    // boundary (a2 through 0). This was tracked as a bug for a while (open-astro#255, deferred from #214) and even
    // implemented -- and the "fix" made the axis reverse and oscillate right at the crossing, breaking the
    // "DeclinationRate drives Dec with the east-branch sign" loopback test, which asserts a HELD sign for exactly this
    // case. a2 = 0 is the celestial pole in this driver's convention (dec = 90 at a2 = 0 on both branches): continuing
    // a raw axis motion through it necessarily produces a real cusp in reported Dec (it rises to 90 then falls), on any
    // correctly-behaving mount -- confirmed on hardware during the EQM-35 Pro bring-up ("at a2 = 0, reported Dec rises
    // for EITHER mechanical direction", see .github/instructions/skywatcher.instructions.md). Holding the sign is what
    // produces that correct cusp; dynamically flipping it to keep reported
    // Dec monotonic would be fighting the mount's own geometry. Closed as
    // not a bug: see open-astro#255 for the full derivation. Every real
    // re-apply trigger (goto completion, sync, pulse end, MoveAxis stop,
    // tracking toggle, a rate write) already re-reads the axis position
    // fresh, which is the only case that ever needed covering.
    void apply_dec_rate_offset_locked(StateLock& lock, bool defer_motion = false) {
        dec_write_.reset();
        try {
            run_dec_rate_offset_locked(lock, defer_motion);
        } catch (const MotionSupersededError&) {
            throw;  // the command that took Dec owns the flag
        } catch (...) {
            // #4048: the offset is missing (dec_offset_missing_locked()), and Dec may still move: a stop is owed.
            if (connected_) {
                dec_offset_running_ = false;
                dec_stop_ = motion_owner_.observe(axis_bit(kAxisDec));
            }
            throw;
        }
    }
    void run_dec_rate_offset_locked(StateLock& lock, bool defer_motion) {
        double rate = dec_rate_arcsec_per_sec_ / 3600.0;
        if (rate == 0.0) {
            dec_duty_rate_deg_s_ = 0.0;
            if ((dec_offset_running_ || dec_stop_) && !defer_motion) {
                stop_dec_offset_locked(lock);
            } else {
                dec_offset_running_ = false;
            }
            return;
        }
        refresh_position_cache_locked(false);
        if ((branch_from_axis_locked(cached_dec_axis_deg_) > 0) != hemisphere_south_locked()) {
            rate = -rate;
        }
        // Rates within kSlowModeFloorPad of the floor still duty-cycle: an
        // ":I" value pinned at 0xFFFFFF cannot resolve them continuously.
        double floor_rate = slow_mode_floor_rate_locked(kAxisDec) * kSlowModeFloorPad;
        if (std::abs(rate) >= floor_rate) {
            dec_duty_rate_deg_s_ = 0.0;
            if (defer_motion) {
                // Continuous motion starts when the busy operation's restore
                // path re-applies (restore_tracking_after_slew_/pulse end/
                // MoveAxis stop all funnel through here without defer).
                dec_offset_running_ = false;
                return;
            }
            // Before the stop-wait: a Tracking=false that lands in it takes Dec from this start (#4048).
            dec_offset_running_ = true;
            start_speed_motion_locked(lock, kAxisDec, rate);
        } else {
            if ((dec_offset_running_ || dec_stop_) && !defer_motion) {
                const util::MotionClaim claim = claim_axis_locked(kAxisDec);
                if (!stop_axis_and_wait_locked(lock, kAxisDec, claim)) {
                    // Lost in the stop-wait: the command that took Dec (a MoveAxis, say) dead-reckons its own
                    // rate, which this stale one must not replace (#2431 review). Its end re-applies the offset.
                    // dec_offset_running_ stays true, unlike the zero branch above: the new owner's end re-applies
                    // the offset through here, and with the flag set it stops the axis first.
                    return;
                }
            }
            dec_duty_rate_deg_s_ = rate;
            if (defer_motion) {
                // The duty worker's go-gate idles until the axes are free;
                // do not touch cmd_axis_rate_deg_s_ mid-goto.
                dec_offset_running_ = false;
                return;
            }
            set_commanded_rate_locked(1, rate);  // dead-reckon the requested average
        }
        dec_offset_running_ = true;
    }

    // Duty-cycle worker for sub-floor Dec rates: floor-rate bursts sized to
    // the requested average. Exits when the duty rate returns to zero; idles
    // while tracking is off or a slew/park/home owns the axes.
    // Duty-cycle worker for sub-floor offset rates on EITHER axis: floor-rate
    // bursts sized so the average matches the requested rate, one interleaved
    // state machine per axis on a 50 ms tick (the axes' bursts overlap freely
    // — a near-stationary satellite can need both at once). Exits when both
    // duty rates return to zero; idles an axis while tracking is off or a
    // slew/park/home/pulse/manual motion owns the axes.
    void duty_loop(util::OperationContext& ctx) {
        constexpr auto kDutyPeriod = std::chrono::milliseconds(3000);
        struct AxisDuty {
            bool bursting = false;
            util::MotionClaim claim;
            double rate = 0.0;  // the duty rate this burst was sized for
            std::chrono::steady_clock::time_point burst_end{};
            std::chrono::steady_clock::time_point next_start = std::chrono::steady_clock::time_point::min();
        };
        AxisDuty ax[2];
        // Ownership is judged PER AXIS: a goto/park/home owns both axes, a pulse or manual MoveAxis owns only its own,
        // a MoveAxis from its claim on (#4048).
        const auto same_axis_owner_locked = [this](int i) {
            return goto_in_progress_ || parking_ || homing_ || slewing_cached_ || manual_axis_slewing_[i] ||
                   motion_owner_.jogging(i) || pulse_axis_active_[i];
        };
        {
            // The RA burst an earlier body left to a Tracking write (#4070): it is over, and the first tick below
            // stops RA if that write did not.
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (const auto left = std::exchange(ra_burst_left_, std::nullopt)) {
                ax[0].bursting = true;
                ax[0].claim = *left;
                ax[0].rate = ra_duty_rate_deg_s_;
                ax[0].burst_end = std::chrono::steady_clock::time_point::min();
            }
        }
        while (ctx.stop_reason() == util::StopReason::None) {
            bool any_rate = false;
            try {
                StateLock lock(lock_gate_);
                for (int i = 0; i < 2; ++i) {
                    const int channel = i + 1;
                    double rate = duty_rate_locked(channel);
                    if (rate != 0.0) {
                        any_rate = true;
                    }
                    auto now = clock_.now();
                    if (ax[i].bursting) {
                        if (rate == ax[i].rate && now < ax[i].burst_end) {
                            continue;
                        }
                        // A lost claim with no same-axis owner (a Tracking
                        // or rate write that re-commanded the axis) means the
                        // burst still runs and must be stopped (with a fresh
                        // claim) rather than left creeping at the floor rate.
                        const bool same_axis_owner = same_axis_owner_locked(i);
                        const bool lost = claim_lost_locked(ax[i].claim);
                        if (rate == 0.0 || (lost && same_axis_owner)) {
                            // Zeroed by its owner, or a same-axis command took
                            // the axis: nothing left for this burst to stop.
                            ax[i].bursting = false;
                        } else if ((!lost && same_axis_owner) || (lost && tracking_write_waits_locked())) {
                            // Same-axis operation is dispatching this tick;
                            // it will supersede momentarily. Retry. The same
                            // while a Tracking write waits for the stop it
                            // sent (#4034, #4048): a fresh claim would end
                            // that wait. If that stop fails, the tick after it
                            // stops the burst below.
                        } else {
                            util::MotionClaim stop_claim = ax[i].claim;
                            if (lost) {
                                stop_claim = claim_axis_locked(channel);  // lost to no same-axis owner: still ours
                            }
                            // A command that took the axis in the stop-wait owns its commanded rate.
                            if (stop_axis_and_wait_locked(lock, channel, stop_claim) &&
                                duty_rate_locked(channel) == ax[i].rate) {
                                set_commanded_rate_locked(i, ax[i].rate);  // still the average rate
                            }
                            ax[i].bursting = false;
                        }
                    } else if (rate != 0.0 && now >= ax[i].next_start && connected_ && tracking_ &&
                               !tracking_write_waits_locked() && !axes_busy_locked() &&
                               !tracking_restart_pending_locked() && !link_faulted_locked()) {
                        // open-astro#882: a burst is a motion command the
                        // driver sends by itself, so no burst STARTS while the
                        // link is faulted or the board restarted. next_start is
                        // left alone: the first tick after the latch clears
                        // starts one. The burst END above is not gated: an axis
                        // left running at the floor rate is worse than a stop
                        // that times out, so a burst running when the link
                        // faults resends its stop (one ':K' per tick) until the
                        // stop lands.
                        // tracking_restart_pending_locked() is in this gate and NOT in
                        // axes_busy_locked() on purpose: a burst START here
                        // would claim RA under the post-slew
                        // rate check's supersession guard and make it skip,
                        // while a rate SETTER in the same window must go
                        // through. The burst END above is not gated: a burst
                        // already running when the restore began still stops
                        // with a fresh claim, and the rate check then
                        // logs a skip that names a newer motion command. It
                        // is visible in the log, not closed.
                        // ~140 ms stop-landing overrun measured on hardware;
                        // shorten the wait so the physical on-duration matches
                        // the duty fraction. The RAW floor is correct here
                        // (the burst physically runs at it); rates inside the
                        // kSlowModeFloorPad margin just compute an on-time
                        // near/above the period and become continuous.
                        double floor_rate = slow_mode_floor_rate_locked(channel);
                        auto on_time = std::chrono::milliseconds(
                            std::clamp(static_cast<int>(3000.0 * std::abs(rate) / floor_rate) - 140, 50, 3000));
                        ax[i].claim = start_speed_motion_locked(lock, channel, rate > 0.0 ? floor_rate : -floor_rate);
                        ax[i].rate = rate;
                        ax[i].bursting = true;
                        ax[i].burst_end = clock_.now() + on_time;
                        ax[i].next_start = clock_.now() + kDutyPeriod;
                        set_commanded_rate_locked(i, rate);
                    }
                }
            } catch (...) {  // NOLINT(bugprone-empty-catch): the next tick re-evaluates
                // Superseded or transport hiccup; next tick re-evaluates.
            }
            if (!any_rate) {
                break;
            }
            if (!ctx.wait_for(std::chrono::milliseconds(50))) {
                break;
            }
        }
        // Never leave an axis creeping on exit. A zeroed duty rate means
        // whoever cleared it already stopped the axis; only a cancel with the
        // rate still set (disconnect mid-burst) needs the safety stop. No
        // body is ever superseded: start_duty_worker() joins the old body
        // before it starts a new one, under duty_transition_mutex_.
        seams_.duty_before_exit_stop();
        try {
            StateLock lock(lock_gate_);
            for (int channel = 1; channel <= 2; ++channel) {
                // Not RA while a Tracking write waits for the stop it sent there: a claim would end that wait (#4034).
                const bool stop_owned = channel == kAxisRa && tracking_write_waits_locked();
                if (stop_owned && ax[0].bursting) {
                    ra_burst_left_ = ax[0].claim;  // the next body stops RA if that write does not (#4070)
                }
                // Nor an axis that a MoveAxis, a pulse or a slew took from the burst: the claim would end it (#4048).
                const AxisDuty& duty = ax[channel - 1];
                const bool taken =
                    same_axis_owner_locked(channel - 1) && (!duty.bursting || claim_lost_locked(duty.claim));
                if (duty_rate_locked(channel) != 0.0 && connected_ && !stop_owned && !taken) {
                    const util::MotionClaim claim = claim_axis_locked(channel);
                    static_cast<void>(stop_axis_and_wait_locked(lock, channel, claim));
                }
            }
        } catch (...) {  // NOLINT(bugprone-empty-catch): best-effort exit stop
        }
    }

    double duty_rate_locked(int channel) const {
        return channel == kAxisRa ? ra_duty_rate_deg_s_ : dec_duty_rate_deg_s_;
    }

    // Re-command the RA axis after a rate change. In-place step-period writes
    // are only legal while the direction is unchanged; a sign flip (or a
    // stopped/reversed axis) needs a full stop-and-restart.
    // Drive the RA axis at the current effective rate, handling all three
    // regimes: continuous speed motion at/above the slow-mode floor, a
    // duty-cycled sub-floor rate (":I" clamps at 0xFFFFFF — issuing a
    // sub-floor rate directly would silently creep at the floor rate), and
    // an exact zero (offset cancels the drive: the axis must STOP, not
    // creep). The duty worker must be running when this sets a duty rate —
    // callers check duty rates after and start it outside the mutex.
    // False when a newer command took RA in the stop-wait of a duty or zero rate; a continuous rate throws
    // MotionSupersededError then. `at_rest` as for start_speed_motion_locked().
    bool apply_ra_drive_locked(StateLock& lock, bool* at_rest = nullptr) {
        double eff = effective_ra_rate_locked();
        double floor_rate = slow_mode_floor_rate_locked(kAxisRa) * kSlowModeFloorPad;
        if (std::abs(eff) >= floor_rate) {
            ra_duty_rate_deg_s_ = 0.0;
            start_speed_motion_locked(lock, kAxisRa, eff, /*jog=*/false, at_rest);
            return true;
        }
        const util::MotionClaim claim = claim_axis_locked(kAxisRa);
        if (!stop_axis_and_wait_locked(lock, kAxisRa, claim)) {
            return false;  // a command that took RA in the stop-wait owns its rate and model (#2431 review)
        }
        ra_duty_rate_deg_s_ = eff;  // 0.0 = stay stopped; else the worker bursts
        set_commanded_rate_locked(0, eff);
        return true;
    }

    // True when the RA drive is not a continuous slow-mode rate: a duty rate is armed (a RightAscensionRate or
    // SiteLatitude write pre-arms it while a pulse owns RA, and starts the worker), or the effective rate is under
    // the floor or zero. A pulse-end restore then has to go through apply_ra_drive_locked(): writing the rate with
    // ":I" clamps it at the floor and leaves RA tracking at the wrong rate (open-astro#1720).
    bool ra_drive_needs_duty_locked() const {
        return ra_duty_rate_deg_s_ != 0.0 ||
               std::abs(effective_ra_rate_locked()) < slow_mode_floor_rate_locked(kAxisRa) * kSlowModeFloorPad;
    }

    void apply_ra_tracking_rate_locked(StateLock& lock, double previous_effective) {
        double eff = effective_ra_rate_locked();
        double floor_rate = slow_mode_floor_rate_locked(kAxisRa) * kSlowModeFloorPad;
        // An axis that a goto left stopped (#3903) has no rate to change in place: it is started.
        if (cmd_axis_rate_deg_s_[0] != 0.0 && std::abs(eff) >= floor_rate &&
            std::abs(previous_effective) >= floor_rate && (eff > 0.0) == (previous_effective > 0.0)) {
            // Same direction, both continuous: change the step period in
            // place — the axis never stops. ":J" kick for the same reason
            // as the PulseGuide live-rate change (see
            // verify_live_rate_or_rekick): a bare ":I" here is not always
            // enough on some firmware (EQM-35 Pro), except on boards where
            // live_rate_change_needs_relatch() is false (the EQ-AL55i Pro),
            // which apply a bare ":I" and skip the kick. The sampled rate-applied check cannot
            // run here (synchronous under mutex_ from a property setter, and
            // it needs an unlocked ~450 ms window), so it runs as a one-shot
            // background task instead.
            if (eff == previous_effective) {
                // Nothing changed: no write, no blocking ":J" round-trip under
                // mutex_ (#249 review) -- and deliberately NO reap either: a
                // check still in flight for this very rate is still valid.
                // set_tracking_rate() has no idempotent-rewrite guard of its
                // own, so a client re-asserting the same TrackingRate lands
                // here mid-check; reaping it with nothing to replace it would
                // silently drop the one chance to catch a stalled ":I" (#258
                // review).
                return;
            }
            // A check still sampling an OLDER rate change would resend that
            // rate over this one; this write supersedes it (see
            // cancel_rate_verify_locked for why cancelling under mutex_ is
            // safe).
            cancel_rate_verify_locked();
            const Wire protocol = wire();
            protocol.set_step_period(kAxisRa, tracking_step_period_for(eff));
            if (live_rate_relatch_) {  // open-astro#666: see live_rate_change_needs_relatch()
                protocol.start_motion(kAxisRa);
            }
            set_commanded_rate_locked(0, eff);  // keep dead reckoning on the new rate
            spawn_rate_verify_task_locked(lock, previous_effective, eff);
        } else {
            // Stop-and-restart path: the axis is about to stop, so any
            // pending check must go first (its resend would restart it).
            cancel_rate_verify_locked();
            // Before the write takes the drive: a Dec jog that ended a goto starts RA at its end (#3903).
            const bool jog_owes_ra =
                cmd_axis_rate_deg_s_[0] == 0.0 && (manual_axis_slewing_[1] || motion_owner_.jogging(1));
            bool at_rest = false;
            try {
                // RA is at rest in that wait because of this write: the end of a Dec jog there must not read the drive
                // as lost and turn Tracking off over an RA that starts next (#3903).
                const PendingWrite drive(ra_drive_pending_);
                apply_ra_drive_locked(lock, &at_rest);
            } catch (const MotionSupersededError&) {
                throw;  // the command that took RA owns the state
            } catch (...) {
                note_failed_ra_restart_locked(lock, at_rest, jog_owes_ra);
                throw;
            }
        }
    }

    // A rate write stopped RA and did not start it again (#4388). The write reports its own error, so Slewing raises
    // nothing. Tracking must not go on reading true over RA at rest, where the next Tracking=true does nothing.
    void note_failed_ra_restart_locked(StateLock& lock, bool at_rest, bool jog_owes_ra) {
        // A pulse that has RA reports the failure itself (#4328). A Dec jog that owes the start of RA keeps Tracking
        // on, because it starts RA at its end. Not one that ended while the write waited for RA: it left RA to the
        // write.
        const bool dec_jog = manual_axis_slewing_[1] || motion_owner_.jogging(1);
        if (!connected_ || axis_busy_locked(kAxisRa) || (jog_owes_ra && dec_jog)) {
            return;
        }
        if (at_rest && !axis_unstopped_[0]) {
            static_cast<void>(drop_lost_tracking_locked(lock));  // logs a stop of Dec that fails, which stays owed
        } else if (ra_duty_rate_deg_s_ == 0.0) {
            // The stop itself failed, so RA may still turn: Tracking reads true until a poll shows RA at rest. Not over
            // an armed duty rate, because the duty worker drives RA on and RA rests between its bursts. A write from a
            // duty rate to a continuous rate has already cleared the duty rate (apply_ra_drive_locked()).
            ra_stop_ = RaStop{motion_owner_.observe(axis_bit(kAxisRa)), clock_.now(), /*owes_tracking=*/false};
        }
    }

    // Tracking as a client reads it. A stop of RA that nobody saw the end of (ra_stop_) leaves tracking_ true. Once
    // a poll measured after that stop shows the RA axis stopped, the stop did land:
    // Tracking must not read true for a stopped axis. Served from the polled
    // frame, never the board (decision 0010). Only while that stop still owns
    // RA: a newer motion command (its claim on RA) or a pulse, slew or
    // tracking restore holding RA stopped took the axis over, and settling
    // then would end the limit guard while a slew is set to restore tracking.
    // Not while a DeclinationRate offset runs, because it ends with Tracking=false (#4388). An offset whose own stop
    // is owed (dec_stop_) does not run by the driver's will, and Tracking=false stops Dec then whatever Tracking reads.
    bool read_tracking_locked() const {
        const std::optional<RaStop> stop = ra_stop_;
        if (!tracking_ || !stop || claim_lost_locked(stop->claim) || axis_busy_locked(kAxisRa) ||
            tracking_restart_pending_locked() || (dec_offset_running_ && !dec_stop_)) {
            return tracking_;
        }
        const auto reading = snapshot_.read();
        bool at_rest = stop->at_rest;  // holds over a frame that a later write (a stop of Dec) has made stale
        if (reading && reading->measured_at > stop->since && reading->value.status_current) {
            at_rest = !reading->value.ra_running;
            ra_stop_->at_rest = at_rest;
        }
        if (!at_rest) {
            return true;
        }
        if (!stop->owes_tracking) {
            tracking_ = false;
            ra_stop_.reset();
            restore_tracking_after_slew_ = false;  // no restore without tracking_ (restore_tracking_after_slew_locked)
        }
        return false;
    }

    // True while the axis of ra_stop_ is still that stop's.
    bool ra_stop_held_locked() const { return ra_stop_ && !claim_lost_locked(ra_stop_->claim); }

    // True while a goto, Park or FindHome still owns RA: no jog has taken an axis from it, no AbortSlew has stopped it
    // (its body may still be ending), and it has not landed.
    bool goto_drives_ra_locked() const { return motion_owner_.slew_owns_axes() && !restoring_tracking_; }

    // Tracking written during a goto (open-astro#3903). RA is the goto's until it lands, so the write sends nothing:
    // it sets what the landing leaves, tracking or a stopped RA axis, and the goto reaches its target either way. A
    // Park and a FindHome leave RA stopped, so Tracking=false is all they take (#4048).
    void set_tracking_during_goto_locked(StateLock& lock, bool tracking) {
        ra_stop_.reset();
        restore_tracking_after_slew_ = tracking;
        tracking_ = tracking;
        if (tracking) {
            // Arm the sub-floor rates for the duty worker the caller starts; it idles until the goto has landed.
            const double eff = effective_ra_rate_locked();
            ra_duty_rate_deg_s_ = ra_drive_needs_duty_locked() ? eff : 0.0;
            apply_dec_rate_offset_locked(lock, /*defer_motion=*/true);
        } else {
            ra_duty_rate_deg_s_ = 0.0;
            dec_duty_rate_deg_s_ = 0.0;
        }
    }

    // A background tracking restore threw (open-astro#3903): Tracking reads false when RA is left stopped (a restore
    // that failed on the Dec offset has RA running), and Slewing raises why until the next motion command. A restore
    // that a newer command overtook leaves both to that command.
    void fail_tracking_restore_locked(StateLock& lock, const char* what, const std::exception& e) {
        const std::string error = std::string(what) + e.what();
        ALPACA_LOG_WARN("SkyWatcher", error);
        if (!connected_ || dynamic_cast<const MotionSupersededError*>(&e) != nullptr || axis_busy_locked(kAxisRa)) {
            return;
        }
        last_slew_error_ = error;
        if (cmd_axis_rate_deg_s_[0] == 0.0) {
            const auto epoch = slew_error_epoch_;
            const std::string dec_error = drop_lost_tracking_locked(lock);
            // Not over a command that came while the locks were released.
            if (!dec_error.empty() && slew_error_epoch_ == epoch) last_slew_error_ += "; " + dec_error;
        }
    }

    // A jog or a pulse has Dec, or waits for it: its own end re-applies the DeclinationRate offset, or does not once
    // Tracking is off (#3903, #4048).
    bool dec_taken_locked() const {
        return manual_axis_slewing_[1] || pulse_axis_active_[1] || motion_owner_.jogging(1);
    }

    // The DeclinationRate offset ends with Tracking.
    void end_dec_offset_locked(StateLock& lock) {
        if (dec_taken_locked()) {
            dec_offset_running_ = false;
        } else if (dec_offset_running_ || dec_stop_) {
            stop_dec_offset_locked(lock);
        }
    }

    // A failed AbortSlew or slew has stopped Dec, although RA took no stop, and nothing starts the DeclinationRate
    // offset again. Its flag would hold Tracking true over a mount at rest (read_tracking_locked()). The stop stays
    // owed (dec_stop_), as after a failed start: a Dec that answers it may run on (#2407), and Tracking=false or
    // DeclinationRate=0 must stop it then. An offset under the slow-mode floor runs on while Tracking stays true (not
    // after a slew, #4395): the duty worker sends its next burst, and Tracking=false must still stop that.
    void end_stopped_dec_offset_locked() {
        if (!dec_offset_running_ || dec_duty_rate_deg_s_ != 0.0) return;
        dec_stop_ = motion_owner_.observe(axis_bit(kAxisDec));
        dec_offset_running_ = false;
        set_commanded_rate_locked(1, 0.0);
    }

    // RA is at rest and nothing starts it again, so Tracking goes off, and the DeclinationRate offset with it (#3903).
    // Never throws: a stop of Dec that fails stays owed (dec_stop_), and the text says why. Waits for Dec with the
    // locks released, so the caller reads its state again after it.
    std::string drop_lost_tracking_locked(StateLock& lock) {
        tracking_ = false;
        ra_duty_rate_deg_s_ = 0.0;
        dec_duty_rate_deg_s_ = 0.0;
        try {
            end_dec_offset_locked(lock);
        } catch (const MotionSupersededError& e) {
            ALPACA_LOG_DEBUG("SkyWatcher", e.what());  // a newer command has Dec
        } catch (const std::exception& e) {
            const std::string error = std::string("failed to stop the DeclinationRate offset: ") + e.what();
            ALPACA_LOG_WARN("SkyWatcher", "Tracking is off: " + error);
            return error;
        }
        return {};
    }

    // Counts a Tracking write in `writes` for the life of the object, under mutex_.
    struct PendingWrite {
        explicit PendingWrite(int& writes, bool counts = true) : depth(writes), step(counts ? 1 : 0) { depth += step; }
        PendingWrite(const PendingWrite&) = delete;
        PendingWrite& operator=(const PendingWrite&) = delete;
        ~PendingWrite() { depth -= step; }
        int& depth;
        const int step;
    };

    // True while a DeclinationRate offset moves Dec, or may still move it, with no jog, pulse or slew on it.
    bool dec_offset_moves_locked() const {
        return ((dec_offset_running_ && cmd_axis_rate_deg_s_[1] != 0.0) || dec_stop_) && !axis_busy_locked(kAxisDec);
    }

    // True when Tracking is on and the DeclinationRate offset does not run, although no other command has Dec or is on
    // its way to start it: the board refused it (#4048). A start that still waits for Dec has set the flag.
    bool dec_offset_missing_locked() const {
        return dec_offset_lost_locked() && !tracking_write_waits_locked() && !tracking_restart_pending_locked();
    }

    // The same without a look at the writes and restores that may be on their way to start it.
    bool dec_offset_lost_locked() const {
        return tracking_effectively_on_locked() && dec_rate_arcsec_per_sec_ != 0.0 && !dec_offset_running_ &&
               !axis_busy_locked(kAxisDec);
    }

    // Starts the DeclinationRate offset for a Tracking=true. A command that takes Dec in the wait owns the offset from
    // then on, and RA tracks.
    void start_dec_offset_locked(StateLock& lock, bool defer_motion) {
        try {
            apply_dec_rate_offset_locked(lock, defer_motion);
        } catch (const MotionSupersededError& e) {
            ALPACA_LOG_DEBUG("SkyWatcher", std::string("Dec rate offset not started: ") + e.what());
        }
    }

    // #3903: a newer command took RA from a tracking restart. RA is that command's, but it does not know of Dec, so the
    // restart still starts the DeclinationRate offset that it owes, while Dec is its own. `dec`: Dec as the restart
    // found it.
    void start_owed_dec_offset_locked(StateLock& lock, const util::MotionClaim& dec) {
        const util::MotionClaim& watch = slew_claim_ ? *slew_claim_ : dec;
        if (!connected_ || link_faulted_locked() || (held_axes_locked(watch) & axis_bit(kAxisDec)) == 0) {
            return;
        }
        // The restart of a landed goto. Inside the slew a claim takes both axes, and RA from the newer command with
        // them; and an RA MoveAxis may have noted Dec as a leg that still runs (leftover_).
        struct ClaimOneAxis {
            util::MotionClaim* const slew = std::exchange(slew_claim_, nullptr);
            ~ClaimOneAxis() { slew_claim_ = slew; }
        } const claim_one_axis;
        if (claim_one_axis.slew && leftover_axes_locked() == axis_bit(kAxisDec)) leftover_.reset();
        if (!dec_offset_lost_locked()) return;
        try {
            start_dec_offset_locked(lock, /*defer_motion=*/false);
        } catch (const std::exception& e) {
            // Not thrown: the caller reports that RA went to the newer command, and must not take RA for lost. The
            // offset is missing now, so the same DeclinationRate again starts it.
            ALPACA_LOG_WARN("SkyWatcher", std::string("Dec rate offset not started: ") + e.what());
        }
    }

    // #4048: a write changed what the DeclinationRate offset does, and Dec was not told: a Tracking=false waited for
    // RA, or the RA part of the write failed. Tracking stays on after that failure, so Dec gets the new rate, unless a
    // newer command took Dec and applies the rate at its own end. Keeps dec_write_ while another Tracking=false waits.
    // Never throws: the caller has an error of its own to report, and an offset that Dec refused is missing
    // (dec_offset_missing_locked()). The caller starts the duty worker for a rate under the floor.
    void apply_dec_write_locked(StateLock& lock) {
        if (!dec_write_ || !connected_ || link_faulted_locked() || !tracking_effectively_on_locked() ||
            held_axes_locked(*dec_write_) == 0) {
            return;
        }
        try {
            apply_dec_rate_offset_locked(lock, /*defer_motion=*/axis_busy_locked(kAxisDec));
        } catch (const MotionSupersededError& e) {
            ALPACA_LOG_DEBUG("SkyWatcher", std::string("Dec rate offset not applied: ") + e.what());
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("SkyWatcher", std::string("Dec rate offset not applied: ") + e.what());
        }
    }

    // True while the RA drive or a DeclinationRate offset moves an axis: the offset can outlive Tracking (#4048).
    bool drive_moves_locked() const { return tracking_ || dec_offset_moves_locked(); }

    // Stops the DeclinationRate offset. A stop that throws stays owed (dec_stop_), whatever Tracking reads. A stop that
    // lost Dec leaves it to the newer command, but reports no success over a newer stop that is still owed.
    void stop_dec_offset_locked(StateLock& lock) {
        const util::MotionClaim claim = claim_axis_locked(kAxisDec);
        dec_stop_ = claim;
        if (stop_axis_and_wait_locked(lock, kAxisDec, claim)) {
            dec_stop_.reset();
            dec_offset_running_ = false;  // not when it lost Dec: a newer start has set the flag (#4048)
        } else if (dec_stop_ && !claim_lost_locked(*dec_stop_)) {
            throw MotionSupersededError("Stop of the DeclinationRate offset superseded by a concurrent command",
                                        motion_owner_.stop_reason(claim));
        }
        invalidate_position_cache_locked(false);
    }

    // #4048: a client's Tracking=true takes the mount from a FindHome. The FindHome ends here, as AbortSlew ends one
    // (open-astro#2604): the axes that no jog has are stopped and homing_ is down before its body wakes, so the body
    // sends nothing under the newer command. A stop that throws leaves the FindHome the mount. The caller counts in
    // tracking_on_pending_, so that a Tracking=false in the gap of the stop check takes RA.
    void end_find_home_locked(StateLock& lock) {
        const bool drives = goto_drives_ra_locked();
        if (!drives && motion_owner_.slew_running()) {
            return;  // a failed AbortSlew has cancelled it: its body ends as stopped, and spares RA (#4018)
        }
        std::uint8_t stopped = util::MotionOwner::kBothAxes;
        if (drives) {
            wire().stop_both(&Wire::instant_stop);
        } else {
            // A jog keeps its own axis, and a Sync that failed took both axes but may not have stopped them.
            for (const int channel : {kAxisRa, kAxisDec}) {
                if (manual_axis_slewing_[channel - 1] || motion_owner_.jogging(channel - 1)) {
                    stopped &= static_cast<std::uint8_t>(~axis_bit(channel));
                } else {
                    wire().instant_stop(channel);
                }
            }
        }
        motion_owner_.cancel_keep_jogs(stopped);
        slew_.cancel();
        homing_ = false;
        tracking_ = false;
        set_slewing_cached_false_locked();
        slew_hold_.clear();
        invalidate_position_cache_locked(false);
        last_slew_error_ = "FindHome failed: another motion command took the mount";
        ALPACA_LOG_INFO("SkyWatcher", last_slew_error_);
        if ((stopped & axis_bit(kAxisDec)) == 0) {
            return;
        }
        // Nobody else sees Dec come to rest. The caller takes RA next.
        const util::MotionClaim ra = motion_owner_.observe(axis_bit(kAxisRa));
        start_stop_check(lock, axis_bit(kAxisDec));
        check_connected();
        if (claim_lost_locked(ra)) {
            throw MotionSupersededError("Tracking change superseded by a concurrent motion command",
                                        motion_owner_.stop_reason(ra));
        }
    }

    void set_tracking_locked(StateLock& lock, bool tracking) {
        // Tracking off stops the RA axis: a pending rate-applied check must
        // not resend its ":I"+":J" into the stopped axis and restart it.
        cancel_rate_verify_locked();
        ra_stop_.reset();
        // #4048, one rule for every wait below: a flag is written under the lock hold in which the wait for its own
        // axis ended with the claim still held, never later. So the command that took the axis last has written it.
        if (tracking) {
            // To the end, the wait for Dec included: an RA jog that ends without a restore there writes tracking_
            // false, and a Tracking=false must still end the offset that starts after it.
            const PendingWrite pending(tracking_on_pending_);
            const util::MotionClaim dec = motion_owner_.observe(axis_bit(kAxisDec));
            try {
                const PendingWrite drive(ra_drive_pending_);
                // Track: RA axis in the direction of increasing SKY hour angle
                // (increasing counts north of the equator, decreasing south of
                // it -- effective_ra_rate_locked() carries the sign) at the
                // selected drive rate plus any RightAscensionRate offset.
                if (!apply_ra_drive_locked(lock)) {
                    throw MotionSupersededError("Tracking change superseded by a concurrent motion command",
                                                util::StopReason::Superseded);
                }
            } catch (const MotionSupersededError&) {
                start_owed_dec_offset_locked(lock, dec);
                throw;
            } catch (...) {
                // A restart that failed (a Sync's, say) has stopped RA, with tracking_ still true.
                ra_stop_ = RaStop{motion_owner_.observe(axis_bit(kAxisRa)), clock_.now(), /*owes_tracking=*/false};
                throw;
            }
            tracking_ = true;
            end_overtaken_ra_jog_locked();
            start_dec_offset_locked(lock, /*defer_motion=*/dec_taken_locked());
        } else {
            const util::MotionClaim claim = claim_axis_locked(kAxisRa);
            const bool drives = tracking_ || ra_drive_pending_ > 0;  // else RA rests, whatever becomes of its stop
            bool stopped = false;
            try {
                const PendingWrite pending(tracking_off_pending_);
                const PendingWrite drive(ra_drive_pending_, drives);
                stopped = stop_axis_and_wait_locked(lock, kAxisRa, claim);
            } catch (...) {
                // The ":K" went out and the commanded rate is already zero, but
                // the stop was not confirmed: Tracking reads true while
                // the axis may still move, and get_tracking() drops it once a
                // poll taken after this point sees RA stopped.
                if (connected_ && drives) tracking_ = true;  // it was false over a restore that waited (#4048)
                ra_stop_ = RaStop{claim, clock_.now(), /*owes_tracking=*/false};
                apply_dec_write_locked(lock);
                throw;
            }
            if (!stopped) {
                // A newer motion command took the axes while the mutex was
                // released: it owns the tracking state now — do not stomp it.
                apply_dec_write_locked(lock);
                throw AlpacaException("Tracking change superseded by a concurrent motion command");
            }
            tracking_ = false;
            restore_tracking_after_slew_ = false;  // a goto still to land must not start it again (#3903)
            // Let the duty worker exit while tracking is off; re-enabling
            // tracking recomputes the duty rates and restarts it. The RA stop
            // above already halted the axis for a duty-regime RA offset.
            ra_duty_rate_deg_s_ = 0.0;
            dec_duty_rate_deg_s_ = 0.0;
            end_overtaken_ra_jog_locked();
            end_dec_offset_locked(lock);  // when it throws, Tracking is off all the same: RA rests
        }
        invalidate_position_cache_locked();
    }

    // #4048: a Tracking write took RA from a jog. The jog ends with it, as with MoveAxis(0, 0): no Slewing, no time
    // limit, and the leg of a goto that it interrupted stops too (#3306). A stop of that leg that throws leaves the jog
    // its flag and its limit.
    void end_overtaken_ra_jog_locked() {
        if (!manual_axis_slewing_[0]) {
            return;
        }
        stop_leftover_axis_locked(&Wire::stop_motion);
        take_over_axis_locked(0);
        manual_axis_slewing_[0] = false;
        motion_owner_.set_jogging(0, false);
        move_axis_leases().note_axis_stopped(0);  // #2856: the book's MoveAxis ends with the driver's jog
    }

    // open-astro#437: ":s" is read once at connect, and only for an axis that
    // asked for compensation, so a config without backlash sends the same
    // connect stream as before. A board that rejects ":s" (Wave 100i) or
    // answers 0 (EQ-AL55i) gives no worm count to derive a speed from: that axis
    // stays uncompensated, loudly.
    void read_backlash_rates_locked(const Wire& protocol) {
        backlash_rate_deg_s_[0] = backlash_rate_deg_s_[1] = 0.0;
        const BacklashSettings::Axis* cfg[2] = {&backlash_.ra, &backlash_.dec};
        for (int channel = kAxisRa; channel <= kAxisDec; ++channel) {
            if (!cfg[channel - 1]->active()) {
                continue;
            }
            uint32_t worm = 0;
            try {
                worm = protocol.get_steps_per_worm(channel);
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): handled as zero below
                // Rejected: handled with the zero case below.
            }
            if (worm == 0) {
                ALPACA_LOG_WARN("SkyWatcher", std::string("Backlash compensation on the ") +
                                                  (channel == kAxisRa ? "RA" : "Dec") +
                                                  " axis is off: the board reports no worm step count (':s'), so "
                                                  "there is no speed to derive (open-astro#437)");
                continue;
            }
            // INDI's way: the speed follows the worm. A sixteenth of a worm turn
            // per second, held under the slow-mode ceiling so the final leg is
            // a plain slow GOTO.
            const double deg_per_s = 360.0 * kBacklashWormTurnsPerSecond * worm /
                                     static_cast<double>(axis_params_[channel - 1].counts_per_revolution);
            backlash_rate_deg_s_[channel - 1] = std::min(deg_per_s, kFastModeThresholdDegPerSec);
        }
    }

    static constexpr double kBacklashWormTurnsPerSecond = 1.0 / 16.0;

    // open-astro#437: the side each axis finishes every compensated goto
    // from, as a count direction (+1 increasing). RA: the tracking direction
    // of the site's hemisphere, so tracking resumes with the gears already
    // engaged; Dec: increasing counts. Fixed here, in one place: a later
    // change can make them config without touching the config keys. RA's side
    // needs the site; dispatch_goto_locked() skips RA while it is unknown.
    int backlash_approach_sign_locked(int channel) const {
        return channel == kAxisRa ? (ra_axis_sign_locked() > 0.0 ? 1 : -1) : 1;
    }

    // open-astro#437: the final leg a goto owes: its motion claim, axes and targets.
    struct FinalApproach {
        util::MotionClaim claim;
        bool owed[2]{};
        double target_deg[2]{};
    };

    // open-astro#437: the landing wait calls this whenever the board reports the
    // goto stopped. The final leg goes out once each axis that owes one has
    // settled (the rule of every landing), and only while its goto is still the
    // current motion: a newer motion command (AbortSlew, MoveAxis, a pulse, a
    // newer goto) takes the goto's claim and the leg is dropped unsent. True
    // when it went out. The position register is never written, so an
    // unfinished goto leaves nothing to undo.
    bool send_final_approach_locked(StateLock& lock) {
        const FinalApproach leg = final_approach_;
        final_approach_ = {};
        for (int i = 0; i < 2; ++i) {
            if (leg.owed[i] && !claim_lost_locked(leg.claim)) {
                wait_axis_stationary_locked(lock, i + 1);
            }
        }
        if ((!leg.owed[0] && !leg.owed[1]) || claim_lost_locked(leg.claim) || body_stopped()) {
            return false;
        }
        slewing_cached_ = true;  // as before every goto: a failed first poll of the leg must not land it
        dispatch_goto_locked(lock, leg.target_deg[0], leg.target_deg[1], /*compensate_backlash=*/false, &leg);
        return true;
    }

    // `compensate_backlash` is false for the AutoHome hunt: its moves read the
    // home index against the count frame, and it waits for its own landings
    // (autohome_wait_axes_stopped), which never send a final leg. A final leg
    // (open-astro#437) keeps its goto's claim and moves only the axes that
    // owe one, in a slow GOTO (':G' mode '2', ':I' the step period) at the
    // derived speed.
    void dispatch_goto_locked(StateLock& lock, double target_ra_axis_deg, double target_dec_axis_deg,
                              bool compensate_backlash = true, const FinalApproach* final_leg = nullptr) {
        // Park, FindHome and the final-approach legs reach here from a body that may outlive the link: send
        // nothing, not even the leading stops (the goto forms are stopped earlier by their position read).
        throw_if_link_faulted_locked();
        const Wire protocol = wire();
        const util::MotionClaim claim = final_leg ? final_leg->claim : claim_both_axes_locked();
        const bool moves[2] = {!final_leg || final_leg->owed[0], !final_leg || final_leg->owed[1]};
        set_commanded_rate_locked(0, 0.0);
        set_commanded_rate_locked(1, 0.0);
        // A single claim spans BOTH stop-waits and the goto commands
        // below: if either wait loses it (AbortSlew cancels it too), the
        // whole dispatch aborts before any new motor command is sent.
        // Evaluate BOTH waits unconditionally (round-4 finding: a short-
        // circuit skipped the second axis entirely) — while the stale-
        // claim gate inside the wait ensures a superseded dispatch
        // never emits stops that could clobber the superseding command's
        // fresh motion (round-6 finding).
        const bool ra_stopped = !moves[0] || stop_axis_and_wait_locked(lock, kAxisRa, claim);
        // Lost in the wait for RA, it sends Dec no stop, and the DeclinationRate offset runs on (#3903). The flag goes
        // before the wait for Dec, because a newer command that takes Dec there may set it again.
        const bool ends_dec_offset = moves[1] && ra_stopped && dec_offset_running_;
        if (ends_dec_offset) dec_offset_running_ = false;
        bool dec_stopped = false;
        try {
            dec_stopped = !moves[1] || stop_axis_and_wait_locked(lock, kAxisDec, claim);
        } catch (...) {
            // The offset may still turn Dec: its stop is owed, or Tracking=false and DeclinationRate=0 send Dec none.
            if (connected_ && ends_dec_offset) dec_stop_ = motion_owner_.observe(axis_bit(kAxisDec));
            throw;
        }
        if (!ra_stopped || !dec_stopped) {
            throw AlpacaException("Slew superseded before dispatch");
        }
        refresh_position_cache_locked(true);

        struct AxisGoto {
            int channel;
            double current_deg;
            double target_deg;
        };
        const AxisGoto plans[2] = {
            {kAxisRa, cached_ra_axis_deg_, target_ra_axis_deg},
            {kAxisDec, cached_dec_axis_deg_, target_dec_axis_deg},
        };
        FinalApproach owes{claim, {false, false}, {target_ra_axis_deg, target_dec_axis_deg}};
        for (const auto& plan : plans) {
            const auto i = static_cast<std::size_t>(plan.channel - 1);
            if (!moves[i]) {
                continue;
            }
            const uint32_t cpr = axis_params_[i].counts_per_revolution;
            const double delta = plan.target_deg - plan.current_deg;
            const uint32_t target = degrees_to_counts(plan.target_deg, cpr);
            uint32_t first_leg = target;
            // open-astro#437: a move against the approach side overshoots the
            // target by the backlash steps; the final leg comes back onto it
            // from the approach side (send_final_approach_locked(), from the
            // landing wait). A move of under one count has no direction.
            const int approach = backlash_approach_sign_locked(plan.channel);
            // Park and the no-indexer FindHome run without a site (decision
            // 0019), and the RA approach side reads the hemisphere: an unset
            // latitude would read as north and load a southern rig's gears
            // the wrong way. RA is left uncompensated until the site is known.
            const bool approach_known = plan.channel != kAxisRa || site_coordinates_known_locked();
            if (compensate_backlash && approach_known && backlash_rate_deg_s_[i] > 0.0 &&
                std::abs(delta) * cpr / 360.0 >= 0.5 && (delta > 0.0 ? 1 : -1) != approach) {
                const uint32_t steps = i == 0 ? backlash_.ra.steps : backlash_.dec.steps;
                first_leg = (approach > 0 ? target - steps : target + steps) & kCountsMask;
                owes.owed[i] = true;
            }
            // Motion mode '0' = fast GOTO (the controller manages ramp and the
            // brake point), '2' for a final leg; direction from the signed move.
            protocol.set_motion_mode(plan.channel, final_leg ? '2' : '0', direction_char(delta));
            if (final_leg) {
                protocol.set_step_period(plan.channel,
                                         step_period_for_locked(plan.channel, backlash_rate_deg_s_[i], false));
            }
            protocol.set_goto_target(plan.channel, first_leg);
        }
        final_approach_ = owes;  // after a final leg: nothing (it is not compensated)
        if (owes.owed[0] || owes.owed[1]) {
            // The landing time of a two-leg goto is no sample of the one-leg
            // goto overhead the aim-ahead estimate learns (wait_for_slew_complete).
            last_goto_dispatch_time_ = std::chrono::steady_clock::time_point{};
        }
        if (moves[0]) protocol.start_motion(kAxisRa);
        if (moves[1]) protocol.start_motion(kAxisDec);
        // open-astro#459: every commanded dec-axis angle passes through here
        // (sky goto, the no-indexer FindHome and Park gotos to home, the
        // AutoHome hunt phases), so this is the one place the branch memory
        // is set for a goto. AFTER the motor commands: a dispatch that threw
        // above must not leave the memory claiming a branch the mount never
        // moved to (a mount sitting at the pole would flip its reported RA
        // by 12 h without moving).
        remember_command_branch_locked(target_dec_axis_deg);
    }

    // LST advances 24 sidereal hours per sidereal day of SI seconds.
    static constexpr double kLstHoursPerSecond = 24.0 / 86164.0905;
    // Fixed goto overhead beyond distance/max-rate (ramp up + down, the
    // pre-dispatch stop-wait, landing detection). INITIAL estimate only: the
    // overhead differs by mount and by goto length. An EQM-35 Pro measured
    // 0.26 s for a 259-count refinement goto (open-astro#1025) and ~3.7 s of
    // overhead on a 15 deg one, so goto_overhead_seconds_ is measured on
    // every goto (see wait_for_slew_complete). A fixed value mis-aims one of
    // the two: an earlier fixed 2.5 s made each refinement land ~0.6 s off
    // and the loop never converged (ConformU SlewToCoordinates "10.8 arc
    // seconds away").
    static constexpr double kGotoRampSeconds = 2.5;
    // After the goto lands, the RA axis sits stopped while tracking restarts;
    // aim that far ahead so the drift-back lands ON target. 0.7 s is the
    // Wave 100i over Wi-Fi and only the INITIAL estimate: the restart on an
    // EQM-35 Pro over USB takes ~0.2 s, and with 0.7 s assumed in BOTH the
    // aim and the landing deadband check a 20 deg goto whose duration
    // estimate ran 1.2 s long read as 6 arcsec off (inside the deadband,
    // no refinement) and then resumed tracking 1.03 s ahead of the sky --
    // ConformU SyncToCoordinates "15.4 arc seconds away from RA target"
    // (2026-09-12). resume_latency_seconds_ is measured landing-to-":J" on
    // every slew and replaces this constant after the first one.
    static constexpr double kTrackingResumeSeconds = 0.7;
    // Landing deadband per axis (~8 arcsec; ConformU checks RA to 10 arcsec).
    static constexpr double kLandingDeadbandDeg = 8.0 / 3600.0;

    // First goto aimed at the ARRIVAL-time sky position: estimate the slew
    // duration from the distance and advance the LST used for the axis
    // target. An uncompensated goto lands east by the slew duration
    // (~3 arcmin of RA for a long slew on the Wave 100i).
    void dispatch_predicted_goto_locked(StateLock& lock, double ra, double dec) {
        refresh_position_cache_locked(true);
        auto [p1, p2] = ra_dec_to_axis_degrees_locked(ra, dec);
        double dist = std::max(std::abs(p1 - cached_ra_axis_deg_), std::abs(p2 - cached_dec_axis_deg_));
        last_goto_dispatch_time_ = clock_.now();
        last_goto_dist_deg_ = dist;
        double est_seconds = dist / kMaxMoveAxisRateDegPerSec + goto_overhead_seconds_ + resume_latency_seconds_;
        auto [t1, t2] = ra_dec_to_axis_degrees_locked(ra, dec, est_seconds * kLstHoursPerSecond);
        if (std::signbit(p2) != std::signbit(t2)) {
            // The aim-ahead carries the target across HA = 0, so the goto takes
            // the other dec-axis branch than the one the distance above was
            // measured on (a 180 deg RA error that fed a 57 s estimate and
            // aimed the goto that far ahead). Measure on the branch the goto
            // will take and aim on it; the landing check reads the same branch
            // back from pointing_branch_.
            const int branch = std::signbit(t2) ? -1 : 1;
            std::tie(p1, p2) = ra_dec_to_axis_degrees_locked(ra, dec, 0.0, branch);
            dist = std::max(std::abs(p1 - cached_ra_axis_deg_), std::abs(p2 - cached_dec_axis_deg_));
            last_goto_dist_deg_ = dist;
            est_seconds = dist / kMaxMoveAxisRateDegPerSec + goto_overhead_seconds_ + resume_latency_seconds_;
            std::tie(t1, t2) = ra_dec_to_axis_degrees_locked(ra, dec, est_seconds * kLstHoursPerSecond, branch);
        }
        dispatch_goto_locked(lock, t1, t2);  // records the branch of t2 once the goto is on its way
    }

    // Longest the RA axis is held still after a landing for the sky to reach
    // it. A lead beyond this means the goto estimate was badly off, and a
    // re-goto is cheaper than a long hold.
    static constexpr double kMaxLandingHoldSeconds = 5.0;

    // Seconds until the target reaches the RA axis angle the mount is parked
    // at (positive: the mount is ahead and the sky has yet to arrive). The
    // RA axis angle of a fixed target moves at sidereal rate with LST, in
    // the hemisphere's direction. Caller holds mutex_ and has refreshed the
    // position cache.
    double landing_lead_seconds_locked(double ra, double dec) const {
        const double target_now = ra_dec_to_axis_degrees_locked(ra, dec, 0.0, pointing_branch_).first;
        const double sky_sign = hemisphere_south_locked() ? -1.0 : 1.0;
        const double axis_deg_per_second = sky_sign * kHoursToDegrees * kLstHoursPerSecond;
        return (cached_ra_axis_deg_ - target_now) / axis_deg_per_second;
    }

    // After the first goto lands, close the residual (prediction error) with
    // short re-gotos until inside the deadband. Slewing is held true across
    // the inter-goto gaps by goto_in_progress_, which both callers set.
    //
    // open-astro#1019: every goto aims ahead by its estimated duration, so
    // it lands with the mount parked ahead of the sky by however much that
    // estimate ran long. Restarting tracking straight away kept that error
    // (6-8" short in RA on an EQM-35 Pro, whose gotos cost far less than the
    // 0.5 s floor of goto_overhead_seconds_), and re-goto-ing an ahead
    // landing aimed off the same over-estimate: one such re-goto targeted
    // the counts the mount already held, the board never moved, the wait
    // charged its 2 s start grace to the overhead estimate, and ConformU
    // read the result as 17.0" off. An ahead landing is therefore held, axis
    // stopped, until the sky is one resume latency away, and only a landing
    // that is behind, off in Dec, or ahead by more than
    // kMaxLandingHoldSeconds gets another goto.
    //
    // The hold also runs when tracking was off before the slew, and it still
    // subtracts resume_latency_seconds_ although no restart follows. With
    // tracking off the stopped mount drifts against the sky from the moment
    // Slewing clears, whether or not the hold ran, so the subtracted latency
    // only shifts where that drift starts. Nothing measures or corrects it.
    // `expected` is the synchronous slew's claim; each re-dispatch replaces it (claim_both_axes_locked()).
    bool refine_goto_landing(StateLock& lock, double ra, double dec, const util::MotionClaim* expected = nullptr) {
        const double deadband_seconds = kLandingDeadbandDeg / (kHoursToDegrees * kLstHoursPerSecond);
        // `expected` is still held on entry and after each re-goto's wait: both waits end false once it is lost,
        // and the hold returns false; nothing else here releases mutex_.
        // The loop ends at once when AbortSlew, unpark or a disconnect cancelled the slew, or a newer operation
        // replaced it; the check after the loop then returns false.
        for (int iter = 0; !body_stopped(); ++iter) {
            refresh_position_cache_locked(true);
            const double dec_target = ra_dec_to_axis_degrees_locked(ra, dec, 0.0, pointing_branch_).second;
            const bool dec_landed = std::abs(dec_target - cached_dec_axis_deg_) <= kLandingDeadbandDeg;
            // Time to hold before tracking restarts: the sky still has to
            // close the lead, less the restart's own latency.
            const double hold_seconds = landing_lead_seconds_locked(ra, dec) - resume_latency_seconds_;
            if (dec_landed && hold_seconds >= -deadband_seconds && hold_seconds <= kMaxLandingHoldSeconds) {
                if (hold_seconds > 0.0 && !hold_for_sky_locked(lock, hold_seconds, expected)) {
                    return false;
                }
                break;
            }
            if (iter >= 3) {
                // Three re-gotos did not converge. A residual near the deadband keeps the old bound; one past
                // util::kLandingFarMissArcsec is a failed slew, not a landing (open-astro#2407, #2396 AB-7): the throw
                // reaches the slew's failure path, which stops both axes before Slewing raises it.
                // On the sky, in the axis frame: the Dec axis reads the angle from the pole.
                const double ra_target = ra_dec_to_axis_degrees_locked(ra, dec, 0.0, pointing_branch_).first;
                const util::MountPosition target{ra_target / kHoursToDegrees, 90.0 - dec_target};
                const util::MountPosition at{cached_ra_axis_deg_ / kHoursToDegrees, 90.0 - cached_dec_axis_deg_};
                const double miss_arcsec = util::landing_miss_arcsec(at, target);
                if (miss_arcsec > util::kLandingFarMissArcsec) {
                    throw AlpacaException("Slew did not converge: " + std::to_string(std::lround(miss_arcsec)) +
                                          " arcsec from the target after three re-gotos");
                }
                break;
            }
            // A re-goto is a goto: the altitude floor that refused the first leg applies to it too (#2407).
            check_target_altitude_locked(ra, dec, "Slew re-goto");
            slewing_cached_ = true;
            dispatch_predicted_goto_locked(lock, ra, dec);
            if (!wait_for_slew_complete(lock, expected)) {
                return false;
            }
        }
        if (body_stopped()) {
            return false;  // cancelled or replaced: the canceller/new slew owns Slewing
        }
        set_slewing_cached_false_locked();
        return true;
    }

    // Holds the landed mount still for `seconds` of task-clock time, mutex_
    // released between short sleeps so reads stay responsive. In a slew body
    // the sleep goes through the operation slot, so an AbortSlew, a newer
    // motion command or a disconnect wakes it at once. False when the slew
    // was superseded; true on a cancel, which the caller then sees through
    // body_stopped(). The landing time is stamped again at the end:
    // resume_latency_seconds_ measures landing to ":J", and the hold is not
    // part of that.
    bool hold_for_sky_locked(StateLock& lock, double seconds, const util::MotionClaim* expected) const {
        constexpr auto kHoldStep = std::chrono::milliseconds(100);
        const auto hold = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(seconds));
        const auto until = clock_.now() + hold;
        while (clock_.now() < until) {
            const auto left = until - clock_.now();
            lock.unlock();
            body_sleep(std::min<std::chrono::nanoseconds>(left, kHoldStep));
            lock.lock();
            check_connected();
            if (expected && claim_lost_locked(*expected)) {
                return false;
            }
            if (body_stopped()) {
                return true;  // the caller sees the cancel through body_stopped() and stops refining
            }
        }
        last_landing_time_ = clock_.now();
        return true;
    }

    void do_slew_to_ra_dec_locked(StateLock& lock, double ra, double dec) {
        invalidate_position_cache_locked();
        slewing_cached_ = true;
        restore_tracking_after_slew_ = tracking_;
        // open-astro#404: the target is what the client ASKED for, so it is
        // published before dispatch on every writer (this one, the async slew
        // and sync). A dispatch that fails does not un-ask it, and the three
        // paths now agree on what TargetRightAscension reads afterwards.
        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        try {
            dispatch_predicted_goto_locked(lock, ra, dec);
        } catch (...) {
            // Dispatch failed before the mount started moving: clear the
            // pre-published slew state so Slewing cannot wedge true.
            set_slewing_cached_false_locked();
            restore_tracking_after_slew_ = false;
            last_goto_dispatch_time_ = std::chrono::steady_clock::time_point{};
            throw;
        }
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
        parked_ = false;
        at_home_ = false;
    }

    // Some controllers stop tracking during a GOTO and do not resume; always
    // re-issue tracking after a completed slew when it was on (project lesson).
    // No start_limit_guard() here: restore_tracking_after_slew_ is set only
    // from tracking_ == true, and every path that clears tracking_ during the
    // slew clears it too, so tracking_ stayed true and the guard body started
    // by Tracking=true is still running (exempt while the slew owns the axes).
    void restore_tracking_after_slew_locked(StateLock& lock) {
        if (restore_tracking_after_slew_) {
            restore_tracking_after_slew_ = false;
            try {
                set_tracking_locked(lock, true);
                // Landing -> ":J" latency of THIS restart, folded into the
                // aim-ahead/deadband estimate (see kTrackingResumeSeconds).
                if (last_landing_time_ != std::chrono::steady_clock::time_point{}) {
                    const double measured = std::chrono::duration<double>(clock_.now() - last_landing_time_).count();
                    if (measured > 0.0 && measured < 5.0) {
                        resume_latency_seconds_ = std::clamp(0.5 * resume_latency_seconds_ + 0.5 * measured, 0.05, 2.0);
                    }
                }
            } catch (const std::exception& e) {
                fail_tracking_restore_locked(lock, "Failed to restore tracking after slew: ", e);
                return;
            }
            // Separate catch on purpose: tracking IS running by this point, so
            // logging "Failed to restore tracking" for a failed VERIFICATION
            // sends the reader looking for a restart that did happen.
            try {
                verify_post_slew_tracking_rate_locked(lock);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("SkyWatcher",
                                std::string("Post-slew tracking rate check skipped: tracking is running, but the check "
                                            "threw before it completed a measurement: ") +
                                    e.what());
            }
        }
    }

    // The RA axis restarted from a goto landing has been seen running at ~2x
    // the commanded period (see kLandingSettle). Sample the count rate over
    // kPostSlewRateWindow and, if it is not the commanded drive rate, stop the
    // axis, wait for it to settle and restart once. Continuous drive only: a
    // duty-cycled sub-floor rate has no steady rate to sample. Runs inside the
    // slew task with restoring_tracking_ set, so Slewing stays true while the
    // axes read free -- see that flag for why the two had to be separated.
    void verify_post_slew_tracking_rate_locked(StateLock& lock) {
        assert(lock.owns_lock() && "the caller holds the state lock: this reads tracking_ and the RA rates");
        if (!tracking_ || ra_duty_rate_deg_s_ != 0.0) {
            ALPACA_LOG_INFO("SkyWatcher", std::string("Post-slew tracking rate check skipped: ") +
                                              (!tracking_ ? "tracking is off"
                                                          : "the RA drive is in the duty-cycled sub-floor regime"));
            return;
        }
        const Wire protocol = wire();
        const double expected_cps =
            std::abs(effective_ra_rate_locked()) * axis_params_[0].counts_per_revolution / 360.0;
        // ":j" is whole counts and both reads truncate, so a sample carries
        // up to ~2 counts of error -- the same limit verify_live_rate_or_rekick
        // reasons about above. If the window cannot accumulate enough counts
        // to tell the expected rate from its quantisation, every possible
        // reading lands outside the tolerance and the check condemns a
        // healthy axis: with RightAscensionRate near-cancelling sidereal
        // (the documented satellite/geostationary use), expected_cps can be
        // ~5, so a 300 ms window expects 1.48 counts and :j1 can only answer
        // 1 or 2 -- both outside 25%. That produced a stop, a restart, a
        // second failed sample and a "restart did not correct it" WARN on an
        // axis that was tracking correctly. Below the resolution floor there
        // is nothing to verify, so say so once and leave the axis alone. A
        // zero effective rate (the offset cancels the drive) lands here too.
        constexpr double kMinResolvableDeltaCounts = 4.0;
        const double expected_counts_in_window =
            expected_cps * std::chrono::duration<double>(kPostSlewRateWindow).count();
        if (expected_counts_in_window < kMinResolvableDeltaCounts) {
            ALPACA_LOG_INFO("SkyWatcher", "Post-slew tracking rate check skipped: expected " +
                                              std::to_string(expected_counts_in_window) +
                                              " counts in the sample window, below the " +
                                              std::to_string(kMinResolvableDeltaCounts) + " needed to resolve it");
            return;
        }
        // Everything above is a snapshot taken under the lock, and the sleeps
        // below drop it for kRateVerifySettle + kPostSlewRateWindow. Whatever
        // claims the RA axis in that window -- Tracking off, MoveAxis, a
        // RightAscensionRate write -- owns it afterwards, so re-validate on
        // every re-lock rather than acting on the stale snapshot. Without
        // this, a client writing Tracking = false during the settle sleep got
        // delta == 0 measured against the old expected_cps, a bogus "running
        // at 0 counts/s" WARN, and then apply_ra_drive_locked() driving the
        // axis at sidereal while the Tracking property reported False.
        // The claim is captured HERE, before the first unlock: taking it
        // after the window (as a fresh claim would) cannot detect a
        // command that landed inside the window, which is the only thing it
        // needed to detect. The check runs inside the slew operation, so its
        // claim is the operation's newest (see "Motion claims").
        //
        // NOT const, and re-seeded after the attempt-0 recovery below: that
        // recovery is itself a motion command (its own claim, and
        // start_speed_motion_locked() claims again), so leaving the
        // entry value in place made attempt 1's first sleep_unlocked() read
        // its OWN restart as somebody else's supersession and return. The
        // second sample was unreachable, "restart did not correct it" could
        // never be emitted, and a restart that also latched wrong ran at the
        // wrong rate for the rest of the session in silence -- the #432
        // symptom, from inside the check meant to catch it (round-1 review).
        // Both callers (the synchronous slew and the async slew body) run inside their SlewClaimScope.
        assert(slew_claim_ && "the post-slew check runs inside a slew operation");
        util::MotionClaim entry_claim = *slew_claim_;
        auto sleep_unlocked = [&](std::chrono::milliseconds d) {
            lock.unlock();
            body_sleep(d);
            lock.lock();
            check_connected();
            if (body_stopped()) {
                ALPACA_LOG_INFO("SkyWatcher", "Post-slew tracking rate check skipped: slew cancelled");
                return false;
            }
            // Superseded, or the client stopped tracking: not ours any more.
            const bool lost = claim_lost_locked(entry_claim);
            if (lost || !tracking_ || ra_duty_rate_deg_s_ != 0.0) {
                // .github/instructions/skywatcher.instructions.md tells the reader to grep for "rate check skipped"
                // when a slew was never verified (review note on #448). Every
                // exit that does NOT complete a measurement says so -- this
                // one, the entry guards, the three exits inside the attempt-0 recovery
                // (including the restart throwing), the catch around the
                // position reads, and the catch in the caller that wraps
                // the whole check. A
                // check that ran and found the rate correct is deliberately
                // silent: it is the ordinary case, once per goto, and the
                // grep is for slews that were never verified.
                ALPACA_LOG_INFO("SkyWatcher",
                                std::string("Post-slew tracking rate check skipped: ") +
                                    (lost ? "a newer motion command took the RA axis"
                                          : (!tracking_ ? "tracking was turned off"
                                                        : "the RA drive moved to the duty-cycled regime")));
                return false;
            }
            return true;
        };
        for (int attempt = 0; attempt < 2; ++attempt) {
            uint32_t before = 0;
            uint32_t after = 0;
            // Measured, not nominal: the real gap between the two :j1 reads is
            // kPostSlewRateWindow plus the mutex_ re-acquisition plus a serial
            // round trip. Dividing by the nominal window biases observed_cps
            // low by that overhead, which under GET polling can approach the
            // 25% tolerance and stop-and-restart the RA axis after every slew.
            std::chrono::steady_clock::time_point sampled_at{};
            double elapsed = 0.0;
            try {
                if (!sleep_unlocked(kRateVerifySettle)) {
                    return;
                }
                before = protocol.inquire_position(kAxisRa);
                sampled_at = clock_.now();
                if (!sleep_unlocked(kPostSlewRateWindow)) {
                    return;
                }
                after = protocol.inquire_position(kAxisRa);
                elapsed = std::chrono::duration<double>(clock_.now() - sampled_at).count();
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(
                    "SkyWatcher",
                    std::string("Post-slew tracking rate check skipped: could not read position: ") + e.what());
                return;
            }
            int32_t delta = static_cast<int32_t>((after - before) & kCountsMask);
            if (delta > static_cast<int32_t>(kCountsMask >> 1)) {
                delta -= static_cast<int32_t>(kCountsMask) + 1;
            }
            const double observed_cps = std::abs(static_cast<double>(delta)) / elapsed;
            if (std::abs(observed_cps - expected_cps) <= kPostSlewRateTolerance * expected_cps) {
                return;  // verified: the one exit that deliberately says nothing
            }
            ALPACA_LOG_WARN("SkyWatcher",
                            "Post-slew tracking restart: RA axis running at " + std::to_string(observed_cps) +
                                " counts/s, expected " + std::to_string(expected_cps) +
                                (attempt == 0 ? "; stopping and restarting tracking" : "; restart did not correct it"));
            if (attempt == 0) {
                // Re-checked immediately above by sleep_unlocked(); claim the
                // axis only now that we know it is still ours.
                const util::MotionClaim claim = claim_axis_locked(kAxisRa);
                if (!stop_axis_and_wait_locked(lock, kAxisRa, claim)) {
                    // A supersession exit, and it has to say so: the check has
                    // already stopped the RA axis by this point, and .github/instructions/skywatcher.instructions.md
                    // tells an operator to grep for "rate check skipped" when a
                    // slew was never verified (round-3 review).
                    ALPACA_LOG_INFO("SkyWatcher",
                                    "Post-slew tracking rate check skipped: a newer motion command took the RA "
                                    "axis during the restart, which now owns it");
                    return;
                }
                wait_axis_stationary_locked(lock, kAxisRa);
                if (!tracking_effectively_on_locked()) {
                    // Do not restart the drive: the client turned tracking off
                    // while we waited for the axis to settle, or its stop-wait
                    // is still running (#4034).
                    ALPACA_LOG_INFO("SkyWatcher",
                                    "Post-slew tracking rate check skipped: tracking was turned off while the axis "
                                    "settled, so the drive was not restarted");
                    return;
                }
                try {
                    apply_ra_drive_locked(lock);
                    // Our own restart is the baseline for attempt 1's
                    // supersession test, not the value captured on entry.
                    entry_claim = *slew_claim_;
                } catch (const std::exception& e) {
                    // This path has already stopped the axis. Leaving
                    // tracking_ true would report Tracking on a mount whose
                    // RA axis is stationary, so report what is true and let
                    // the client decide to re-enable it.
                    fail_tracking_restore_locked(
                        lock,
                        "Post-slew tracking rate check skipped: the restart failed; RA axis left stopped and Tracking "
                        "now reports false: ",
                        e);
                    return;
                }
            }
        }
    }

    bool get_slewing_locked() const {
        // A park in progress reports Slewing until AtPark flips in the same
        // locked step -- ConformU polls Slewing for park completion, and a
        // fast (localhost) poller caught the gap between the slew ending and
        // parked_ being set, declaring the park failed.
        if (parking_ || homing_ || goto_in_progress_ || restoring_tracking_ || abort_restoring_tracking_ ||
            abort_braking_locked()) {
            return true;
        }
        return served_hardware_slewing_locked();
    }

    bool abort_braking_locked() const {
        return abort_braking_watch_.has_value() && held_axes_locked(*abort_braking_watch_) != 0;
    }

    // The client-facing form of get_hardware_slewing_locked(): answered
    // from the polled frame, never from the board (decision 0010). Motion the
    // driver itself started (a manual axis, the force window of an async slew
    // initiator) answers first, as in the direct form.
    bool served_hardware_slewing_locked() const {
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            return true;
        }
        if (slew_hold_.active(clock_.now())) {
            return true;
        }
        const auto frame = served_frame_locked().value;
        return ended_leg_axes_ != 0 || (frame.status_current && frame.goto_running());
    }

    // #3903: the axis of `channel` has been seen at rest, or at a speed, since its goto ended.
    void end_leg_locked(int channel) { ended_leg_axes_ &= static_cast<std::uint8_t>(~axis_bit(channel)); }

    // Hardware/manual slewing state WITHOUT the parking_ override. The park
    // task's own wait_for_slew_complete must poll this variant: polling
    // get_slewing_locked() while parking_ is set can never see "stopped" and
    // times out at util::park_time_budget() (AtPark stays false -- ConformU Park failure).
    //
    // Only an async coordinate goto arms the public Slewing hold. Its initiator
    // clears AtHome under the same lock, and claiming Park or FindHome clears
    // the hold before their bodies can publish AtHome. Both landing detection
    // and the already-home check therefore ask the board directly (#715).
    bool get_hardware_slewing_locked() const {
        if (manual_axis_slewing_[0] || manual_axis_slewing_[1]) {
            return true;
        }
        bool was_slewing = slewing_cached_;
        try {
            const Wire protocol = wire();
            AxisStatus ra = protocol.inquire_status(kAxisRa);
            AxisStatus dec = protocol.inquire_status(kAxisDec);
            // Trust the controller's status register: a GOTO is in progress
            // while either axis is running in GOTO mode. A tracking axis
            // (speed mode) is NOT slewing.
            slewing_cached_ = (ra.running && !ra.speed_mode) || (dec.running && !dec.speed_mode);
            last_slewing_poll_ = clock_.now();
        } catch (...) {
            // Keep last known state across a transient poll failure, but a
            // sustained fault must surface, not report frozen Slewing forever.
            if ((clock_.now() - last_slewing_poll_) > kStaleCacheLimit) {
                throw;
            }
        }
        if (was_slewing && !slewing_cached_) {
            invalidate_position_cache_locked(false);
        }
        return slewing_cached_;
    }

    // ── AutoHome (home index sensors) ───────────────────────────────────────
    // Port of the SynScan/EQMod AutoHome procedure (indi-eqmod eqmodbase.cpp).
    // The Wave's home index sensor latches the axis count when the axis sweeps
    // past the physical home mark. Reading the indexer (":q" data 0x000000)
    // returns 0 (armed, currently below the index), 0xFFFFFF (armed, above),
    // or the latched count; ":W" data 0x000008 re-arms it. The procedure hunts
    // the sensor edge on both axes, always makes the final approach from below
    // (consistent direction kills backlash), then re-stamps the position
    // registers to kHomeCounts at the sensed mark — re-anchoring the count
    // frame to the physical home regardless of where the mount was powered on.
    // TODO: Validate AutoHome direction conventions in the southern hemisphere.
    // (start_speed_motion_locked no longer flips the RA sign there -- see
    // 48afe0d -- so the hunt runs the same way in both hemispheres; the only
    // southern mount tested so far, the EQM-35 Pro, has no index sensors and
    // never reaches this code.)

    void autohome_sleep(StateLock& lock, std::chrono::milliseconds d) const {
        lock.unlock();
        body_sleep(d);
        lock.lock();
        check_connected();
        if (body_stopped()) {
            throw AlpacaException("AutoHome cancelled");
        }
        if (claim_lost_locked(*slew_claim_)) {
            // open-astro#3903: a MoveAxis took an axis from the search, which must send no further phase.
            throw AlpacaException("AutoHome: another motion command took the mount");
        }
    }

    // A jog that took an axis from a FindHome is the client's to end (#3903, #4018). The end of a FindHome stops the
    // axes, so its body waits here first, until no jog runs, the body is stopped or the link is lost.
    bool must_wait_for_jog_locked() const {
        return (manual_axis_slewing_[0] || manual_axis_slewing_[1]) && !body_stopped() && protocol_->link_alive();
    }
    void wait_for_jog_end_locked(StateLock& lock) const {
        while (must_wait_for_jog_locked()) {
            lock.unlock();
            body_sleep(std::chrono::milliseconds(250));
            lock.lock();
        }
    }

    void autohome_wait_axes_stopped(StateLock& lock) const {
        const Wire proto = wire();
        const auto start = clock_.now();
        while (proto.inquire_status(kAxisRa).running || proto.inquire_status(kAxisDec).running) {
            if (clock_.now() - start > util::kMaxHomeSearchDuration) {
                throw HomeSearchTimedOut("AutoHome: axes did not stop");
            }
            autohome_sleep(lock, std::chrono::milliseconds(250));
        }
    }

    void run_autohome(StateLock& lock) {
        const Wire proto = wire();
        const int axes[2] = {kAxisRa, kAxisDec};
        auto read_idx = [&](int i) { return proto.get_feature(axes[i], kIndexerInquiry); };
        auto reset_idx = [&](int i) { proto.set_feature(axes[i], kIndexerReset); };
        auto axis_deg = [&](int i) { return i == 0 ? cached_ra_axis_deg_ : cached_dec_axis_deg_; };
        auto idx_to_deg = [&](int i, uint32_t counts) {
            return counts_to_degrees(counts, axis_params_[i].counts_per_revolution);
        };

        // Phase 1: stop everything, arm the indexers, pick directions from the
        // armed reading (0 = below the index -> move down first, away from it),
        // and step 5 degrees off so the edge is approached cleanly.
        ALPACA_LOG_INFO("SkyWatcher", "AutoHome phase 1: arming home indexers");
        {
            const util::MotionClaim claim = claim_both_axes_locked();
            // Both waits evaluated unconditionally (see dispatch_goto_locked).
            const bool ra_stopped = stop_axis_and_wait_locked(lock, kAxisRa, claim);
            const bool dec_stopped = stop_axis_and_wait_locked(lock, kAxisDec, claim);
            if (!ra_stopped || !dec_stopped) {
                throw AlpacaException("AutoHome cancelled");
            }
        }
        tracking_ = false;
        bool up[2];
        for (int i = 0; i < 2; ++i) {
            reset_idx(i);
            up[i] = read_idx(i) == 0;
        }
        refresh_position_cache_locked(true);
        dispatch_goto_locked(lock, axis_deg(0) + (up[0] ? -5.0 : 5.0), axis_deg(1) + (up[1] ? -5.0 : 5.0),
                             /*compensate_backlash=*/false);
        autohome_wait_axes_stopped(lock);

        // Phase 2: if the 5-degree step swept PAST the index (latched), move a
        // further 5 degrees in the same direction, then re-arm and re-read the
        // side (0 now means above -> hunt downward).
        bool swept[2];
        for (int i = 0; i < 2; ++i) {
            uint32_t v = read_idx(i);
            swept[i] = v != 0 && v != kIndexerAbove;
        }
        if (swept[0] || swept[1]) {
            ALPACA_LOG_INFO("SkyWatcher", "AutoHome phase 2: stepping past a latched index");
            refresh_position_cache_locked(true);
            dispatch_goto_locked(lock, axis_deg(0) + (swept[0] ? (up[0] ? -5.0 : 5.0) : 0.0),
                                 axis_deg(1) + (swept[1] ? (up[1] ? -5.0 : 5.0) : 0.0), /*compensate_backlash=*/false);
            autohome_wait_axes_stopped(lock);
            for (int i = 0; i < 2; ++i) {
                if (swept[i]) {
                    reset_idx(i);
                    up[i] = read_idx(i) != 0;
                }
            }
        }

        // Phase 3: any axis above the index hunts downward at the coarse rate
        // until the indexer reports the below side, runs 3 s further, stops,
        // and re-arms — every axis now sits below its index.
        if (!up[0] || !up[1]) {
            ALPACA_LOG_INFO("SkyWatcher", "AutoHome phase 3: coarse hunt below the index");
            bool hunting[2] = {!up[0], !up[1]};
            for (int i = 0; i < 2; ++i) {
                if (hunting[i]) {
                    start_speed_motion_locked(lock, axes[i], -kAutoHomeCoarseRateDegPerSec);
                }
            }
            std::chrono::steady_clock::time_point edge_at[2];
            bool edge[2] = {false, false};
            const auto start = clock_.now();
            while (hunting[0] || hunting[1]) {
                if (clock_.now() - start > util::kMaxHomeSearchDuration) {
                    throw HomeSearchTimedOut("AutoHome: coarse hunt timed out");
                }
                for (int i = 0; i < 2; ++i) {
                    if (!hunting[i]) continue;
                    if (!edge[i] && read_idx(i) != kIndexerAbove) {
                        edge[i] = true;
                        edge_at[i] = clock_.now();
                    }
                    if (edge[i] && clock_.now() - edge_at[i] > std::chrono::seconds(3)) {
                        {
                            const util::MotionClaim claim = claim_both_axes_locked();
                            if (!stop_axis_and_wait_locked(lock, axes[i], claim)) {
                                throw AlpacaException("AutoHome cancelled");
                            }
                        }
                        reset_idx(i);
                        up[i] = true;
                        hunting[i] = false;
                    }
                }
                autohome_sleep(lock, std::chrono::milliseconds(200));
            }
        }

        // Phase 4: sweep upward at the detect rate; the indexer latches the
        // exact count of the home mark as each axis crosses it.
        ALPACA_LOG_INFO("SkyWatcher", "AutoHome phase 4: detecting the home index");
        uint32_t home_idx[2] = {0, 0};
        bool latched[2] = {false, false};
        start_speed_motion_locked(lock, kAxisRa, kAutoHomeDetectRateDegPerSec);
        start_speed_motion_locked(lock, kAxisDec, kAutoHomeDetectRateDegPerSec);
        const auto detect_start = clock_.now();
        while (!latched[0] || !latched[1]) {
            if (clock_.now() - detect_start > util::kMaxHomeSearchDuration) {
                throw HomeSearchTimedOut("AutoHome: index detect timed out");
            }
            for (int i = 0; i < 2; ++i) {
                if (latched[i]) continue;
                uint32_t v = read_idx(i);
                if (v != 0) {
                    home_idx[i] = v;
                    latched[i] = true;
                    {
                        const util::MotionClaim claim = claim_both_axes_locked();
                        if (!stop_axis_and_wait_locked(lock, axes[i], claim)) {
                            throw AlpacaException("AutoHome cancelled");
                        }
                    }
                }
            }
            autohome_sleep(lock, std::chrono::milliseconds(150));
        }
        ALPACA_LOG_INFO("SkyWatcher", "AutoHome: index latched at RA=" + std::to_string(home_idx[0]) +
                                          " Dec=" + std::to_string(home_idx[1]));

        // Phase 5+6: back 10 degrees below the latched mark, then approach it
        // from below and stamp the position registers to the home offset.
        dispatch_goto_locked(lock, idx_to_deg(0, home_idx[0]) - 10.0, idx_to_deg(1, home_idx[1]) - 10.0,
                             /*compensate_backlash=*/false);
        autohome_wait_axes_stopped(lock);
        const double index_deg[2] = {idx_to_deg(0, home_idx[0]), idx_to_deg(1, home_idx[1])};
        dispatch_goto_locked(lock, index_deg[0], index_deg[1], /*compensate_backlash=*/false);
        autohome_wait_axes_stopped(lock);
        // The stamp below makes this position home, so an approach that ended short must not reach it (#3987).
        refresh_position_cache_locked(true);
        if (!axes_at_locked(index_deg[0], index_deg[1])) {
            throw AlpacaException("AutoHome: the axes stopped short of the home index");
        }
        proto.set_position(kAxisRa, kHomeCounts);
        proto.set_position(kAxisDec, kHomeCounts);
        pointing_branch_ = 1;  // open-astro#459: re-anchored at home, no branch commanded yet
        invalidate_position_cache_locked();
        ALPACA_LOG_INFO("SkyWatcher", "AutoHome: complete, count frame re-anchored to home");
    }

    // Poll for slew completion, RELEASING the mutex around every sleep so a
    // sync slew/park doesn't block all GETs (project reference pattern).
    // The controller's stopped flag is not the end of a goto (see
    // kLandingSettle): poll until it reads stopped AND two position reads
    // kLandingSettle apart agree. Releases mutex_ around every sleep.
    void wait_axis_stationary_locked(StateLock& lock, int channel) const {
        const Wire protocol = wire();
        const auto deadline = clock_.now() + kLandingSettleTimeout;
        try {
            // A stopped body reads nothing more: the canceller owns the axes (open-astro#2604).
            if (body_stopped()) {
                return;
            }
            uint32_t last = protocol.inquire_position(channel);
            while (clock_.now() < deadline) {
                lock.unlock();
                body_sleep(kLandingSettle);
                lock.lock();
                check_connected();
                if (body_stopped()) {
                    return;
                }
                const AxisStatus status = protocol.inquire_status(channel);
                const uint32_t now = protocol.inquire_position(channel);
                if (!status.running && now == last) {
                    return;
                }
                last = now;
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("SkyWatcher", "Axis " + std::to_string(channel) +
                                              " landing settle check could not read the board: " + e.what());
            return;
        }
        ALPACA_LOG_WARN(
            "SkyWatcher",
            "Axis " + std::to_string(channel) + " still moving " +
                std::to_string(std::chrono::duration_cast<std::chrono::seconds>(kLandingSettleTimeout).count()) +
                " s after the controller reported it stopped");
    }

    // Thrown by wait_for_slew_complete() when the slew runs past its timeout.
    struct SlewTimedOut : AlpacaException {
        SlewTimedOut() : AlpacaException("Slew timed out") {}
    };
    // Thrown by an AutoHome phase past util::kMaxHomeSearchDuration (#2823): the FindHome body stops the axes with
    // the verified stop (fail_phase_at_deadline_locked()).
    struct HomeSearchTimedOut : AlpacaException {
        explicit HomeSearchTimedOut(const std::string& what) : AlpacaException(what) {}
    };

    // `expected` (the synchronous slew's claim, which has no body) ends the wait once lost. `timeout` bounds each leg;
    // Park passes util::park_time_budget() (#2824).
    bool wait_for_slew_complete(StateLock& lock, const util::MotionClaim* expected = nullptr,
                                std::chrono::nanoseconds timeout = std::chrono::seconds(180)) {
        auto start = clock_.now();
        const auto start_grace = std::chrono::seconds(2);
        bool saw_slewing = false;
        auto sleep_unlocked = [&](std::chrono::milliseconds d) {
            lock.unlock();
            body_sleep(d);
            lock.lock();
            check_connected();
        };
        while (true) {
            if (expected && claim_lost_locked(*expected)) {
                return false;
            }
            if (body_stopped()) {
                // Unpark or AbortSlew cancelled this body, or a newer slew
                // replaced it; abandon the wait promptly so the join is bounded.
                throw AlpacaException("Slew wait cancelled");
            }
            bool slewing = get_hardware_slewing_locked();
            if (slewing) {
                saw_slewing = true;
            }
            if (!slewing) {
                if (!saw_slewing && (clock_.now() - start) < start_grace) {
                    sleep_unlocked(std::chrono::milliseconds(200));
                    continue;
                }
                if (send_final_approach_locked(lock)) {
                    // open-astro#437: land the final leg the same way, with its own
                    // start grace: a stopped read right after its ":J" is not the end.
                    // The 180 s Slew timeout restarts with it, so a goto that owes a
                    // final leg may wait up to about 360 s in all.
                    saw_slewing = false;
                    start = clock_.now();
                    continue;
                }
                break;
            }
            if (clock_.now() - start > timeout) {
                throw SlewTimedOut();
            }
            sleep_unlocked(std::chrono::milliseconds(250));
        }
        wait_axis_stationary_locked(lock, kAxisRa);
        wait_axis_stationary_locked(lock, kAxisDec);
        if (expected && claim_lost_locked(*expected)) {
            return false;
        }
        if (body_stopped()) {
            // The settle waits release mutex_: a newer slew may have claimed the
            // slot meanwhile, and the landing writes below would clear ITS
            // Slewing window. Same exit as the polling loop above.
            throw AlpacaException("Slew wait cancelled");
        }
        last_landing_time_ = clock_.now();
        if (last_goto_dispatch_time_ != std::chrono::steady_clock::time_point{}) {
            const double took = std::chrono::duration<double>(last_landing_time_ - last_goto_dispatch_time_).count();
            const double overhead = took - last_goto_dist_deg_ / kMaxMoveAxisRateDegPerSec;
            if (overhead > 0.0 && overhead < 30.0) {
                goto_overhead_seconds_ = std::clamp(0.5 * goto_overhead_seconds_ + 0.5 * overhead, 0.5, 10.0);
            }
            last_goto_dispatch_time_ = std::chrono::steady_clock::time_point{};
        }
        set_slewing_cached_false_locked();
        // Landed: end the async initiator's window too, or Slewing would stay
        // true for the rest of its 8 s after a short goto and its restore.
        slew_hold_.clear();
        invalidate_position_cache_locked();
        // No post-slew position freeze: gotos are LST-compensated and refined
        // (see goto helpers), so live reads land on target -- freezing them
        // corrupted ConformU's rate-offset endpoint measurements instead.
        return !expected || !claim_lost_locked(*expected);
    }

    // SlewSettleTime, once per operation and after its last motion: never between a goto leg and its landing check,
    // where the sky moves on under a stopped mount (open-astro#3669).
    void settle_after_slew_locked(StateLock& lock) {
        if (slew_settle_time_seconds_ <= 0) {
            return;
        }
        const auto settle = std::chrono::seconds(slew_settle_time_seconds_);
        if (body_ctx_ == nullptr) {
            // A synchronous goto: a newer goto, Park or FindHome takes the generation, an AbortSlew or a MoveAxis
            // clears restoring_tracking_.
            const auto generation = slew_generation_.current();
            // Named, not inline: GCC's gcov reports an argument lambda's opening line as never run.
            const auto sleep_unlocked = [&](std::chrono::milliseconds step) {
                lock.unlock();
                clock_.sleep_for(step);
                lock.lock();
                check_connected();
            };
            util::wait_out_slew_settle(clock_, settle, sleep_unlocked, [&] {
                return !restoring_tracking_ || slew_generation_.current() != generation;
            });
            return;
        }
        lock.unlock();
        body_sleep(settle);
        lock.lock();
        check_connected();
    }

    // The settle time of a goto, with tracking restarted and restoring_tracking_ holding Slewing true. The motion is
    // over, so the slew's claim ends here: a jog in the settle time must not take the tracking axis for a goto still
    // running, and stop it with the jog (#3306).
    void settle_after_goto_locked(StateLock& lock) {
        motion_owner_.finished(*slew_claim_);
        settling_generation_ = slew_generation_.current();
        settle_after_slew_locked(lock);
    }

    // True from a goto's landing until its tracking restart has been checked. The settle time that follows is not part
    // of it: the mount tracks there, so the limit guard and the duty-cycled rates run as for any tracking mount.
    bool tracking_restart_pending_locked() const {
        return restoring_tracking_ && settling_generation_ != slew_generation_.current();
    }

    // ── Live limit guard (open-astro#436) ───────────────────────────────────
    //
    // Watches a MoveAxis or tracking motion while a limit is set and stops it
    // the moment it carries the tube from inside a limit to outside it (the
    // edge rule of util::crossed: motion that starts outside a limit is never
    // stopped, so a mount below the floor can always be driven back up).
    // One body per guarded motion: every MoveAxis start and every Tracking
    // false -> true starts a new one, superseding the last, and the body
    // returns once neither runs, nor a DeclinationRate offset. The previous sample lives in the driver
    // (limit_guard_baseline_, under mutex_), not in the body, so a body
    // superseded between two polls never takes an edge with it; a motion
    // that starts from rest re-seeds it before its first command
    // (seed_limit_guard_baseline_locked), since the last body may not have
    // polled since its own motion ended. Goto, Park
    // and FindHome are exempt: while one owns the axes the baseline is
    // dropped, and the first sample after it starts a new one. A crossing
    // stops the motion through the public entry points with mutex_ released:
    // the Dec MoveAxis stop first (an asynchronous initiator, so a slow
    // tracking stop never holds it back), then tracking, then the RA MoveAxis
    // stop (tracking off before it, so its stop task finds tracking off and
    // does not restore it, #535). Each stop is tried on its own, and the
    // crossing is consumed only once every stop has landed in a body that is
    // still current: a stop that throws, or one a superseded body skips,
    // leaves the inside baseline in place, so the current body's next poll
    // sees the same crossing and stops again.

    // Call without mutex_ held (AsyncOperation rule 10), and never from the
    // body.
    void start_limit_guard() {
        if (!motion_limits_.enabled()) {
            return;
        }
        std::string why;
        try {
            limit_guard_.start([this](util::OperationContext& ctx) { run_limit_guard(ctx); });
            return;
        } catch (const std::exception& e) {
            why = std::string("Motion limit guard did not start: ") + e.what();
        }
        // open-astro#3011: fail closed. No guard watches the motion just commanded, so stop what runs as a
        // crossing would (best effort, same order and entry points as run_limit_guard), keep the error on Slewing
        // and refuse the call.
        ALPACA_LOG_ERROR("SkyWatcher", why + "; stopping the motion");
        bool stop_ra = false;
        bool stop_dec = false;
        bool stop_tracking = false;
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            stop_ra = manual_axis_slewing_[0];
            stop_dec = manual_axis_slewing_[1];
            stop_tracking = drive_moves_locked();
        }
        const auto stop = [](bool wanted, const auto& command) {
            if (!wanted) {
                return;
            }
            try {
                command();
            } catch (const std::exception& e) {
                ALPACA_LOG_ERROR("SkyWatcher", std::string("Motion limit guard: stop failed: ") + e.what());
            }
        };
        stop(stop_dec, [this] { move_axis(1, 0.0); });
        stop(stop_tracking, [this] { set_tracking(false); });
        stop(stop_ra, [this] { move_axis(0, 0.0); });
        {
            StateLock lock(lock_gate_);
            last_slew_error_ = why;  // after the stops: each MoveAxis clears it
        }
        throw AlpacaException(why, AlpacaError::DriverException);
    }

    // The guard's position source (open-astro#436, decision 0010): the polled
    // frame while it is fresh (kSnapshotMaxAge, under the guard's 250 ms
    // MoveAxis poll), so a moving axis is watched without extra board traffic;
    // the direct read of old while it is stale, so a slow link or a stalled
    // poll never leaves the guard blind. Caller holds mutex_.
    void refresh_for_guard_locked() const {
        const auto reading = snapshot_.read();
        if (reading && !reading->stale) {
            (void)served_frame_locked();  // the refusals still apply
            return;
        }
        refresh_position_cache_locked(false);
    }

    // Caller holds mutex_ and has refreshed the position cache.
    util::MotionSample limit_sample_locked() const {
        const double a1 = dead_reckoned_axes_locked().first;
        auto [alt, az] = compute_alt_az_locked();
        return {alt, az, std::abs(a1) - 90.0};
    }

    // A guarded motion started from rest takes its baseline BEFORE the first
    // command goes out (open-astro#886): the guard's own first sample comes
    // after the start, and a position already outside by then would otherwise
    // become the baseline and never read as a crossing. The cache is reused
    // (no extra board round trips under the lock): the axes are at rest, so a
    // cached position within its TTL is the position the motion starts from.
    // No sample (limits off, or a link fault) leaves no baseline, and the
    // guard's first sample then seeds it as before. Caller holds mutex_.
    void seed_limit_guard_baseline_locked() {
        limit_guard_baseline_.reset();
        if (!motion_limits_.enabled()) {
            return;
        }
        try {
            refresh_position_cache_locked(false);
            limit_guard_baseline_ = limit_sample_locked();
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG("SkyWatcher", std::string("Motion limit guard: no pre-dispatch sample: ") + e.what());
        }
    }

    static std::string limit_number(double v) {
        char text[32];
        std::snprintf(text, sizeof text, "%.1f", v);
        return text;
    }

    void run_limit_guard(util::OperationContext& ctx) {
        detail::g_limit_guard_started.fetch_add(1);
        detail::g_limit_guard_running.fetch_add(1);
        struct Running {
            ~Running() { detail::g_limit_guard_running.fetch_sub(1); }
        } running;

        // 250 ms while MoveAxis drives an axis, 2 s while only tracking.
        constexpr auto kManualPoll = kGuardManualPoll;
        constexpr auto kTrackingPoll = std::chrono::milliseconds(2000);
        // A stop that failed stays owed and is resent on every tick, sample or not (a faulted link
        // mostly gives none), until it is acked or the link is lost (open-astro#2068).
        bool owed_ra = false;
        bool owed_dec = false;
        bool owed_tracking = false;
        for (;;) {
            std::chrono::milliseconds poll = kTrackingPoll;
            auto crossing = util::LimitCrossing::None;
            util::MotionSample sample;
            bool sampled = false;
            bool stop_ra = false;
            bool stop_dec = false;
            bool stop_tracking = false;
            {
                StateLock lock(lock_gate_);
                // Superseded or cancelled: the newer body (or the
                // disconnect) owns the baseline now.
                if (ctx.stop_reason() != util::StopReason::None) {
                    return;
                }
                const bool manual = manual_axis_slewing_[0] || manual_axis_slewing_[1];
                if (!connected_ || (!manual && !drive_moves_locked())) {
                    limit_guard_baseline_.reset();
                    return;
                }
                if (manual) {
                    poll = kManualPoll;
                }
                if (goto_in_progress_ || parking_ || homing_ || slewing_cached_ || tracking_restart_pending_locked()) {
                    limit_guard_baseline_.reset();
                    owed_ra = owed_dec = owed_tracking = false;  // a newer motion owns the axes
                } else {
                    try {
                        refresh_for_guard_locked();
                        sample = limit_sample_locked();
                        sampled = true;
                        if (limit_guard_baseline_) {
                            crossing = util::crossed(motion_limits_, *limit_guard_baseline_, sample);
                        }
                        // On a crossing the inside baseline stays until the
                        // stops have landed (below).
                        if (crossing == util::LimitCrossing::None) {
                            limit_guard_baseline_ = sample;
                        }
                    } catch (const std::exception& e) {
                        // No sample this poll: the read paths report the
                        // link fault; keep the last good baseline.
                        ALPACA_LOG_DEBUG("SkyWatcher", std::string("Motion limit guard: no sample: ") + e.what());
                    }
                }
                if (crossing != util::LimitCrossing::None) {
                    stop_ra = manual_axis_slewing_[0];
                    stop_dec = manual_axis_slewing_[1];
                    stop_tracking = drive_moves_locked();
                } else {
                    // Only what still runs: a client's own stop in between settles the debt.
                    stop_ra = owed_ra && manual_axis_slewing_[0];
                    stop_dec = owed_dec && manual_axis_slewing_[1];
                    stop_tracking = owed_tracking && drive_moves_locked();
                }
            }
            const bool owed = stop_ra || stop_dec || stop_tracking;
            if ((crossing != util::LimitCrossing::None || owed) && ctx.stop_reason() != util::StopReason::Cancelled) {
                const bool at_floor = crossing == util::LimitCrossing::AltitudeFloor;
                const std::string what =
                    at_floor
                        ? "Minimum altitude limit (" + limit_number(motion_limits_.min_altitude_deg.value_or(0.0)) +
                              " deg) crossed at altitude " + limit_number(sample.altitude_deg) + " deg"
                        : "Meridian limit (" + limit_number(motion_limits_.meridian_limit_minutes.value_or(0.0)) +
                              " min) crossed at " + limit_number(sample.counterweight_up_deg * 4.0) +
                              " min past the meridian";
                if (crossing != util::LimitCrossing::None) {
                    ALPACA_LOG_WARN("SkyWatcher", what + ": stopping" + (stop_tracking ? " tracking" : "") +
                                                      (stop_ra || stop_dec ? " MoveAxis" : ""));
                }
                bool all_stopped = true;
                const auto stop = [&](bool wanted, bool& still_owed, const auto& command) {
                    still_owed = false;
                    if (!wanted) {
                        return;
                    }
                    // A superseded body leaves the stop to the current one,
                    // which may own a MoveAxis started since the decision.
                    if (ctx.stop_reason() != util::StopReason::None) {
                        all_stopped = false;
                        return;
                    }
                    try {
                        command();
                    } catch (const AlpacaException& e) {
                        all_stopped = false;
                        // A lost link is not retried (decision 0009); a fault is.
                        still_owed = e.error_code() != AlpacaError::NotConnected;
                        ALPACA_LOG_ERROR("SkyWatcher", std::string("Motion limit guard: stop failed: ") + e.what());
                    } catch (const std::exception& e) {
                        all_stopped = false;
                        still_owed = true;
                        ALPACA_LOG_ERROR("SkyWatcher", std::string("Motion limit guard: stop failed: ") + e.what());
                    }
                };
                stop(stop_dec, owed_dec, [this] { move_axis(1, 0.0); });
                stop(stop_tracking, owed_tracking, [this] { set_tracking(false); });
                stop(stop_ra, owed_ra, [this] { move_axis(0, 0.0); });
                // Only a sample taken this tick is a baseline; with none the last inside one stays.
                if (all_stopped && sampled) {
                    StateLock lock(lock_gate_);
                    // Not when a sync, goto or newer body has reset or taken
                    // the baseline since the decision.
                    if (ctx.stop_reason() == util::StopReason::None && limit_guard_baseline_) {
                        limit_guard_baseline_ = sample;
                    }
                }
            }
            if (!ctx.wait_for(poll)) {
                return;
            }
        }
    }

    // A slew/park/home task that dies CANCELLED may have launched its goto
    // before the cancel landed (abort in the pre-dispatch window): the goto
    // must not keep running. Best effort — an aborting reaper re-commands or
    // has already stopped the axes; running this before the reaper's join
    // returns keeps the two orderings consistent. An axis that a newer command
    // took from the body's claim is that command's: it gets no stop (#4018).
    // Runs inside the body's SlewClaimScope.
    void stop_axes_if_cancelled_locked() {
        if (!body_cancelled() || !connected_) {
            return;
        }
        for (const int channel : {kAxisRa, kAxisDec}) {
            util::MotionClaim axis = *slew_claim_;
            axis.axes = axis_bit(channel);
            if (motion_owner_.stop_reason(axis) == util::StopReason::Superseded) continue;
            try {
                wire().instant_stop(channel);
                set_commanded_rate_locked(channel - 1, 0.0);
            } catch (...) {
                // Best effort; the aborter already stopped the axes, or the next connect does (open-astro#2407).
                driver_stop_unverified_ = true;
            }
        }
    }

    // ── The MoveAxis cap (open-astro#2407, #2651, #3304) ─────────────────────────────────────────────────────────
    // util::MoveAxisCap owns the per-axis slots, the start guard and the deadline run. The driver supplies one start's
    // body, which carries the jog serial the move left: the body owns the move only while jog_serial_[axis] still has
    // it. A renewal, MoveAxis(axis, 0) and AbortSlew take it over, and a disconnect joins it.

    // A MoveAxis, its answered stop or an answered AbortSlew owns the axis from here (decision 0006 rules 3 and 6,
    // #2651). The cap and the stop body of the jog before it are cancelled, and one that had no body to cancel yet, or
    // that woke while the locks were released, finds the serial moved on when it takes the lock. Returns the new
    // serial.
    std::uint64_t take_over_axis_locked(int axis) {
        move_axis_cap_.cancel(axis);
        stop_ops_[axis].cancel();
        return ++jog_serial_[axis];
    }

    // A MoveAxis start that failed (#3921). Superseded: a slew or a Tracking or rate write commands the axis now (the
    // board has answered this start's stop), so the jog is over. Otherwise nobody else ends it: the start whose reply
    // was lost, the jog it renews, or one whose AbortSlew failed may still move, and a drive it stopped is gone. So the
    // axis is stopped here. Returns the cap to start when that stop fails and leaves a jog on the axis. When the jog
    // also took its axis from a goto or a FindHome, the other axis may still move and no client command ends it
    // (#3903), so the stop check sends the stop to both again. The caller has held the operation lock since the
    // failure, and a closed session reads disconnected or Superseded, so no stop or cap reaches the next one.
    std::optional<util::MoveAxisCap::Ticket> recover_failed_jog_start_locked(StateLock& lock, int axis,
                                                                             std::uint64_t jog, util::StopReason lost) {
        if (!connected_ || jog_serial_[axis] != jog) {
            return std::nullopt;  // a newer MoveAxis or an answered AbortSlew has settled the axis
        }
        if (lost == util::StopReason::Superseded) {
            if (manual_axis_slewing_[axis]) move_axis_leases().note_axis_stopped(axis);  // #2856: the jog it renewed
            manual_axis_slewing_[axis] = false;
            motion_owner_.set_jogging(axis, false);
            return std::nullopt;
        }
        manual_axis_slewing_[axis] = true;
        const bool leftover = leftover_axes_locked() != 0;
        bool stop_failed = false;
        try {
            stop_jog_locked(lock, axis);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("SkyWatcher", std::string("MoveAxis: stop after a failed start: ") + e.what());
            stop_failed = true;
        }
        if (!stop_failed) return std::nullopt;
        motion_owner_.set_jogging(axis, true);
        const auto cap = move_axis_cap_.arm(axis, move_axis_time_limit());
        if (leftover) {
            // The stop check ends the jog too, once it sees the axis at rest. The time limit is for a check that fails.
            tracking_ = false;
            restore_tracking_after_slew_ = false;
            start_stop_check(lock);
        }
        return cap;
    }

    // ── A guide pulse that could not stop its axis (#4328) ──
    // The axis may run on at the guide rate, so it gets what a failed MoveAxis start gets: it reads as jogging and has
    // a cap. No limit guard starts here. A tracking mount has one, which also stops this axis at a limit. With
    // tracking off the cap ends the motion first, and start_limit_guard() must not run on a pulse body: its own stop
    // joins the pulse slot.
    struct PulseRunOn {
        util::MoveAxisCap::Ticket cap;
        std::uint64_t jog = 0;  // jog_serial_ of the axis, as take_over_axis_locked() left it
    };

    // `axis` 0 RA, 1 Dec. `error` is kept for IsPulseGuiding. Returns the cap to start. Caller holds mutex_, connected.
    PulseRunOn note_pulse_ran_on_locked(int axis, const std::string& error) {
        const std::uint64_t jog = take_over_axis_locked(axis);
        manual_axis_slewing_[axis] = true;
        if (axis == 1) dec_offset_running_ = false;  // nothing puts it back: the time limit ends this motion
        motion_owner_.set_jogging(axis, cmd_axis_rate_deg_s_[axis] != 0.0);
        pulse_ran_on_jog_[axis] = jog;
        pulse_errors_[axis] = error;
        return {move_axis_cap_.arm(axis, move_axis_time_limit()), jog};
    }

    // The same for a pulse that did not start, on an axis that took no stop (axis_unstopped_).
    PulseRunOn note_pulse_not_started_locked(int axis, const std::string& why) {
        return note_pulse_ran_on_locked(axis, "PulseGuide on axis " + std::to_string(axis) +
                                                  " did not start and its axis took no stop; the axis may still be "
                                                  "moving: " +
                                                  why);
    }

    // True while `axis` still counts as moving from a pulse that could not stop it, and no newer command has it.
    bool pulse_ran_on_locked(int axis) const {
        return manual_axis_slewing_[axis] && pulse_ran_on_jog_[axis] == jog_serial_[axis];
    }

    // The board answered a newer command that stopped the axis or gave it a rate of its own (a new pulse, or a later
    // stop of the same one), so the cap must not stop it. A Tracking write ends it in end_overtaken_ra_jog_locked().
    void end_pulse_ran_on_locked(int axis) {
        if (pulse_ran_on_locked(axis)) {
            take_over_axis_locked(axis);
            manual_axis_slewing_[axis] = false;
            motion_owner_.set_jogging(axis, false);
        }
    }

    // With no driver lock held. A cap that cannot start stops the axis at once; it logs, since no caller waits.
    void start_pulse_ran_on_limit(const PulseRunOn& ran_on) {
        try {
            start_move_axis_cap(ran_on.cap, ran_on.jog);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("SkyWatcher", std::string("After a failed pulse stop: ") + e.what());
        }
    }

    // What ends a jog that nobody stops: its cap, then the limit guard. With no driver lock held (decision 0006 rule
    // 4). The cap first: a guard that cannot start may fail to stop the axis. A cap that cannot start stops the axis
    // and throws, and a jog that this stop does not end still gets the guard (#3921).
    void start_jog_watches(const util::MoveAxisCap::Ticket& ticket, std::uint64_t jog) {
        try {
            start_move_axis_cap(ticket, jog);
        } catch (const AlpacaException&) {
            bool runs_on = false;
            {
                StateLock lock(lock_gate_, StateLock::Mode::State);
                runs_on = manual_axis_slewing_[ticket.axis] && jog_serial_[ticket.axis] == jog;
            }
            if (runs_on) {
                start_limit_guard();
            }
            throw;
        }
        start_limit_guard();
    }

    // Starts the cap body of `ticket`. With no driver lock held (decision 0006 rule 4).
    void start_move_axis_cap(const util::MoveAxisCap::Ticket& ticket, std::uint64_t owner) {
        const int axis = ticket.axis;
        util::MoveAxisCap::Body body;
        body.hooks = [this, axis, owner](util::OperationContext& ctx) { return move_axis_cap_hooks(axis, owner, ctx); };
        body.outcome = std::bind_front(&SkyWatcherTelescopeDriver::keep_move_axis_cap_outcome, this, axis, owner);
        body.emergency_stop = [this, axis, owner] { return stop_refused_cap(axis, owner); };
        move_axis_cap_.start(ticket, body);
    }

    // The stop of a move whose cap the slot refused (fail closed), only while the move still owns the axis, so it never
    // follows a newer command. A stop that throws is owed to the next connect (driver_stop_unverified_) and throws.
    bool stop_refused_cap(int axis, std::uint64_t owner) {
        StateLock lock(lock_gate_);
        if (!connected_ || !manual_axis_slewing_[axis] || jog_serial_[axis] != owner) {
            return false;
        }
        stop_jog_locked(lock, axis);
        return true;
    }

    // Stops the jog on `axis`, and what is left of the goto it interrupted, and ends it with no tracking restore. A
    // stop that throws leaves the jog its flag and is owed to the next connect. The locks may be released at its end.
    void stop_jog_locked(StateLock& lock, int axis) {
        const bool leftover = leftover_axes_locked() != 0;
        try {
            wire().instant_stop(axis == 0 ? kAxisRa : kAxisDec);
            stop_leftover_axis_locked(&Wire::instant_stop);  // #3306
        } catch (...) {
            driver_stop_unverified_ = true;
            throw;
        }
        advance_model_anchor_locked();
        set_commanded_rate_locked(axis, 0.0);
        if (leftover) set_commanded_rate_locked(1 - axis, 0.0);
        motion_owner_.cancel(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
        manual_axis_slewing_[axis] = false;
        move_axis_leases().note_axis_stopped(axis);  // #2856: the MoveAxis throws, so no route notes this stop
        invalidate_position_cache_locked(false);
        if (leftover || leaves_ra_stopped_locked(axis)) drop_lost_tracking_locked(lock);
    }

    // Stops RA at the end of a pulse that must leave it at rest. Same three attempts as the pulse's own stop, and the
    // same run-on if all fail (#4328), which it returns; nullopt when the board answered one.
    [[nodiscard]] std::optional<PulseRunOn> stop_ra_with_retries_locked(const char* after) {
        constexpr int kAttempts = 3;
        std::string last_error;
        for (int attempt = 0; attempt < kAttempts; ++attempt) {
            try {
                wire().stop_motion(kAxisRa);
                set_commanded_rate_locked(0, 0.0);
                invalidate_position_cache_locked(false);
                return std::nullopt;
            } catch (const std::exception& e) {
                last_error = e.what();
            }
        }
        ALPACA_LOG_ERROR("SkyWatcher", std::string("Pulse: failed to stop RA after ") + after + " (" +
                                           std::to_string(kAttempts) +
                                           " attempts) -- axis may still be moving: " + last_error);
        return note_pulse_ran_on_locked(0, std::string("PulseGuide could not stop RA after ") + after +
                                               "; the axis may still be moving: " + last_error);
    }

    // The driver ended the jog on `axis` and restores nothing: true when RA stands still, which is the jogged axis
    // itself, or the RA leg of the goto that a Dec jog interrupted (#3903). Tracking is off then.
    bool leaves_ra_stopped_locked(int axis) const { return axis == 0 || ra_drive_missing_locked(); }

    // True while the cap body of `axis` still owns its move: connected, not cancelled or superseded, the axis still
    // jogging and no newer MoveAxis call on it. Caller holds mutex_.
    bool move_axis_cap_owns_locked(int axis, std::uint64_t owner, const util::OperationContext& ctx) const {
        return connected_ && ctx.stop_reason() == util::StopReason::None && manual_axis_slewing_[axis] &&
               jog_serial_[axis] == owner;
    }

    // The hooks of one axis's verified stop. Each takes the operation lock for its own exchange and holds none between
    // them (decision 0016). The verification reads that axis alone: its motor controller's running bit, and its own
    // axis angle with the other field pinned (the board's axis frame), so the other axis jogging on never reads as
    // this axis moving.
    util::StopVerifyHooks move_axis_cap_hooks(int axis, std::uint64_t owner, const util::OperationContext& ctx) {
        const int channel = axis == 0 ? kAxisRa : kAxisDec;
        const auto send_stop = [this, axis, channel, owner, &ctx] {
            seams_.move_axis_cap_stop(false);
            StateLock lock(lock_gate_);
            if (!move_axis_cap_owns_locked(axis, owner, ctx)) {
                return;  // a newer command or a disconnect owns the axis: it sends nothing
            }
            limit_stop_unverified_[axis] = clock_.now();
            wire().instant_stop(channel);
            stop_leftover_axis_locked(&Wire::instant_stop);  // #3306: the cap ends the jog as MoveAxis(axis, 0) does
        };
        const auto read_status = [this, channel]() -> std::optional<util::MotionStatusReading> {
            {
                StateLock lock(lock_gate_, StateLock::Mode::State);
                if (!connected_) return std::nullopt;
            }
            const bool running = wire().inquire_status(channel).running;
            return util::MotionStatusReading{running, clock_.now()};
        };
        const auto read_position = [this, axis, channel]() -> std::optional<util::PositionReading> {
            uint32_t cpr = 0;
            {
                StateLock lock(lock_gate_, StateLock::Mode::State);
                if (!connected_) return std::nullopt;
                cpr = axis_params_[axis].counts_per_revolution;
            }
            const double degrees = counts_to_degrees(wire().inquire_position(channel), cpr);
            // The axis's angle: axis 0 reports it as hours (the field axis_movement_arcsec scales back by 15).
            const util::MountPosition position{axis == 0 ? degrees / 15.0 : 0.0, axis == 0 ? 0.0 : degrees};
            return util::PositionReading{position, clock_.now()};
        };
        return {send_stop, read_status, read_position};
    }

    // What the cap kept, only while the body still owns its move. The stop verified: the axis is at rest, with no
    // tracking restore (the client that owned the jog is gone, so the drive stays off), and the next Slewing read
    // raises why (INFO, decision 0007 rule 9: any client jog of 60 s reaches it). The stop did not verify: the flag
    // stays, the axis may still move, and the next connect owes a stop (limit_stop_unverified_).
    // Lease book (#2856): note_axis_stopped() stays here, under the state lock beside the flag write.
    void keep_move_axis_cap_outcome(int axis, std::uint64_t owner, const util::OperationContext& ctx,
                                    util::MoveAxisCap::Outcome outcome, const std::string& text) {
        seams_.move_axis_cap_stop(true);
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (!move_axis_cap_owns_locked(axis, owner, ctx)) {
            return;
        }
        const std::string report = util::MoveAxisCap::report(outcome, last_slew_error_, text);
        // #4328: no MoveAxis ran after a pulse that could not stop its axis, and IsPulseGuiding already raises why the
        // axis ran on. A stop that is verified adds nothing to that.
        if (outcome == util::MoveAxisCap::Outcome::StopFailed || !pulse_ran_on_locked(axis)) {
            last_slew_error_ = report;
        }
        if (outcome == util::MoveAxisCap::Outcome::StopFailed) {
            ALPACA_LOG_WARN("SkyWatcher", report);
            return;
        }
        limit_stop_unverified_[axis].reset();
        move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jog
        const int channel = axis == 0 ? kAxisRa : kAxisDec;
        advance_model_anchor_locked();
        set_commanded_rate_locked(channel - 1, 0.0);
        motion_owner_.cancel(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, channel - 1));
        manual_axis_slewing_[axis] = false;
        // A DeclinationRate offset runs on (#4048): the wait for Dec to stop needs the operation lock.
        if (leaves_ra_stopped_locked(axis)) tracking_ = false;
        invalidate_position_cache_locked(false);
        ALPACA_LOG_INFO("SkyWatcher", report);
    }

    // The axes AbortSlew leaves at rest: RA unless it restored tracking, Dec unless that restore restarted a
    // DeclinationRate offset.
    std::uint8_t abort_axes_at_rest_locked() const {
        if (!tracking_) return util::MotionOwner::kBothAxes;
        return dec_rate_arcsec_per_sec_ == 0.0 ? util::MotionOwner::kSecondaryAxis : std::uint8_t{0};
    }

    void start_abort_verify(const util::MotionClaim& abort_generation) {
        seams_.stop_check_before_start();
        // Held across the ownership check and abort_verify_.start() so a newer stop's start cannot run first and
        // then be replaced by this older one (issue #4057).
        const std::lock_guard<std::mutex> start_lock(abort_verify_start_mutex_);
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            // A watch that holds no axis reads as ended already (abort_braking_locked()).
            if (!connected_ || held_axes_locked(abort_generation) == 0) return;
        }
        try {
            abort_verify_.start(
                [this, abort_generation](util::OperationContext& ctx) { run_abort_verify(ctx, abort_generation); });
        } catch (const std::exception& e) {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            driver_stop_unverified_ = true;  // unverified: the next connect still owes a stop
            const std::string why =
                std::string("AbortSlew: the stop could not be confirmed (the stop check did not start: ") + e.what() +
                ")";
            ALPACA_LOG_ERROR("SkyWatcher", why);
            // Nothing confirms the stop, so Slewing must not read as a stopped mount; newer motion commands that took
            // every axis own Slewing instead.
            const std::uint8_t held = held_axes_locked(abort_generation);
            if (held != 0) {
                add_stop_check_error_locked(why);
                leave_axes_to_client_locked(held);
            }
        }
    }

    // Under mutex_: keeps why a stop is not verified, behind the failure that is stored: Slewing reports both, the
    // first cause first (#4146).
    void add_stop_check_error_locked(const std::string& text) {
        last_slew_error_ += (last_slew_error_.empty() ? "" : "; ") + text;
    }

    // open-astro#2407 (#2396 AB-4), #2966: an accepted ":L" is not an axis at rest. The AbortSlew stop check runs
    // util::run_verified_stop() on its own slot (abort_verify_), after AbortSlew released the driver locks. The caller
    // already sent the stop, so the first send_stop is skipped, also when that stop failed (#3921): ":f" reads each
    // axis's own running bit, which a slow axis sets too, so a stop that never went out does not verify. It checks the
    // axes of `abort_generation` (motion_owner_.observe(), #2263): verified when ":f" reads them stopped and their
    // angles hold still (util::StillnessCheck; an axis it does not check reads as pinned). A round that ends unverified
    // sends ":L" to them again, util::kStopResendRounds stops in all. One that never verifies leaves
    // util::kStopNotVerifiedText for Slewing and owes the next connect a stop. A newer motion command or stop on an
    // axis takes that axis from the check, which goes on for the other one (#4018): nobody else would stop it. When the
    // check fails after that, it runs once more for the axis that is left. Once no axis is left, or after a disconnect
    // or a newer check, every hook sends and reads nothing (decision 0006 rule 6), and the body never cancels its slot,
    // since a cancel would reach the newer check. Each hook takes the locks for its own step only (decision 0016).
    void run_abort_verify(util::OperationContext& ctx, const util::MotionClaim& abort_generation) {
        const auto held_locked = [&] {
            return connected_ && ctx.stop_reason() == util::StopReason::None ? held_axes_locked(abort_generation)
                                                                             : std::uint8_t{0};
        };
        const auto held_axes = [&] {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            return held_locked();
        };
        bool first_stop_already_sent = true;
        const auto send_stop = [&] {
            if (std::exchange(first_stop_already_sent, false)) return;
            StateLock lock(lock_gate_);
            const std::uint8_t held = held_locked();
            if (held == 0) return;
            ALPACA_LOG_WARN("SkyWatcher", "AbortSlew: the mount still reports motion; sending the stop again");
            for (const int channel : {kAxisRa, kAxisDec}) {
                if ((held & axis_bit(channel)) == 0) continue;
                try {
                    wire().instant_stop(channel);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("SkyWatcher", std::string("AbortSlew: repeated stop failed: ") + e.what());
                }
            }
        };
        const auto read_status = [&]() -> std::optional<util::MotionStatusReading> {
            const std::uint8_t held = held_axes();
            if (held == 0) return std::nullopt;
            const bool moving = ((held & axis_bit(kAxisRa)) != 0 && wire().inquire_status(kAxisRa).running) ||
                                ((held & axis_bit(kAxisDec)) != 0 && wire().inquire_status(kAxisDec).running);
            return util::MotionStatusReading{moving, clock_.now()};
        };
        const auto read_position = [&]() -> std::optional<util::PositionReading> {
            uint32_t ra_cpr = 0;
            uint32_t dec_cpr = 0;
            std::uint8_t held = 0;
            {
                StateLock lock(lock_gate_, StateLock::Mode::State);
                held = held_locked();
                ra_cpr = axis_params_[0].counts_per_revolution;
                dec_cpr = axis_params_[1].counts_per_revolution;
            }
            if (held == 0) return std::nullopt;
            // The board's axis frame: axis 0 as hours (the field axis_movement_arcsec scales back by 15).
            const double ra_hours = (held & axis_bit(kAxisRa)) != 0
                                        ? counts_to_degrees(wire().inquire_position(kAxisRa), ra_cpr) / 15.0
                                        : 0.0;
            const double dec_degrees =
                (held & axis_bit(kAxisDec)) != 0 ? counts_to_degrees(wire().inquire_position(kAxisDec), dec_cpr) : 0.0;
            return util::PositionReading{{ra_hours, dec_degrees}, clock_.now()};
        };
        // The runner uses these callbacks synchronously. References keep the captures on this body's stack.
        const util::StopVerifyHooks hooks{std::cref(send_stop), std::cref(read_status), std::cref(read_position)};
        std::uint8_t checked = held_axes();
        while (checked != 0) {
            std::string failure;
            try {
                static_cast<void>(util::run_verified_stop(ctx, clock_, hooks));
            } catch (const AlpacaException& e) {
                failure = e.what();
            }
            StateLock lock(lock_gate_, StateLock::Mode::State);
            const std::uint8_t held = held_locked();
            // Nothing left to check: newer commands, a disconnect or a newer AbortSlew own the axes and Slewing. A
            // failure that a newly taken axis may have caused says nothing about the other one, which is checked again.
            if (held == 0 || (!failure.empty() && held != checked)) {
                checked = held;
                continue;
            }
            abort_braking_watch_.reset();
            if (!failure.empty()) {
                driver_stop_unverified_ = true;  // unverified: the next connect still owes a stop
                add_stop_check_error_locked(failure);
                leave_axes_to_client_locked(held);
                ALPACA_LOG_ERROR("SkyWatcher", last_slew_error_);
                return;
            }
            for (const int axis : {0, 1}) {
                if ((held & axis_bit(axis + 1)) == 0) continue;
                limit_stop_unverified_[axis].reset();
                if (manual_axis_slewing_[axis]) end_jog_at_rest_locked(axis);
            }
            if (held == abort_generation.axes) {
                // Every axis that should rest does: a stop that failed, or that a relink could not send, is made good
                // (#3921).
                relink_stop_.stop_sent();
                driver_stop_unverified_ = false;
            }
            return;
        }
    }

    // #3903: the stop check has seen `axis` at rest, and a jog that its own stop did not reach still counts there
    // (recover_failed_jog_start_locked()). It ends, as its time limit would end it.
    void end_jog_at_rest_locked(int axis) {
        advance_model_anchor_locked();
        take_over_axis_locked(axis);
        set_commanded_rate_locked(axis, 0.0);
        manual_axis_slewing_[axis] = false;
        motion_owner_.set_jogging(axis, false);
        move_axis_leases().note_axis_stopped(axis);
        if (leaves_ra_stopped_locked(axis)) tracking_ = false;
        invalidate_position_cache_locked(false);
    }

    void cancel_async_tasks() {
        // First: the limit guard stops motion through move_axis(), which
        // spawns a stop task, so it must be gone before those are joined.
        limit_guard_.cancel_all_and_join();
        abort_verify_.cancel_all_and_join();
        // The status poll (decision 0010) only reads, but its exchanges must
        // be done before a disconnect closes the transport.
        status_poll_.cancel_all_and_join();
        // Cancel every slot body before joining any, so they unwind in
        // parallel; the slots join below with no driver mutex held.
        slew_.cancel();
        move_axis_cap_.cancel_all();
        stop_ops_[0].cancel();
        stop_ops_[1].cancel();
        pulse_ops_[0].cancel();
        pulse_ops_[1].cancel();
        rate_verify_.cancel();
        duty_.cancel();
        seams_.slots_cancelled.run_noexcept();  // test seam: also runs in the destructor
        slew_.cancel_all_and_join();
        pulse_ops_[0].cancel_all_and_join();
        pulse_ops_[1].cancel_all_and_join();
        move_axis_cap_.join();  // after the pulses: one whose stop failed starts a cap on its way out (#4328)
        stop_ops_[0].cancel_all_and_join();
        stop_ops_[1].cancel_all_and_join();
        rate_verify_.cancel_all_and_join();
        stop_duty_worker();
        seams_.slots_joined.run_noexcept();  // test seam: also runs in the destructor
    }

    // ── Slew and stop slots ─────────────────────────────────────────────────
    //
    // Slew, goto, Park and FindHome bodies share one slot (slew_); the
    // MoveAxis(axis, 0) stop-completion body of each axis has its own
    // (stop_ops_[axis]) with its own generation, so a stop on one axis never
    // marks the other axis's body Superseded (CONTEXT.md, "Cancelled vs
    // superseded"). A start does not wait for the body it replaces, so every
    // initiator CLAIMS the slot under mutex_ first: the bump makes the old
    // body Superseded in the same locked step that sets the new operation's
    // flags, and an old body checks owns_slew_state_locked() under that same
    // mutex_ before it touches a flag or the axes.

    // The slot context of the body running on this thread; null on every other
    // thread (a synchronous SlewToCoordinates on its HTTP thread, the pulse and
    // duty bodies, which take no BodyScope). The wait and cancellation helpers
    // below consult it, so the same helpers serve a body and a synchronous caller.
    static inline thread_local util::OperationContext* body_ctx_ = nullptr;

    struct BodyScope {
        explicit BodyScope(util::OperationContext& ctx) { body_ctx_ = &ctx; }
        BodyScope(const BodyScope&) = delete;
        BodyScope& operator=(const BodyScope&) = delete;
        ~BodyScope() { body_ctx_ = nullptr; }
    };

    // #2263: the claim of the slew, Park or FindHome running on this thread (see "Motion claims"); null on
    // every other thread. A SlewClaimScope sets it for the operation's life and ends the claim with
    // MotionOwner::finished() when the operation ends, on every exit, a throw included, so a PulseGuide is
    // accepted again. Declared after the operation's StateLock, so the end lands under the same lock hold that
    // clears the operation's Slewing flags: a client that reads Slewing false is never refused.
    // Invariant: each slew body runs on its own slot thread, and the synchronous slew clears it on exit
    // (~SlewClaimScope), so no other command ever runs on a thread where it is set.
    static inline thread_local util::MotionClaim* slew_claim_ = nullptr;

    struct SlewClaimScope {
        SlewClaimScope(SkyWatcherTelescopeDriver& owner, StateLock& held, const util::MotionClaim& first)
            : driver(owner), lock(held), claim(first) {
            slew_claim_ = &claim;
        }
        SlewClaimScope(const SlewClaimScope&) = delete;
        SlewClaimScope& operator=(const SlewClaimScope&) = delete;
        ~SlewClaimScope() {
            slew_claim_ = nullptr;
            try {
                if (!lock.owns_lock()) {
                    lock.lock();
                }
                driver.motion_owner_.finished(claim);
            } catch (...) {  // NOLINT(bugprone-empty-catch): a destructor; the next both-axes claim replaces it
            }
        }

        SkyWatcherTelescopeDriver& driver;
        StateLock& lock;
        util::MotionClaim claim;  // the operation's newest claim
    };

    // #4018: the watch of the AbortSlew that restores tracking on this thread; null on every other thread. It follows
    // the claims of that restore, so when the restore fails the stop check still has the axes the restore started.
    static inline thread_local util::MotionClaim* abort_claims_ = nullptr;

    struct AbortClaimScope {
        explicit AbortClaimScope(util::MotionClaim& watch) { abort_claims_ = &watch; }
        AbortClaimScope(const AbortClaimScope&) = delete;
        AbortClaimScope& operator=(const AbortClaimScope&) = delete;
        ~AbortClaimScope() { abort_claims_ = nullptr; }
    };

    // True when the body running on this thread has been cancelled or replaced.
    bool body_stopped() const { return body_ctx_ && body_ctx_->stop_reason() != util::StopReason::None; }
    bool body_cancelled() const { return body_ctx_ && body_ctx_->stop_reason() == util::StopReason::Cancelled; }

    // A sleep with mutex_ released. In a body it goes through the slot, so a
    // cancel or a replacement wakes it at once; elsewhere, the plain clock.
    void body_sleep(std::chrono::nanoseconds d) const {
        if (body_ctx_) {
            body_ctx_->wait_for(d);
            if (body_ctx_->stop_reason() != util::StopReason::None) {
                seams_.stopped_body_wake();
            }
        } else {
            clock_.sleep_for(d);
        }
    }

    // False once a newer operation has replaced this body: it then leaves every
    // flag and the axes to that operation. Caller holds mutex_.
    static bool owns_slew_state_locked(const util::OperationContext& ctx) {
        return ctx.stop_reason() != util::StopReason::Superseded;
    }

    struct SlewStart {
        util::MotionClaim axes;
        std::uint64_t session = 0;
        std::array<std::uint64_t, 2> jogs{};  // jog_serial_ at the claim
    };

    // Caller holds mutex_, immediately before it sets the new operation's flags.
    // The body being replaced is Superseded from here on, so it will not clear
    // its own phase flag; clear both here (the initiator sets its own after).
    // Returns whether a body or a MoveAxis was in flight (now superseded): only then is there
    // a motion nobody will stop if the start is refused. `claim` is the new
    // operation's claim on both axes, for its SlewClaimScope.
    // A pulse in flight on either axis is superseded too, without a join
    // (decision 0006 rule 3, #2416): the goto, Park or FindHome re-commands
    // both axes, and the pulse body sends neither axis anything more. A pulse
    // counts as a body in flight, since its axis may be moving at the guide rate.
    bool claim_slew_slot_locked(SlewStart& claim, bool keep_jogs = false) {
        // A MoveAxis too (#3903): a refused start leaves it without its time limit, and Slewing reads false over it.
        const bool displaced = slew_.running() || pulse_ops_[0].running() || pulse_ops_[1].running() ||
                               manual_axis_slewing_[0] || manual_axis_slewing_[1] || motion_owner_.jogging(0) ||
                               motion_owner_.jogging(1);
        slew_generation_.bump();
        // A synchronous slew reads position before dispatch. If both that read and its failure stop
        // fail, the jog is still live. Dispatch or an answered stop clears it with the commanded rate.
        claim = {keep_jogs ? motion_owner_.claim_slew_keep_jogs() : motion_owner_.claim(util::MotionCommand::Slew),
                 session_generation_,
                 {jog_serial_[0], jog_serial_[1]}};
        ended_leg_axes_ = 0;
        supersede_pulse_locked(0);
        supersede_pulse_locked(1);
        move_axis_cap_.cancel_all();  // #2651: the slew took both axes; no cap has a jog left to stop
        // The replaced body is Superseded and leaves the axes to this
        // operation; abandon_slew_body_locked() skips a stop once the flag
        // is down, so only a canceller that stopped the axes may clear it.
        parking_ = false;
        homing_ = false;
        // The replaced goto's 8 s Slewing window is not the new operation's
        // (FindHome never passes wait_for_slew_complete, which would end it);
        // an initiator that wants a window sets its own after the claim.
        slew_hold_.clear();
        return displaced;
    }

    // Call without mutex_ held. Starts the body on the slew slot; when the slot
    // refuses (stale bound, or no thread), `rollback_locked` undoes the flags
    // the initiator published and the AlpacaException goes to the caller.
    // `displaced` is claim_slew_slot_locked()'s result: a refused start that
    // replaced nothing cancels nothing (a tracking mount keeps tracking).
    template <typename Rollback>
    void start_slew_body(std::function<void(util::OperationContext&)> body, bool displaced, const SlewStart& claim,
                         Rollback&& rollback_locked) {
        try {
            slew_.start(std::move(body));
        } catch (...) {
            StateLock lock(lock_gate_);
            motion_owner_.finished(claim.axes);  // no body will end it
            if (claim.session != session_generation_) {
                throw;  // the refusal belongs to a retired claim; preserve the replacement's state and drive
            }
            rollback_locked();
            if (displaced && !stop_axes_and_drive_locked()) {
                resend_failed_slew_stop_locked(lock);
            }
            throw;
        }
    }

    // The claim before a refused start() already told the body in flight it is
    // Superseded, so it skips its own stop and nothing else will halt the axes
    // it was driving. Unpark during a Park ends the park's motion with it too.
    // Best effort, like stop_axes_if_cancelled_locked(). False when a stop failed.
    bool stop_axes_and_drive_locked() {
        // The RA axis is taken here, so a pending rate-applied check ends first
        // (it would resend :I/:J and restart RA while Tracking reads false).
        cancel_rate_verify_locked();
        bool stopped = false;
        try {
            wire().stop_both(&Wire::instant_stop);
            set_commanded_rate_locked(0, 0.0);
            set_commanded_rate_locked(1, 0.0);
            invalidate_position_cache_locked(false);
            stopped = true;
        } catch (...) {
            driver_stop_unverified_ = true;  // the superseded driver motion may still run on the refusing axis
        }
        // Same published state as AbortSlew: the drive is stopped, so neither
        // Tracking nor a pending tracking restore may claim otherwise.
        goto_in_progress_ = false;
        restoring_tracking_ = false;
        restore_tracking_after_slew_ = false;
        tracking_ = false;
        return stopped;
    }

    // `errors` is a by-value parameter only so the caller owns the returned string: an empty default.
    std::string stop_axes_after_operation_failure_locked(std::string errors = {}) {
        cancel_rate_verify_locked();
        const auto stop = [&](int axis, int index) {
            try {
                wire().instant_stop(axis);
                set_commanded_rate_locked(index, 0.0);
                if (axis == kAxisDec) end_stopped_dec_offset_locked();
            } catch (const std::exception& ex) {
                if (!errors.empty()) errors += "; ";
                errors += "axis " + std::to_string(axis) + ": " + ex.what();
            } catch (...) {
                if (!errors.empty()) errors += "; ";
                errors += "axis " + std::to_string(axis) + ": unknown stop error";
            }
        };
        stop(kAxisRa, 0);
        stop(kAxisDec, 1);
        if (!errors.empty()) {
            // open-astro#2407: the axes may still run, and the next connect stops them first.
            driver_stop_unverified_ = true;
        }
        return errors;
    }

    // open-astro#2407: SiteLongitude sets the sidereal time a GoTo aims by, its re-gotos re-aim by and the limit
    // guard measures by. Changed mid-motion it moves the target under a slew in flight, so it is refused until the
    // GoTo, Park, FindHome or MoveAxis ends. Pulses and tracking do not block it. UTCDate is not refused: decision
    // 0001 rule 2 accepts every write on an undisciplined host.
    void refuse_time_base_write_while_moving_locked(const char* what) const {
        if (connected_ && driver_motion_active_locked()) {
            throw AlpacaException(std::string(what) +
                                      " cannot change while the mount slews or a MoveAxis runs: it sets the sidereal "
                                      "time the slew aims by",
                                  AlpacaError::InvalidOperation);
        }
    }

    // A GoTo, Park, FindHome or MoveAxis this driver issued is under way (open-astro#2407). Pulses and tracking
    // are not: a tracking axis is left running across a relink, as before.
    bool driver_motion_active_locked() const {
        return goto_in_progress_ || parking_ || homing_ || slewing_cached_ || manual_axis_slewing_[0] ||
               manual_axis_slewing_[1];
    }

    // A refusal on one axis still leaves an open link to stop the other before closing.
    void stop_axes_before_close_locked(bool driver_motion_before_cancel) {
        bool both_stopped = true;
        const Wire protocol = wire();
        for (const int axis : {kAxisRa, kAxisDec}) {
            try {
                protocol.stop_motion(axis);
            } catch (...) {
                both_stopped = false;
            }
        }
        if (both_stopped) {
            relink_stop_.stop_sent();
            driver_stop_unverified_ = false;
        } else {
            relink_stop_.note_link_lost(driver_motion_before_cancel || driver_motion_active_locked());
        }
    }

    // Called where a link loss or a failed disconnect stop ends a session: a driver motion still under way
    // is owed a stop on the next connect (adopt_surviving_motion_locked()), however short the outage.
    // A stop still being checked counts: the board may not have obeyed it (#3348).
    void note_motion_at_link_loss_locked() {
        relink_stop_.note_link_lost(driver_motion_active_locked() || abort_braking_locked());
    }

    // A Park or FindHome body that failed. A MoveAxis is refused while parking and takes no slot claim during a
    // FindHome, so it never supersedes the body and owns neither its axes nor its failure (open-astro#2552): only
    // a supersession or a cancellation does, and that path is abandon_slew_body_locked(). No epoch check, then: a
    // MoveAxis during a FindHome used to make this return before homing_ dropped, and Slewing stayed true with
    // nothing moving.
    // Every caller has checked under the lock it still holds that the body is neither cancelled nor superseded.
    // `by_client`: a client's motion command took the axes, which is no fault to warn about (decision 0007 rule 9).
    // `lock` as in start_stop_check().
    void fail_async_phase_locked(StateLock& lock, util::OperationContext& ctx, bool& phase_flag,
                                 const std::string& message, bool by_client = false) {
        const std::string stop_error = stop_axes_after_operation_failure_locked();
        if (!owns_slew_state_locked(ctx) || ctx.stop_reason() != util::StopReason::None) {
            return;
        }
        phase_flag = false;
        parked_ = false;
        at_home_ = false;
        goto_in_progress_ = false;
        restoring_tracking_ = false;
        restore_tracking_after_slew_ = false;
        const auto full_error = stop_error.empty() ? message
                                                   : message + "; stopping after failure failed: " + stop_error +
                                                         "; the mount may still be moving";
        last_slew_error_ = full_error;
        // Also when the stop failed (#4395): the error speaks for Slewing, and a flag left set keeps both axes busy, so
        // Tracking holds its value over RA at rest and a rate write is only stored.
        tracking_ = false;
        set_slewing_cached_false_locked();
        slew_hold_.clear();
        invalidate_position_cache_locked(false);
        if (by_client && stop_error.empty()) {
            ALPACA_LOG_INFO("SkyWatcher", full_error);
        } else {
            ALPACA_LOG_WARN("SkyWatcher", full_error);
        }
        if (!stop_error.empty()) {
            ALPACA_LOG_ERROR("SkyWatcher", "Stop after async motion failure failed: " + stop_error +
                                               "; the mount may still be moving");
            resend_failed_slew_stop_locked(lock);
        }
    }

    // #2824, #2823: a Park past util::park_time_budget() or an AutoHome past util::kMaxHomeSearchDuration. Both axes
    // get the shared verified stop (util::run_verified_stop(), the locks released), then the phase (`phase_flag`:
    // parking_ or homing_) fails as fail_async_phase_locked() fails it, with `timed_out`. A stop that does not verify
    // keeps its error for Slewing and owes the next connect a stop. A cancelled or superseded body leaves the axes to
    // the newer owner. A FindHome accepts a MoveAxis at any time, also while the locks are released here: no stop goes
    // out under a jog, and the verified stop runs again once the client has ended it (#4018).
    void fail_phase_at_deadline_locked(StateLock& lock, util::OperationContext& ctx, bool& phase_flag,
                                       const std::string& timed_out) {
        const auto owns_locked = [&] {
            return connected_ && phase_flag && ctx.stop_reason() == util::StopReason::None;
        };
        const auto send_stop = [&] {
            StateLock stop_lock(lock_gate_);
            if (!owns_locked() || must_wait_for_jog_locked()) return;
            wire().stop_both(&Wire::instant_stop);
        };
        const auto read_status = [this]() -> std::optional<util::MotionStatusReading> {
            const bool running = wire().inquire_status(kAxisRa).running || wire().inquire_status(kAxisDec).running;
            return util::MotionStatusReading{running, clock_.now()};
        };
        const auto read_position = [this]() -> std::optional<util::PositionReading> {
            uint32_t ra_cpr = 0;
            uint32_t dec_cpr = 0;
            {
                StateLock state(lock_gate_, StateLock::Mode::State);
                if (!connected_) return std::nullopt;
                ra_cpr = axis_params_[0].counts_per_revolution;
                dec_cpr = axis_params_[1].counts_per_revolution;
            }
            // The board's axis frame: axis 0 as hours (the field axis_movement_arcsec scales back by 15).
            const double ra_degrees = counts_to_degrees(wire().inquire_position(kAxisRa), ra_cpr);
            const double dec_degrees = counts_to_degrees(wire().inquire_position(kAxisDec), dec_cpr);
            return util::PositionReading{{ra_degrees / 15.0, dec_degrees}, clock_.now()};
        };
        // The runner uses these callbacks synchronously. References keep the captures on this body's stack.
        const util::StopVerifyHooks hooks{std::cref(send_stop), std::cref(read_status), std::cref(read_position)};
        std::string stop_failure;
        std::uint64_t jogs[2] = {};
        do {
            wait_for_jog_end_locked(lock);
            jogs[0] = jog_serial_[0];
            jogs[1] = jog_serial_[1];
            stop_failure.clear();
            lock.unlock();
            try {
                static_cast<void>(util::run_verified_stop(ctx, clock_, hooks));  // false: stopped, checked below
            } catch (const AlpacaException& e) {
                stop_failure = e.what();
            }
            lock.lock();
            if (ctx.stop_reason() != util::StopReason::None) {
                abandon_slew_body_locked(ctx, phase_flag);
                return;
            }
        } while (must_wait_for_jog_locked() || jog_serial_[0] != jogs[0] || jog_serial_[1] != jogs[1]);
        if (stop_failure.empty()) {
            fail_async_phase_locked(lock, ctx, phase_flag, timed_out + "; the driver stopped the mount");
            return;
        }
        driver_stop_unverified_ = true;  // unverified: the next connect still owes a stop
        leave_axes_to_client_locked(util::MotionOwner::kBothAxes);
        fail_async_phase_locked(lock, ctx, phase_flag,
                                timed_out + "; the stop failed (" + stop_failure + "), the mount may still be moving");
    }

    // A Park or FindHome body that failed or was stopped: end its phase flag
    // unless a newer operation owns it, and stop the axes if cancelled. A
    // flag already down means AbortSlew or Unpark stopped the axes and ended
    // the operation (open-astro#2604): nothing is left to send.
    void abandon_slew_body_locked(util::OperationContext& ctx, bool& phase_flag) {
        if (!owns_slew_state_locked(ctx) || !phase_flag) {
            return;
        }
        phase_flag = false;
        set_slewing_cached_false_locked();
        stop_axes_if_cancelled_locked();
    }

    // For a slew, Park or FindHome body at its entry. A stop between the claim and the slot start meets no body to
    // cancel, only the claim (#3921), so the body cancels itself and ends as one that a stop reached in time. Only a
    // stop counts: a MoveAxis takes an axis from a FindHome's claim, and the body then ends as failed, also when the
    // MoveAxis has been stopped again (find_home_overtaken_locked()). stop_reason() would hide the stop when a command
    // after it, a Tracking=true say, took an axis: that claim reads Superseded.
    void cancel_body_of_stopped_claim_locked(const util::OperationContext& ctx, const SlewStart& claim) {
        if (owns_slew_state_locked(ctx) &&
            motion_owner_.observe(util::MotionOwner::kBothAxes).cancels != claim.axes.cancels) {
            slew_.cancel();  // this body, since no newer one has taken the slot
        }
    }

    // For the FindHome body at its entry (#3903): true when a MoveAxis took an axis and its stop came too, both before
    // the body. That stop cancels the claim as AbortSlew does, but the FindHome ends as failed: the client was told
    // that it started. An AbortSlew that failed owes its stop still, and the body sends it.
    bool find_home_overtaken_locked(const util::OperationContext& ctx, const SlewStart& claim) const {
        return connected_ && homing_ && ctx.stop_reason() == util::StopReason::None && !driver_stop_unverified_ &&
               (jog_serial_[0] != claim.jogs[0] || jog_serial_[1] != claim.jogs[1]) &&
               motion_owner_.observe(util::MotionOwner::kBothAxes).cancels != claim.axes.cancels;
    }

    // True when a Park or FindHome was ended before its body took the lock: the body sends no motion. An Unpark or an
    // answered AbortSlew has dropped the phase flag; after a failed AbortSlew the body stops the axes.
    bool ended_before_start_locked(util::OperationContext& ctx, const SlewStart& claim, bool& phase_flag) {
        cancel_body_of_stopped_claim_locked(ctx, claim);
        if (connected_ && phase_flag && ctx.stop_reason() == util::StopReason::None) {
            return false;
        }
        abandon_slew_body_locked(ctx, phase_flag);
        return true;
    }

    // The async goto body's failure path (open-astro#575). A cancellation
    // (AbortSlew, disconnect) or a replacement is not a failure -- the
    // canceller already owns clearing/replacing last_slew_error_. The epoch
    // covers a supersession in the dispatch's unlock windows ("Slew superseded
    // before dispatch" after a MoveAxis/AbortSlew already cleared it): any
    // newer command that cleared the slot owns it now. last_slew_error_ stays
    // a driver member rather than the slot's last_failure(): AbortSlew,
    // MoveAxis and a reconnect must clear it without starting a body.
    // Returns true when this failure owns the axes and its stop was answered. `lock` as in start_stop_check().
    bool fail_async_slew_locked(StateLock& lock, util::OperationContext& ctx, uint64_t slew_epoch,
                                const std::string& message) {
        if (!owns_slew_state_locked(ctx)) {
            return false;
        }
        // open-astro#2407: a goto that timed out, or whose dispatch, wait or
        // landing threw, can leave an axis running, so the failure stops both
        // axes before Slewing drops. A newer command that cleared the epoch
        // (MoveAxis, AbortSlew, a reconnect) owns the axes instead.
        const auto failure_owns_axes = [&] {
            return owns_slew_state_locked(ctx) && ctx.stop_reason() == util::StopReason::None &&
                   slew_error_epoch_ == slew_epoch;
        };
        std::string stop_error;
        bool stopped = false;
        if (connected_ && failure_owns_axes()) {
            stop_error = stop_axes_after_operation_failure_locked();
            // Each instant stop drops only the state lock. A replacement must claim
            // the slew generation under the operation lock, which this body still holds.
            stopped = stop_error.empty();
        }
        goto_in_progress_ = false;
        restoring_tracking_ = false;
        // A cancelled goto (AbortSlew throws "Slew wait cancelled") must not
        // leave its dispatch stamp for the next landing's overhead EMA.
        last_goto_dispatch_time_ = std::chrono::steady_clock::time_point{};
        set_slewing_cached_false_locked();
        slew_hold_.clear();
        const bool answered = stopped && failure_owns_axes();
        if (failure_owns_axes()) {
            if (stopped) {
                // Both axes are stopped: the drive is off, and the restart the
                // landing would have made is not owed.
                tracking_ = false;
                restore_tracking_after_slew_ = false;
                invalidate_position_cache_locked(false);
            }
            last_slew_error_ = stop_error.empty() ? message
                                                  : message + "; stopping after failure failed: " + stop_error +
                                                        "; the mount may still be moving";
        }
        if (!stop_error.empty()) {
            ALPACA_LOG_ERROR("SkyWatcher",
                             "Stop after async slew failure failed: " + stop_error + "; the mount may still be moving");
        }
        // open-astro#2635: an AbortSlew whose stops were answered starts a new epoch before the body it cancelled
        // takes mutex_ back, so that goto's axes are AbortSlew's: nothing is left to send, as for Park and FindHome
        // (abandon_slew_body_locked()). A disconnect cancels the body with the epoch unchanged and keeps this stop.
        if (slew_error_epoch_ == slew_epoch) {
            stop_axes_if_cancelled_locked();
        }
        if (!stop_error.empty() && failure_owns_axes()) {
            resend_failed_slew_stop_locked(lock);
        }
        return answered;
    }

    // #2699: a GoTo past its 180 s deadline whose stop of both axes was answered, #3921: a slew whose AbortSlew failed,
    // and #4395: a slew, Park or FindHome that failed and whose own stop failed too. An answered ":L" is not an axis at
    // rest, so the AbortSlew stop check (run_abort_verify()) confirms it: Slewing holds true until the axes read
    // stopped and still (abort_braking_watch_), ":L" is sent again as util::StopVerifier asks, and a stop that never
    // verifies leaves util::kStopNotVerifiedText for Slewing and owes the next connect a stop. A newer motion command
    // or stop takes its own axis from the check (#4018). `lock` is held on entry and on return, released around the
    // start.
    void start_stop_check(StateLock& lock, std::uint8_t axes = util::MotionOwner::kBothAxes) {
        const util::MotionClaim watch = motion_owner_.observe(axes);
        leave_axes_to_client_locked(watch.axes);
        abort_braking_watch_ = watch;
        lock.unlock();
        start_abort_verify(watch);
        lock.lock();
    }

    // #3921, #4395: a slew, Park or FindHome failed and so did its stop, so an axis may run on: a MoveAxis that it had
    // taken over has lost its time limit, an axis at a home search speed has no target that would end it, and a goto
    // leg runs to its target. As after an AbortSlew that failed, the stop check sends the stop again, to both axes.
    // RA is one of them, so Tracking goes off.
    void resend_failed_slew_stop_locked(StateLock& lock) {
        tracking_ = false;
        restore_tracking_after_slew_ = false;
        start_stop_check(lock);
    }

    // #4395: no command has `axes`, and one that still turns at a speed is the client's to stop: Tracking=false stops
    // RA when no rate is commanded (ra_running_unowned_locked()), and a Tracking write or DeclinationRate=0 stops Dec
    // (stop_surviving_dec_locked()) until it has been read at rest. Called when a stop check starts after a driver
    // motion, not only when one gives up: a command may take an axis from the check and fail to stop it too, and with a
    // rate left here the position would go on moving over an axis that the check stopped. The rate is written past
    // set_commanded_rate_locked(), which would end the jog that recover_failed_jog_start_locked() leaves to the check
    // and its time limit. Under mutex_.
    void leave_axes_to_client_locked(std::uint8_t axes) {
        if ((axes & axis_bit(kAxisRa)) != 0) cmd_axis_rate_deg_s_[0] = 0.0;
        if ((axes & axis_bit(kAxisDec)) != 0) {
            cmd_axis_rate_deg_s_[1] = 0.0;
            dec_survived_ = true;
        }
    }

    // The one start path of the four goto initiators (SlewToCoordinates[Async],
    // SlewToTarget[Async]; the Target forms call the Coordinates ones), and the
    // only place the open-astro#436 altitude check runs for them. Park and
    // FindHome do not come through here: they are exempt from the limits.
    // Caller holds initiator_mutex_ and not mutex_.
    //   Async (`body` set): gates, claims the slot, publishes the initiator's
    //   flags, starts the body and returns an unlocked lock.
    //   Synchronous (`body` empty): gates, stops any body in flight, and
    //   returns with mutex_ held for the caller to run the goto itself.
    StateLock start_goto(const char* who, double ra, double dec,
                         std::function<void(util::OperationContext&, uint64_t, const SlewStart&)> body,
                         SlewStart* claim_out = nullptr) {
        util::validate_ra_dec(ra, dec, who);  // #2257: the argument check runs first
        const auto check_request_locked = [&] {
            check_writable_locked();
            check_not_parked_locked(who);
            require_site_locked();
            check_target_altitude_locked(ra, dec, who);
            // ITelescopeV4: an equatorial slew with Tracking false is InvalidOperation
            // (open-astro#1274). Read it as the Tracking getter does.
            if (!read_tracking_locked()) {
                throw AlpacaException(std::string(who) + " requires Tracking to be true",
                                      AlpacaError::InvalidOperation);
            }
        };
        {
            // A refused goto must not supersede a goto, park or pulse in flight,
            // so gate BEFORE touching them (the copy below re-checks).
            StateLock gate(lock_gate_);
            check_request_locked();
        }
        StateLock lock(lock_gate_);
        check_request_locked();
        SlewStart claim;
        if (!body) {
            // Decision 0006 rule 3: supersede, never join. The claim bumps the
            // slot generation, so a running body sees Superseded under the lock
            // before it touches an axis.
            claim_slew_slot_locked(*claim_out, /*keep_jogs=*/true);
            return lock;
        }
        const bool displaced = claim_slew_slot_locked(claim);
        invalidate_position_cache_locked(false);
        slewing_cached_ = true;
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that retries a rejected goto must not be told the OLD goto failed.
        clear_last_slew_error_locked();
        const uint64_t slew_epoch = slew_error_epoch_;
        // Slewing must read true once this returns, but goto_in_progress_ is
        // only set when the body takes mutex_. This window covers that gap for
        // client reads; landing detection ignores it.
        slew_hold_.arm(clock_.now(), std::chrono::seconds(8));
        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        restore_tracking_after_slew_ = tracking_;
        manual_axis_slewing_[0] = false;
        manual_axis_slewing_[1] = false;
        goto_in_progress_ = false;
        restoring_tracking_ = false;
        parked_ = false;
        at_home_ = false;
        lock.unlock();
        std::function<void(util::OperationContext&)> run =
            [body = std::move(body), slew_epoch, claim](util::OperationContext& ctx) { body(ctx, slew_epoch, claim); };
        start_slew_body(std::move(run), displaced, claim, [this] {
            set_slewing_cached_false_locked();
            slew_hold_.clear();
            if (!tracking_) {
                // Tracking=false came in after the claim and left the stop of RA to the landing (#3903).
                stop_axes_and_drive_locked();
            }
        });
        return lock;
    }

    util::AsyncOperation& stop_op(int axis) { return stop_ops_[axis]; }

public:
    // The hook and spawn seams, for seams_for_testing().
    SkyWatcherTelescopeSeams& seams() { return seams_; }

    bool pulse_hold_active_for_testing(int axis) const {
        StateLock lock(lock_gate_);
        return pulse_hold_[axis - 1].active(clock_.now());
    }

    std::pair<double, double> optics_for_testing() const {
        return {aperture_diameter_m_.load(), focal_length_m_.load()};
    }

    SiteForTesting site_for_testing() const {
        SiteForTesting site;
        if (site_latitude_set_.load()) site.latitude = site_latitude_.load();
        if (site_elevation_set_.load()) site.elevation = site_elevation_m_.load();
        std::lock_guard<std::mutex> lock(client_clock_mutex_);
        if (client_clock_.site_longitude_set) site.longitude = client_clock_.site_longitude;
        return site;
    }

    void set_status_poll_paused_for_testing(bool paused) { status_poll_paused_for_testing_.store(paused); }

    bool limit_guard_live_for_testing() const { return limit_guard_.live(); }

private:
    // Per-axis (open-astro#620): a pulse on one axis must never cancel or
    // join the other axis's pulse body -- ASCOM allows RA and Dec PulseGuide
    // to run concurrently. Call without mutex_ held (AsyncOperation rule 10):
    // the join waits for the body, which may need mutex_ to return. @p axis is kAxisRa or kAxisDec.
    void stop_pulse_op(int axis) { pulse_ops_[axis - 1].cancel_all_and_join(); }

    // #2263, decision 0006 rule 3: a moving MoveAxis supersedes the pulse on its own axis (`axis` 0 RA, 1 Dec)
    // without a join, and a goto, Park or FindHome both pulses (claim_slew_slot_locked(), #2416). Under mutex_ it
    // takes the pulse's published state (IsPulseGuiding, the hold window) and its sequence, so the old body owns
    // nothing any more, and cancel()s the slot to wake it. The body checks its sequence under mutex_ before every
    // exchange and sends its axis nothing more; the newer command's own claim makes a dispatch stop-wait it is
    // parked in give up the same way.
    void supersede_pulse_locked(int axis) {
        ++pulse_seq_[axis];
        pulse_axis_active_[axis] = false;
        pulse_axis_in_motion_[axis] = false;
        pulse_hold_[axis].clear();
        pulse_ops_[axis].cancel();
    }

    // #2503: the driver's own goto or FindHome is still running, read from its flags rather than its claim. A jog
    // between start_goto()'s or find_home()'s unlock and the body's first dispatch takes an axis from the slew claim
    // (a one-axis claim on its own thread), so slew_running() reads false there while the body is still to
    // dispatch both axes. Each term makes Slewing read true, so a client that reads Slewing false is never refused.
    // A Park is refused earlier, by check_not_parked_locked(). Under mutex_.
    bool own_slew_in_flight_locked(util::HoldWindow::mono now) const {
        return goto_in_progress_ || restoring_tracking_ || homing_ || slew_hold_.active(now);
    }

    // Both-axes wrapper for the stop paths that stop BOTH axes afterwards:
    // AbortSlew, and sync_to_coordinates(), which stops both for its ":E"
    // writes (disconnect joins in cancel_async_tasks()). A goto, Park or
    // FindHome supersedes the pulses instead (claim_slew_slot_locked(),
    // #2416); MoveAxis(axis, 0) stops only its own axis's body
    // (open-astro#620, open-astro#630). Cancel BOTH before joining either
    // (mirrors cancel_async_tasks()): joining RA first would let the
    // still-uncancelled Dec body run to completion (sending its own
    // stop/offset-reapply I/O) while this reaper waits on RA, instead of both
    // unwinding in parallel.
    void stop_pulse_ops() {
        pulse_ops_[kAxisRa - 1].cancel();
        pulse_ops_[kAxisDec - 1].cancel();
        stop_pulse_op(kAxisRa);
        stop_pulse_op(kAxisDec);
    }

    // Ends a pending rate-applied check. Safe with mutex_ held (and called
    // with it held): cancel() never joins. Bumping the epoch under mutex_ is
    // what keeps a check that is past its last wait from resending ":I"+":J"
    // after the caller took the RA axis (its resend runs under mutex_ and
    // compares the epoch).
    void cancel_rate_verify_locked() {
        ++rate_verify_epoch_;
        rate_verify_.cancel();
    }

    // ── State ───────────────────────────────────────────────────────────────

    int device_number_;
    ConnectionInfo connection_info_;
    // Set by the auto-detect factory; empty for an explicit port or host.
    // connection_resolved_ is true once a connect has run the resolver, so a
    // later connect retries that endpoint before scanning again (#659).
    util::ConnectionResolver<ConnectionInfo> connection_resolver_;
    // open-astro#436: per-device limits, off by default.
    util::MotionLimits motion_limits_;
    bool connection_resolved_ = false;
    std::unique_ptr<SkyWatcherProtocolWrapper> protocol_;
    // The clock every task wait and deadline runs on (open-astro#743,
    // decision 0005): the slew, stop-confirm, settle and homing waits and
    // the slew-timing state (slew_hold_, pulse_hold_, last_goto_dispatch_time_,
    // last_landing_time_, last_slewing_poll_). Pointing time (UTC anchor,
    // dead reckoning, the discipline resample) stays on steady_clock / system time.
    util::TaskClock& clock_;
    // Decision 0016: see the lock-order comment at the top of the class. Both are mutable: a const helper
    // that reaches the wire (Wire::call) takes and drops them.
    // set_connected() against set_connected(); no getter takes it. set_connected() runs cancel_async_tasks()
    // under it, which joins task threads. That is safe only while no task body calls set_connected():
    // such a body would wait on this mutex for the thread that is joining it.
    std::mutex transition_mutex_;
    mutable std::mutex io_mutex_;
    mutable std::mutex mutex_;
    // Which of the two this thread holds, and the exchanges that drop mutex_ (#1729).
    util::LockGate lock_gate_{io_mutex_, mutex_, "SkyWatcher"};
    // Lock-free (decision 0016 rule 3): Connected reads it without a lock. Written under mutex_.
    std::atomic<bool> connected_{false};
    // True from the moment a connect opens the session until it returns (also on failure).
    std::atomic<bool> session_connecting_{false};

    AxisParameters axis_params_[2]{};

    double target_ra_hours_ = 0.0;
    double target_dec_degrees_ = 0.0;
    bool target_ra_set_ = false;
    bool target_dec_set_ = false;

    std::atomic<double> aperture_diameter_m_ = 0.0;
    std::atomic<double> focal_length_m_ = 0.0;

    // Lock-free, like the elevation: the setter writes the value before the flag, and the acquire load of
    // the flag orders the value read after it. Written under io_mutex_ and mutex_.
    std::atomic<double> site_latitude_;
    std::atomic<double> site_elevation_m_;  // read without mutex_, see get_site_elevation()
    // open-astro#274: "was this coordinate ever explicitly set", tracked apart
    // from the value because 0.0 is a legitimate coordinate. Seeded from the
    // constructor's optionals and set by each ASCOM setter for its own axis.
    // Declared after site_elevation_m_ to match the initialiser order.
    std::atomic<bool> site_latitude_set_;
    std::atomic<bool> site_elevation_set_;  // decision 0019: SiteElevation reads as unset until written
    // The client-clock state one SiderealTime or UTCDate read needs, published as one snapshot (decision
    // 0016): the client's UTCDate offset with the anchors client_offset_survives() uses to notice a
    // host clock step underneath it (both clocks answer that question, and both time paths ask it), the
    // discipline flags, and the site longitude the sidereal time is computed at. A reader takes
    // client_clock_mutex_ once and sees the offset and the longitude of the same moment, never an old offset
    // with a new longitude. A leaf lock: nothing is taken under it and no exchange runs under it, so a getter
    // takes it without waiting on the wire. Writers (the UTCDate and SiteLongitude setters, a connect's reset)
    // hold io_mutex_ and mutex_ as well. Mutable: the offset is dropped, and the discipline re-sampled, on a read.
    struct ClientClock {
        // Was a UTCDate offset written, and is it still the host clock's?
        bool has_offset = false;
        // Was the host clock NTP/PTP-disciplined when the client wrote UTCDate?
        // Sampled at the write (open-astro#301) and, only from false to true,
        // re-sampled on the pointing path at most once per interval (#405).
        bool offset_host_was_synchronized = false;
        std::chrono::steady_clock::time_point next_discipline_resample{};  // open-astro#405
        std::chrono::system_clock::duration offset{};
        std::chrono::system_clock::time_point anchor_system{};
        std::chrono::steady_clock::time_point anchor_steady{};
        // open-astro#274: "was this coordinate ever explicitly set", tracked apart from the value because 0.0
        // is a legitimate coordinate. Seeded from the constructor's optional, set by the ASCOM setter.
        double site_longitude = 0.0;
        bool site_longitude_set = false;
    };
    mutable std::mutex client_clock_mutex_;
    mutable ClientClock client_clock_;

    mutable double cached_ra_axis_deg_ = 0.0;
    mutable double cached_dec_axis_deg_ = 0.0;
    // open-astro#459: the dec-axis branch (+1: a2 >= 0, -1: a2 < 0) the
    // command path last committed; the readback's answer inside the pole
    // deadband where the encoder cannot say. See branch_from_axis_locked().
    int pointing_branch_ = 1;
    // open-astro#458, #582: eps of the connected board -- the user override,
    // else measured_dec_axis_sense() -- 0 when unmeasured or unknown. See
    // resolve_dec_axis_sense_locked() and home_term_sign_locked().
    int dec_axis_sense_ = 0;
    // open-astro#582: the configured decAxisSense; fixed at construction.
    const DecAxisSenseSetting dec_axis_sense_setting_;
    // open-astro#437: the configured goto backlash compensation; fixed at construction.
    const BacklashSettings backlash_;
    // Final-leg speed per axis in deg/s, derived at connect from ":s" and ":a";
    // 0 = this axis is not compensated (off, or the board gave no worm count).
    double backlash_rate_deg_s_[2]{};
    // The final leg the last goto owes, if any (see send_final_approach_locked).
    FinalApproach final_approach_;
    // open-astro#666: live_rate_change_needs_relatch() of the connected board,
    // true when unknown. Atomic because the pulse task's restore reads it
    // without mutex_.
    std::atomic<bool> live_rate_relatch_{true};
    mutable bool position_cache_valid_ = false;
    // open-astro#505: set when a recovered link turned out to belong to a
    // board that had restarted (init_done cleared, position registers reset).
    // Terminal for the session — only a reconnect re-sends ":F" — and mutable
    // because it is latched from the read path. Empty means no such fault.
    mutable std::string board_reset_fault_;
    // Copy of board_reset_fault_ for get_link_fault(), under its own leaf
    // mutex so the listing never waits on mutex_.
    mutable std::mutex link_fault_mutex_;
    mutable std::string published_board_reset_fault_;
    // True from a successful connect until a deliberate or failed disconnect.
    // Unlike connected_ it survives a lost link, and it is atomic so
    // get_link_fault() reads it without mutex_.
    std::atomic<bool> session_open_{false};
    // A delayed slot start still belongs to its original connection. A jog in that connection can take one axis
    // without retiring the slot itself (#2503). Protected by the state lock.
    std::uint64_t session_generation_ = 0;
    // Last protocol-side recovery epoch this driver has validated.
    mutable std::uint64_t seen_recovery_epoch_ = 0;
    // open-astro#4009: this session read both axes initialised, and a later poll read one cleared. The suspicion
    // stands until both probes of check_board_survived_recovery_locked() have answered.
    mutable bool board_seen_initialised_ = false;
    mutable bool board_restart_suspected_ = false;
    mutable std::chrono::steady_clock::time_point last_position_update_{};

    // True while RA tracks, or while the motion that has RA gives it back to the drive at its end. A Park or a
    // FindHome that found it true drops it only at its end. A write that waits for RA changes it only when the wait
    // has ended (set_tracking_locked()).
    // mutable: get_tracking() drops it once a poll confirms a stop whose wait threw.
    mutable bool tracking_ = false;
    // A stop of RA that nobody saw the end of, with tracking_ still true. read_tracking_locked() reads false once a
    // poll after `since` sees RA at rest, while nothing has taken RA from `claim`.
    struct RaStop {
        util::MotionClaim claim;
        std::chrono::steady_clock::time_point since;
        // tracking_ stays true all the same: the end of a jog, or the next AbortSlew or Tracking write, has work to do.
        bool owes_tracking;
        bool at_rest = false;  // what the last current poll showed
    };
    mutable std::optional<RaStop> ra_stop_;
    // Number of Tracking=true writes and restores in flight. They wait for RA and then for Dec, while tracking_ may
    // read false: a Tracking=false is no no-op then (#4048).
    int tracking_on_pending_ = 0;
    // Number of Tracking writes and restores, and of rate writes that start RA (#3903), that wait for RA while the
    // drive runs, or may run. A Tracking=false whose stop fails then leaves tracking_ true (#4048).
    int ra_drive_pending_ = 0;
    // Number of Tracking=false stop-waits in flight (under mutex_), while
    // tracking_ still reads true. A counter, not a flag: a second setter can
    // enter the wait while the first is in its unlocked poll, and the first
    // one's exit must not clear the second's pending state. The RA pulse
    // task's unlocked restore can land inside such a wait; every read of
    // "tracking is on" that lets a background body start RA (the pulse task,
    // the duty worker, the post-slew rate check, #4034) goes through
    // tracking_effectively_on_locked(), so it does not restart RA (which would
    // supersede the setter or leave its wait to time out).
    int tracking_off_pending_ = 0;
    // The claim of an RA burst whose duty worker ended while a Tracking write waited for its RA stop (#4070). The next
    // worker takes the burst over; a disconnect sends its own stop.
    std::optional<util::MotionClaim> ra_burst_left_;
    // Caller holds mutex_.
    bool tracking_effectively_on_locked() const { return tracking_ && tracking_off_pending_ == 0; }
    // True while a Tracking write or restore, on or off, waits for an axis.
    bool tracking_write_waits_locked() const { return tracking_on_pending_ > 0 || tracking_off_pending_ > 0; }
    mutable bool restore_tracking_after_slew_ = false;  // mutable: get_tracking() settle clears it
    mutable bool parked_ = false;
    mutable bool at_home_ = false;
    mutable bool slewing_cached_ = false;
    // Per axis (0 RA, 1 Dec), why the last PulseGuide was not started (#3907) or could not stop its axis or put RA back
    // on its drive (#4328), else empty. IsPulseGuiding raises it until the next PulseGuide on that axis is accepted,
    // both stops of an AbortSlew are answered, or a disconnect or connect. Nothing else ends it, a stop that
    // MoveAxis(axis, 0) or the time limit has verified included. mutex_.
    std::array<std::string, 2> pulse_errors_;
    std::uint64_t pulse_ran_on_jog_[2] = {0, 0};  // pulse_ran_on_locked(), mutex_
    // #4328: per axis (0 RA, 1 Dec), that it may move with no stop answered since: a start failed and so did the stop
    // after it, or a new pulse took the axis from one that could not stop it. Read only when a pulse did not start;
    // each accepted PulseGuide sets it afresh. mutex_.
    bool axis_unstopped_[2] = {false, false};
    // open-astro#575: an async slew that fails AFTER slew_to_coordinates_async()
    // returned used to be logged and forgotten, leaving Slewing read FALSE --
    // indistinguishable from a landed goto. Set (under mutex_) by the slew
    // task's catch block on a REAL failure (never on the task's own
    // cancellation -- that is AbortSlew/a newer initiator reaping it, not a
    // failure), cleared by the next slew initiator and by AbortSlew. Consulted
    // by get_slewing() before the cached bool.
    mutable std::string last_slew_error_;
    // Bumped by every clear_last_slew_error_locked() (under mutex_): the slew
    // task records a failure only if no newer command cleared the slot since
    // its initiator did.
    uint64_t slew_error_epoch_ = 0;
    mutable std::chrono::steady_clock::time_point last_slewing_poll_ = clock_.now();
    mutable util::HoldWindow slew_hold_;
    mutable bool manual_axis_slewing_[2] = {false, false};

    int slew_settle_time_seconds_ = 0;
    GuideRate guide_rate_{};
    // open-astro#620: one pulse task per axis (index = axis - 1, 0=RA,
    // 1=Dec) -- ASCOM allows RA and Dec
    // PulseGuide to run concurrently, and a shared slot let an RA pulse reap
    // (and thereby strand) a running Dec pulse. pulse_axis_active_[i] is the
    // ownership flag (burst-stop / busy-axis gate, replaces the old
    // pulse_guiding_active_ + pulse_axis_ pair).
    mutable bool pulse_axis_active_[2] = {false, false};
    // open-astro#559: the ASCOM IsPulseGuiding value, true from dispatch
    // until that axis's pulse task ends (stop landed, post-stop verify
    // done). The task clears pulse_axis_active_[i] above at the same point;
    // the per-axis dispatch-time deadline remains only as a backstop.
    // IsPulseGuiding is the OR of both axes (open-astro#620). Both arrays
    // under mutex_.
    bool pulse_axis_in_motion_[2] = {false, false};
    // Incremented per pulse, per axis, under mutex_, so a task can tell
    // whether it has been superseded before clearing its axis's pulse state.
    std::uint64_t pulse_seq_[2] = {0, 0};
    mutable std::array<util::HoldWindow, 2> pulse_hold_;

    mutable bool parking_ = false;
    mutable bool homing_ = false;
    // open-astro#2407: a driver motion was under way when the link dropped or a disconnect's stop failed, so the next
    // connect stops any axis it finds running. Survives reset_runtime_state_locked() on purpose;
    // adopt_surviving_motion_locked() clears it once its stops went out, as do an answered AbortSlew, the stop check
    // once it verifies the stop, and a disconnect whose stops are acked.
    util::RelinkMotionStop relink_stop_;
    // A driver stop (a failure, cancelled-body, Unpark or AbortSlew stop) that did not reach or did not verify on
    // the board, with no link loss (#3072 review): the next connect stops any axis it finds running, as for
    // relink_stop_, and what clears that clears this. Survives reset_runtime_state_locked() too.
    bool driver_stop_unverified_ = false;
    // #4408: per axis (0 RA, 1 Dec), when a MoveAxis time limit last sent its stop, until the axis has been read at
    // rest after it. The board can ignore that stop and the next one, which ends the MoveAxis or the session, so the
    // next connect owes a stop as for driver_stop_unverified_. A poll clears it only once the MoveAxis is over. A
    // disconnect does not, and neither does reset_runtime_state_locked(). Under mutex_.
    std::array<std::optional<std::chrono::steady_clock::time_point>, 2> limit_stop_unverified_;
    // This connect's stop was not seen to take effect: AbortSlew's stop check follows it (#3348). Under mutex_.
    bool relink_stop_unverified_ = false;
    // start_abort_verify() holds it from the check that its watch still holds an axis across abort_verify_.start(), so
    // an older start never supersedes a newer stop check (#4057). Lock order: transition_mutex_, this, mutex_. No slot
    // body takes it with io_mutex_ or mutex_ held, and no abort_verify_ body takes it.
    std::mutex abort_verify_start_mutex_;
    // An AbortSlew whose axes were still braking when it returned (":L" ramps down like ":K" on MC 3.47, rig
    // 2026-11-29): the watch of those axes, so Slewing reads true until the stop check sees them at rest. A newer
    // motion command or stop ends it for its own axis, a reconnect (claim_both_axes_locked()) for both. Under mutex_.
    std::optional<util::MotionClaim> abort_braking_watch_;
    // open-astro#2407: a Sync of this session reached the board; later ones are bounded. Under mutex_.
    bool sync_reference_set_ = false;
    // True from goto dispatch until the landing refinement finishes: Slewing
    // must not flicker false mid-refinement (the timed 3 s window this
    // replaced expired during a slow refine iteration, ConformU proceeded, and the
    // next refinement goto fought its pulse-guide test for the motors).
    mutable bool goto_in_progress_ = false;
    // Slewing must stay true across the post-slew tracking restore and its
    // rate check, which release mutex_ for ~450 ms (up to ~7.5 s if every
    // bound is hit), or a client polling Slewing sees the slew finish and
    // fires motion into exactly the restart window the check exists to
    // protect. But the axes are NOT owned in that window: the restore has
    // already re-applied the drive, so a rate write landing there must be
    // applied on the spot -- deferring it to "the busy operation's restore
    // path" defers it to something that has already run, and the rate is
    // stored and silently never driven. goto_in_progress_ answers both
    // questions at once and cannot express that, hence a second flag, which
    // get_slewing_locked() consults and axes_busy_locked() deliberately does
    // not (round-2 review).
    mutable bool restoring_tracking_ = false;
    bool abort_restoring_tracking_ = false;  // AbortSlew's own tracking restore runs (#3749), under mutex_
    // slew_generation_ of the goto in its settle time (tracking_restart_pending_locked()). Never cleared: the next
    // goto, Park or FindHome bumps the generation.
    std::uint64_t settling_generation_ = 0;
    // Measured goto-landing -> tracking-restart latency (EMA), see
    // kTrackingResumeSeconds; stamped by wait_for_slew_complete().
    mutable double resume_latency_seconds_ = kTrackingResumeSeconds;
    // Measured goto overhead (EMA), see kGotoRampSeconds; the dispatch stamp
    // is set by dispatch_predicted_goto_locked() and consumed at landing.
    mutable double goto_overhead_seconds_ = kGotoRampSeconds;
    mutable std::chrono::steady_clock::time_point last_goto_dispatch_time_{};
    mutable double last_goto_dist_deg_ = 0.0;
    mutable std::chrono::steady_clock::time_point last_landing_time_{};
    bool has_home_indexer_ = false;
    int tracking_rate_ = 0;                      // ASCOM DriveRate (0/1/2)
    double ra_rate_sec_per_sidereal_sec_ = 0.0;  // RightAscensionRate
    double dec_rate_arcsec_per_sec_ = 0.0;       // DeclinationRate
    double ra_duty_rate_deg_s_ = 0.0;            // sub-floor effective RA rate (duty-cycled)
    double dec_duty_rate_deg_s_ = 0.0;           // sub-floor Dec rate (duty-cycled)
    bool dec_offset_running_ = false;
    // Dec was left turning by the connect (adopt_surviving_motion_locked()) or left to a stop check
    // (leave_axes_to_client_locked()), and no read since found it at rest. Not dec_stop_, which is the stop of the
    // DeclinationRate offset: that one goes out with no look at the board.
    bool dec_survived_ = false;
    // Set from a DeclinationRate, TrackingRate or SiteLatitude write until the offset is applied again: Dec as that
    // write found it (apply_dec_write_locked()).
    std::optional<util::MotionClaim> dec_write_;
    // Set from a stop, or a failed start, of the DeclinationRate offset until a stop of it or a Sync saw Dec at rest,
    // or a start put a new rate on Dec. A command that takes Dec and cannot stop it leaves it set: Dec may still run at
    // the old rate (#4048). The claim tells a stop that lost Dec whether a newer stop is the one that waits.
    std::optional<util::MotionClaim> dec_stop_;
    mutable double cmd_axis_rate_deg_s_[2] = {0.0, 0.0};  // dead-reckoning rates
    // #2263: who owns each axis. Every motion command claims the axes it moves (claim_axis_locked(),
    // claim_both_axes_locked()) and every unlocked stop-wait checks its claim (claim_lost_locked()).
    util::MotionOwner motion_owner_;
    // #3306: the axis a goto, Park or FindHome still drives after a non-zero MoveAxis took the other one from it,
    // watched from that MoveAxis on (observe()), and when the watch began. mutex_. It holds until a newer claim or a
    // stop reaches that axis, or a poll sampled after `since` reads that axis at rest (leftover_axes_locked()).
    std::optional<util::MotionClaim> leftover_;
    std::chrono::steady_clock::time_point leftover_since_{};
    // #3903: the axes (util::MotionOwner axis bits) that have not been seen out of their goto since it was interrupted
    // at `since`. mutex_. A poll sampled after it, or a stop-wait, clears its axis; Slewing reads true until then.
    std::uint8_t ended_leg_axes_ = 0;
    std::chrono::steady_clock::time_point ended_legs_since_{};
    bool park_position_set_ = false;
    double park_ra_axis_deg_ = 0.0;
    double park_dec_axis_deg_ = 0.0;

    // Web-UI firmware copy under its own narrow mutex (never mutex_).
    mutable std::mutex firmware_mutex_;
    std::string model_cache_;  // guarded by firmware_mutex_
    // open-astro#582: where eps came from, shown in get_description(). Guarded by firmware_mutex_.
    enum class EpsSource : std::uint8_t { None, Measured, Override, Unmeasured, IdentifyFailed };
    EpsSource eps_source_ = EpsSource::None;
    std::string firmware_cache_;

    // Serializes the async initiators (park, slew_to_coordinates_async,
    // pulse_guide -- open-astro#620) so their check -> claim -> spawn
    // sequences cannot interleave. Never held by the task threads and never
    // taken while io_mutex_ or mutex_ is held (it comes first in the lock order).
    std::mutex initiator_mutex_;
    // Guarded by mutex_: bumped by every rate-applied check start and cancel.
    std::uint64_t rate_verify_epoch_ = 0;

    // Test seams, bound in the constructor; empty in production. Declared before every slot, so a body the slots join
    // still finds its hook.
    SkyWatcherTelescopeSeams seams_;

    // open-astro#436 live limit guard. The baseline is the last sample taken
    // (under mutex_), empty when no guarded motion runs. Its own generation:
    // no other slot owns these bodies, and only a newer start() supersedes
    // one. Declared last, so the slot is destroyed (and joins) first.
    std::optional<util::MotionSample> limit_guard_baseline_;
    util::OperationGeneration limit_guard_generation_;
    util::AsyncOperation limit_guard_{"SkyWatcher limit guard", limit_guard_generation_, clock_};

    // Decision 0010: the polled frame the getters and DeviceState are served
    // from, and the one poll body that fills it for the life of a connection.
    mutable util::StateSnapshot<PolledFrame> snapshot_{clock_, kSnapshotMaxAge};
    std::atomic<bool> status_poll_paused_for_testing_{false};
    util::OperationGeneration status_poll_generation_;
    util::AsyncOperation status_poll_{"SkyWatcher status poll", status_poll_generation_, clock_};

    // Slew, goto, Park and FindHome share one slot and one generation; each
    // axis's MoveAxis stop-completion body has its own of both (see "Slew and
    // stop slots"). The same-axis refinement near the stop body's tail stays on
    // the stop's motion claim. Declared after the limit guard, so they are destroyed
    // (and join) before it.
    util::OperationGeneration slew_generation_;
    util::AsyncOperation slew_{"SkyWatcher slew", slew_generation_, clock_};
    // Pulse guide, one slot per axis (open-astro#620) with a generation of its
    // own each: a pulse start must not supersede the slew body or the other
    // axis's pulse (decision 0006). An abort, sync, MoveAxis(axis, 0) or
    // disconnect ends a pulse by cancelling and joining its slot
    // (stop_pulse_op[s]); a newer pulse, a moving MoveAxis, a slew, Park or
    // FindHome supersedes it without a join (supersede_pulse_locked(), #2263,
    // #2416).
    util::OperationGeneration pulse_generation_[2];
    util::AsyncOperation pulse_ops_[2] = {{"SkyWatcher pulse guide (RA)", pulse_generation_[0], clock_},
                                          {"SkyWatcher pulse guide (Dec)", pulse_generation_[1], clock_}};
    // The one-shot RightAscensionRate/TrackingRate rate-applied check.
    util::OperationGeneration rate_verify_generation_;
    util::AsyncOperation rate_verify_{"SkyWatcher rate-applied check", rate_verify_generation_, clock_};
    std::uint64_t jog_serial_[2] = {0, 0};  // which MoveAxis command has the axis; take_over_axis_locked(), mutex_
    util::OperationGeneration stop_generation_[2];  // the two stop slots' own; a start bumps it with no driver lock
    util::AsyncOperation stop_ops_[2] = {{"SkyWatcher MoveAxis stop (RA)", stop_generation_[0], clock_},
                                         {"SkyWatcher MoveAxis stop (Dec)", stop_generation_[1], clock_}};
    // open-astro#2407, #2651, #3304: the MoveAxis cap of each axis.
    util::MoveAxisCap move_axis_cap_{"SkyWatcher", clock_, "the driver stopped it"};
    // open-astro#2407: the AbortSlew stop check (run_abort_verify()).
    util::OperationGeneration abort_verify_generation_;
    util::AsyncOperation abort_verify_{"SkyWatcher AbortSlew stop check", abort_verify_generation_, clock_};
    // The sub-floor duty-cycle worker (both axes, 50 ms tick). A generation of
    // its own: starting or replacing it must not supersede a slew, pulse or
    // stop body, and their preemption of the axes is judged per axis inside
    // the body, as before. Declared last, so it is destroyed (and joins) first.
    // Held for the whole of start_duty_worker() and stop_duty_worker() (see the lock-order comment at the top
    // of the class). Guards no data; no slot body takes it.
    std::mutex duty_transition_mutex_;
    util::OperationGeneration duty_generation_;
    util::AsyncOperation duty_{"SkyWatcher duty cycle", duty_generation_, clock_};
};

namespace detail {
namespace {
std::mutex& probe_mutex() {
    static std::mutex m;
    return m;
}
std::function<bool()>& probe_slot() {
    static std::function<bool()> probe = &alpacacore::util::HostClock::kernel_is_synchronized;
    return probe;
}
std::chrono::milliseconds& resample_slot() {
    static std::chrono::milliseconds interval{30000};
    return interval;
}
std::chrono::milliseconds& relink_window_slot() {
    static std::chrono::milliseconds window =
        std::chrono::duration_cast<std::chrono::milliseconds>(kRelinkMotionPreserveWindow);
    return window;
}
}  // namespace

void set_host_synchronized_probe(std::function<bool()> probe) {
    std::lock_guard<std::mutex> lock(probe_mutex());
    probe_slot() =
        probe ? std::move(probe) : std::function<bool()>(&alpacacore::util::HostClock::kernel_is_synchronized);
}

std::uint64_t limit_guard_bodies_started() { return g_limit_guard_started.load(); }
int limit_guard_bodies_running() { return g_limit_guard_running.load(); }

namespace {
std::function<void()>& pulse_restore_hook_slot() {
    static std::function<void()> hook;
    return hook;
}
}  // namespace

void set_pulse_restore_hook(std::function<void()> hook) {
    std::lock_guard<std::mutex> lock(probe_mutex());
    pulse_restore_hook_slot() = std::move(hook);
}

namespace {
std::function<void()>& pulse_dispatch_failure_hook_slot() {
    static std::function<void()> hook;
    return hook;
}
}  // namespace

void set_pulse_dispatch_failure_hook(std::function<void()> hook) {
    std::lock_guard<std::mutex> lock(probe_mutex());
    pulse_dispatch_failure_hook_slot() = std::move(hook);
}

void run_pulse_dispatch_failure_hook() {
    std::function<void()> hook;
    {
        std::lock_guard<std::mutex> lock(probe_mutex());
        hook = pulse_dispatch_failure_hook_slot();
    }
    if (hook) {
        hook();
    }
}

namespace {
std::function<void()>& pulse_stop_hook_slot() {
    static std::function<void()> hook;
    return hook;
}
}  // namespace

void set_pulse_stop_hook(std::function<void()> hook) {
    std::lock_guard<std::mutex> lock(probe_mutex());
    pulse_stop_hook_slot() = std::move(hook);
}

void run_pulse_stop_hook() {
    std::function<void()> hook;
    {
        std::lock_guard<std::mutex> lock(probe_mutex());
        hook = pulse_stop_hook_slot();
    }
    if (hook) {
        hook();
    }
}

namespace {
std::function<void()>& pulse_release_hook_slot() {
    static std::function<void()> hook;
    return hook;
}
}  // namespace

void set_pulse_release_hook(std::function<void()> hook) {
    std::lock_guard<std::mutex> lock(probe_mutex());
    pulse_release_hook_slot() = std::move(hook);
}

void run_pulse_release_hook() {
    std::function<void()> hook;
    {
        std::lock_guard<std::mutex> lock(probe_mutex());
        hook = pulse_release_hook_slot();
    }
    if (hook) {
        hook();
    }
}

void run_pulse_restore_hook() {
    std::function<void()> hook;
    {
        std::lock_guard<std::mutex> lock(probe_mutex());
        hook = pulse_restore_hook_slot();
    }
    if (hook) {
        hook();
    }
}

bool host_synchronized_probe() {
    std::function<bool()> probe;
    {
        std::lock_guard<std::mutex> lock(probe_mutex());
        probe = probe_slot();
    }
    return probe();
}

void set_host_discipline_resample_interval(std::chrono::milliseconds interval) {
    std::lock_guard<std::mutex> lock(probe_mutex());
    resample_slot() = interval;
}

std::chrono::milliseconds host_discipline_resample_interval() {
    std::lock_guard<std::mutex> lock(probe_mutex());
    return resample_slot();
}

void set_relink_motion_preserve_window(std::chrono::milliseconds window) {
    std::lock_guard<std::mutex> lock(probe_mutex());
    relink_window_slot() = window;
}

std::chrono::milliseconds relink_motion_preserve_window() {
    std::lock_guard<std::mutex> lock(probe_mutex());
    return relink_window_slot();
}

bool host_clock_stepped(std::chrono::system_clock::duration system_elapsed,
                        std::chrono::steady_clock::duration steady_elapsed, std::chrono::milliseconds tolerance) {
    return alpacacore::util::HostClock::clock_was_stepped(system_elapsed, steady_elapsed, tolerance);
}

namespace {
std::function<bool()>& step_probe_slot() {
    static std::function<bool()> probe;
    return probe;
}
}  // namespace

void set_host_clock_step_probe(std::function<bool()> probe) {
    std::lock_guard<std::mutex> lock(probe_mutex());
    step_probe_slot() = std::move(probe);
}

bool host_clock_stepped_since_write(std::chrono::system_clock::duration system_elapsed,
                                    std::chrono::steady_clock::duration steady_elapsed) {
    std::function<bool()> probe;
    {
        std::lock_guard<std::mutex> lock(probe_mutex());
        probe = step_probe_slot();
    }
    return probe ? probe() : host_clock_stepped(system_elapsed, steady_elapsed);
}

bool pointing_uses_client_offset(bool offset_survives, bool host_was_synchronized) {
    return alpacacore::util::HostClock::pointing_uses_client_offset(offset_survives, host_was_synchronized);
}
}  // namespace detail

std::unique_ptr<TelescopeDriver> create_skywatcher_telescope(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::unique_ptr<SkyWatcherProtocolWrapper> protocol, util::MotionLimits motion_limits, util::TaskClock& clock,
    DecAxisSenseSetting dec_axis_sense, BacklashSettings backlash) {
    return std::make_unique<SkyWatcherTelescopeDriver>(
        device_number, connection_info, site_latitude_deg, site_longitude_deg, site_elevation_m, std::move(protocol),
        util::ConnectionResolver<ConnectionInfo>{}, motion_limits, clock, dec_axis_sense, backlash);
}

SkyWatcherTelescopeSeams& seams_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<SkyWatcherTelescopeDriver&>(driver).seams();
}

void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused) {
    if (auto* sw = dynamic_cast<SkyWatcherTelescopeDriver*>(&driver)) {
        sw->set_status_poll_paused_for_testing(paused);
    }
}

bool pulse_hold_active_for_testing(TelescopeDriver& driver, int axis) {
    auto* sw = dynamic_cast<SkyWatcherTelescopeDriver*>(&driver);
    return sw != nullptr && sw->pulse_hold_active_for_testing(axis);
}

std::pair<double, double> optics_for_testing(const TelescopeDriver& driver) {
    const auto* sw = dynamic_cast<const SkyWatcherTelescopeDriver*>(&driver);
    return sw != nullptr ? sw->optics_for_testing() : std::pair<double, double>{-1.0, -1.0};
}

SiteForTesting site_for_testing(const TelescopeDriver& driver) {
    const auto* sw = dynamic_cast<const SkyWatcherTelescopeDriver*>(&driver);
    return sw != nullptr ? sw->site_for_testing() : SiteForTesting{};
}

bool limit_guard_live_for_testing(const TelescopeDriver& driver) {
    const auto* sw = dynamic_cast<const SkyWatcherTelescopeDriver*>(&driver);
    return sw != nullptr && sw->limit_guard_live_for_testing();
}

std::unique_ptr<TelescopeDriver> create_skywatcher_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
    std::optional<double> site_elevation_m, std::unique_ptr<SkyWatcherProtocolWrapper> protocol,
    util::MotionLimits motion_limits, util::TaskClock& clock, DecAxisSenseSetting dec_axis_sense,
    BacklashSettings backlash) {
    if (!connection_resolver) {
        throw AlpacaException("Sky-Watcher telescope: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<SkyWatcherTelescopeDriver>(
        device_number, ConnectionInfo{}, site_latitude_deg, site_longitude_deg, site_elevation_m, std::move(protocol),
        std::move(connection_resolver), motion_limits, clock, dec_axis_sense, backlash);
}

namespace {
// `conn` is a by-value parameter filled in place, so no local is left for a cleanup-only brace.
ConnectionInfo serial_endpoint(ConnectionInfo conn, const SkyWatcherPortInfo& port) {
    conn.type = ConnectionType::Serial;
    conn.port_path = port.port_path;
    conn.baud_rate = port.baud_rate;
    return conn;
}
}  // namespace

ConnectionInfo resolve_skywatcher_auto(int mount_index, const catalog::AttachedDeviceRoots& roots,
                                       const SkyWatcherDiscoveryTargets& targets) {
    auto ports = enumerate_skywatcher_ports(roots);
    if (!ports.empty()) {
        if (mount_index < 0 || mount_index >= static_cast<int>(ports.size())) {
            throw AlpacaException("Mount index " + std::to_string(mount_index) + " out of range (found " +
                                  std::to_string(ports.size()) + " mount(s))");
        }
        const auto& port = ports[static_cast<std::size_t>(mount_index)];
        ALPACA_LOG_INFO("SkyWatcher", "Auto-detected " + port.model_name + " on " + port.port_path + " (MC fw " +
                                          port.firmware_version + ", " + std::to_string(port.baud_rate) + " baud)");
        // The probe already proved which baud this board answers at; dropping
        // it here would reopen an EQM-35 Pro's 115200 port at the 9600 default.
        return serial_endpoint({}, port);
    }

    auto hosts = discover_skywatcher_hosts(1500, targets);
    if (hosts.empty()) {
        throw AlpacaException(
            "No Sky-Watcher motor controller found on any serial port or via "
            "Wi-Fi discovery (UDP 11880).");
    }
    if (mount_index < 0 || mount_index >= static_cast<int>(hosts.size())) {
        throw AlpacaException("Mount index " + std::to_string(mount_index) + " out of range (found " +
                              std::to_string(hosts.size()) + " mount(s))");
    }
    const auto& host = hosts[static_cast<std::size_t>(mount_index)];
    ALPACA_LOG_INFO("SkyWatcher", "Auto-detected mount at " + host.host + " (MC fw " + host.firmware_version + ")");
    ConnectionInfo conn;
    conn.type = ConnectionType::Network;
    conn.host = host.host;
    conn.udp_port = host.udp_port;
    return conn;
}

std::unique_ptr<TelescopeDriver> create_skywatcher_telescope_auto(
    int device_number, int mount_index, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m, util::MotionLimits motion_limits,
    DecAxisSenseSetting dec_axis_sense, BacklashSettings backlash, const catalog::AttachedDeviceRoots& roots,
    const SkyWatcherDiscoveryTargets& targets) {
    // The serial scan and UDP discovery run at connect time (#659), not here.
    return create_skywatcher_telescope_deferred(
        device_number, [mount_index, roots, targets] { return resolve_skywatcher_auto(mount_index, roots, targets); },
        site_latitude_deg, site_longitude_deg, site_elevation_m, {}, motion_limits, util::default_task_clock(),
        dec_axis_sense, backlash);
}

}  // namespace alpacacore::vendor::skywatcher
