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

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/motion_limits.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <utility>

namespace alpacacore::vendor::skywatcher {

// Driver for Sky-Watcher mounts spoken to directly at the motor controller
// level (Wave 100i/150i over USB serial or built-in Wi-Fi UDP). Equatorial
// mode only. Unlike the SynScan hand-controller driver, all pointing math
// (RA/Dec <-> axis counts, LST, pier side) lives in this driver; the mount
// stores no site or time information, so the site must be provided via
// configuration or the SiteLatitude/SiteLongitude setters.

namespace detail {
// True when the host clock moved underneath a client-set UTCDate offset: the
// system clock advanced by a different amount than the steady clock since the
// offset was captured (Sync Time, NTP taking over, a manual `date`). The
// offset described the old host clock, so it is dropped rather than applied
// on top of the corrected one. Pure, so the rule is unit-testable without
// stepping the test host's clock.
// open-astro#395: the driver samples the host's clock discipline through
// this probe instead of calling HostClock::kernel_is_synchronized() directly,
// so a test can drive both branches of the #301 rule on any build host. The
// default is the real adjtimex read; a test installs a lambda and restores
// the default afterwards. Process-wide; tests restore it after use.
void set_host_synchronized_probe(std::function<bool()> probe);
bool host_synchronized_probe();
// Test-only: called by the RA pulse task after the in-place restore ":I" and
// before the ":J", with no driver lock held, so a test can hold the task in
// that window. Default empty; a blocking hook must be released before the
// driver is destroyed. Process-wide; tests clear it afterwards.
void set_pulse_restore_hook(std::function<void()> hook);
void run_pulse_restore_hook();
// Test-only: called by the RA pulse task when the dispatch threw after the
// live ":I" went out, before the drive-rate recovery takes the lock and with no
// driver lock held, so a test can change SiteLatitude in that window. Default
// empty; process-wide; tests clear it afterwards.
void set_pulse_dispatch_failure_hook(std::function<void()> hook);
void run_pulse_dispatch_failure_hook();
// Test-only: called by a pulse task whose end-of-pulse stop or restore has
// run, before it takes the lock that releases the axis, with no driver lock
// held, so a test can write a rate in that window (#2431). Default empty; a
// blocking hook must be released before the driver is destroyed.
// Process-wide; tests clear it afterwards.
void set_pulse_release_hook(std::function<void()> hook);
void run_pulse_release_hook();
// Test-only (#2889): called by a pulse task at the start of each end-of-pulse stop attempt, before it takes the
// lock that checks it still owns its axis, with no driver lock held. Default empty; process-wide; tests clear it.
void set_pulse_stop_hook(std::function<void()> hook);
void run_pulse_stop_hook();
// open-astro#405: how often the pointing path re-samples discipline while a
// client offset is armed on a host that was undisciplined at the write
// (default 30 s; a test shortens it). Zero disables the re-sample.
void set_host_discipline_resample_interval(std::chrono::milliseconds interval);
std::chrono::milliseconds host_discipline_resample_interval();
// open-astro#521: how long a link may be gone before motion that survived the
// outage is treated as unattended and stopped at relink, rather than preserved
// as a glitch the client still wants (default 5 s; a test shortens it so both
// branches are reachable without a five-second sleep). Process-wide; tests
// restore the default afterwards.
void set_relink_motion_preserve_window(std::chrono::milliseconds window);
std::chrono::milliseconds relink_motion_preserve_window();
// open-astro#436: the live limit guard's bodies, counted process-wide for
// tests. started: bodies ever entered; running: bodies not yet returned. A
// driver with no limit set never starts one, and a disconnect returns only
// after its driver's body has returned.
std::uint64_t limit_guard_bodies_started();
int limit_guard_bodies_running();

bool host_clock_stepped(std::chrono::system_clock::duration system_elapsed,
                        std::chrono::steady_clock::duration steady_elapsed,
                        std::chrono::milliseconds tolerance = std::chrono::milliseconds(1000));
// What the driver asks after a client's UTCDate write: host_clock_stepped(), unless a test installed a step
// probe (#2889), whose answer it takes instead so a case can step the host clock without stepping the build
// host's. Process-wide; tests clear the probe afterwards with an empty function.
void set_host_clock_step_probe(std::function<bool()> probe);
bool host_clock_stepped_since_write(std::chrono::system_clock::duration system_elapsed,
                                    std::chrono::steady_clock::duration steady_elapsed);

// Whether the driver's one time source (UTCDate, LST, SiderealTime,
// DestinationSideOfPier, every goto; decision 0001) applies the client's
// UTCDate offset (open-astro#301, #1472).
//
// A client's offset is applied when the host clock has nothing better to
// offer, and ignored once the host is found NTP/PTP-disciplined by a later
// re-sample (#405) -- there, a tablet with a 30-minute error would otherwise
// skew every goto by 7.5 degrees of RA on a rig whose own time is good. On a
// host disciplined at the write the write itself is refused
// (PropertyNotImplemented), so no offset is stored. The router already
// refuses to step a disciplined clock; this makes the driver agree with it.
//
// `host_was_synchronized` is false at the write (a disciplined host refuses
// it) and, while an offset is armed, re-sampled at most once per interval on
// the time path (open-astro#405; one adjtimex read, no device I/O). Pure, so
// the rule is unit-testable without an NTP daemon.
//
// `offset_survives` folds in both "an offset was written" and "the host clock
// has not been stepped since", because the caller's
// client_offset_survives() already answers exactly that and the two
// can never disagree at the call site.
bool pointing_uses_client_offset(bool offset_survives, bool host_was_synchronized);
}  // namespace detail

/// open-astro#582: the per-device dec-axis sense. Auto uses the measured-board
/// table (else the unmeasured default); Normal and Reversed set eps = +1 / -1
/// on connect, whatever the table says, and also when the board will not
/// identify itself. It sets eps, never the hemisphere term k = s * eps.
enum class DecAxisSenseSetting : std::uint8_t { Auto, Normal, Reversed };

/// open-astro#437: per-axis goto backlash compensation. `steps` is the
/// overshoot in microsteps (the board's own counts) a goto against the axis'
/// approach side makes before its slow final leg back onto the target; an axis
/// with `enabled` false or `steps` 0 is never compensated. Applies to gotos only (decision in the
/// Sky-Watcher docs): PulseGuide, MoveAxis and the rate properties are not.
struct BacklashSettings {
    struct Axis {
        std::uint32_t steps = 0;
        bool enabled = false;
        bool active() const { return enabled && steps > 0; }
    };
    Axis ra;
    Axis dec;
    bool any_active() const { return ra.active() || dec.active(); }
};

// `motion_limits` (open-astro#436): per-device altitude floor and meridian
// limit, both off by default; see <alpacacore/util/motion_limits.h>.
/// `clock` is the TaskClock the driver's task waits and deadlines run on
/// (open-astro#743, decision 0005): real by default, a FakeTaskClock in tests.
/// It must outlive the driver. Pointing time stays on the host clock.
std::unique_ptr<TelescopeDriver> create_skywatcher_telescope(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg = std::nullopt,
    std::optional<double> site_longitude_deg = std::nullopt, std::optional<double> site_elevation_m = std::nullopt,
    std::unique_ptr<SkyWatcherProtocolWrapper> protocol = {}, util::MotionLimits motion_limits = {},
    util::TaskClock& clock = util::default_task_clock(), DecAxisSenseSetting dec_axis_sense = DecAxisSenseSetting::Auto,
    BacklashSettings backlash = {});

/// Test seams of the Sky-Watcher telescope (issue #3888): each field is one hook point or one slot's thread factory.
/// Empty in production. Release anything a hook blocks on before the driver is destroyed, and set a spawn field only
/// while no start of its slot is in flight.
struct SkyWatcherTelescopeSeams {
    /// On the poll thread between a poll's sample and its publish, with no driver lock held, so a case can land a
    /// client write in that window.
    util::TestHook<void()> status_poll_after_sample;
    /// On the thread of a non-zero MoveAxis, after the rate command and before the axis's cap body starts, with no
    /// driver lock held, so a case can land a second MoveAxis on the axis there (#2651).
    util::TestHook<void()> move_axis_cap_before_start;
    /// On the thread of a MoveAxis(axis, 0) that found the axis moving, before it sends its stop, with no driver lock
    /// held, so a case can end the move there (#3371).
    util::TestHook<void()> move_axis_stop;
    /// On a MoveAxis cap body's thread, with no driver lock held: with false before each stop the cap sends, with true
    /// before it keeps the outcome of an expired cap. A case lands a newer command on the axis there (#2889).
    util::TestHook<void(bool outcome)> move_axis_cap_stop;
    /// On the thread that changes the RA rate, after it released io_mutex_ and mutex_ and before the rate-applied check
    /// starts, so a case can land a disconnect and a reconnect there.
    util::TestHook<void()> rate_verify_before_start;
    /// On the thread of a clean set_connected(false), after the axes are stopped and before the close, with
    /// transition_mutex_ and io_mutex_ held and mutex_ released, so a case can read a getter while the close is in
    /// flight. What it throws skips the close and leaves set_connected(); the destructor catches it.
    util::TestHook<void()> disconnect_before_close;
    /// On the duty-cycle worker's thread when it is stopping, before its safety stop. The worker holds no driver lock;
    /// a thread that joins it holds duty_transition_mutex_. A case can hold the body here.
    util::TestHook<void()> duty_before_exit_stop;
    /// On a slot body's thread when a sleep of a body told to stop (cancelled or superseded) returns, before the body
    /// takes a lock back, with no driver lock held, so a case can act while a cancelled Park or FindHome body is still
    /// winding down (#2604).
    util::TestHook<void()> stopped_body_wake;
    /// On the thread that starts AbortSlew's stop check (a client's stop, a failed slew or a relink), before it asks
    /// whether its watch still holds an axis, with io_mutex_, mutex_ and the start mutex free, so a case can land a
    /// whole AbortSlew there (#4057).
    util::TestHook<void()> stop_check_before_start;
    /// On the disconnecting thread once every operation slot is told to stop and before any is joined, so a case can
    /// release a body it holds in an exchange right after the cancel (#2889). io_mutex_ and mutex_ are free;
    /// set_connected() holds transition_mutex_. Also runs in the destructor, so what it throws is dropped.
    util::TestHook<void()> slots_cancelled;
    /// On the disconnecting thread once every operation slot is joined and before the disconnect takes io_mutex_ and
    /// mutex_ to close, so a case can start a motion that the disconnect no longer joins (#3371). Locks and throws as
    /// for slots_cancelled.
    util::TestHook<void()> slots_joined;

    /// The slew slot (goto, Park and FindHome bodies).
    util::TestSpawn slew_spawn;
    /// The RA pulse slot.
    util::TestSpawn pulse_ra_spawn;
    /// The Dec pulse slot.
    util::TestSpawn pulse_dec_spawn;
    /// The AbortSlew stop-check slot (#2407).
    util::TestSpawn abort_verify_spawn;
    /// Both MoveAxis cap slots, one per axis (#2651).
    util::TestSpawn move_axis_cap_spawn;
    /// Both MoveAxis(axis, 0) stop-check slots, one per axis.
    util::TestSpawn move_axis_stop_spawn;
    /// The motion-limit guard slot.
    util::TestSpawn limit_guard_spawn;
    /// The status poll slot (decision 0010). Set it before the connect.
    util::TestSpawn status_poll_spawn;
    /// The thread the async Connect/Disconnect task runs on (AsyncConnectable). Set it before the first connect.
    util::TestSpawn connection_spawn;
    /// The RA rate-applied check slot.
    util::TestSpawn rate_verify_spawn;
    /// The duty-cycle worker slot (the sub-floor RA and Dec rates).
    util::TestSpawn duty_spawn;
};

/// The seams of a driver from the factories in this header, valid for its lifetime. Throws std::bad_cast on any other
/// driver.
SkyWatcherTelescopeSeams& seams_for_testing(TelescopeDriver& driver);

/// Test seam: whether the ownership window armed by the axis's last pulse is
/// still open (1 RA, 2 Dec), read without the IsPulseGuiding guard.
bool pulse_hold_active_for_testing(TelescopeDriver& driver, int axis);

/// Test seam: the aperture diameter and focal length (metres) the driver holds, read without the
/// connection check the ApertureDiameter and FocalLength members make, so a catalog case can check
/// what a factory injected into a disconnected driver. {-1, -1} for a driver not from the factories above.
std::pair<double, double> optics_for_testing(const TelescopeDriver& driver);

/// Test seam: the site the driver holds, read without the connection check the site members make (#3921). A value never
/// set, or a driver not from the factories above, is nullopt.
struct SiteForTesting {
    std::optional<double> latitude;
    std::optional<double> longitude;
    std::optional<double> elevation;
};
SiteForTesting site_for_testing(const TelescopeDriver& driver);

/// Test seam: while paused the driver's status poll (decision 0010) wakes and
/// samples nothing, so a case can age the snapshot's frame on the task clock
/// without the board going quiet. `driver` must come from the factories above;
/// anything else is ignored.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);

/// Test probe (#3371): true while a limit guard body runs that nothing has told to stop. `driver` must come from the
/// factories above; anything else reads false.
bool limit_guard_live_for_testing(const TelescopeDriver& driver);

/// Endpoint resolved at connect time by `connection_resolver` (#659); the
/// auto-detect factory below wraps it, tests inject a fake's endpoint.
std::unique_ptr<TelescopeDriver> create_skywatcher_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    std::optional<double> site_latitude_deg = std::nullopt, std::optional<double> site_longitude_deg = std::nullopt,
    std::optional<double> site_elevation_m = std::nullopt, std::unique_ptr<SkyWatcherProtocolWrapper> protocol = {},
    util::MotionLimits motion_limits = {}, util::TaskClock& clock = util::default_task_clock(),
    DecAxisSenseSetting dec_axis_sense = DecAxisSenseSetting::Auto, BacklashSettings backlash = {});

/// The scan behind create_skywatcher_telescope_auto(): serial ports first, then
/// Wi-Fi discovery (UDP 11880); throws when nothing answers.
ConnectionInfo resolve_skywatcher_auto(int mount_index, const catalog::AttachedDeviceRoots& roots = {},
                                       const SkyWatcherDiscoveryTargets& targets = {});

// Auto-detect: scan serial ports first, then Wi-Fi discovery (UDP 11880). The
// scan runs at connect time, so construction succeeds while the mount is absent (#659).
std::unique_ptr<TelescopeDriver> create_skywatcher_telescope_auto(
    int device_number, int mount_index = 0, std::optional<double> site_latitude_deg = std::nullopt,
    std::optional<double> site_longitude_deg = std::nullopt, std::optional<double> site_elevation_m = std::nullopt,
    util::MotionLimits motion_limits = {}, DecAxisSenseSetting dec_axis_sense = DecAxisSenseSetting::Auto,
    BacklashSettings backlash = {}, const catalog::AttachedDeviceRoots& roots = {},
    const SkyWatcherDiscoveryTargets& targets = {});

}  // namespace alpacacore::vendor::skywatcher
