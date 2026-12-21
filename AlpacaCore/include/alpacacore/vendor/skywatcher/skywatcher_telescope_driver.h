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
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <thread>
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

/// Test seam: replaces the thread factory of the driver's slew slot, so a case
/// can hold a new body's thread back until a replaced body has finished its
/// tail. Call only while no start is in flight. `driver` must come from the
/// factories above; anything else is ignored.
void set_slew_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread factory of one axis's (1 RA, 2 Dec) pulse slot,
/// so a case can make a pulse dispatch fail. Call only while no pulse is in flight.
void set_pulse_spawn_for_testing(TelescopeDriver& driver, int axis,
                                 std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: whether the ownership window armed by the axis's last pulse is
/// still open (1 RA, 2 Dec), read without the IsPulseGuiding guard.
bool pulse_hold_active_for_testing(TelescopeDriver& driver, int axis);

/// Test seam: the aperture diameter and focal length (metres) the driver holds, read without the
/// connection check the ApertureDiameter and FocalLength members make, so a catalog case can check
/// what a factory injected into a disconnected driver. {-1, -1} for a driver not from the factories above.
std::pair<double, double> optics_for_testing(const TelescopeDriver& driver);

/// Test seam: replaces the thread factory of the driver's AbortSlew stop-check slot (open-astro#2407), so a case
/// can make that check fail to start. `driver` must come from the factories above; anything else is ignored.
void set_abort_verify_spawn_for_testing(TelescopeDriver& driver,
                                        std::function<std::thread(std::function<void()>)> spawn);

/// Test seam (issue #2651): replaces the thread factory of both MoveAxis cap slots (one per axis), so a case can make
/// a cap body's start fail. Call only while no start is in flight. `driver` must come from the factories above;
/// anything else is ignored.
void set_move_axis_cap_spawn_for_testing(TelescopeDriver& driver,
                                         std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread factory of both MoveAxis(axis, 0) stop-check slots (one per axis), so a case can
/// make a stop body's start fail. Call only while no start is in flight. `driver` must come from the factories above;
/// anything else is ignored.
void set_move_axis_stop_spawn_for_testing(TelescopeDriver& driver,
                                          std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread factory of the motion-limit guard slot, so a case can make the guard fail to
/// start. Call only while no start is in flight. `driver` must come from the factories above; anything else is
/// ignored.
void set_limit_guard_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread factory of the status poll slot (decision 0010), so a case can make the poll fail
/// to start at connect. Call before the connect. `driver` must come from the factories above; anything else is
/// ignored.
void set_status_poll_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread the async Connect/Disconnect task runs on (AsyncConnectable), so a case can hold
/// a connect task before it starts. Call before the first connect. `driver` must come from the factories above;
/// anything else is ignored.
void set_connection_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread factory of the RA rate-applied check slot, so a case can make the check fail to
/// start. Call only while no start is in flight. `driver` must come from the factories above; anything else is
/// ignored.
void set_rate_verify_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread factory of the duty-cycle worker slot (the sub-floor RA and Dec rates), so a case can
/// hold a worker before its first tick. Call only while no start is in flight. `driver` must come from the factories
/// above; anything else is ignored.
void set_duty_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: while paused the driver's status poll (decision 0010) wakes and
/// samples nothing, so a case can age the snapshot's frame on the task clock
/// without the board going quiet. `driver` must come from the factories above;
/// anything else is ignored.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);

/// Test seam: `hook` runs on the poll thread between a poll's sample and its
/// publish, with no driver lock held, so a case can land a client write in that
/// window. Pass an empty function to clear it, and release anything the hook
/// blocks on before the driver is destroyed.
void set_status_poll_after_sample_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam: `hook` runs on the thread of a non-zero MoveAxis, after the rate command, with the driver locks
/// released and the axis's cap body not yet started, so a case can land a second MoveAxis on the axis in that
/// window (#2651). Pass an empty function to clear it, and release anything the hook blocks on first.
void set_move_axis_cap_before_start_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam (#3371): `hook` runs on the thread of a MoveAxis(axis, 0) that found the axis moving, with the driver
/// locks released and before it sends its stop, so a case can end the move in that window. Pass an empty function to
/// clear it.
void set_move_axis_stop_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam (#2889): `hook` runs on a MoveAxis cap body's thread with the driver locks released: with false before
/// each stop the cap sends, with true before it keeps the outcome of an expired cap. A case lands a newer command on
/// the axis there. Pass an empty function to clear it.
void set_move_axis_cap_stop_hook_for_testing(TelescopeDriver& driver, std::function<void(bool outcome)> hook);

/// Test seam: `hook` runs on the thread that changes the RA rate, in the window
/// where it has released the driver locks and not yet started the rate-applied
/// check, so a case can land a disconnect and a reconnect before the check body
/// starts. Pass an empty function to clear it.
void set_rate_verify_before_start_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam: `hook` runs on the thread of a clean set_connected(false), after
/// the axes are stopped, with the driver's state lock released and the close
/// not yet sent, so a case can read a getter while the close is in flight.
/// Pass an empty function to clear it.
void set_disconnect_before_close_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam: `hook` runs on the duty-cycle worker's thread when it is stopping,
/// before its safety stop, with no driver lock held, so a case can hold the
/// body there while another thread joins it. Pass an empty function to clear
/// it, and release anything the hook blocks on before the driver is destroyed.
void set_duty_before_exit_stop_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam: `hook` runs on a slot body's thread when a sleep of a body told to stop (cancelled or superseded)
/// returns, with no driver lock held and before the body takes one back, so a case can act while a cancelled Park
/// or FindHome body is still winding down (open-astro#2604). Pass an empty function to clear it, and release
/// anything the hook blocks on before the driver is destroyed.
void set_stopped_body_wake_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam: `hook` runs on the disconnecting thread once every operation slot is told to stop and before any is
/// joined, with no driver lock held, so a case can release a body it holds in an exchange right after the cancel
/// (#2889). Pass an empty function to clear it.
void set_slots_cancelled_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam: `hook` runs on the disconnecting thread once every operation slot is joined and before the disconnect
/// takes the driver locks to close, so a case can start a motion that the disconnect no longer joins (#3371). Pass an
/// empty function to clear it.
void set_slots_joined_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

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
