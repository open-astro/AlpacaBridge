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
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace alpacacore::vendor::synscan {

enum class SynScanVersion {
    Auto,
    V3,
    V4
};

/// Configured geometry of an AZ-EQ mount (model IDs 5/6), whose handset does
/// not report whether it is set up Alt-Az or equatorial (#860). Auto keeps the
/// driver's refusal to guess; other models ignore the setting.
enum class SynScanAlignmentSetting : std::uint8_t { Auto, AltAz, Equatorial };

/// Park RA for a saved hour angle: (lst - hour_angle) wrapped into [0, 24).
/// Never returns 24.0, which validate_ra_dec() rejects (#869).
double park_ra_from_hour_angle(double lst_hours, double hour_angle_hours);

std::unique_ptr<TelescopeDriver> create_synscan_telescope(
    int device_number,
    const ConnectionInfo& connection_info,
    SynScanVersion version);

std::unique_ptr<TelescopeDriver> create_synscan_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, SynScanVersion version,
    std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
    std::optional<double> site_elevation_m, std::optional<bool> sync_time_on_connect,
    SynScanAlignmentSetting alignment = SynScanAlignmentSetting::Auto,
    util::TaskClock& clock = util::default_task_clock());

/// Test seams of the SynScan telescope (issue #3888): each field is one hook point or one slot's thread factory. Empty
/// in production.
struct SynScanTelescopeSeams {
    /// On the PulseGuide caller's thread, after the pulse's wire turn is released and before its stop timer starts,
    /// with initiator_mutex_ held and no other driver lock, so an older pulse's timer can run there; it must not start
    /// a motion command (#2467). Its argument is the axis, 0 RA and 1 Dec.
    util::TestHook<void(int axis)> pulse_start;
    /// Between a probe's last exchange and its decode, with mutex_ and the wrapper's lock released and the probe still
    /// marked as sampling, so a case can land a client write in the window where a frame is dropped (decision 0010
    /// point 3). On the poll's thread, or on the thread that runs poll_status_now_for_testing() or a connect's first
    /// probe; a connect holds transition_mutex_ there, and on a relink initiator_mutex_ too.
    util::TestHook<void()> status_poll_after_sample;
    /// When a sender has taken its wire-turn ticket and is about to wait for its turn, with turn_mutex_ and mutex_
    /// released, so a case that holds the wire in one exchange can tell a second sender is queued behind it. A lock
    /// the sender took before its turn (initiator_mutex_, config_write_mutex_) stays held.
    util::TestHook<void()> wire_turn_wait;
    /// When a Disconnect, a relink or the destructor has decided whether to raise the wrapper interrupt, so a case can
    /// hold the teardown there and check whose exchanges it cuts (#2070). set_connected() holds transition_mutex_, the
    /// destructor no driver lock. What it throws in the destructor is dropped.
    util::TestHook<void()> closing;
    /// On the slew slot's thread as each slew or Park body returns, before the slot counts it as returned, with no
    /// driver lock held, so a case can act while a cancelled body is still winding down (#2586).
    util::TestHook<void()> slew_body_exit;
    /// After each read of a stop check, before the check takes mutex_ again to apply it, so a case can land a newer
    /// AbortSlew there. On the slew slot's thread with no driver lock held; on the thread of a command that stops a
    /// motion itself (a synchronous slew, a refused start), the locks of that command stay held.
    util::TestHook<void()> stop_state_read;
    /// As each host clock re-sync body ends, with no driver lock held; it is told whether the body wrote the mount
    /// clock (open-astro#2419). Runs in a destructor, so what it throws is dropped.
    util::TestHook<void(bool wrote)> clock_resync_done;
    /// As a connect begins a new session, before the connect drops a host clock change left pending (open-astro#2419),
    /// so a case can leave one there. It runs under transition_mutex_ and, on a relink (a Connected=true after the link
    /// was lost), initiator_mutex_ too; never under mutex_ or a wire turn. It must not call the driver on the
    /// connecting thread (it may on another thread, but must not wait there for a call that takes either lock).
    util::TestHook<void()> connect_start;

    /// The slew slot (async slew, Park, the AbortSlew stop check). Set it while no start is in flight.
    util::TestSpawn slew_spawn;
    /// Both pulse guide timer slots, one per axis: both get the factory. Set it while no start is in flight.
    util::TestSpawn pulse_spawn;
    /// The host clock re-sync slot. Set it while the slot is idle.
    util::TestSpawn clock_resync_spawn;
    /// Both MoveAxis cap slots, one per axis: both get the factory (#2412, #2651).
    util::TestSpawn move_axis_cap_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
SynScanTelescopeSeams& seams_for_testing(TelescopeDriver& driver);

/// Test seams of the status poll (decision 0010): the poll's own module seams (util::PolledState). Pausing makes the
/// poll wait its ticks on the task clock and probe nothing; poll_status_now runs one full tick (alt/az, pier side and
/// tracking mode included) on the calling thread, paused or not. `driver` must come from the factories above;
/// anything else is ignored.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);
void poll_status_now_for_testing(TelescopeDriver& driver);
/// Isolate the two cancellations a queued AbortSlew resend can see. Disconnect cancels the axes before it
/// stops the slot. Destruction stops the slot first. Use only with a SynScan driver at the `wire_turn_wait` hook.
void cancel_motion_for_testing(TelescopeDriver& driver);
void cancel_slew_slot_for_testing(TelescopeDriver& driver);
/// Test seam (open-astro#2419): the host clock re-sync bodies started so far. A driver not from the factories above
/// counts 0.
int clock_resync_starts_for_testing(const TelescopeDriver& driver);

/// Test seam: replaces the wall time the driver uses for local sidereal time (park and SetPark target,
/// DestinationSideOfPier, SiderealTime); an empty function restores std::chrono::system_clock. `driver` must come from
/// the factories above.
void set_sidereal_wall_clock_for_testing(TelescopeDriver& driver,
                                         std::function<std::chrono::system_clock::time_point()> now);

/// Endpoint resolved at connect time by `connection_resolver` (#659); the
/// auto-detect factory below wraps it, tests inject a fake's endpoint.
std::unique_ptr<TelescopeDriver> create_synscan_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    SynScanVersion version = SynScanVersion::Auto, std::optional<double> site_latitude_deg = std::nullopt,
    std::optional<double> site_longitude_deg = std::nullopt, std::optional<double> site_elevation_m = std::nullopt,
    std::optional<bool> sync_time_on_connect = std::nullopt,
    SynScanAlignmentSetting alignment = SynScanAlignmentSetting::Auto,
    util::TaskClock& clock = util::default_task_clock());

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the SynScan factories (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(TelescopeDriver& driver);

/// Replace the resolver's whole scan. Install and clear only while no connect is running.
void set_synscan_scan_for_testing(std::function<std::vector<SynScanPortInfo>()> scan);

/// The serial scan behind create_synscan_telescope_auto(); throws when nothing answers.
ConnectionInfo resolve_synscan_serial_auto(int mount_index);

// Auto-detect: the scan runs at connect time, so construction succeeds while
// the mount is absent (#659).
std::unique_ptr<TelescopeDriver> create_synscan_telescope_auto(
    int device_number, int mount_index = 0, SynScanVersion version = SynScanVersion::Auto,
    std::optional<double> site_latitude_deg = std::nullopt, std::optional<double> site_longitude_deg = std::nullopt,
    std::optional<double> site_elevation_m = std::nullopt, std::optional<bool> sync_time_on_connect = std::nullopt,
    SynScanAlignmentSetting alignment = SynScanAlignmentSetting::Auto,
    util::TaskClock& clock = util::default_task_clock());

} // namespace alpacacore::vendor::synscan
