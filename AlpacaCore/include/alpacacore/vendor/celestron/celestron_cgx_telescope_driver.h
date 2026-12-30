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
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::celestron {

struct CelestronCgxConnectionInfo {
    std::string port_path;
    /// SkyPortal WiFi: an adapter address or host name selects AUX over TCP, and port_path is then unused.
    std::string host;
    int tcp_port = 2000;
    std::optional<double> site_latitude_degrees;
    std::optional<double> site_longitude_degrees;
    std::optional<double> site_elevation_meters;
    double aperture_diameter_meters = 0.0;
    double focal_length_meters = 0.0;
};

using CgxSystemNow = std::function<std::chrono::system_clock::time_point()>;

/// `system_now` is a deterministic wall-clock seam for UTCDate/pointing tests.
std::unique_ptr<TelescopeDriver> create_celestron_cgx_telescope(int device_number,
                                                                const CelestronCgxConnectionInfo& info,
                                                                util::TaskClock& clock = util::default_task_clock(),
                                                                CgxSystemNow system_now = {});

/// Where the `pulse_pre_lock` seam runs: before a guide poll's MC_AUX_GUIDE_ACTIVE read, its next packet, or the
/// end-of-pulse position read (publish_guide_end_frame()).
enum class CgxPulsePreLockPoint : std::uint8_t { GuidePoll, GuideNextChunk, GuideEndFrame };

/// The test seams of one CGX telescope driver, reached through cgx_seams_for_testing(); empty in production.
struct CelestronCgxTelescopeSeams {
    /// On a motion body's thread before its checked stop takes the motion-start lock, with no driver lock held. A case
    /// can start a newer command between the body's two supersede checks.
    util::TestHook<void()> stop_worker;
    /// On the stop body's thread before it takes any driver lock, passed the body's context: a case waits on it to hold
    /// the body until it is cancelled.
    util::TestHook<void(util::OperationContext&)> stop_start;
    /// On the stop body's thread once it has released the driver locks, before the slot marks the stop finished.
    util::TestHook<void()> stop_completion;
    /// After both encoder replies of a control path's coordinate read, with mutex_ released and motion_start_mutex_
    /// still held, before the reader takes mutex_ back.
    util::TestHook<void()> coordinate_read;
    /// On the initiator's thread inside every motion transition's guide handoff (the join of the pulse bodies, or a
    /// slew, Park or FindHome's wait on the mount), with transition_mutex_ held and motion_start_mutex_ released,
    /// before the new command claims; a case blocks there to let a running body reach a stage.
    util::TestHook<void()> drain;
    /// On the pulse body's thread at the top of every guide poll, before the body reads its stop reason, with no driver
    /// lock held; a case blocks there to hold a pulse body while another command runs.
    util::TestHook<void()> pulse_poll;
    /// On the pulse body's thread just before it takes motion_start_mutex_ to re-check its stop reason ahead of the
    /// exchange the argument names, with no driver lock held; a case blocks there to land a supersede between the
    /// body's unlocked check and that exchange.
    util::TestHook<void(CgxPulsePreLockPoint)> pulse_pre_lock;
    /// On the initiator's thread just before each MC_AUX_GUIDE_ACTIVE read in a slew, Park or FindHome's wait for a
    /// superseded pulse's packet, passed the timeout that read gets (nullopt: the transport's), with only
    /// transition_mutex_ held; a case blocks there to model a slow read on the task clock.
    util::TestHook<void(std::optional<std::chrono::milliseconds>)> guide_end_read;
    /// In IsPulseGuiding between its two reads, whether a pulse body runs and the pulses' kept failure, on the caller's
    /// thread with no driver lock held; a case lets a pulse fail there.
    util::TestHook<void()> pulse_guiding_read;

    /// The state poll slot. Set it before Connect.
    util::TestSpawn state_poll_spawn;
    /// The AbortSlew and Unpark stop slot. Set it before its first start.
    util::TestSpawn stop_spawn;
    /// The per-axis time limit workers. Set before the first jog.
    util::TestSpawn move_axis_cap_spawn;
};

/// The seams of a driver from create_celestron_cgx_telescope(), valid for its lifetime. Throws std::bad_cast on any
/// other driver. Not named like the NexStar function, which takes the same type in this namespace.
CelestronCgxTelescopeSeams& cgx_seams_for_testing(TelescopeDriver& driver);

/// Poll control of the state poll (`util::PolledState`, decision 0010): while paused the poll waits its ticks but
/// probes nothing; one poll cycle runs on the calling thread, the loss handling included. A driver that is not the CGX
/// is ignored.
void set_state_poll_paused_for_testing(TelescopeDriver& driver, bool paused);
void poll_state_now_for_testing(TelescopeDriver& driver);
/// Reads and clears the link-loss stamp (decision 0009 point 3); nullopt when none is held.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(TelescopeDriver& driver);

}  // namespace alpacacore::vendor::celestron
