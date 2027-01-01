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

// The Rainbow Astro RST/MC mount as an ASCOM Telescope (ITelescopeV4). The driver class lives in an anonymous
// namespace in rainbowastro_telescope_driver.cpp; this header has the factories and the test seams.

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace alpacacore::vendor::rainbowastro {

/// The configured model (the mount does not report it). Exact names, never a prefix match: the vendor driver
/// reselects MC700GE as MC700GEII. The RST series (and the MC700GEII) has a home sensor: CanFindHome true and the
/// :GH#/:CT# polls; the other MC models report CanFindHome false.
enum class Model : std::uint8_t {
    Rst135,
    Rst135E,
    Rst150H,
    Rst300,
    Rst400,
    Rst1500,
    Rst2000F,
    Mc700GeII,
    Mc200Ge,
    Mc300Ge,
    Mc500Ge,
    Mc700Ge,
    Mc1300Ge,
};

/// "RST-135" -> Model::Rst135; nullopt for anything else (case-sensitive, whole string).
std::optional<Model> parse_model(std::string_view name);
/// The config and display name ("RST-135", "MC700GEII").
std::string_view model_name(Model model);

/// Per-entry settings the catalog passes in. The default park position is the vendor's Park1 slot (EQ north).
struct TelescopeOptions {
    Model model = Model::Rst135;
    double park_altitude_degrees = 0.0;
    double park_azimuth_degrees = 270.0;
    /// The configured site elevation in metres; the mount stores none (RST-protocol.md section 6). nullopt, a
    /// non-finite value or one outside -300..10000 m leaves SiteElevation unset: it throws InvalidOperation until a
    /// client writes it (decision 0019). Only a client write changes it after construction; a reconnect keeps it.
    std::optional<double> site_elevation_m;
};

// `clock` drives every wait, sleep, hold window and deadline of the driver (decision 0005) and the wrapper's
// link-loss stamps. Tests inject a FakeTaskClock. Construction never opens or scans anything (#659).
std::unique_ptr<TelescopeDriver> create_rainbowastro_telescope(int device_number, const ConnectionInfo& connection_info,
                                                               const TelescopeOptions& options = {},
                                                               util::TaskClock& clock = util::default_task_clock());

/// Endpoint resolved at connect time by `connection_resolver` (#659): the auto-detect factory wraps it, tests inject a
/// fake's endpoint. Throws InvalidValue without a resolver.
std::unique_ptr<TelescopeDriver> create_rainbowastro_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    const TelescopeOptions& options = {}, util::TaskClock& clock = util::default_task_clock());

/// The Auto scan behind create_rainbowastro_telescope_auto(): the `mount_index`-th mount of scan_rainbowastro_mounts()
/// (FTDI serial ports that answer :AV#, read-only probes, a port a connected Rainbow Astro entry holds counted). When
/// no serial mount answers and `mount_index` is 0, the mount's WiFi access point 192.168.5.1:7100, unprobed (a probe
/// would take the access point's only client slot); the connect then runs the identity check. Otherwise throws
/// NotConnected: util::serial_auto_detect_failed_message when no serial mount was found, "Rainbow Astro mount index N
/// out of range (detected M)" when some were. Runs only at connect. `roots` is where the serial scan looks (tests
/// point it at a fake tree).
ConnectionInfo resolve_rainbowastro_auto(int mount_index, const catalog::AttachedDeviceRoots& roots = {});

/// Auto-detect: the scan runs at connect time, so construction succeeds while the mount is absent (#659). `roots` is
/// passed to resolve_rainbowastro_auto() at each resolve.
std::unique_ptr<TelescopeDriver> create_rainbowastro_telescope_auto(int device_number, int mount_index = 0,
                                                                    const TelescopeOptions& options = {},
                                                                    const catalog::AttachedDeviceRoots& roots = {});

// ── Test seams.

/// The driver's callback hooks and spawn seams (util/test_seams.h): empty in production. An empty function clears a
/// hook. Set a spawn only while no start of its slot is in flight, so a case can make a start fail or hold a body
/// before it runs.
struct RainbowAstroTelescopeSeams {
    /// Runs with no driver lock held at named points of the motion paths, so a case can land a newer command in each
    /// gap: "goto_before_start" (a GOTO, Park or FindHome is dispatched, its body not started), "goto_body_tick" (each
    /// motion body poll), "pulse_before_start", "pulse_before_turn_off", "move_axis_cap_before_start",
    /// "move_axis_cap_before_outcome", "abort_before_verify", "abort_read_status", "stop_check_before_restore" (a
    /// verified stop about to restore presets and Tracking), "driver_stop_verified" (a motion body verified its own
    /// stop and has not noted that yet), "driver_stop_read_position" (a motion body's stop check read :CL# and is about
    /// to read the position), "disconnect_before_axis_stop".
    util::TestHook<void(const char* where)> motion;
    /// Runs once the status poll was asked to stop and before its body is joined, with no driver lock held.
    util::TestHook<void()> status_poll_stopping;
    /// Runs at the start of each host clock re-sync body, with no driver lock held.
    util::TestHook<void()> clock_resync_before_lock;

    /// The status poll.
    util::TestSpawn status_poll_spawn;
    /// The both-axes motion slot: GOTO, Alt/Az GOTO, Park, FindHome.
    util::TestSpawn motion_spawn;
    /// The pulse slot of each axis.
    util::TestSpawn pulse_ra_spawn;
    util::TestSpawn pulse_dec_spawn;
    /// The MoveAxis cap's slots, both axes.
    util::TestSpawn move_axis_cap_spawn;
    /// The AbortSlew and Unpark stop check.
    util::TestSpawn stop_verify_spawn;
    /// The host clock re-sync.
    util::TestSpawn clock_resync_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
RainbowAstroTelescopeSeams& seams_for_testing(TelescopeDriver& driver);

// The free functions below ignore any driver not from the factories above (a bool one returns false).

/// Stops the status poll and joins it (true), so it parks no waiter on a fake task clock and a connect does not start
/// it, or lets it run again (false). Call with no driver call in flight on the calling thread.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);
/// One poll tick on the calling thread as tick number `tick` (0 = the first; ticks select the slow and diagnostic
/// reads). False when the connection is gone or lost.
bool poll_status_tick_for_testing(TelescopeDriver& driver, int tick);

/// True while the current re-sync body has not returned.
bool clock_resync_running_for_testing(const TelescopeDriver& driver);
/// How many client commands wait for the I/O lock now (counted while ClientIo::take() waits), so a case can release a
/// held exchange only once its client is queued behind it. 0 for any other driver.
int client_io_waiting_for_testing(const TelescopeDriver& driver);

/// The speed presets as the driver holds them: the value read at connect (or set through GuideRate) and the value it
/// wrote over it for a MoveAxis, if any; slot 0 in x sidereal with one decimal, slots 1-3 integer x sidereal.
struct RatePresetForTesting {
    double baseline = 0.0;
    std::optional<double> written;
};
std::optional<RatePresetForTesting> rate_preset_for_testing(const TelescopeDriver& driver, RateSlot slot);

/// One :GR# exchange from the calling thread without the I/O lock, which the driver's exchange gate refuses: throws
/// the refusal (an AlpacaException); returns whether the mount answered when the exchange went out.
bool exchange_without_io_lock_for_testing(TelescopeDriver& driver);

}  // namespace alpacacore::vendor::rainbowastro
