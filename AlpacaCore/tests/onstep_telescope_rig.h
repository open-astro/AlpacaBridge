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

// The rig of the OnStep telescope cases: a scripted OnStepX (fake_onstep_scripted.h) behind a loopback server, the
// driver on a FakeTaskClock, the steps that bring the two into a state, and the reads that check it. The status poll
// ticks only when a case advances the clock or calls Rig::tick().

#pragma once

#include <alpacacore/telescope_driver.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_onstep_scripted.h"
#include "fake_task_clock.h"

namespace alpacacore::test::onstep_telescope {

namespace onstep = alpacacore::vendor::onstep;
using std::chrono::milliseconds;
using std::chrono::seconds;

// An OnStepX, tracking, no GOTO, not parked.
inline std::shared_ptr<ScriptedOnStep> tracking_onstepx() {
    return std::make_shared<ScriptedOnStep>(alpacacore::test::OnStepScenario{.product = "OnStep",
                                                                             .version = "10.23a",
                                                                             .coordinate_mode = "1",
                                                                             .status = "NpEW180#",
                                                                             .local_time = "10:20:30",
                                                                             .local_date = "10/28/26",
                                                                             .utc_offset = "+00:00"});
}

struct Rig {
    std::shared_ptr<ScriptedOnStep> mount = tracking_onstepx();
    FakeTaskClock clock;
    alpacacore::test::FakeMountServer server{alpacacore::test::onstep_responder(mount)};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    onstep::ConnectionInfo info;

    // Without a site in the config the connect reads the mount's (:Gt#/:Gg#).
    explicit Rig(bool with_site = true, int response_timeout_ms = 300) {
        info.type = onstep::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = server.port();
        info.response_timeout_ms = response_timeout_ms;
        driver = onstep::create_onstep_telescope_with_site(
            0, info, with_site ? std::optional<double>(-33.856784) : std::nullopt,
            with_site ? std::optional<double>(151.215297) : std::nullopt, std::nullopt, false, clock);
        mount->clock = &clock;
    }
    ~Rig() {
        mount->mute = false;
        mount->block_status = false;
        mount->latency_ms = 0;
        try {
            driver->set_connected(false);
        } catch (...) {  // NOLINT(bugprone-empty-catch): best-effort teardown
        }
        driver.reset();
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;

    void connect() {
        REQUIRE(server.ok());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }
    void pause() { onstep::set_status_poll_paused_for_testing(*driver, true); }
    bool tick(bool full = true) { return onstep::poll_status_now_for_testing(*driver, full); }
};

inline bool has_entry(const alpacacore::TelescopeDriver& driver, const std::string& name) {
    const auto state = driver.get_device_state();
    return std::any_of(state.begin(), state.end(), [&](const auto& e) { return e.name == name; });
}

// Runs a synchronous slew call on a thread and steps the clock in the slew loop's 250 ms waits until it
// returns (the poll is paused, so the slew's wait is the only waiter). Rethrows the slew's exception.
inline void synchronous_call(Rig& rig, const std::function<void()>& call) {
    std::exception_ptr error;
    std::atomic<bool> done{false};
    std::thread slew([&] {
        try {
            call();
        } catch (...) {
            error = std::current_exception();
        }
        done = true;
    });
    const auto give_up = std::chrono::steady_clock::now() + seconds(20);
    while (!done.load() && std::chrono::steady_clock::now() < give_up) {
        if (rig.clock.wait_for_waiters(1, milliseconds(50))) {
            rig.clock.advance(milliseconds(250));
            (void)rig.clock.wait_for_woken_settled(seconds(5));
        }
    }
    alpacacore::test::join_or_abort(slew, [&] { return done.load(); }, rig.clock, milliseconds(250));
    REQUIRE(done.load());
    if (error) std::rethrow_exception(error);
}

inline void synchronous_slew(Rig& rig, double ra, double dec) {
    synchronous_call(rig, [&] { rig.driver->slew_to_coordinates(ra, dec); });
}

// Pauses the status poll from another thread, which cancels it as a Disconnect does (stop_status_poller()), from inside
// the poll's own tick (a mount reply hook or the after-sample hook). Returns once the cancel is set while the tick
// still runs; the pause's join ends with the tick. `seen` reads false when the cancel never showed (#2942), or when
// the poll did not read as running before the pause, so a running read that is always false cannot pass (#3274).
inline std::future<void> pause_poll_inside_its_tick(alpacacore::TelescopeDriver& driver, std::atomic<bool>& seen) {
    const bool was_running = onstep::status_poll_running_for_testing(driver);
    auto pause =
        std::async(std::launch::async, [&driver] { onstep::set_status_poll_paused_for_testing(driver, true); });
    seen = was_running && alpacacore::test::wait_until(
                              [&driver] { return !onstep::status_poll_running_for_testing(driver); }, seconds(5));
    return pause;
}

// Steps the poll one period at a time, each step once what it woke has settled, until `fired` (at most `ticks`).
inline bool tick_until(Rig& rig, const std::atomic<bool>& fired, int ticks = 6) {
    for (int i = 0; i < ticks && !fired.load(); ++i) {
        rig.clock.advance(seconds(1));
        if (!rig.clock.wait_for_woken_settled(seconds(5))) return false;
    }
    return fired.load();
}

inline constexpr double kThirdOfAnHour = 20.0 / 60.0;
inline const char* const kWestStatus = "NpEW180#";     // tracking, no GOTO, pier west
inline const char* const kEastStatus = "NpET180#";     // tracking, no GOTO, pier east
inline const char* const kParkedStatus = "NPHEo180#";  // parked at home
inline const char* const kNotTrackingStatus = "nNpEW180#";
inline const char* const kGotoStatus = "pEW180#";  // tracking, a GOTO runs

inline void set_pier(Rig& rig, const std::string& preferred, const std::string& flips = "2") {
    std::lock_guard<std::mutex> lock(rig.mount->mutex);
    rig.mount->gx96 = preferred;
    rig.mount->gx94 = flips;
}

// The mount points at hour angle `ha_hours` (Dec 30) with `status`, and the driver has sampled it.
inline void place(Rig& rig, double ha_hours, const char* status) {
    rig.mount->point_at(rig.driver->get_sidereal_time(), ha_hours, 30.0);
    rig.mount->set_status(status);
    REQUIRE(rig.tick());
}

// A connected, paused rig (north site, from the mount) for the pier cases.
inline void connect_paused(Rig& rig) {
    rig.connect();
    rig.pause();
}

inline std::size_t index_of(const std::vector<std::string>& commands, const std::string& prefix, std::size_t from = 0) {
    for (std::size_t i = from; i < commands.size(); ++i) {
        if (commands[i].rfind(prefix, 0) == 0) return i;
    }
    return commands.size();
}

inline const char* const kLunarStatus = "Np(EW180#";
inline const char* const kCompensatedStatus = "NprEW180#";  // refraction compensation: the frame names no rate

// The mount shows `status` and the driver has sampled it.
inline void show(Rig& rig, const char* status, bool full = false) {
    rig.mount->set_status(status);
    REQUIRE(rig.tick(full));
}

// Moves virtual time `span` forward, then takes one tick, as the 1 s poll would have: a frame no tick refreshed for
// util::kLinkStalenessBound is a lost link (#2495), so a long jump on a paused poll needs one.
inline void elapse(Rig& rig, std::chrono::nanoseconds span) {
    rig.clock.advance(span);
    REQUIRE(rig.tick(false));
}

// A firmware that applies a client-set rate offset at once (OnStepX 10.30d and later, #3815).
inline constexpr const char* kSettableVersion = "10.30e";

// A connected, paused rig whose mount answers `version`.
inline void connect_rates(Rig& rig, const char* version = "10.23a") {
    {
        std::lock_guard<std::mutex> lock(rig.mount->mutex);
        rig.mount->version = version;
    }
    connect_paused(rig);
}

inline bool contains(const std::string& text, const char* part) { return text.find(part) != std::string::npos; }

// A paused rig whose mount answers `version`, with a coordinate GOTO started from a tracking, idle mount (a #1230
// tracking restore is owed when it ends) and the slew grace run out.
inline void goto_started(Rig& rig, const char* version = "10.23a", const char* before = "NpEW180#") {
    connect_rates(rig, version);
    show(rig, before);
    rig.driver->slew_to_coordinates_async(2.0, 20.0);
    rig.clock.advance(seconds(3));
}

// The controller hangs up (a lost link, decision 0009) and the client's Connect relinks at once.
inline void lose_and_relink(Rig& rig) {
    REQUIRE(rig.server.drop_connections());
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
}

// The mount's base slew rate replies (:GX93# us/step, :GXE4# steps per degree), set before the connect reads them.
inline void base_rate(Rig& rig, const char* us_per_step, const char* steps_per_degree) {
    std::lock_guard<std::mutex> lock(rig.mount->mutex);
    rig.mount->gx93 = us_per_step;
    rig.mount->gxe4 = steps_per_degree;
}

}  // namespace alpacacore::test::onstep_telescope
