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
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/celestron/celestron_cgx_telescope_driver.h>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

namespace alpacacore::test {

// Holds the CGX state poll (#1940): its slot gets a thread that runs no body, so after Connect's inline first frame
// no poll exchange reaches the fake and no poll waiter sits on a FakeTaskClock. A case that counts wire requests or
// clock waiters, or that drives a clock through drain_cgx_clock_task, holds it; such a case reads a new frame only
// through vendor::celestron::poll_state_now_for_testing(). Set before Connect.
inline void hold_cgx_state_poll(TelescopeDriver& driver, FakeTaskClock* clock) {
    vendor::celestron::cgx_seams_for_testing(driver).state_poll_spawn.set(
        [clock](std::function<void()>) { return clock != nullptr ? clock->spawn_without_body() : std::thread([] {}); });
}

// create_celestron_cgx_telescope() with the state poll held.
template <typename... Args>
std::unique_ptr<TelescopeDriver> create_cgx_telescope_poll_held(Args&&... args) {
    FakeTaskClock* clock = nullptr;  // null for a driver on the real clock
    // Also a fake passed as its base: a plain thread in the poll's slot keeps wait_for_quiescent() false (#3784).
    const auto pick = [&clock](auto& arg) {
        if constexpr (std::is_base_of_v<util::TaskClock, std::remove_cvref_t<decltype(arg)>> &&
                      !std::is_const_v<std::remove_reference_t<decltype(arg)>>) {
            if (auto* fake = dynamic_cast<FakeTaskClock*>(&arg)) clock = fake;
        }
    };
    (pick(args), ...);
    auto driver = vendor::celestron::create_celestron_cgx_telescope(std::forward<Args>(args)...);
    hold_cgx_state_poll(*driver, clock);
    return driver;
}

// Drain before asserting: a future's destructor cannot join a virtual sleeper unaided.
template <typename T>
void drain_cgx_clock_task(std::future<T>& task, FakeTaskClock& clock) {
    using namespace std::chrono_literals;
    const auto watchdog = std::chrono::steady_clock::now() + 10s;
    while (task.wait_for(1ms) != std::future_status::ready) {
        // A watchdog failure must stop the harness, never abandon a fixture-capturing task.
        if (std::chrono::steady_clock::now() >= watchdog) {
            FAIL_CHECK("CGX clock task exceeded the real harness watchdog");
            std::abort();
        }
        if (clock.wait_for_waiters(1, 1ms)) {
            clock.advance(20ms);
            if (!clock.wait_for_woken_settled(2s)) {
                FAIL_CHECK("CGX clock task did not register its next wait or exit");
                std::abort();
            }
        }
    }
}

// step_until() for a CGX motion body, where `advance` moves every clock the case models (the fake clock last, which
// wakes the body) by `step`. 5 s: a lost TCP reply's timeouts run in real time, 1 s each.
inline bool step_cgx_motion(FakeTaskClock& clock, const std::function<void(std::chrono::milliseconds)>& advance,
                            const std::function<bool()>& done, std::chrono::milliseconds step) {
    using namespace std::chrono_literals;
    return step_until(
        clock, done,
        {.step = step, .limit = 10min, .rendezvous = 5s, .advance = [&](std::chrono::nanoseconds) { advance(step); }});
}

// True once a CGX motion ended: Slewing reads false or raises the motion's own error. The link fault a lost reply
// latches raises too, but only until the body's stop gets its first ACK (#1950), so it is not the end (#3787).
inline bool cgx_motion_ended(const TelescopeDriver& driver) {
    try {
        return !driver.get_slewing();
    } catch (const AlpacaException& error) {
        return std::string_view(error.what()).find("communications compromised") == std::string_view::npos;
    }
}

inline void set_cgx_connected(TelescopeDriver& driver, FakeTaskClock& clock, bool connected) {
    auto task = std::async(std::launch::async, [&] { driver.set_connected(connected); });
    drain_cgx_clock_task(task, clock);
    task.get();
}

// Declared after the driver, so normal and assertion-unwind cleanup precede member destruction.
struct CgxClockCleanup {
    std::unique_ptr<TelescopeDriver>& driver;
    FakeTaskClock& clock;

    ~CgxClockCleanup() {
        if (driver) CHECK_NOTHROW(set_cgx_connected(*driver, clock, false));
    }
};

}  // namespace alpacacore::test
