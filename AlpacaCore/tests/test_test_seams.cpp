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

// The test-seam fields (issue #3887) through their own interface; the drivers that hold them have their own cases.

#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/test_seams.h>

#include <atomic>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::Latch;
using alpacacore::test::require_alpaca_error;
using alpacacore::util::AsyncOperation;
using alpacacore::util::OperationContext;
using alpacacore::util::OperationGeneration;
using alpacacore::util::TestHook;
using alpacacore::util::TestSpawn;

static_assert(!std::is_copy_constructible_v<TestHook<void()>> && !std::is_copy_assignable_v<TestHook<void()>>);
static_assert(!std::is_copy_constructible_v<TestSpawn> && !std::is_copy_assignable_v<TestSpawn>);

TEST_CASE("TestHook - an empty hook returns a default value", "[util][test-seams][unit]") {
    const TestHook<void()> none;
    const TestHook<bool()> flag;
    const TestHook<std::string(int)> text;
    CHECK_NOTHROW(none());
    CHECK_NOTHROW(none.run_noexcept());
    CHECK_FALSE(flag());
    CHECK(text(3).empty());
}

TEST_CASE("TestHook - arguments and the result pass through", "[util][test-seams][unit]") {
    TestHook<std::string(const char*, int&)> hook;
    hook.set([](const char* where, int& count) {
        ++count;
        return std::string(where) + "!";
    });
    int count = 0;
    CHECK(hook("body_start", count) == "body_start!");
    CHECK(count == 1);
}

TEST_CASE("TestHook - an empty function clears the hook", "[util][test-seams][unit]") {
    TestHook<bool()> hook;
    hook.set([] { return true; });
    CHECK(hook());
    hook.set({});
    CHECK_FALSE(hook());
    hook.set([] { return true; });
    CHECK(hook());
    hook.set(nullptr);
    CHECK_FALSE(hook());
}

TEST_CASE("TestHook - a hook can replace itself while it runs", "[util][test-seams][unit]") {
    TestHook<int()> hook;
    hook.set([&hook] {
        hook.set([] { return 2; });
        return 1;
    });
    CHECK(hook() == 1);
    CHECK(hook() == 2);
}

TEST_CASE("TestHook - a run finishes on the hook it started with", "[util][test-seams][unit]") {
    TestHook<int()> hook;
    Latch in_hook;
    std::atomic<bool> left{false};
    hook.set([&in_hook, &left] {
        in_hook.block();
        left = true;
        return 1;
    });
    std::atomic<int> first{0};
    std::thread runner([&] { first = hook(); });
    const bool entered = in_hook.wait_entered();
    hook.set([] { return 2; });  // returns at once: the running hook holds no lock
    const int second = hook();
    const bool still_running = !left;  // else set() waited for the latch to time out
    in_hook.release();
    runner.join();
    CHECK(entered);
    CHECK(still_running);
    CHECK(second == 2);
    CHECK(first == 1);
}

TEST_CASE("TestHook - a throw gets out of a call and not out of run_noexcept", "[util][test-seams][unit]") {
    TestHook<void()> hook;
    int runs = 0;
    hook.set([&runs] {
        ++runs;
        throw std::runtime_error("seam");
    });
    CHECK_THROWS_AS(hook(), std::runtime_error);
    hook.run_noexcept();
    CHECK(runs == 2);
}

TEST_CASE("TestSpawn - an unbound seam throws", "[util][test-seams][unit]") {
    const TestSpawn spawn;
    require_alpaca_error([&] { spawn.set([](std::function<void()> body) { return std::thread(std::move(body)); }); },
                         AlpacaError::DriverException);
}

TEST_CASE("TestSpawn - a bound seam starts the slot's body", "[util][test-seams][unit]") {
    OperationGeneration generation;
    AsyncOperation slot("seam", generation);
    TestSpawn spawn;
    spawn.bind(slot);
    int spawns = 0;
    spawn.set([&spawns](std::function<void()> body) {
        ++spawns;
        return std::thread(std::move(body));
    });
    std::atomic<bool> ran{false};
    slot.start([&ran](OperationContext&) { ran = true; });
    slot.cancel_all_and_join();
    CHECK(spawns == 1);
    CHECK(ran);
}

TEST_CASE("TestSpawn - a sink takes the factory", "[util][test-seams][unit]") {
    TestSpawn spawn;
    TestSpawn::Spawn taken;
    spawn.bind_sink([&taken](TestSpawn::Spawn factory) { taken = std::move(factory); });
    spawn.set([](std::function<void()> body) { return std::thread(std::move(body)); });
    REQUIRE(taken);
    bool ran = false;
    taken([&ran] { ran = true; }).join();
    CHECK(ran);
}
