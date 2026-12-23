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

// Issue #3878: the gate between our SDK calls and the SDK's own unplug handling, alone and with real threads. The
// wrapper's use of it is covered in test_qhy_c_api_wrappers.cpp.

#include <alpacacore/vendor/qhy/detail/qhy_unplug_gate.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"

using alpacacore::test::wait_until;
using alpacacore::vendor::qhy::detail::UnplugGate;
using alpacacore::vendor::qhy::detail::UsbAddress;
using namespace std::chrono_literals;

namespace {

constexpr auto kLong = 30s;     // never reached in a passing case
constexpr auto kStill = 100ms;  // long enough to see a wait that should not end

const auto no_frame = [](void*) { FAIL("no frame download to cancel"); };

std::shared_ptr<UnplugGate::Open> open_at(UnplugGate& gate, const std::string& id, std::uint8_t device) {
    auto open = std::make_shared<UnplugGate::Open>();
    open->camera_id = id;
    open->address = UsbAddress{1, device};
    gate.add(open);
    return open;
}

}  // namespace

// Falsified by: UnplugGate::device_left() returning without the wait, or enter_locked() not looking at left.
TEST_CASE("QHY unplug gate - an unplug waits for the call in progress and refuses the next one (#3878)",
          "[qhy][unit][issue3878]") {
    UnplugGate gate;
    const auto open = open_at(gate, "cam", 4);
    std::future<bool> unplug;
    {
        const auto call = gate.enter(open);
        REQUIRE(call);
        CHECK_FALSE(gate.left(open));
        unplug = std::async(std::launch::async, [&] { return gate.device_left({1, 4}, kLong, no_frame); });
        REQUIRE(wait_until([&] { return gate.left(open); }));
        CHECK(unplug.wait_for(kStill) == std::future_status::timeout);
        CHECK(gate.left(open));
        CHECK_FALSE(gate.enter(open));
        CHECK_FALSE(gate.enter_frame(open));
    }
    REQUIRE(unplug.wait_for(kLong) == std::future_status::ready);
    CHECK(unplug.get());
}

// Falsified by: UnplugGate::device_left() waiting without a limit.
TEST_CASE("QHY unplug gate - a call that never returns holds an unplug only until the limit (#3878)",
          "[qhy][unit][issue3878]") {
    UnplugGate gate;
    const auto open = open_at(gate, "cam", 4);
    const auto call = gate.enter(open);
    CHECK_FALSE(gate.device_left({1, 4}, 20ms, no_frame));
}

// Falsified by: UnplugGate::device_left() marking every open instead of the one at the address.
TEST_CASE("QHY unplug gate - another device's unplug neither waits for nor refuses this camera (#3878)",
          "[qhy][unit][issue3878]") {
    UnplugGate gate;
    const auto open = open_at(gate, "cam", 4);
    auto unknown = std::make_shared<UnplugGate::Open>();  // its address could not be read
    gate.add(unknown);
    const auto call = gate.enter(open);
    CHECK(gate.device_left({1, 5}, 0ms, no_frame));
    CHECK(gate.device_left({2, 4}, 0ms, no_frame));
    CHECK_FALSE(gate.left(open));
    CHECK_FALSE(gate.left(unknown));
    CHECK(gate.enter(open));
}

// Falsified by: UnplugGate::device_left() not counting table_calls_.
TEST_CASE("QHY unplug gate - every unplug waits for a scan or an open in progress (#3878)", "[qhy][unit][issue3878]") {
    UnplugGate gate;
    {
        const auto table = gate.enter_table(0ms);
        CHECK(table);
        CHECK_FALSE(gate.device_left({1, 9}, 20ms, no_frame));
    }
    CHECK(gate.device_left({1, 9}, 0ms, no_frame));
}

// Falsified by: UnplugGate::add() not looking at leaving_, so a camera unplugged while it is opened stays usable.
TEST_CASE("QHY unplug gate - a camera unplugged while it is being opened is refused from the start (#3878)",
          "[qhy][unit][issue3878]") {
    UnplugGate gate;
    const auto second = open_at(gate, "same device", 4);  // shows when device_left() has begun
    std::shared_ptr<UnplugGate::Open> open;
    std::future<bool> unplug;
    {
        const auto table = gate.enter_table(0ms);
        unplug = std::async(std::launch::async, [&] { return gate.device_left({1, 4}, kLong, no_frame); });
        REQUIRE(wait_until([&] { return gate.left(second); }));
        open = open_at(gate, "cam", 4);
        CHECK_FALSE(gate.enter(open));
        CHECK_FALSE(gate.left(open_at(gate, "other", 5)));
    }
    REQUIRE(unplug.wait_for(kLong) == std::future_status::ready);
    CHECK(unplug.get());
    CHECK_FALSE(gate.left(open_at(gate, "cam", 4)));  // the unplug is over: a later device with this number is new
}

// Falsified by: UnplugGate::enter_table() not waiting for a teardown, or waiting for it without a limit.
TEST_CASE("QHY unplug gate - a scan waits for the SDK's teardown of a camera that left (#3878)",
          "[qhy][unit][issue3878]") {
    UnplugGate gate;
    const auto open = open_at(gate, "cam", 4);
    REQUIRE(gate.device_left({1, 4}, 0ms, no_frame));
    CHECK(gate.enter_table(20ms));  // the SDK never reports it: goes on at the limit
    auto scan = std::async(std::launch::async, [&] { return static_cast<bool>(gate.enter_table(kLong)); });
    CHECK(scan.wait_for(kStill) == std::future_status::timeout);
    gate.torn_down("cam");
    REQUIRE(scan.wait_for(kLong) == std::future_status::ready);
    CHECK(scan.get());
}

// Falsified by: UnplugGate::enter_close() not counting our own close, so the SDK tears the camera down under it.
TEST_CASE("QHY unplug gate - an unplug waits for our own close in progress, also of a camera that left (#3878)",
          "[qhy][unit][issue3878]") {
    UnplugGate gate;
    const auto open = open_at(gate, "cam", 4);
    {
        const auto close = gate.enter_close(open, kLong);
        CHECK(close);
        CHECK_FALSE(gate.device_left({1, 4}, 0ms, no_frame));
    }
    {
        const auto close = gate.enter_close(open, 0ms);  // left, and the SDK has not torn it down
        CHECK(close);
        CHECK_FALSE(gate.device_left({1, 4}, 0ms, no_frame));
    }
    CHECK(gate.device_left({1, 4}, 0ms, no_frame));
}

// Falsified by: UnplugGate::device_left() not calling cancel_frame, or calling it with the gate's mutex held.
TEST_CASE("QHY unplug gate - an unplug cancels a frame download and waits for it (#3878)", "[qhy][unit][issue3878]") {
    UnplugGate gate;
    const auto open = open_at(gate, "cam", 4);
    int handle = 0;
    open->handle = &handle;
    std::promise<void> cancelled;
    std::vector<void*> cancels;
    std::future<bool> unplug;
    {
        const auto frame = gate.enter_frame(open);
        REQUIRE(frame);
        unplug = std::async(std::launch::async, [&] {
            return gate.device_left({1, 4}, kLong, [&](void* h) {
                cancels.push_back(h);
                static_cast<void>(gate.left(open));  // deadlocks when called under the mutex
                cancelled.set_value();
            });
        });
        REQUIRE(cancelled.get_future().wait_for(kLong) == std::future_status::ready);
        CHECK(unplug.wait_for(kStill) == std::future_status::timeout);
    }
    REQUIRE(unplug.wait_for(kLong) == std::future_status::ready);
    CHECK(unplug.get());
    CHECK(cancels == std::vector<void*>{&handle});
}

// Falsified by: UnplugGate::torn_down() marking a camera that has not left, or another camera's open.
TEST_CASE("QHY unplug gate - a close waits for the SDK's teardown of its own camera (#3878)",
          "[qhy][unit][issue3878]") {
    UnplugGate gate;
    const auto open = open_at(gate, "cam", 4);
    gate.torn_down("cam");  // still on USB: an older plug's report
    REQUIRE(gate.device_left({1, 4}, 0ms, no_frame));
    gate.torn_down("other");
    CHECK(gate.enter_close(open, 0ms));
    auto close = std::async(std::launch::async, [&] { return !gate.enter_close(open, kLong); });
    CHECK(close.wait_for(kStill) == std::future_status::timeout);
    gate.torn_down("cam");
    REQUIRE(close.wait_for(kLong) == std::future_status::ready);
    CHECK(close.get());
}
