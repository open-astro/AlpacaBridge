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

#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/qhy/qhy_camera_driver.h>
#include <alpacacore/vendor/qhy/qhy_filterwheel_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_qhy_sdk.h"
#include "fake_task_clock.h"
#include "locked_qhy_sdk.h"
#include "qhy_mutex_watch.h"

namespace {

using alpacacore::test::require_alpaca_error;

using alpacacore::test::FakeQHYSDK;
using alpacacore::test::LockedQHYSDK;

// Connect coverage runs over the SDK seam (issue #321) -- the real SDK cannot
// initialise on a test runner, so nothing here reached set_connected(true)
// before the seam existed.
// One-camera fake, shared with the other QHY seam test files (issue #342):
// this was three verbatim copies, so a change to what a default test fake
// looks like had to be made in three places with nothing failing if it was
// made in two.
FakeQHYSDK make_fake(const std::string& id = "fake-qhy-0") { return FakeQHYSDK::with_one_camera(id); }

// The driver's kStatusReadInterval (issue #3878): the first status read of a move is due this long after the order, and
// each later one this long after the last. A case advances the fake clock by it before a Position read that must
// reach the SDK.
constexpr std::chrono::milliseconds kStatusReadDue{500};

}  // namespace

TEST_CASE("QHY Filter Wheel Driver - Defaults", "[qhy][filterwheel][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::FilterWheel);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);
    CHECK(driver->get_name() == "QHY CFW");
}

TEST_CASE("QHY Filter Wheel Driver - Device metadata", "[qhy][filterwheel][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "QHY integrated color filter wheel driver");
    CHECK(driver->get_driver_info() == "AlpacaCore QHY Filter Wheel Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "QHY_CFW_3");
}

TEST_CASE("QHY Filter Wheel Driver - Not connected throws", "[qhy][filterwheel][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0);

    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_THROWS_WITH(driver->set_position(0), "Filter wheel not connected");
    require_alpaca_error([&]() { driver->set_position(0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY Filter Wheel Driver - Unsupported actions", "[qhy][filterwheel][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("QHY Filter Wheel Driver - Names and focus offsets configurable while disconnected",
          "[qhy][filterwheel][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(1, 0);

    // Slot count is unknown until connect, so no length validation is imposed yet.
    REQUIRE(driver->get_focus_offsets().empty());
    REQUIRE(driver->get_names().empty());
    REQUIRE_NOTHROW(driver->set_focus_offsets({0, 10}));
    REQUIRE_NOTHROW(driver->set_names({"L", "R"}));
    REQUIRE(driver->get_focus_offsets() == std::vector<int>{0, 10});
    REQUIRE(driver->get_names() == std::vector<std::string>{"L", "R"});
}

TEST_CASE("QHY Filter Wheel Driver - Value range validation", "[qhy][filterwheel][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0);

    // ASCOM precedence (per driver-lifecycle.instructions.md): range validation precedes the
    // connection check. A negative position is unconditionally invalid, so it
    // is InvalidValue even while disconnected. The upper bound depends on the
    // hardware-reported slot count (unknown until connect), so an
    // in-range-but-unverifiable index reports NotConnected instead;
    // ConformU covers the connected out-of-range InvalidValue path on
    // hardware (matches the ToupTek AFW test pattern).
    require_alpaca_error([&]() { driver->set_position(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_position(99); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY Filter Wheel Driver - State machine contracts", "[qhy][filterwheel][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0);

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);

    // Platform 7 DeviceState: Position throws while disconnected and is
    // omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list; the non-compliant "Connected"
    // entry must not appear.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);
    // The disconnected list is empty, so the loop above never iterates: the
    // "no Connected entry" claim is only live on a connected driver.
    CHECK(state.empty());

    auto fake = make_fake();
    fake.params[alpacacore::vendor::qhy::control::CFWSLOTSNUM] = 7.0;
    LockedQHYSDK sdk(fake);
    auto connected = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    connected->set_connected(true);
    const auto live = connected->get_device_state();
    REQUIRE_FALSE(live.empty());
    bool has_position = false;
    for (const auto& entry : live) {
        CHECK(entry.name != "Connected");
        if (entry.name == "Position") has_position = true;
    }
    CHECK(has_position);
    connected->set_connected(false);
}

TEST_CASE("QHY Filter Wheel Driver - Unsupported methods", "[qhy][filterwheel][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0);

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("QHY Filter Wheel Driver - Create by id and device number assignment", "[qhy][filterwheel][unit]") {
    auto d0 = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0);
    auto d1 = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(1, 0);
    auto by_id = alpacacore::vendor::qhy::create_qhy_filterwheel(7, "qhy-cfw-test-id");

    CHECK(d0->get_device_number() == 0);
    CHECK(d1->get_device_number() == 1);
    CHECK(d0->get_unique_id() != d1->get_unique_id());

    CHECK(by_id->get_device_number() == 7);
    CHECK(by_id->get_unique_id() == "QHY_CFW_qhy-cfw-test-id");
    CHECK(by_id->get_connected() == false);
    CHECK(by_id->get_device_type() == alpacacore::DeviceType::FilterWheel);
}

// ── Connect path (over the SDK seam, issue #321) ────────────────────────────

TEST_CASE("QHY Filter Wheel Driver - Connects and reads its slot count", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    fake.params[alpacacore::vendor::qhy::control::CFWSLOTSNUM] = 7.0;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.physical_opens == 1);
    // The wheel works on the raw opened handle; it must NOT trigger the
    // imaging chip's init sequence.
    CHECK(fake.init_calls == 0);
    CHECK(driver->get_names().size() == 7);
    CHECK(driver->get_names()[0] == "Filter 1");
    CHECK(driver->get_focus_offsets().size() == 7);
    CHECK(driver->get_name() == "QHY CFW");
    CHECK(driver->get_description() == "QHY color filter wheel on FakeQHY600");

    driver->set_connected(false);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.underflow_closes == 0);
}

// Falsified by: qhy_filterwheel_driver.cpp teardown() not calling slots_.clear_slot_count(), so a Disconnect keeps
// the slot count and a names list of another length is still refused.
TEST_CASE("QHY Filter Wheel Driver - Names follow the slot count only while connected", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();  // 5 slots
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_names().size() == 5);

    const auto before = driver->get_names();
    require_alpaca_error([&] { driver->set_names({"L", "R"}); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_names() == before);

    driver->set_names({"LRGBH"});
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R", "G", "B", "H"});

    driver->set_connected(false);
    REQUIRE_NOTHROW(driver->set_names({"L", "R"}));
    REQUIRE_NOTHROW(driver->set_focus_offsets({1, 2, 3}));
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R"});
    CHECK(driver->get_focus_offsets() == std::vector<int>{1, 2, 3});
}

TEST_CASE("QHY Filter Wheel Driver - A camera with no CFW port is refused", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    fake.controls_available.erase(alpacacore::vendor::qhy::control::CFWPORT);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    // The open must be rolled back, or the shared handle is pinned forever.
    CHECK(fake.physical_opens == 1);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

TEST_CASE("QHY Filter Wheel Driver - An invalid slot count is refused", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    fake.params[alpacacore::vendor::qhy::control::CFWSLOTSNUM] = 0.0;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

TEST_CASE("QHY Filter Wheel Driver - A slot count the SDK cannot read is refused", "[qhy][filterwheel][unit]") {
    // Issue #510: get_param() answers the QHYCCD_ERROR sentinel (about 4.29e9)
    // when the read fails, and static_cast<int> of a double outside int's
    // range is undefined behaviour. x86_64 happens to produce INT_MIN, which
    // the <= 0 check refused by luck; arm64 saturates to INT_MAX, a
    // two-billion-slot wheel. The sentinel must be refused the same way as 0.
    auto fake = make_fake();
    fake.params.erase(alpacacore::vendor::qhy::control::CFWSLOTSNUM);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);

    try {
        driver->set_connected(true);
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()) == "QHY CFW reported an invalid slot count");
    }
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_closes == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

TEST_CASE("QHY Filter Wheel Driver - Connect seeds the position cache", "[qhy][filterwheel][unit]") {
    // The warm-up read exists so the first Position poll after Connect does not
    // pay the ~100-130ms hardware round trip (it blows ConformU's FAST target).
    auto fake = make_fake();
    fake.cfw_position_script = {2};
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);

    driver->set_connected(true);
    const int reads_after_connect = fake.call_count("get_cfw_position");
    CHECK(reads_after_connect == 1);
    int position;
    int state_lock_entries;
    {
        alpacacore::test::QhyMutexWatch watch;
        position = driver->get_position();
        state_lock_entries = watch.state_lock_entries;
    }
    CHECK(position == 2);
    // The cached read takes only the first state lock and skips the I/O path.
    CHECK(state_lock_entries == 1);
    // Served from cache -- no second SDK round trip.
    CHECK(fake.call_count("get_cfw_position") == reads_after_connect);
}

TEST_CASE("QHY Filter Wheel Driver - A move reports -1 in transit then settles", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);

    driver->set_position(3);
    CHECK(fake.last_cfw_target == 3);
    // A transit reading that is not the commanded slot is masked to -1 rather
    // than passed through -- NINA read a passing slot number as an arrival.
    //
    // The script MUST be assigned after set_position(): move_cfw() clears any
    // pending script (see "a move clears any pending script" in
    // test_qhy_fake_sdk.cpp), so hoisting this line above the move would wipe
    // it and leave the case asserting against a settled position instead of a
    // transit -- passing for the wrong reason.
    fake.cfw_position_script = {1, 2, 3};
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == -1);
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == -1);
    clock.advance(kStatusReadDue);
    REQUIRE(driver->get_position() == 3);
    const int reads_at_target = fake.call_count("get_cfw_position");
    fake.cfw_position_script = {4};
    CHECK(driver->get_position() == 3);
    CHECK(fake.call_count("get_cfw_position") == reads_at_target);

    driver->set_connected(false);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Filter Wheel Driver - A slot above the protocol ceiling issues no move", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    fake.params[alpacacore::vendor::qhy::control::CFWSLOTSNUM] = 12.0;
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);

    // The CFW wire protocol is a single ASCII digit. Throwing here (rather
    // than from move_cfw) keeps pending_target_ clear, so later Position polls
    // are not degraded to live reads for a move that never happened.
    require_alpaca_error([&]() { driver->set_position(10); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(fake.call_count("move_cfw") == 0);

    REQUIRE_NOTHROW(driver->set_position(9));
    CHECK(fake.last_cfw_target == 9);
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == 9);
}

TEST_CASE("QHY Filter Wheel Driver - Shares one physical handle with the paired camera", "[qhy][filterwheel][unit]") {
    // The miniCam8M's wheel hangs off the camera's USB handle. Each driver has
    // its own connect lifecycle over ONE open_count -- this pairing is the
    // reason the wrapper reference-counts at all, and it has never had a test.
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto camera = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    auto wheel = alpacacore::vendor::qhy::create_qhy_filterwheel(1, "fake-qhy-0", sdk);

    camera->set_connected(true);
    wheel->set_connected(true);
    CHECK(fake.physical_opens == 1);  // shared, opened once
    CHECK(fake.ref_count("fake-qhy-0") == 2);

    // Either one disconnecting must leave the other's handle alive.
    wheel->set_connected(false);
    CHECK(fake.physical_closes == 0);
    CHECK(camera->get_connected());
    CHECK(camera->get_camera_x_size() == 64);

    camera->set_connected(false);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Filter Wheel Driver - Connecting by index with no cameras detected fails", "[qhy][filterwheel][unit]") {
    // The empty-enumeration branch of resolve_camera_id_locked() -- unreachable
    // by the by-id factory, only exercisable through _by_index.
    FakeQHYSDK fake;  // no cameras added
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0, sdk);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == 0);
}

TEST_CASE("QHY Filter Wheel Driver - Connecting by an out-of-range index fails and leaks nothing",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();  // exactly one camera, index 0
    LockedQHYSDK sdk(fake);
    for (const int index : {-1, 1, 3}) {
        CAPTURE(index);
        auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, index, sdk);

        require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
        CHECK_FALSE(driver->get_connected());
        CHECK(fake.physical_opens == 0);
        CHECK(fake.underflow_closes == 0);
    }
}

TEST_CASE("QHY Filter Wheel Driver - Connecting by index resolves the id and connects", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0, sdk);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.physical_opens == 1);
    CHECK(fake.last_opened_id == "fake-qhy-0");

    driver->set_connected(false);
    CHECK(fake.physical_closes == 1);
}

TEST_CASE("QHY Filter Wheel Driver - An empty model reply preserves the camera description",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    fake.before_call = [&](const std::string& fn) {
        if (fn == "get_camera_model") {
            fake.cameras.front().model.clear();
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0, sdk);

    // Enumeration still had the model when the SDK's separate reply came back empty.
    driver->set_connected(true);
    CHECK(driver->get_description() == "QHY color filter wheel on FakeQHY600");
    driver->set_connected(false);

    // The next enumeration also has an empty model. Keep the last name reported.
    driver->set_connected(true);
    CHECK(driver->get_description() == "QHY color filter wheel on FakeQHY600");
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp set_position() not resetting
// pending_target_ when move_cfw throws.
TEST_CASE("QHY Filter Wheel Driver - A failed move leaves Position on live reads", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    fake.cfw_position_script = {2};
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 2);

    fake.throw_from.insert("move_cfw");
    require_alpaca_error([&] { driver->set_position(3); }, alpacacore::AlpacaError::DriverException);
    fake.throw_from.clear();

    fake.cfw_position_script = {1};
    const int reads = fake.call_count("get_cfw_position");
    for (int i = 0; i < 5; ++i) {
        CHECK(driver->get_position() == 1);
    }
    CHECK(fake.call_count("get_cfw_position") == reads + 1);
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp get_position() dropping the rest
// detection (or kSettleTime never elapsing), so a stopped wheel reads -1 forever.
TEST_CASE("QHY Filter Wheel Driver - A wheel settling on a non-target slot reports that slot",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);

    driver->set_position(3);
    // Transit readings change every poll, so they stay -1 however long the move runs.
    fake.cfw_position_script = {4, 5, 6, 1, 2, 0, 0, 0};
    for (int i = 0; i < 6; ++i) {
        clock.advance(std::chrono::seconds(1));
        CHECK(driver->get_position() == -1);
    }
    // The last read is the first sighting of slot 0. The third at two seconds settles it.
    clock.advance(std::chrono::seconds(1));
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(1));
    REQUIRE(driver->get_position() == 0);
    const int reads_at_rest = fake.call_count("get_cfw_position");
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("get_cfw_position") == reads_at_rest);
    driver->set_connected(false);
}

TEST_CASE("QHY Filter Wheel Driver - A replacement move starts a new settling window", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);

    driver->set_position(3);
    fake.cfw_position_script = {0, 0};
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(1));
    CHECK(driver->get_position() == -1);

    driver->set_position(4);
    fake.cfw_position_script = {0, 0, 0};
    clock.advance(std::chrono::seconds(1));
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(1));
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(1));
    CHECK(driver->get_position() == 0);
}

// Falsified by: qhy_filterwheel_driver.cpp get_position() dropping the deadline check, so a pulled cable reads -1
// forever, or not keeping move_failure_, so the error shows once and Position goes back to -1.
TEST_CASE("QHY Filter Wheel Driver - A move still reading -1 at its deadline fails and keeps the error",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);

    driver->set_position(3);
    fake.cfw_position_script = {-1};
    clock.advance(std::chrono::seconds(14));
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(1));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::DriverException);
    // Kept with no further SDK read, and Connected stays true (decision 0009).
    const int reads = fake.call_count("get_cfw_position");
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::DriverException);
    CHECK(fake.call_count("get_cfw_position") == reads);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("QHY Filter Wheel Driver - slot zero at the move deadline still reports motion", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);

    driver->set_position(3);
    fake.cfw_position_script = {0, 3};
    clock.advance(std::chrono::seconds(15));
    CHECK(driver->get_position() == -1);
    CHECK(fake.call_count("is_camera_listed") == 0);  // a slot read is no reason to ask for a pull
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == 3);
}

// Falsified by: qhy_filterwheel_driver.cpp set_position() not clearing move_failure_, so a good move still raises.
TEST_CASE("QHY Filter Wheel Driver - The next move clears a failed move", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    fake.cfw_position_script = {-1};
    clock.advance(std::chrono::seconds(15));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::DriverException);

    driver->set_position(2);
    fake.cfw_position_script = {2};
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == 2);
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp teardown() not clearing move_failure_, so a reconnect still raises.
TEST_CASE("QHY Filter Wheel Driver - A reconnect clears a failed move", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    fake.cfw_position_script = {-1};
    clock.advance(std::chrono::seconds(15));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::DriverException);

    driver->set_connected(false);
    fake.cfw_position_script = {3};
    driver->set_connected(true);
    CHECK(driver->get_position() == 3);
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp set_position() timing the deadline from a constant, so a wheel with many
// slots fails at the floor.
TEST_CASE("QHY Filter Wheel Driver - A wheel with many slots gets a longer deadline", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    fake.params[alpacacore::vendor::qhy::control::CFWSLOTSNUM] = 9.0;
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    fake.cfw_position_script = {-1};
    clock.advance(std::chrono::seconds(17));
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(1));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

// ── Getters never wait on device I/O (decision 0016, issue #1395) ───────────

namespace {

// Holds one named SDK call open for kHold through FakeQHYSDK::before_call, so
// a test can ask what the no-I/O getters do while the wire is busy. The hook is
// installed once, before any thread runs; only the atomics change afterwards.
constexpr auto kHold = std::chrono::milliseconds(300);
// Half the hold: a blocked getter waits the full hold, so half separates the two
// without a tight limit that a loaded sanitizer runner could miss.
constexpr auto kGetterBudget = kHold / 2;

struct SlowCall {
    explicit SlowCall(FakeQHYSDK& fake) {
        fake.before_call = [this](const std::string& fn) {
            if (!armed.load() || (!match.empty() && fn != match)) {
                return;
            }
            inside.store(true);
            std::this_thread::sleep_for(kHold);
        };
    }
    void arm(const std::string& fn) {
        match = fn;
        inside.store(false);
        armed.store(true);
    }
    void disarm() { armed.store(false); }
    bool wait_inside() const {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!inside.load() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return inside.load();
    }
    std::string match;  // empty: every call
    std::atomic<bool> armed{false};
    std::atomic<bool> inside{false};
};

// Slowest of the no-I/O getters, in milliseconds.
long long slowest_no_io_getter_ms(alpacacore::FilterWheelDriver& d) {
    long long worst = 0;
    const auto timed = [&](const std::function<void()>& fn) {
        const auto t0 = std::chrono::steady_clock::now();
        fn();
        const auto dt = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0);
        worst = std::max<long long>(worst, dt.count());
    };
    timed([&] { static_cast<void>(d.get_name()); });
    timed([&] { static_cast<void>(d.get_unique_id()); });
    timed([&] { static_cast<void>(d.get_connected()); });
    timed([&] { static_cast<void>(d.get_connecting()); });
    timed([&] { static_cast<void>(d.get_names()); });
    timed([&] { static_cast<void>(d.get_focus_offsets()); });
    return worst;
}

// The driver's io_mutex_, seen by the thread watch: a move to slot 3 takes it just before its second mutex_ lock.
// Leaves that move pending.
pthread_mutex_t* wheel_io_lock(alpacacore::FilterWheelDriver& driver) {
    pthread_mutex_t* state_lock = nullptr;
    {
        alpacacore::test::QhyMutexWatch capture;
        static_cast<void>(driver.get_description());
        state_lock = capture.state_lock;
    }
    alpacacore::test::QhyMutexWatch capture(state_lock);
    driver.set_position(3);
    return capture.before_second_state_lock == state_lock ? nullptr : capture.before_second_state_lock;
}

}  // namespace

// Falsified by: qhy_filterwheel_driver.cpp get_position() taking mutex_ across
// get_cfw_position(), so Name/Names wait out the ~100-130 ms status read.
TEST_CASE("QHY Filter Wheel Driver - Getters do not wait behind a Position read", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    SlowCall slow(fake);
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    clock.advance(kStatusReadDue);  // the next Position read is live

    slow.arm("get_cfw_position");
    std::thread reader([&] { static_cast<void>(driver->get_position()); });
    REQUIRE(slow.wait_inside());
    const long long worst = slowest_no_io_getter_ms(*driver);
    slow.disarm();
    reader.join();
    CHECK(worst <= kGetterBudget.count());
    driver->set_connected(false);
}

TEST_CASE("QHY Filter Wheel Driver - An invalid slot is refused while the SDK is busy", "[qhy][filterwheel][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::Latch status_read;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    clock.advance(kStatusReadDue);  // the next Position getter reads through the SDK
    fake.before_call = [&](const std::string& fn) {
        if (fn == "get_cfw_position") {
            status_read.block();
        }
    };

    auto reader = std::async(std::launch::async, [&] { return driver->get_position(); });
    REQUIRE(status_read.wait_entered());
    auto rejected_move = std::async(std::launch::async,
                                    [&] { return alpacacore::test::worker_code_of([&] { driver->set_position(5); }); });
    const auto returned = rejected_move.wait_for(1s);
    status_read.release();
    (void)reader.get();

    CHECK(returned == std::future_status::ready);
    CHECK(rejected_move.get() == alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("QHY Filter Wheel Driver - A waiting Position getter uses the slot settled by another reader",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::Latch before_io;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    pthread_mutex_t* io_lock = wheel_io_lock(*driver);
    REQUIRE(io_lock != nullptr);
    clock.advance(kStatusReadDue);
    const int reads_before = fake.call_count("get_cfw_position");
    int expected = 0;

    // The waiting reader found a status read due and stops in front of the I/O lock; this thread takes that read.
    auto waiting = std::async(std::launch::async, [&] {
        alpacacore::test::QhyMutexWatch watch(io_lock, &before_io);
        return driver->get_position();
    });
    REQUIRE(before_io.wait_entered());
    SECTION("settled: both answer the slot") {
        fake.cfw_position_script = {3, 4};
        expected = 3;
    }
    // Falsified by: qhy_filterwheel_driver.cpp get_position() not claiming the interval in its second look.
    SECTION("still moving: the waiting reader answers -1 (#3878)") {
        fake.cfw_position_script = {1, 3};
        expected = -1;
    }
    const int first = driver->get_position();
    before_io.release();

    CHECK(first == expected);
    CHECK(waiting.get() == expected);
    CHECK(fake.call_count("get_cfw_position") == reads_before + 1);
}

// Issue #3878: QHY's ASCOM driver polls the wheel on a 500 ms timer that starts with the order. A read per client poll
// kept GetQHYCCDCFWStatus in flight for most of a move, and a USB pull inside that call crashes the server.
// Falsified by: qhy_filterwheel_driver.cpp cached_or_id() not answering -1 while now < next_status_read_.
TEST_CASE("QHY Filter Wheel Driver - A move sends one status read per 500 ms and answers -1 in between (#3878)",
          "[qhy][filterwheel][unit][issue3878]") {
    using namespace std::chrono_literals;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    fake.cfw_position_script = {1, 3, 4};
    const int reads = fake.call_count("get_cfw_position");

    CHECK(driver->get_position() == -1);
    clock.advance(499ms);
    CHECK(driver->get_position() == -1);
    CHECK(fake.call_count("get_cfw_position") == reads);  // none before the first interval ends
    clock.advance(1ms);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == -1);
    CHECK(fake.call_count("get_cfw_position") == reads + 1);
    clock.advance(499ms);
    CHECK(driver->get_position() == -1);
    CHECK(fake.call_count("get_cfw_position") == reads + 1);
    clock.advance(1ms);
    CHECK(driver->get_position() == 3);
    clock.advance(1h);
    CHECK(driver->get_position() == 3);  // settled: from the cache
    CHECK(fake.call_count("get_cfw_position") == reads + 2);
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp cached_or_id() claiming the interval only after the status read returned, so
// a second reader waits out the first one's SDK call.
TEST_CASE("QHY Filter Wheel Driver - A Position read during a status read answers -1 without waiting (#3878)",
          "[qhy][filterwheel][unit][issue3878]") {
    alpacacore::test::Latch status_read;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    clock.advance(kStatusReadDue);
    const int reads = fake.call_count("get_cfw_position");
    fake.before_call = [&](const std::string& fn) {
        if (fn == "get_cfw_position") status_read.block();
    };

    auto first = std::async(std::launch::async, [&] { return driver->get_position(); });
    REQUIRE(status_read.wait_entered());
    auto second = std::async(std::launch::async, [&] { return driver->get_position(); });
    const auto second_state = second.wait_for(std::chrono::seconds(5));
    status_read.release();

    CHECK(second_state == std::future_status::ready);
    CHECK(second.get() == -1);
    CHECK(first.get() == 3);
    CHECK(fake.call_count("get_cfw_position") == reads + 1);
}

// Decision 0016 rule 1: until the order is accepted Position needs no device access, so it does not wait behind an
// order that waits out a frame download on the shared handle. Falsified by: qhy_filterwheel_driver.cpp set_position()
// not setting next_status_read_ before the order.
TEST_CASE("QHY Filter Wheel Driver - A Position read during the move order answers -1 without waiting (#3878)",
          "[qhy][filterwheel][unit][issue3878]") {
    alpacacore::test::Latch order;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.before_call = [&](const std::string& fn) {
        if (fn == "move_cfw") order.block();
    };

    auto mover = std::async(std::launch::async, [&] { driver->set_position(3); });
    REQUIRE(order.wait_entered());
    auto reader = std::async(std::launch::async, [&] { return driver->get_position(); });
    const auto reader_state = reader.wait_for(std::chrono::seconds(5));
    order.release();
    mover.get();

    CHECK(reader_state == std::future_status::ready);
    CHECK(reader.get() == -1);
}

// Falsified by: qhy_filterwheel_driver.cpp get_position() leaving the interval claimed when the status read throws, so
// the next Position answers a clean -1 while the fault is still there.
TEST_CASE("QHY Filter Wheel Driver - A status read that throws is raised again by the next Position (#3878)",
          "[qhy][filterwheel][unit][issue3878]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    clock.advance(kStatusReadDue);
    fake.throw_from.insert("get_cfw_position");
    for (int i = 0; i < 2; ++i) {
        require_alpaca_error([&] { static_cast<void>(driver->get_position()); },
                             alpacacore::AlpacaError::DriverException);
    }
    fake.throw_from.clear();
    CHECK(driver->get_position() == 3);
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp set_position()'s catch not clearing next_status_read_, so Position answers
// -1 for the rest of the replaced move's interval.
TEST_CASE("QHY Filter Wheel Driver - A refused replacement move leaves Position on live reads (#3878)",
          "[qhy][filterwheel][unit][issue3878]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    fake.throw_from.insert("move_cfw");
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::DriverException);
    fake.throw_from.clear();
    CHECK(driver->get_position() == 3);
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp teardown() not clearing next_status_read_, so the first read of the new
// connection answers -1 for the rest of the old move's interval, or not clearing pending_target_ (with
// connect_locked()), so slot 1 reads as a wheel still on its way to 3.
TEST_CASE("QHY Filter Wheel Driver - A reconnect drops the old move's status read interval (#3878)",
          "[qhy][filterwheel][unit][issue3878]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    driver->set_connected(false);
    fake.cfw_position_script = {-1, 1};  // the warm-up read finds the wheel between slots
    driver->set_connected(true);
    CHECK(driver->get_position() == 1);  // read live, and not masked by the old target 3
    driver->set_connected(false);
}

TEST_CASE("QHY Filter Wheel Driver - Getters do not wait behind a move", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    SlowCall slow(fake);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    slow.arm("move_cfw");
    std::thread mover([&] { driver->set_position(2); });
    REQUIRE(slow.wait_inside());
    const long long worst = slowest_no_io_getter_ms(*driver);
    slow.disarm();
    mover.join();
    CHECK(worst <= kGetterBudget.count());
    driver->set_connected(false);
}

// Falsified by: set_connected(true) holding mutex_ across the connect SDK calls.
TEST_CASE("QHY Filter Wheel Driver - Getters do not wait behind a connect", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    SlowCall slow(fake);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);

    slow.arm("get_param");
    std::thread connecter([&] { driver->set_connected(true); });
    REQUIRE(slow.wait_inside());
    const long long worst = slowest_no_io_getter_ms(*driver);
    CHECK_FALSE(driver->get_connected());
    slow.disarm();
    connecter.join();
    CHECK(worst <= kGetterBudget.count());
    CHECK(driver->get_connected());
    CHECK(driver->get_names().size() == 5);
    driver->set_connected(false);
}

// Forwards to LockedQHYSDK and records a close_camera() that arrives while a
// get_cfw_position() is still inside the SDK. LockedQHYSDK serialises every
// forward under one mutex, so it can never show this overlap itself: the
// counter sits outside that mutex, in front of it.
class CloseDuringReadSDK : public LockedQHYSDK {
public:
    explicit CloseDuringReadSDK(FakeQHYSDK& fake) : LockedQHYSDK(fake) {}
    int get_cfw_position(const std::string& id) override {
        reads_in_flight.fetch_add(1);
        struct Done {
            std::atomic<int>& n;
            ~Done() { n.fetch_sub(1); }
        } done{reads_in_flight};
        return LockedQHYSDK::get_cfw_position(id);
    }
    void close_camera(const std::string& id) override {
        if (reads_in_flight.load() > 0) {
            closes_during_read.fetch_add(1);
        }
        LockedQHYSDK::close_camera(id);
    }
    std::atomic<int> reads_in_flight{0};
    std::atomic<int> closes_during_read{0};
};

// Forwards to LockedQHYSDK, counts the finished closes and can hold one in front of its mutex. An idle pull releases
// the handle on the driver's own thread (issue #3526), so a case waits for closes_done before it reads the bare fake's
// counters, and a held close models one that waits behind another camera's open in the wrapper.
class GatedCloseSDK : public LockedQHYSDK {
public:
    explicit GatedCloseSDK(FakeQHYSDK& fake) : LockedQHYSDK(fake) {}
    void close_camera(const std::string& id) override {
        if (hold.load()) {
            gate.block();
        }
        LockedQHYSDK::close_camera(id);
        closes_done.fetch_add(1);
    }
    bool wait_closed(int closes) const {
        return alpacacore::test::wait_until([&] { return closes_done.load() >= closes; });
    }
    std::atomic<bool> hold{false};
    alpacacore::test::Latch gate;
    std::atomic<int> closes_done{0};
};

// Falsified by: qhy_filterwheel_driver.cpp set_connected(false) closing the
// handle without taking io_mutex_, so close_camera() arrives while a
// get_cfw_position() is still in the SDK (closes_during_read).
TEST_CASE("QHY Filter Wheel Driver - Disconnect returns with a Position read in flight", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    SlowCall slow(fake);
    CloseDuringReadSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    clock.advance(kStatusReadDue);

    slow.arm("get_cfw_position");
    std::thread reader([&] {
        try {
            static_cast<void>(driver->get_position());
        } catch (const alpacacore::AlpacaException&) {
            // NotConnected from losing the race is a valid outcome.
        }
    });
    REQUIRE(slow.wait_inside());
    // A hang (for example mutex_ held across the I/O-locked close) becomes a
    // failed CHECK instead of a runner timeout.
    auto closer = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const bool returned = closer.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    slow.disarm();
    reader.join();
    CHECK(returned);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.closes_during_read.load() == 0);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.underflow_closes == 0);
}

// Falsified by: set_position() validating the slot count without re-checking the
// connection, so a racing disconnect surfaces as DriverException "slot count unavailable".
TEST_CASE("QHY Filter Wheel Driver - concurrent connect/disconnect/operate stress",
          "[qhy][filterwheel][stress-guard]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(15)));
    CHECK_NOTHROW(driver->set_connected(false));

    alpacacore::test::StressCallGuard guard({alpacacore::AlpacaError::NotConnected});
    alpacacore::test::run_lifecycle_stress(*driver, [&](alpacacore::AlpacaDriver& d) {
        auto& wheel = static_cast<alpacacore::FilterWheelDriver&>(d);
        guard([&] { static_cast<void>(wheel.get_position()); });
        guard([&] { static_cast<void>(wheel.get_names()); });
        guard([&] { static_cast<void>(wheel.get_focus_offsets()); });
        guard([&] { wheel.set_position(3); });
        clock.advance(kStatusReadDue);  // the status read of the move is due: the next Position is live (#3878)
        guard([&] { static_cast<void>(wheel.get_position()); });
        guard([&] { wheel.set_position(0); });
        guard([&] { static_cast<void>(wheel.get_device_state()); });
    });
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    CHECK(fake.call_count("get_cfw_position") > fake.call_count("open_camera"));  // more than the warm-up reads
    CHECK(fake.underflow_closes == 0);
}

// ── Link loss (decision 0009, issue #1985) ──────────────────────────────────
// Only the wrapper's removal answer (NotConnected from the wheel's own SDK
// call, QHYCCD_ERROR_DEVICELOSE on hardware) loses the link. The fake's
// remove_from throws that answer; the -3 mapping itself is in the wrapper.

namespace {

// Counts the QHY WARNs that announce a lost link, and restores the sink after.
struct LossWarnCounter {
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    std::atomic<int> warns{0};
    std::string last;
    LossWarnCounter() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn && component == "QHY" &&
                    message.find("link lost") != std::string_view::npos) {
                    ++warns;
                    last = std::string(message);
                }
            });
    }
    ~LossWarnCounter() { alpacacore::logging::set_log_sink(previous); }
    LossWarnCounter(const LossWarnCounter&) = delete;
    LossWarnCounter& operator=(const LossWarnCounter&) = delete;
};

}  // namespace

// Falsified by: qhy_filterwheel_driver.cpp get_connected() returning connected_ alone, ignoring the lost link.
// Falsified by: qhy_filterwheel_driver.cpp throw_not_connected() throwing the default text instead of the kept loss
// reason (the refusal of a lost wheel does not carry the removal), and on_link() passing steady_clock::now() instead
// of clock_.now() to mark_lost() (the stamp is not the task-clock time of the loss).
TEST_CASE("QHY Filter Wheel Driver - A removal on a move drops Connected", "[qhy][filterwheel][unit]") {
    using alpacacore::vendor::qhy::consume_integrated_wheel_link_lost_at_for_testing;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    LossWarnCounter warns;
    driver->set_connected(true);
    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();

    fake.remove_from.insert("move_cfw");
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("is_camera_listed") == 0);  // a removal code needs no second opinion
    CHECK(warns.warns.load() == 1);
    CHECK(warns.last.find("fake-qhy-0") != std::string::npos);
    CHECK(driver->get_link_fault().find("0xfffffffd") != std::string::npos);
    clock.advance(std::chrono::seconds(5));
    std::string refusal;  // a later member refuses with the kept reason, not the default text
    try {
        driver->set_position(1);
    } catch (const alpacacore::AlpacaException& e) {
        refusal = e.what();
    }
    CHECK(refusal == driver->get_link_fault());
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    CHECK(consume_integrated_wheel_link_lost_at_for_testing(*driver) == lost_at);  // kept across the Disconnect
}

// Falsified by: qhy_filterwheel_driver.cpp get_position() calling sdk_.get_cfw_position() outside on_link(), so a
// removal on the status read is rethrown without losing the link.
TEST_CASE("QHY Filter Wheel Driver - A removal on a status read drops Connected", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    fake.cfw_position_script = {-1};
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == -1);  // a pending move reads live
    clock.advance(kStatusReadDue);

    fake.remove_from.insert("get_cfw_position");
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    driver->set_connected(false);
}

// Design limit, GREEN on the parent by intent: an idle wheel serves Position from
// its cache and makes no SDK call, so it cannot see the SDK's removal code until a
// move. A pull it finds through sysfs instead (the #3526 cases).
// Falsified by: qhy_filterwheel_driver.cpp cached_or_id() never serving cached_position_, so idle reads go live.
TEST_CASE("QHY Filter Wheel Driver - An idle Position read makes no SDK call and keeps the link",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    const int reads = fake.call_count("get_cfw_position");

    fake.remove_from.insert("get_cfw_position");
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("get_cfw_position") == reads);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp on_link() losing the link on any exception, not only util::is_link_loss.
TEST_CASE("QHY Filter Wheel Driver - Failed reads and generic SDK errors keep the link", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    LossWarnCounter warns;
    driver->set_connected(true);

    // -1 is the moving answer whether the wheel moves or the read failed: no
    // count of them loses the link, even past the move's deadline (no latch).
    driver->set_position(3);
    fake.cfw_position_script = {-1};
    for (int i = 0; i < 29; ++i) {  // 14.5 s of live reads, inside the 15 s deadline
        clock.advance(kStatusReadDue);
        CHECK(driver->get_position() == -1);
    }
    clock.advance(std::chrono::hours(1));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());

    fake.throw_from.insert("move_cfw");
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::DriverException);
    fake.throw_from.clear();
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(warns.warns.load() == 0);
    driver->set_connected(false);

    // The driver's own NotConnected while disconnected is not evidence either.
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_link_fault().empty());
    CHECK(warns.warns.load() == 0);
}

// Issue #3254: a bare USB pull answers the generic error, not a removal code (rig, #1985), so a failed move asks the
// SDK's camera list; a camera it no longer lists is the same lost link, stamped once.
TEST_CASE("QHY Filter Wheel Driver - A generic move error from a camera gone from the list drops Connected (#3254)",
          "[qhy][filterwheel][unit][issue3254]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    LossWarnCounter warns;
    driver->set_connected(true);

    fake.set_no_usb_snapshot(true);  // the evidence when the open found no QHY device in sysfs (#3878)
    fake.set_pulled(true);
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
    CHECK(warns.warns.load() == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(alpacacore::vendor::qhy::consume_integrated_wheel_link_lost_at_for_testing(*driver).has_value());

    fake.set_pulled(false);
    driver->set_connected(true);  // the relink clears the reason
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Issue #3688: the camera pulled and plugged back in before any call is listed again, so the old handle's generic
// move error used to keep the wheel Connected. The wrapper's sysfs check finds the USB device renumbered.
// Falsified by: qhy_filterwheel_driver.cpp lose_if_unlisted() losing its sdk_.camera_replugged() step.
TEST_CASE("QHY Filter Wheel Driver - A generic move error after a pull and replug no call saw drops Connected (#3688)",
          "[qhy][filterwheel][unit][issue3688]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    LossWarnCounter warns;
    driver->set_connected(true);

    // The replug lands inside the order (#3878): the wrapper's check before the SDK passed, so only the generic error
    // and the driver's look at the list and the replug check after it can find the loss.
    fake.before_call = [&](const std::string& fn) {
        if (fn == "move_cfw") fake.set_replugged(true);
    };
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::NotConnected);
    fake.before_call = nullptr;
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("unplugged and plugged back in") != std::string::npos);
    CHECK(warns.warns.load() == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);

    fake.set_replugged(false);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// A replug check that fails is no evidence: the listed camera's generic move error keeps the link (decision 0009).
// Falsified by: qhy_filterwheel_driver.cpp lose_if_unlisted() reading a throwing camera_replugged() as a replug.
TEST_CASE("QHY Filter Wheel Driver - A failed replug check is no evidence of a pull (#3688)",
          "[qhy][filterwheel][unit][issue3688]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.throw_from.insert("move_cfw");
    fake.throw_from.insert("camera_replugged");
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    fake.throw_from.clear();
    driver->set_connected(false);
}

// A scan that fails is no evidence: the generic move error keeps the link.
TEST_CASE("QHY Filter Wheel Driver - A failed camera list is no evidence of a pull (#3254)",
          "[qhy][filterwheel][unit][issue3254]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.throw_from.insert("move_cfw");
    fake.throw_from.insert("is_camera_listed");
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    fake.throw_from.clear();
    driver->set_connected(false);
}

// Issue #3526 (rig, miniCam8M, 2026-12-21): a wheel at rest kept Connected true and answered its last slot for minutes
// after a pull, until a move. A settled Position read now asks the wrapper's sysfs check, with no move and no SDK call
// on the shared handle, and releases the wheel's count.
// Falsified by: qhy_filterwheel_driver.cpp get_position() serving the cache without lose_if_left_usb().
TEST_CASE("QHY Filter Wheel Driver - An idle wheel finds a pull with no move sent (#3526)",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    GatedCloseSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    LossWarnCounter warns;
    driver->set_connected(true);
    CHECK(driver->get_position() == 0);
    const int reads = fake.call_count("get_cfw_position");

    fake.set_pulled(true);
    clock.advance(std::chrono::seconds(1));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("left USB") != std::string::npos);
    CHECK(warns.warns.load() == 1);
    REQUIRE(sdk.wait_closed(1));
    CHECK(fake.ref_count("fake-qhy-0") == 0);  // the wheel's count on the shared handle is released
    CHECK(fake.call_count("move_cfw") == 0);
    CHECK(fake.call_count("get_cfw_position") == reads);
    CHECK(fake.cfw_calls_refused() == 0);
    CHECK(alpacacore::vendor::qhy::consume_integrated_wheel_link_lost_at_for_testing(*driver).has_value());

    fake.set_pulled(false);
    driver->set_connected(true);  // the replug and a Connect relink it
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.physical_opens == 2);
    CHECK(fake.ref_count("fake-qhy-0") == 1);
    driver->set_connected(false);
    CHECK(fake.underflow_closes == 0);
}

// The check is sysfs reads, but a client polls Position many times a second: it runs at most once per interval, and a
// camera still on USB keeps the link.
// Falsified by: qhy_filterwheel_driver.cpp cached_or_id() not advancing next_usb_check_, so every read checks.
TEST_CASE("QHY Filter Wheel Driver - The idle USB check runs at most once a second and keeps a present camera",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    const int checks = fake.call_count("camera_left_usb");
    CHECK(driver->get_position() == 0);
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("camera_left_usb") == checks + 1);
    clock.advance(std::chrono::milliseconds(999));
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("camera_left_usb") == checks + 1);
    clock.advance(std::chrono::milliseconds(1));
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("camera_left_usb") == checks + 2);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp lose_if_left_usb() reading a throwing camera_left_usb() as a pull.
TEST_CASE("QHY Filter Wheel Driver - A failed idle USB check is no evidence of a pull (#3526)",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.throw_from.insert("camera_left_usb");
    CHECK(driver->get_position() == 0);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    fake.throw_from.clear();
    driver->set_connected(false);
}

// A guide camera of the same brand is an ordinary setup. Its replug changes the open's USB snapshot, but no call to
// this camera failed, so the wheel stays, idle and moving, and can reconnect while the paired camera holds the first
// open. Falsified by: qhy_filterwheel_driver.cpp lose_if_left_usb() asking camera_replugged() instead of
// camera_left_usb().
TEST_CASE("QHY Filter Wheel Driver - A replug of another QHY camera keeps a healthy wheel (#3526)",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto camera = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    auto wheel = alpacacore::vendor::qhy::create_qhy_filterwheel(1, "fake-qhy-0", sdk, clock);
    camera->set_connected(true);
    wheel->set_connected(true);
    fake.set_other_camera_replugged(true);

    clock.advance(std::chrono::seconds(1));
    CHECK(wheel->get_position() == 0);
    CHECK(wheel->get_connected());
    wheel->set_position(3);
    clock.advance(kStatusReadDue);
    CHECK(wheel->get_position() == 3);
    wheel->set_connected(false);
    wheel->set_connected(true);
    CHECK(wheel->get_position() == 3);
    CHECK(wheel->get_link_fault().empty());
    wheel->set_connected(false);
    camera->set_connected(false);
}

// The paired camera's call holds the shared handle (an exposure arming or downloading). The idle check makes no SDK
// call on the handle, so Position answers at once and still finds a pull. The bare fake, not LockedQHYSDK: that
// decorator serialises every call under one mutex, which the real wrapper's sysfs check does not take (it holds only
// its usb_mutex leaf). The camera's body is parked inside before_call for the whole check, so the fake sees one
// thread at a time.
// Falsified by: qhy_filterwheel_driver.cpp lose_if_left_usb() probing the handle (get_param, is_control_available).
TEST_CASE("QHY Filter Wheel Driver - The idle USB check makes no call on the handle while the camera exposes (#3526)",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    auto& sdk = fake;
    alpacacore::test::FakeTaskClock clock;
    auto camera = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    auto wheel = alpacacore::vendor::qhy::create_qhy_filterwheel(1, "fake-qhy-0", sdk, clock);
    camera->set_connected(true);
    wheel->set_connected(true);

    std::promise<void> armed;
    std::promise<void> release;
    auto release_gate = release.get_future().share();
    // A failed REQUIRE below must still let the parked camera body go, or the teardown joins it forever.
    struct ReleaseOnExit {
        std::promise<void>& gate;
        bool released = false;
        void now() {
            if (!released) gate.set_value();
            released = true;
        }
        ~ReleaseOnExit() { now(); }
    } release_on_exit{release};
    std::atomic<bool> gated{false};
    const auto main_thread = std::this_thread::get_id();
    std::vector<std::string> wheel_calls;
    fake.before_call = [&](const std::string& fn) {
        if (std::this_thread::get_id() == main_thread) {
            wheel_calls.push_back(fn);
        } else if (fn == "start_single_frame" && !gated.exchange(true)) {
            armed.set_value();
            release_gate.wait();
        }
    };
    auto started = std::async(std::launch::async, [&] { camera->start_exposure(1.0, true); });
    armed.get_future().wait();  // the exposure's SDK call is in flight

    wheel_calls.clear();
    CHECK(wheel->get_position() == 0);
    CHECK(wheel_calls == std::vector<std::string>{"camera_left_usb"});

    fake.set_pulled(true);
    clock.advance(std::chrono::seconds(1));
    wheel_calls.clear();
    require_alpaca_error([&] { static_cast<void>(wheel->get_position()); }, alpacacore::AlpacaError::NotConnected);
    CHECK(wheel_calls == std::vector<std::string>{"camera_left_usb"});  // the close is not the getter's
    CHECK_FALSE(wheel->get_connected());
    wheel->set_connected(false);  // joins the release, so the fake sees one thread at a time again
    CHECK(fake.call_count("close_camera") == 1);

    release_on_exit.now();
    started.get();
    camera->set_connected(false);
    fake.before_call = nullptr;
    fake.set_pulled(false);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

// Issue #3878 (rig, miniCam8M, 2 of 2 pulls): a pull during a move crashed the server inside the SDK's wheel status
// read. A wheel call on a camera that left USB is refused before the SDK, and the move ends as a lost link.
// Falsified by: fake_qhy_sdk.h / qhy_sdk_wrapper.cpp get_cfw_position() reaching the SDK without refuse_if_left_usb().
TEST_CASE("QHY Filter Wheel Driver - A pull during a move is a lost link with no status read sent (#3878)",
          "[qhy][filterwheel][unit][issue3878]") {
    auto fake = make_fake();
    fake.cfw_reads_per_slot = 3;
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    LossWarnCounter warns;
    driver->set_connected(true);
    driver->set_position(3);
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == -1);
    clock.advance(kStatusReadDue);
    const int reads = fake.call_count("get_cfw_position");

    fake.set_pulled(true);
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    CHECK(fake.call_count("get_cfw_position") == reads);  // refused before the SDK
    CHECK(fake.cfw_calls_refused() == 1);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("left USB") != std::string::npos);
    CHECK(warns.warns.load() == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);

    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::NotConnected);
    CHECK(fake.cfw_calls_refused() == 1);  // lost: the driver refuses before the wrapper
    fake.set_pulled(false);
    driver->set_connected(false);
}

// After the loss a replug and a Connect of the camera alone opens a new handle: the wheel let go of the dead one
// (rig, #3526: with the wheel still holding its count, the camera's Connect failed with "InitQHYCCD failed").
// Falsified by: qhy_filterwheel_driver.cpp lose_if_left_usb() latching the loss without lose_link().
TEST_CASE("QHY Filter Wheel Driver - After an idle pull the camera alone reconnects on a new handle (#3526)",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    GatedCloseSDK sdk(fake);
    auto camera = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    auto wheel = alpacacore::vendor::qhy::create_qhy_filterwheel(1, "fake-qhy-0", sdk);
    wheel->set_connected(true);
    REQUIRE(fake.physical_opens == 1);

    fake.set_pulled(true);
    require_alpaca_error([&] { static_cast<void>(wheel->get_position()); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(sdk.wait_closed(1));  // with no Disconnect of the wheel
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.physical_closes == 1);

    fake.set_pulled(false);  // plugged back in
    camera->set_connected(true);
    CHECK(camera->get_connected());
    CHECK(fake.physical_opens == 2);  // a new handle, not the dead one
    camera->set_connected(false);
    wheel->set_connected(false);
    CHECK(fake.underflow_closes == 0);
}

// Decision 0016 rule 1: a settled Position needs no device access, so the read that finds the pull does not wait for
// the close, which can sit behind another camera's open in the wrapper and can run CloseQHYCCD. Falsified by:
// qhy_filterwheel_driver.cpp lose_if_left_usb() calling lose_link() on the getter instead of release_op_.
TEST_CASE("QHY Filter Wheel Driver - The Position read that finds an idle pull does not wait for the close (#3526)",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    GatedCloseSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.set_pulled(true);
    sdk.hold.store(true);

    auto reader = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { static_cast<void>(driver->get_position()); });
    });
    const auto reader_state = reader.wait_for(std::chrono::seconds(5));
    const bool close_started = sdk.gate.wait_entered();
    CHECK(sdk.closes_done.load() == 0);
    CHECK_FALSE(driver->get_connected());
    sdk.gate.release();

    CHECK(reader_state == std::future_status::ready);
    CHECK(reader.get() == alpacacore::AlpacaError::NotConnected);
    CHECK(close_started);
    driver->set_connected(false);
    CHECK(fake.call_count("close_camera") == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

// Falsified by: qhy_filterwheel_driver.cpp teardown() not joining release_op_, so Disconnect returns with the shared
// handle still open.
TEST_CASE("QHY Filter Wheel Driver - Disconnect waits for the release an idle pull started (#3526)",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    GatedCloseSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.set_pulled(true);
    sdk.hold.store(true);
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(sdk.gate.wait_entered());

    auto disconnect = std::async(std::launch::async, [&] {
        driver->set_connected(false);
        return sdk.closes_done.load();
    });
    const auto early = disconnect.wait_for(std::chrono::milliseconds(100));
    sdk.gate.release();
    CHECK(early == std::future_status::timeout);
    CHECK(disconnect.get() == 1);
    CHECK(fake.call_count("close_camera") == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

// Falsified by: qhy_filterwheel_driver.cpp lose_if_left_usb() taking open_id_ before release_op_.start(), so a refused
// thread leaks the wheel's count on the shared handle.
TEST_CASE("QHY Filter Wheel Driver - A refused release thread leaves the close to Disconnect (#3526)",
          "[qhy][filterwheel][unit][issue3526]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    int refused = 0;
    alpacacore::vendor::qhy::set_integrated_wheel_release_spawn_for_testing(
        *driver, [&](std::function<void()>) -> std::thread {
            ++refused;
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    driver->set_connected(true);
    fake.set_pulled(true);
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(refused == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 1);
    driver->set_connected(false);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

// The wrapper answers -1 for a failed status read, so a pulled wheel reads as one that never arrives: at the move's
// deadline the camera list tells a pull from a stalled wheel.
TEST_CASE(
    "QHY Filter Wheel Driver - A move still reading -1 past its deadline with the camera gone is a lost link (#3254)",
    "[qhy][filterwheel][unit][issue3254]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    fake.cfw_position_script = {-1};
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == -1);

    fake.cameras.clear();                 // the camera leaves the list; the status read still answers -1
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == -1);  // inside the deadline: still a moving wheel
    clock.advance(std::chrono::hours(1));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp lose_link() copying open_id_ instead of taking it, so the teardown closes a
// second time and drops the paired camera's reference.
TEST_CASE("QHY Filter Wheel Driver - A lost wheel releases only its own reference", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto camera = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    auto wheel = alpacacore::vendor::qhy::create_qhy_filterwheel(1, "fake-qhy-0", sdk);
    camera->set_connected(true);
    wheel->set_connected(true);
    REQUIRE(fake.ref_count("fake-qhy-0") == 2);

    fake.remove_from.insert("move_cfw");
    require_alpaca_error([&] { wheel->set_position(1); }, alpacacore::AlpacaError::NotConnected);
    fake.remove_from.clear();
    CHECK(fake.ref_count("fake-qhy-0") == 1);  // released once, at the loss

    const int closes = fake.call_count("close_camera");
    wheel->set_connected(false);
    wheel.reset();
    CHECK(fake.call_count("close_camera") == closes);
    CHECK(fake.ref_count("fake-qhy-0") == 1);
    CHECK(fake.physical_closes == 0);
    CHECK(camera->get_connected());
    CHECK(camera->get_camera_x_size() == 64);

    camera->set_connected(false);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.underflow_closes == 0);
}

// Falsified by: qhy_filterwheel_driver.cpp get_position() calling sdk_.get_cfw_position() outside on_link(), so the
// loss is never applied and Position keeps answering.
TEST_CASE("QHY Filter Wheel Driver - While lost, members refuse and the move state is gone",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    clock.advance(kStatusReadDue);
    fake.cfw_position_script = {-1};
    fake.remove_from.insert("get_cfw_position");
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    fake.remove_from.clear();

    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());
    // Names and offsets are driver-side configuration and stay readable (FilterWheel semantics).
    CHECK(driver->get_names().size() == 5);
}

// Falsified by: qhy_filterwheel_driver.cpp teardown() without link_.begin_disconnect(): the reason outlives Disconnect.
TEST_CASE("QHY Filter Wheel Driver - Disconnect owns the close after a position read claims the loss",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::Latch before_loss_state;
    alpacacore::test::Latch before_disconnect_close;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);

    pthread_mutex_t* state_lock;
    {
        alpacacore::test::QhyMutexWatch capture;
        static_cast<void>(driver->get_description());
        state_lock = capture.state_lock;
    }
    REQUIRE(state_lock != nullptr);
    pthread_mutex_t* io_lock;
    {
        alpacacore::test::QhyMutexWatch capture(state_lock);
        driver->set_position(3);
        io_lock = capture.before_second_state_lock;
    }
    REQUIRE(io_lock != nullptr);
    REQUIRE(io_lock != state_lock);

    clock.advance(kStatusReadDue);
    fake.remove_from.insert("get_cfw_position");
    fake.before_call = [&](const std::string& fn) {
        if (fn == "get_cfw_position") {
            if (auto* watch = alpacacore::test::qhy_mutex_watch) watch->pause = &before_loss_state;
        }
    };
    auto reader = std::async(std::launch::async, [&] {
        alpacacore::test::QhyMutexWatch watch(state_lock);
        return alpacacore::test::worker_code_of([&] { static_cast<void>(driver->get_position()); });
    });
    REQUIRE(before_loss_state.wait_entered());  // mark_lost succeeded, reference still owned by the driver
    auto disconnect = std::async(std::launch::async, [&] {
        alpacacore::test::QhyMutexWatch watch(io_lock, &before_disconnect_close);
        driver->set_connected(false);
    });
    const bool owns_reference = before_disconnect_close.wait_entered();
    before_loss_state.release();
    const auto error = reader.get();
    before_disconnect_close.release();
    disconnect.get();

    CHECK(owns_reference);
    CHECK(error == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("close_camera") == 1);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.underflow_closes == 0);
}

// Falsified by: qhy_filterwheel_driver.cpp set_connected(true) gating on connected_ alone, so Connected=true over a
// lost link returns at the idempotency check.
TEST_CASE("QHY Filter Wheel Driver - Connect after a loss reconnects without a Disconnect",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0, sdk);

    SECTION("synchronous") {
        driver->set_connected(true);
        driver->set_position(2);
        fake.remove_from.insert("move_cfw");
        CHECK_THROWS(driver->set_position(1));
        fake.remove_from.clear();
        REQUIRE_FALSE(driver->get_connected());
        const int enumerations = fake.call_count("enumerate_cameras");

        fake.cfw_position_script = {4};
        driver->set_connected(true);
        CHECK(driver->get_connected());
        CHECK(fake.call_count("enumerate_cameras") == enumerations + 1);
        CHECK(fake.ref_count("fake-qhy-0") == 1);
        CHECK(driver->get_position() == 4);  // the reconnect's warm-up read
        driver->set_connected(false);
    }
    SECTION("asynchronous") {
        driver->set_connected(true);
        fake.remove_from.insert("move_cfw");
        CHECK_THROWS(driver->set_position(1));
        fake.remove_from.clear();
        REQUIRE_FALSE(driver->get_connected());

        driver->connect();
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        CHECK(fake.ref_count("fake-qhy-0") == 1);
        driver->disconnect();
        REQUIRE(alpacacore::test::settle_connected(*driver, false, std::chrono::seconds(5)));
    }
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

// Falsified by: qhy_filterwheel_driver.cpp lose_link() copying open_id_ instead of taking it, so the Disconnect of a
// lost wheel closes again and a throwing close fails it.
TEST_CASE("QHY Filter Wheel Driver - Disconnect of a lost wheel completes", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.remove_from.insert("move_cfw");
    CHECK_THROWS(driver->set_position(1));
    fake.remove_from.clear();

    // The loss released the reference, so Disconnect has nothing to close and
    // cannot fail on the close, even one that would throw.
    fake.throw_from.insert("close_camera");
    CHECK_NOTHROW(driver->set_connected(false));
    fake.throw_from.clear();
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.underflow_closes == 0);

    driver->set_connected(true);
    CHECK(fake.ref_count("fake-qhy-0") == 1);
    CHECK(fake.physical_opens == 2);
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp connect_locked()'s catch not calling sdk_.close_camera(id), so a removal on
// the warm-up read leaks the open.
TEST_CASE("QHY Filter Wheel Driver - A removal during Connect fails it and leaks nothing", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);

    fake.remove_from.insert("get_cfw_position");
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    fake.remove_from.clear();
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.ref_count("fake-qhy-0") == 0);

    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Filter Wheel Driver - a slot past the wheel's count is InvalidValue while connected",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();  // a 5-slot wheel
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    require_alpaca_error([&] { driver->set_position(5); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(fake.call_count("move_cfw") == 0);
    CHECK(driver->get_position() == 0);
    driver->set_connected(false);
}

TEST_CASE("QHY Filter Wheel Driver - a wheel still moving at connect reads Position live", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    fake.cfw_position_script = {-1, -1, 0, 4};  // the warm-up read finds it between slots
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    REQUIRE(fake.call_count("get_cfw_position") == 1);

    CHECK(driver->get_position() == -1);
    CHECK(fake.call_count("is_camera_listed") == 0);  // no move is pending, so none is overdue
    clock.advance(kStatusReadDue);
    REQUIRE(driver->get_position() == 0);  // no cache to serve: a live read
    CHECK(fake.call_count("get_cfw_position") == 3);
    CHECK(driver->get_position() == 0);  // the live read of slot 0 now serves from cache
    CHECK(fake.call_count("get_cfw_position") == 3);
    driver->set_connected(false);
}

// The wrapper answers -1 for a failed status read too, so with no move pending a wheel whose reads kept failing read
// as moving for ever (#3922).
// Falsified by: qhy_filterwheel_driver.cpp get_position() raising move_failure_ only for a pending move, or
// connect_locked() keeping the last connection's position_deadline_.
TEST_CASE("QHY Filter Wheel Driver - Status reads that fail from the Connect on end in an error (#3922)",
          "[qhy][filterwheel][unit][issue3922]") {
    auto fake = make_fake();
    fake.cfw_position_script = {-1};
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(14));
    CHECK(driver->get_position() == -1);
    CHECK(fake.call_count("is_camera_listed") == 0);
    clock.advance(std::chrono::seconds(1));
    std::string message;
    const auto read = [&] { static_cast<void>(driver->get_position()); };
    CHECK(alpacacore::test::error_code_of(read, &message) == alpacacore::AlpacaError::DriverException);
    CHECK(message == "The filter wheel does not report a position (check its USB cable)");
    CHECK(fake.call_count("is_camera_listed") == 1);
    // Kept with no further SDK call, and Connected stays true: the camera is still listed (decision 0009).
    const int reads = fake.call_count("get_cfw_position");
    require_alpaca_error(read, alpacacore::AlpacaError::DriverException);
    CHECK(fake.call_count("get_cfw_position") == reads);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());

    SECTION("a move clears it") {
        driver->set_position(2);
        clock.advance(kStatusReadDue);
        CHECK(driver->get_position() == 2);
    }
    SECTION("a reconnect clears it and starts the time limit again") {
        driver->set_connected(false);
        fake.cfw_position_script = {-1, -1, 4};
        driver->set_connected(true);
        CHECK(driver->get_position() == -1);
        clock.advance(kStatusReadDue);
        CHECK(driver->get_position() == 4);
    }
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp set_position()'s catch keeping the last move's deadline, so the first -1
// after the refused move is already an error.
TEST_CASE("QHY Filter Wheel Driver - Status reads that fail after a refused move end in an error (#3922)",
          "[qhy][filterwheel][unit][issue3922]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    driver->set_position(3);
    clock.advance(std::chrono::hours(1));
    CHECK(driver->get_position() == 3);

    fake.throw_from.insert("move_cfw");
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::DriverException);
    fake.throw_from.clear();
    fake.cfw_position_script = {-1};
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(15));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Falsified by: qhy_filterwheel_driver.cpp get_position() asking the camera list only for a pending move.
TEST_CASE("QHY Filter Wheel Driver - Failed status reads with no move and the camera gone are a lost link (#3922)",
          "[qhy][filterwheel][unit][issue3922]") {
    auto fake = make_fake();
    fake.cfw_position_script = {-1};
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == -1);
    fake.cameras.clear();  // the camera leaves the list; the status read still answers -1
    clock.advance(std::chrono::seconds(15));
    require_alpaca_error([&] { static_cast<void>(driver->get_position()); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
    driver->set_connected(false);
}

// One failed read long after the Connect is not a wheel that never answers: the limit starts at the first -1.
// Falsified by: qhy_filterwheel_driver.cpp starting the time limit at the Connect.
TEST_CASE("QHY Filter Wheel Driver - The time limit with no move starts at the first -1 a client reads (#3922)",
          "[qhy][filterwheel][unit][issue3922]") {
    auto fake = make_fake();
    fake.cfw_position_script = {-1, -1, 4};
    LockedQHYSDK sdk(fake);
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk, clock);
    driver->set_connected(true);
    clock.advance(std::chrono::hours(1));
    CHECK(driver->get_position() == -1);
    clock.advance(kStatusReadDue);
    CHECK(driver->get_position() == 4);
    driver->set_connected(false);
}

TEST_CASE("QHY Filter Wheel Driver - a close that fails after a loss still drops Connected",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    fake.throw_from.insert("close_camera");
    fake.remove_from.insert("move_cfw");
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("close_camera") == 1);  // the loss tried to release its reference
    CHECK(driver->get_link_fault().find("0xfffffffd") != std::string::npos);
    fake.throw_from.clear();
    driver->set_connected(false);
}

TEST_CASE("QHY Filter Wheel Driver - destruction joins a completed Connect and releases the camera reference",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    {
        auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
        driver->connect();
        REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
        REQUIRE(driver->get_connected());
        REQUIRE(fake.ref_count("fake-qhy-0") == 1);
    }
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.physical_closes == 1);
}

TEST_CASE("QHY Filter Wheel Driver - Disconnect releases the camera before a queued Connect runs",
          "[qhy][filterwheel][unit]") {
    enum class StartingState { NeverConnected, Connected, Disconnected };
    const auto starting_state =
        GENERATE(StartingState::NeverConnected, StartingState::Connected, StartingState::Disconnected);
    const bool initially_connected = starting_state == StartingState::Connected;
    CAPTURE(starting_state);
    alpacacore::test::Latch connect_entry;
    std::atomic<bool> recorded_disconnect{false};
    alpacacore::test::CaseLogSink hold_connect(
        alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view message) {
            if (message == "run_connection_task: entry connect=true") connect_entry.block();
            const auto expected = initially_connected
                                      ? "record_disconnect_if_connect_in_flight: recording, connected_now=true"
                                      : "record_disconnect_if_connect_in_flight: recording, connected_now=false";
            if (message == expected) recorded_disconnect.store(true);
        });
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    if (starting_state != StartingState::NeverConnected) driver->set_connected(true);
    if (starting_state == StartingState::Disconnected) driver->set_connected(false);
    driver->connect();
    REQUIRE(connect_entry.wait_entered());

    driver->set_connected(false);
    const bool released_before_connect = fake.ref_count("fake-qhy-0") == 0;
    connect_entry.release();

    CHECK(released_before_connect);
    CHECK(recorded_disconnect.load());
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    const int expected_opens = starting_state == StartingState::NeverConnected ? 0 : 1;
    CHECK(fake.physical_opens == expected_opens);
    CHECK(fake.physical_closes == expected_opens);
}

TEST_CASE("QHY Filter Wheel Driver - a closed session skips redundant teardown", "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);

    pthread_mutex_t* state_lock;
    {
        alpacacore::test::QhyMutexWatch capture;
        static_cast<void>(driver->get_description());
        state_lock = capture.state_lock;
    }
    REQUIRE(state_lock != nullptr);
    int connect_state_entries;
    {
        alpacacore::test::QhyMutexWatch watch(state_lock);
        driver->set_connected(true);
        connect_state_entries = watch.state_lock_entries;
    }
    REQUIRE(driver->get_connected());
    CHECK(connect_state_entries == 2);
    driver->set_connected(false);
    REQUIRE_FALSE(driver->get_connected());

    int repeated_disconnect_state_entries;
    pthread_mutex_t* transition_lock;
    {
        alpacacore::test::QhyMutexWatch watch;
        driver->set_connected(false);
        transition_lock = watch.state_lock;
    }
    REQUIRE(transition_lock != nullptr);
    REQUIRE(transition_lock != state_lock);
    {
        alpacacore::test::QhyMutexWatch watch(state_lock);
        driver->set_connected(false);
        repeated_disconnect_state_entries = watch.state_lock_entries;
    }
    CHECK(repeated_disconnect_state_entries == 0);

    int destruction_transition_entries;
    {
        alpacacore::test::QhyMutexWatch watch(transition_lock);
        driver.reset();
        destruction_transition_entries = watch.state_lock_entries;
    }
    CHECK(destruction_transition_entries == 0);
    CHECK(fake.physical_closes == 1);
}

TEST_CASE("QHY Filter Wheel Driver - destroying a connected wheel whose close throws does not throw",
          "[qhy][filterwheel][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    fake.throw_from.insert("close_camera");
    REQUIRE_NOTHROW(driver.reset());
    CHECK(fake.call_count("close_camera") == 1);
}

TEST_CASE("QHY Filter Wheel Driver - a connect whose slot publish fails keeps no camera id and closes",
          "[qhy][filterwheel][unit]") {
    // FilterWheelSlots commits all or nothing; its only throw is through the log sink (the resize warning).
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
        ~SinkGuard() {
            alpacacore::logging::set_log_sink(previous);
            alpacacore::logging::set_log_level(level);
        }
    } sink_guard;
    auto fake = make_fake();  // a 5-slot wheel
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_filterwheel_by_index(0, 0, sdk);
    driver->set_names({"L", "R", "G"});  // three names for five slots: the publish warns
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Warn);
    alpacacore::logging::set_log_sink([](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
        if (message.find("does not match wheel slot count") != std::string_view::npos) {
            throw std::runtime_error("the sink refused the line");
        }
    });

    CHECK_THROWS_WITH(driver->set_connected(true), "the sink refused the line");
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.ref_count("fake-qhy-0") == 0);       // the connect's open was rolled back
    CHECK(driver->get_unique_id() == "QHY_CFW_0");  // no camera id kept from the failed connect
}
