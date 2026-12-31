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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/playerone/playerone_filterwheel_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_filterwheel_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_playerone_pw_sdk.h"
#include "fake_task_clock.h"
#include "locked_playerone_pw_sdk.h"

namespace {

using alpacacore::test::require_alpaca_error;

using alpacacore::vendor::playerone::create_playerone_filterwheel;

}  // namespace

TEST_CASE("Player One PW Filter Wheel Driver - Defaults", "[playerone][filterwheel][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_filterwheel(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::FilterWheel);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "Player One Phoenix Wheel");
}

TEST_CASE("Player One PW Filter Wheel Driver - Disconnected Behavior", "[playerone][filterwheel][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_filterwheel(1, 0);

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_supported_actions().empty());

    // Platform 7 DeviceState: Position throws while disconnected and is
    // omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);

    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_position(0); }, alpacacore::AlpacaError::NotConnected);
    // Range validation precedes the connection check (ASCOM precedence): a negative
    // position is InvalidValue even while disconnected (matches the ToupTek AFW).
    require_alpaca_error([&]() { driver->set_position(-1); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE(driver->get_focus_offsets().empty());
    REQUIRE(driver->get_names().empty());
    REQUIRE_NOTHROW(driver->set_focus_offsets({0}));
    REQUIRE_NOTHROW(driver->set_names({"L"}));
    REQUIRE(driver->get_focus_offsets() == std::vector<int>{0});
    REQUIRE(driver->get_names() == std::vector<std::string>{"L"});

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Player One PW Filter Wheel Driver - Device metadata", "[playerone][filterwheel][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_filterwheel(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Player One Phoenix Filter Wheel Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Player One Phoenix Filter Wheel Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "PlayerOne_PW_3");
}

TEST_CASE("Player One PW Filter Wheel Driver - Default names applied", "[playerone][filterwheel][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_filterwheel(0, 0);

    // Empty entries are replaced with the ASCOM-conventional "Filter N".
    driver->set_names({"Red", "", "Blue"});
    REQUIRE(driver->get_names() == std::vector<std::string>{"Red", "Filter 2", "Blue"});
}

TEST_CASE("Player One PW Filter Wheel Driver - Device Number Assignment", "[playerone][filterwheel][unit]") {
    auto d0 = alpacacore::vendor::playerone::create_playerone_filterwheel(0, 0);
    auto d1 = alpacacore::vendor::playerone::create_playerone_filterwheel(1, 0);
    auto d5 = alpacacore::vendor::playerone::create_playerone_filterwheel(5, 0);

    CHECK(d0->get_device_number() == 0);
    CHECK(d1->get_device_number() == 1);
    CHECK(d5->get_device_number() == 5);
}

TEST_CASE("Player One PW Filter Wheel Driver - Unique IDs", "[playerone][filterwheel][unit]") {
    auto d0 = alpacacore::vendor::playerone::create_playerone_filterwheel(0, 0);
    auto d1 = alpacacore::vendor::playerone::create_playerone_filterwheel(1, 0);

    CHECK(d0->get_unique_id() != d1->get_unique_id());
}

// --- SDK seam: driver over FakePlayerOnePWSDK / LockedPlayerOnePWSDK (issue #1256) ---

TEST_CASE("Player One PW Filter Wheel Driver - connects over an injected SDK",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_offset(1, 25);
    fake.set_alias(2, "");
    auto driver = create_playerone_filterwheel(0, 0, fake);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.open_count() == 1);
    CHECK(driver->get_name() == "Player One FakePhoenixWheel");
    CHECK(driver->get_unique_id() == "PlayerOne_PW_SN_fake-pw-41");
    // Aliases and offsets come from the wheel; an empty alias gets the ASCOM default.
    CHECK(driver->get_names() == std::vector<std::string>{"Slot1", "Slot2", "Filter 3", "Slot4", "Slot5"});
    CHECK(driver->get_focus_offsets() == std::vector<int>{0, 25, 0, 0, 0});

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.open_count() == 0);
    CHECK(fake.call_count("close_wheel") == 1);
}

TEST_CASE("Player One PW Filter Wheel Driver - every Phoenix lineup connects with its slot count",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    CHECK_FALSE(fake.set_slot_count(6));
    for (const int slots : {5, 7, 8}) {
        INFO(slots);
        REQUIRE(fake.set_slot_count(slots));
        auto driver = create_playerone_filterwheel(0, 0, fake);
        driver->set_connected(true);
        CHECK(driver->get_names().size() == static_cast<std::size_t>(slots));
        CHECK(driver->get_focus_offsets().size() == static_cast<std::size_t>(slots));
        driver->set_position(slots - 1);
        CHECK(driver->get_position() == slots - 1);
        // The driver refuses the slot itself; the request never reaches the SDK.
        const int moves = fake.call_count("goto_position");
        require_alpaca_error([&] { driver->set_position(slots); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(fake.call_count("goto_position") == moves);
        driver->set_connected(false);
    }
    CHECK(fake.open_count() == 0);
}

TEST_CASE("Player One PW Filter Wheel Driver - Position is -1 while the wheel moves",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_moving_reads(2);
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);

    driver->set_position(3);
    // A second move while the first is under way is refused, not queued.
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == 3);
    // Moving to the slot the wheel is already on never reports motion.
    driver->set_position(3);
    CHECK(driver->get_position() == 3);
    driver->set_connected(false);
}

// Required case 7 (issue #1863). Position is NotConnected while disconnected, the wheel's slot while idle, the ASCOM
// moving sentinel -1 while a move runs and the target once it ends; a reconnect reads the slot the wheel stayed on.
// The moving window alone is also pinned by "Position is -1 while the wheel moves" above; this case runs the whole
// cycle across a Disconnect and a Connect.
TEST_CASE("Player One PW Filter Wheel Driver - State machine", "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(true);
    CHECK(driver->get_position() == 0);
    fake.set_moving_reads(2);
    driver->set_position(4);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == 4);
    CHECK(driver->get_position() == 4);

    driver->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    CHECK(driver->get_position() == 4);
    driver->set_connected(false);
}

TEST_CASE("Player One PW Filter Wheel Driver - no wheel detected refuses the connect",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_no_wheels(true);
    auto driver = create_playerone_filterwheel(0, 0, fake);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(fake.call_count("open_wheel") == 0);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Player One PW Filter Wheel Driver - wheel index out of range is InvalidValue",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 4, fake);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(fake.call_count("open_wheel") == 0);
}

TEST_CASE("Player One PW Filter Wheel Driver - a wheel with no positions closes what the connect opened",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_raw_slot_count(0);
    auto driver = create_playerone_filterwheel(0, 0, fake);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("open_wheel") == 1);
    CHECK(fake.call_count("close_wheel") == 1);
    CHECK(fake.open_count() == 0);
}

TEST_CASE("Player One PW Filter Wheel Driver - an unreadable alias falls back to the default name",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.fail_next("get_filter_alias");
    auto driver = create_playerone_filterwheel(0, 0, fake);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_names()[0] == "Filter 1");
    CHECK(driver->get_names()[1] == "Slot2");
    driver->set_connected(false);
}

TEST_CASE("Player One PW Filter Wheel Driver - configured names beat the wheel's aliases",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_names({"L", "R", "G", "B", "Ha"});

    driver->set_connected(true);
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R", "G", "B", "Ha"});
    driver->set_connected(false);
}

TEST_CASE("Player One PW Filter Wheel Driver - the default factory binds the real SDK, not an injected one",
          "[playerone][filterwheel][unit][fake-sdk]") {
    // The two-argument factory is the production entry point (the catalog calls
    // it); it must keep working without an SDK argument and reach the real
    // wrapper only on connect.
    auto driver = create_playerone_filterwheel(2, 0);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_number() == 2);
    CHECK_FALSE(driver->get_connected());
    // With no wheel attached the real SDK enumerates none and the connect is
    // refused as NotConnected; with one attached it connects. Either way no fake
    // is involved, and a refusal must not leave the driver connected.
    try {
        driver->set_connected(true);
        CHECK(driver->get_connected());
        driver->set_connected(false);
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
        CHECK_FALSE(driver->get_connected());
    }
}

TEST_CASE("Player One PW Filter Wheel Driver - moves a FakePlayerOnePWSDK wheel behind LockedPlayerOnePWSDK",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    alpacacore::test::LockedPlayerOnePWSDK sdk(fake);
    auto driver = create_playerone_filterwheel(0, 0, sdk);

    driver->set_connected(true);
    driver->set_position(4);
    CHECK(driver->get_position() == 4);
    CHECK(fake.call_count("goto_position") == 1);
    driver->set_connected(false);
    CHECK(fake.open_count() == 0);
}

TEST_CASE("FakePlayerOnePWSDK behind LockedPlayerOnePWSDK - forwards every entry point",
          "[playerone][filterwheel][unit][fake-sdk]") {
    using alpacacore::vendor::playerone::PlayerOnePWInfo;
    alpacacore::test::FakePlayerOnePWSDK fake;
    alpacacore::test::LockedPlayerOnePWSDK sdk(fake);
    fake.set_offset(2, 7);
    fake.set_moving_reads(1);
    const int handle = fake.handle();
    PlayerOnePWInfo info;

    CHECK(sdk.get_sdk_version() == "fake-playerone-pw-sdk");
    CHECK(sdk.enumerate_wheels().size() == 1);
    CHECK(sdk.get_wheel_info_by_index(0, info));
    CHECK(info.position_count == 5);
    CHECK_FALSE(sdk.get_wheel_info_by_index(3, info));
    CHECK(sdk.get_wheel_info_by_handle(handle, info));
    CHECK(info.serial_number == "fake-pw-41");
    CHECK_FALSE(sdk.get_wheel_info_by_handle(handle + 1, info));
    sdk.open_wheel(handle);
    CHECK(fake.open_count() == 1);
    sdk.goto_position(handle, 2);
    CHECK(sdk.is_moving(handle));
    CHECK(sdk.get_position(handle) == -1);
    CHECK(sdk.get_position(handle) == 2);
    sdk.set_one_way(handle, true);
    CHECK(sdk.get_one_way(handle));
    CHECK(sdk.get_filter_alias(handle, 1) == "Slot2");
    CHECK(sdk.get_focus_offset(handle, 2) == 7);
    sdk.reset_wheel(handle);
    CHECK(sdk.get_position(handle) == 0);
    sdk.close_wheel(handle);
    CHECK(fake.open_count() == 0);

    for (const char* name : {"enumerate_wheels", "get_wheel_info_by_index", "get_wheel_info_by_handle", "open_wheel",
                             "close_wheel", "get_position", "goto_position", "is_moving", "get_one_way", "set_one_way",
                             "get_filter_alias", "get_focus_offset", "reset_wheel", "get_sdk_version"}) {
        INFO(name);
        CHECK(fake.call_count(name) >= 1);
    }
}

// --- Position served through util::TtlStatusCache (issue #1072) ---
// The cache TTL is 100 ms; kPastTtl clears it. fake.call_count("get_position") counts the SDK reads.

namespace {

using namespace std::chrono_literals;
constexpr auto kPastTtl = 150ms;

}  // namespace

// Falsified by: playerone_filterwheel_driver.cpp get_position() calling the SDK on every read (two SDK reads
// inside the TTL, not one), or a cache that never expires (no second SDK read after the TTL).
TEST_CASE("Player One PW Filter Wheel Driver - two Position reads inside the TTL cost one SDK call",
          "[playerone][filterwheel][unit][fake-sdk][position-cache]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    driver->set_position(3);
    const int before = fake.call_count("get_position");

    CHECK(driver->get_position() == 3);
    CHECK(driver->get_position() == 3);
    CHECK(fake.call_count("get_position") == before + 1);

    std::this_thread::sleep_for(kPastTtl);
    CHECK(driver->get_position() == 3);
    CHECK(fake.call_count("get_position") == before + 2);
    driver->set_connected(false);
}

// Falsified by: playerone_filterwheel_driver.cpp set_position() without status_cache_.invalidate() after
// goto_position (the read after the move is served from the pre-move frame: position 0, one SDK read).
TEST_CASE("Player One PW Filter Wheel Driver - a Position read after set_position goes to the SDK",
          "[playerone][filterwheel][unit][fake-sdk][position-cache]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    const int before = fake.call_count("get_position");
    CHECK(driver->get_position() == 0);
    CHECK(driver->get_position() == 0);

    driver->set_position(4);
    CHECK(driver->get_position() == 4);
    CHECK(fake.call_count("get_position") == before + 2);
    driver->set_connected(false);
}

// Falsified by: playerone_filterwheel_driver.cpp connect or disconnect without status_cache_.reset() (the first
// read after the reconnect is served from the previous session's frame: one SDK read, not two).
TEST_CASE("Player One PW Filter Wheel Driver - a reconnect drops the cached Position",
          "[playerone][filterwheel][unit][fake-sdk][position-cache]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    const int before = fake.call_count("get_position");
    CHECK(driver->get_position() == 0);
    CHECK(driver->get_position() == 0);

    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("get_position") == before + 2);
    driver->set_connected(false);
}

// Falsified by: playerone_filterwheel_driver.cpp reading Position without the cache's fault threshold (the
// third failed read throws the raw scripted failure, not "Player One PW communications compromised"), or serving
// the last good frame after a failed refill (the first failed read returns 0), or dropping its get_link_fault()
// override (decision 0009 rule 5: the latched fault text reads empty).
TEST_CASE("Player One PW Filter Wheel Driver - failed Position reads are not served and latch a link fault",
          "[playerone][filterwheel][unit][fake-sdk][position-cache]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_position() == 0);
    std::this_thread::sleep_for(kPastTtl);

    // fail_next is one-shot: arm it before each read.
    for (int i = 0; i < 2; ++i) {  // below the threshold the raw failure comes through, not the latch
        fake.fail_next("get_position");
        try {
            driver->get_position();
            FAIL("a failed read must throw");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(std::string(ex.what()).find("communications compromised") == std::string::npos);
        }
    }
    fake.fail_next("get_position");
    try {
        driver->get_position();
        FAIL("third consecutive failure must throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        // Decision 0009 rule 5: get_link_fault() is the one fault text, the one the getter throws.
        REQUIRE_FALSE(driver->get_link_fault().empty());
        CHECK(std::string(ex.what()).find(driver->get_link_fault()) != std::string::npos);
    }

    // A good refill clears the latch with no reconnect, and its frame is served again.
    const int before = fake.call_count("get_position");
    CHECK(driver->get_position() == 0);
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("get_position") == before + 1);
    driver->set_connected(false);
}

TEST_CASE("Player One Phoenix refuses moves during a link fault", "[playerone][filterwheel][unit][link][4168]") {
    using alpacacore::test::latch_status_fault;
    using alpacacore::test::thrown_by;
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    fake.set_fail_reads(true);
    const auto fault = latch_status_fault(*driver, [&] { driver->get_position(); });
    fake.set_fail_reads(false);

    CHECK(thrown_by([&] { driver->set_position(1); }) == fault);
    CHECK(fake.call_count("goto_position") == 0);
    CHECK(driver->get_position() == 0);
    driver->set_position(1);
    CHECK(fake.call_count("goto_position") == 1);
}

// Decision 0009 rule 2(b), issue #3253: a latched Position fault that has stood for util::kLinkStalenessBound on the
// task clock is a lost link, found by the next failed read (the driver has no poll).
// Falsified by: playerone_filterwheel_driver.cpp get_position() without lose_link_if_fault_stale_locked() in its catch
// (the fault stands for ever with Connected true), or that function passing link_.mark_lost() another time than
// clock_.now() (a wrong loss stamp), or not closing the wheel at the loss (close_wheel not called), or a Connect
// that leaves the loss reason in get_link_fault().
TEST_CASE("Player One PW Filter Wheel Driver - a Position fault standing for the staleness bound loses the link",
          "[playerone][filterwheel][unit][fake-sdk][position-cache][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 0);
    clock.advance(kPastTtl);
    fake.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound - 1s);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());  // just under the bound: a fault (rule 1)

    clock.advance(1s);
    const auto lost_at = clock.now();
    const int closes = fake.call_count("close_wheel");
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("gave no good status reply for 30 s") != std::string::npos);
    CHECK(fake.call_count("close_wheel") == closes + 1);  // the wheel may still be attached
    require_alpaca_error([&] { driver->set_position(1); }, AlpacaError::NotConnected);
    clock.advance(5s);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(alpacacore::vendor::playerone::consume_link_lost_at_for_testing(*driver) == lost_at);  // once (rule 3)
    CHECK(fake.call_count("open_wheel") == 1);  // nothing reopened it (rule 4)

    // The next Connect relinks with a fresh open and clears the reason.
    fake.set_fail_reads(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("open_wheel") == 2);
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_position() == 0);
    driver->set_connected(false);
}

// Decision 0009 rule 2(a), issue #3644: the wrapper's USB presence check finds the wheel gone (NotConnected), and the
// next Position read loses the link at once, not after the staleness bound, without another SDK read.
// Falsified by: playerone_filterwheel_driver.cpp fetch_status() rethrowing a link loss without lose_link_locked() (the
// read still says NotConnected, but Connected stays true and get_link_fault() is empty), or returning the frame open
// rather than closed (the first read gives a slot, not NotConnected), or lose_link_locked() not closing the wheel
// (close_wheel not called).
TEST_CASE("Player One PW Filter Wheel Driver - a wheel gone from USB is lost at the next Position read",
          "[playerone][filterwheel][unit][fake-sdk][position-cache][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_identity(0, "FakePhoenixWheel", "fake-pw-0");  // 0 is a handle the loss must close too
    auto driver = create_playerone_filterwheel(0, 0, fake, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 0);
    clock.advance(kPastTtl);
    fake.set_removed(true);
    const auto lost_at = clock.now();
    const int closes = fake.call_count("close_wheel");
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("Player One PW was removed") != std::string::npos);
    CHECK(driver->get_link_fault().find("no longer on USB") != std::string::npos);
    CHECK(fake.call_count("close_wheel") == closes + 1);
    CHECK(fake.open_count() == 0);
    const int reads = fake.call_count("get_position");
    clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_position(1); }, AlpacaError::NotConnected);
    CHECK(fake.call_count("get_position") == reads);  // nothing reaches the removed wheel
    CHECK(fake.call_count("goto_position") == 0);
    CHECK(alpacacore::vendor::playerone::consume_link_lost_at_for_testing(*driver) == lost_at);

    // Disconnect clears the reason (rule 5); the next Connect relinks (rule 4).
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    fake.set_removed(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 0);
    driver->set_connected(false);
}

// Decision 0009 rule 2(a), issue #3644: a move refused because the wheel left USB loses the link at once.
// Falsified by: playerone_filterwheel_driver.cpp set_position() rethrowing a link loss from goto_position() (Connected
// stays true and the reason is empty).
TEST_CASE("Player One PW Filter Wheel Driver - a move to a wheel gone from USB loses the link",
          "[playerone][filterwheel][unit][fake-sdk][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake, clock);
    driver->set_connected(true);
    fake.set_removed(true);
    const int closes = fake.call_count("close_wheel");
    require_alpaca_error([&] { driver->set_position(2); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("Player One PW was removed") != std::string::npos);
    CHECK(fake.call_count("close_wheel") == closes + 1);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(fake.call_count("get_position") == 0);
}

// Falsified by: playerone_filterwheel_driver.cpp set_connected(false) returning early on a lost link (Connected
// already reads false), so the kept loss reason outlives the Disconnect (decision 0009 rule 5); or a Connect that
// does not consume the loss stamp (link_.begin_connect(): the stamp kept across the Disconnect is still there).
TEST_CASE(
    "Player One PW Filter Wheel Driver - a Disconnect of a lost wheel clears the loss reason and Connect the stamp",
    "[playerone][filterwheel][unit][fake-sdk][position-cache][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake, clock);
    driver->set_connected(true);
    fake.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int closes = fake.call_count("close_wheel");

    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("close_wheel") == closes);  // closed once, at the loss
    fake.set_fail_reads(false);
    driver->set_connected(true);  // the stamp outlived the Disconnect (decision 0009 Alternative E); this consumes it
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::playerone::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

// Falsified by: playerone_filterwheel_driver.cpp lose_link_if_fault_stale_locked() letting a close_wheel failure
// escape (the loss would surface as the close error, not NotConnected), or not marking the link lost before the close.
TEST_CASE("Player One PW Filter Wheel Driver - a failing close at the loss does not undo the loss",
          "[playerone][filterwheel][unit][fake-sdk][position-cache][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake, clock);
    driver->set_connected(true);
    fake.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    fake.fail_next("close_wheel");
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
}

// A read that began before a Disconnect and Connect finds a stale fault after them: the new link stays up.
// Falsified by: link_epoch.h mark_lost() storing the reason before its CAS check on the captured word
// (a refused loss leaves the old session's reason on the new one: the read says NotConnected, not DriverException).
TEST_CASE("Player One PW Filter Wheel Driver - a stale fault met by a read from before a relink keeps the new link",
          "[playerone][filterwheel][unit][fake-sdk][position-cache][link][timing]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake, clock);
    driver->set_connected(true);
    fake.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    const int before = fake.call_count("get_position");
    fake.set_position_delay(300ms);  // the read below holds the I/O lock for the delay, then fails
    auto read = std::async(std::launch::async,
                           [&] { return alpacacore::test::worker_code_of([&] { (void)driver->get_position(); }); });
    REQUIRE(alpacacore::test::wait_until([&] { return fake.call_count("get_position") > before; }));
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });  // new epoch at once
    CHECK(read.get() == alpacacore::AlpacaError::DriverException);  // not the loss: that link was already gone
    disconnect.get();
    fake.set_position_delay(0ms);
    fake.set_fail_reads(false);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Falsified by: playerone_filterwheel_driver.cpp get_position() refill without the catch (const std::exception&)
// branch (a std::runtime_error from the SDK escapes as-is instead of an AlpacaException with DriverException).
TEST_CASE("Player One PW Filter Wheel Driver - a non-Alpaca SDK failure in Position becomes DriverException",
          "[playerone][filterwheel][unit][fake-sdk][position-cache]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    fake.fail_next_non_alpaca("get_position");
    try {
        driver->get_position();
        FAIL("a failed read must throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("non-Alpaca failure") != std::string::npos);
    }
    driver->set_connected(false);
}

// Falsified by: playerone_filterwheel_driver.cpp caching a -1 frame (the second poll is served -1 from the
// cache: one SDK read for two polls), or mapping -1 to a slot (Position reads 0, not the ASCOM moving sentinel).
TEST_CASE("Player One PW Filter Wheel Driver - Position reads -1 while moving and the move end is seen at once",
          "[playerone][filterwheel][unit][fake-sdk][position-cache]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_moving_reads(2);
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    driver->set_position(3);
    const int before = fake.call_count("get_position");

    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == 3);  // no sleep: a moving frame is never held
    CHECK(fake.call_count("get_position") == before + 3);
    driver->set_connected(false);
}

// Decision 0016: a member that needs no device access never waits behind a Position refill.
// Falsified by: playerone_filterwheel_driver.cpp get_position() holding mutex_ across the SDK read (get_names()
// waits the whole 400 ms delay).
TEST_CASE("Player One PW Filter Wheel Driver - get_names does not wait behind a slow Position refill",
          "[playerone][filterwheel][unit][fake-sdk][position-cache][timing]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    const int before = fake.call_count("get_position");
    fake.set_position_delay(400ms);
    auto refill = std::async(std::launch::async, [&] { return driver->get_position(); });
    for (int i = 0; i < 500 && fake.call_count("get_position") == before; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(fake.call_count("get_position") == before + 1);

    const auto start = std::chrono::steady_clock::now();
    CHECK(driver->get_names().size() == 5);
    CHECK(driver->get_name() == "Player One FakePhoenixWheel");
    CHECK(std::chrono::steady_clock::now() - start < 150ms);
    refill.get();
    driver->set_connected(false);
}

// A move command that throws leaves the cached frame untrusted, whether it throws an AlpacaException or not.
// Falsified by: playerone_filterwheel_driver.cpp set_position() skipping status_cache_.invalidate() in either of its
// catches when goto_position throws (the read after the failed move is served from the old frame: no second SDK
// read).
TEST_CASE("Player One PW Filter Wheel Driver - a failed set_position invalidates the cached Position",
          "[playerone][filterwheel][unit][fake-sdk][position-cache]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_position() == 0);
    CHECK(driver->get_position() == 0);
    const int before = fake.call_count("get_position");

    fake.fail_next("goto_position");
    require_alpaca_error([&] { driver->set_position(3); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("get_position") == before + 1);

    // A vendor failure that is not an AlpacaException passes through unchanged, and still drops the frame.
    CHECK(driver->get_position() == 0);
    REQUIRE(fake.call_count("get_position") == before + 1);
    fake.fail_next_non_alpaca("goto_position");
    CHECK_THROWS_AS(driver->set_position(3), std::runtime_error);
    CHECK(driver->get_position() == 0);
    CHECK(fake.call_count("get_position") == before + 2);
    driver->set_connected(false);
}

// Decision 0016 rules 1 and 4: the connect handshake runs off the state lock.
// Falsified by: playerone_filterwheel_driver.cpp set_connected(true) holding mutex_ across open_wheel
// (get_names() and get_name() wait the whole 400 ms open delay).
TEST_CASE("Player One PW Filter Wheel Driver - get_names does not wait behind a held connect",
          "[playerone][filterwheel][unit][fake-sdk][position-cache][timing]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    fake.set_open_delay(400ms);
    auto connect = std::async(std::launch::async, [&] { driver->set_connected(true); });
    for (int i = 0; i < 500 && fake.call_count("open_wheel") == 0; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(fake.call_count("open_wheel") == 1);

    const auto start = std::chrono::steady_clock::now();
    CHECK_NOTHROW(driver->get_names());
    CHECK_NOTHROW(driver->get_name());
    CHECK(std::chrono::steady_clock::now() - start < 150ms);
    connect.get();
    driver->set_connected(false);
}

// Decision 0016 rule 3: identity and limits publish at the end of connect, so a connect that throws after the
// enumeration leaves the pre-connect values.
// Falsified by: playerone_filterwheel_driver.cpp resolve_handle() storing wheel_info_/wheel_info_valid_ again after
// the enumeration (get_name() reports "Player One FakePhoenixWheel" and set_names() with 3 names is rejected for 5
// positions).
TEST_CASE("Player One PW Filter Wheel Driver - a failed connect leaves the pre-connect name and slot limits",
          "[playerone][filterwheel][unit][fake-sdk][position-cache]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    fake.fail_next("open_wheel");
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "Player One Phoenix Wheel");
    CHECK_NOTHROW(driver->set_names({"A", "B", "C"}));
    CHECK(driver->get_names().size() == 3);
}

// Issue #1991 spec rules 2, 4, 6 and 8: a connected wheel expands a lone shorthand token and checks the length, and
// a disconnect returns the slot count to unknown.
// Falsified by: playerone_filterwheel_driver.cpp seed_slot_data() dropping slots_.publish_slot_count() (the count
// stays unknown: the lone LRGBH token stays one name).
TEST_CASE("Player One PW Filter Wheel Driver - a connected wheel expands shorthand and checks the names length",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_names().size() == 5);

    driver->set_names({"LRGBH"});
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R", "G", "B", "H"});
    require_alpaca_error([&] { driver->set_names({"L", "R", "G", "B"}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_focus_offsets({1, 2}); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R", "G", "B", "H"});

    driver->set_connected(false);
    REQUIRE_NOTHROW(driver->set_names({"L", "R"}));
    REQUIRE_NOTHROW(driver->set_focus_offsets({1, 2, 3}));
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R"});
    CHECK(driver->get_focus_offsets() == std::vector<int>{1, 2, 3});
}

// #2886: a focus offset the wheel cannot report reads 0, and the other slots keep theirs.
TEST_CASE("Player One PW Filter Wheel Driver - an unreadable focus offset reads 0",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_offset(0, 40);
    fake.set_offset(1, 25);
    fake.fail_next("get_focus_offset");
    auto driver = create_playerone_filterwheel(0, 0, fake);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_focus_offsets() == std::vector<int>{0, 25, 0, 0, 0});
    driver->set_connected(false);
}

// #2886: destruction of a connected wheel whose close throws ends without the throw.
TEST_CASE("Player One PW Filter Wheel Driver - destruction survives a close that throws",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    fake.fail_next("close_wheel");

    REQUIRE_NOTHROW(driver.reset());
    CHECK(fake.call_count("close_wheel") == 1);
}

// --- #2959 ------------------------------------------------------------------

namespace {

// Holds the wheel's connect task at its entry log line until release(), so a Disconnect can be sent while it is in
// flight.
struct HeldConnectEntry {
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink{alpacacore::logging::LogLevel::Trace,
                                       [this](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       }};
};

}  // namespace

// Falsified by: playerone_filterwheel_driver.cpp:69 the empty-name check reads false (a wheel with no name is named
// "Player One "); also :79 the empty-serial check reads false (its UniqueID is "PlayerOne_PW_SN_").
TEST_CASE("Player One PW Filter Wheel Driver - a wheel with no name or serial keeps the generic name and ID",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_identity(41, "", "");
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_name() == "Player One Phoenix Wheel");
    CHECK(driver->get_unique_id() == "PlayerOne_PW_0");
    driver->set_connected(false);
}

// Falsified by: playerone_filterwheel_driver.cpp:105 record_disconnect_if_connect_in_flight() is passed false (a sync
// Disconnect of a connected wheel is only recorded, and the wheel stays open until the connect task ends).
TEST_CASE("Player One PW Filter Wheel Driver - a sync Disconnect while a connect task is held tears down at once",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    HeldConnectEntry entry;
    driver->connect();
    REQUIRE(entry.held.wait_entered());
    driver->set_connected(false);
    const bool connected_on_return = driver->get_connected();
    const int closes_on_return = fake.call_count("close_wheel");
    entry.held.release();
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(connected_on_return);
    CHECK(closes_on_return == 1);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.open_count() == 0);
}

// Falsified by: playerone_filterwheel_driver.cpp:108 consume_pending_disconnect() is passed true (a held connect of a
// disconnected wheel opens it before the recorded Disconnect runs).
TEST_CASE("Player One PW Filter Wheel Driver - a Disconnect recorded against a held connect wins",
          "[playerone][filterwheel][unit][fake-sdk]") {
    for (const bool connected_before : {false, true}) {
        CAPTURE(connected_before);
        alpacacore::test::FakePlayerOnePWSDK fake;
        auto driver = create_playerone_filterwheel(0, 0, fake);
        if (connected_before) driver->set_connected(true);
        const int opens_before = fake.call_count("open_wheel");
        {
            HeldConnectEntry entry;
            driver->connect();
            REQUIRE(entry.held.wait_entered());
            driver->disconnect();
            entry.held.release();
            CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
        }
        CHECK_FALSE(driver->get_connected());
        CHECK(fake.call_count("open_wheel") == opens_before);
        CHECK(fake.open_count() == 0);
    }
}

// Falsified by: playerone_filterwheel_driver.cpp:153 `close_handle >= 0` becomes `>` (a wheel with handle 0 is never
// closed); also :208 `handle_ < 0` becomes `<=` (set_position refuses handle 0 as not connected).
TEST_CASE("Player One PW Filter Wheel Driver - a wheel with handle 0 moves and is closed on Disconnect",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    fake.set_identity(0, "FakePhoenixWheel", "fake-pw-0");
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    driver->set_position(2);
    CHECK(driver->get_position() == 2);
    driver->set_connected(false);
    CHECK(fake.call_count("close_wheel") == 1);
    CHECK(fake.open_count() == 0);
}

// Falsified by: playerone_filterwheel_driver.cpp:161 dropping ensure_connected() in get_position(); also :202 dropping
// it in set_position() (either disconnected call says "Filter wheel handle not set").
TEST_CASE("Player One PW Filter Wheel Driver - a disconnected Position read or move says Filter wheel not connected",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    std::string read_message;
    std::string move_message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_position(); }, &read_message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(alpacacore::test::error_code_of([&] { driver->set_position(0); }, &move_message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(read_message == "Filter wheel not connected");
    CHECK(move_message == "Filter wheel not connected");
}

// A Disconnect that lands between a move's connected check and its handle check says NotConnected, and the SDK is
// never asked to move a closed wheel. The seam runs the Disconnect in that window, so the race lands every run.
// Falsified by: playerone_filterwheel_driver.cpp:228 the handle check removed (the move reaches the slot-count
// check and says "Filter position out of range" instead).
TEST_CASE("Player One PW Filter Wheel Driver - a Disconnect between a move's checks says Filter wheel handle not set",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    alpacacore::vendor::playerone::seams_for_testing(*driver).after_connected_check.set(
        [&] { driver->set_connected(false); });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_position(1); }, &message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(message == "Filter wheel handle not set");
    CHECK(fake.call_count("goto_position") == 0);
}

// A Disconnect that lands between a Position read's connected check and its handle read says NotConnected, and the
// SDK is never asked for the status of a closed wheel. The seam runs the Disconnect in that window, every run.
// Falsified by: playerone_filterwheel_driver.cpp:344 the handle check removed (handle_value() returns -1 and the read
// asks the SDK for a closed wheel's status).
TEST_CASE(
    "Player One PW Filter Wheel Driver - a Disconnect between a Position read's checks says Filter wheel handle "
    "not set",
    "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    const int before = fake.call_count("get_position");
    alpacacore::vendor::playerone::seams_for_testing(*driver).after_connected_check.set(
        [&] { driver->set_connected(false); });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_position(); }, &message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(message == "Filter wheel handle not set");
    CHECK(fake.call_count("get_position") == before);
}

// A Position read that waits on the cache behind a refill while a Disconnect lands refills against a wheel that is
// no longer connected: it must say NotConnected, not read the SDK or serve a made-up 0.
// Falsified by: playerone_filterwheel_driver.cpp:168 the refill's connected check reads true (the waiting read gets
// position 0 from the SDK, or the SDK's "wheel not opened"); also :171 `fresh.closed` assigned 0 (it returns 0).
TEST_CASE("Player One PW Filter Wheel Driver - a Position refill after a Disconnect landed says not connected",
          "[playerone][filterwheel][unit][fake-sdk][position-cache][timing]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    const int before = fake.call_count("get_position");
    // The first read holds the cache and the I/O lock for the delay, then fails, so the waiting read refills.
    fake.set_position_delay(600ms);
    fake.fail_next("get_position");
    auto first = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { (void)driver->get_position(); }); });
    for (int i = 0; i < 500 && fake.call_count("get_position") == before; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(fake.call_count("get_position") == before + 1);
    std::atomic<bool> second_started{false};
    auto second = std::async(std::launch::async, [&]() -> std::string {
        second_started.store(true);
        try {
            return "position " + std::to_string(driver->get_position());
        } catch (const std::exception& e) {
            return e.what();
        }
    });
    REQUIRE(alpacacore::test::wait_until([&] { return second_started.load(); }));
    // The cache has no seam that shows a reader waiting on it. The first read still holds it for about 600 ms, so
    // 100 ms after the second thread starts, it is past its connected check and waits on the cache.
    std::this_thread::sleep_for(100ms);
    driver->set_connected(false);
    CHECK(first.get() == alpacacore::AlpacaError::DriverException);
    CHECK(second.get() == "Filter wheel not connected");
}

// Falsified by: playerone_filterwheel_driver.cpp:266 `wheel_index_ >= count` becomes `>` (index 1 of one wheel reads
// past the enumerated list and opens whatever it finds).
TEST_CASE("Player One PW Filter Wheel Driver - a wheel index equal to the wheel count is InvalidValue",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 1, fake);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(message == "Filter wheel index not found");
    CHECK(fake.call_count("open_wheel") == 0);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: playerone_filterwheel_driver.cpp:296 the slot count assigned 42 (42 alias and offset reads); also
// :305 and :317 `i < slots` becomes `<=` (a sixth alias or offset read).
TEST_CASE("Player One PW Filter Wheel Driver - a connect reads each slot's alias and offset once",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("get_filter_alias") == 5);
    CHECK(fake.call_count("get_focus_offset") == 5);
    driver->set_connected(false);
}

// Falsified by: playerone_filterwheel_driver.cpp:297 want_names assigned true or names().empty() reads true (the
// aliases are read although names are configured); also :298 the same for want_offsets and the focus offsets.
TEST_CASE("Player One PW Filter Wheel Driver - configured names and offsets are not read from the wheel",
          "[playerone][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake);
    driver->set_names({"L", "R", "G", "B", "Ha"});
    driver->set_focus_offsets({1, 2, 3, 4, 5});
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("get_filter_alias") == 0);
    CHECK(fake.call_count("get_focus_offset") == 0);
    CHECK(driver->get_focus_offsets() == std::vector<int>{1, 2, 3, 4, 5});
    driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Player One PW Filter Wheel Driver - the test seams refuse another vendor's driver",
          "[playerone][filterwheel][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_filterwheel(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::playerone::seams_for_testing(*other), std::bad_cast);
}
#endif

// Issue #3922: the newer Disconnect wins, and of a lost link it still drops the reason (decision 0009 rule 5).
// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call.
TEST_CASE(
    "Player One PW Filter Wheel Driver - a Disconnect that overtakes a lost wheel's Connect clears the loss (#3922)",
    "[playerone][filterwheel][unit][link][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakePlayerOnePWSDK fake;
    auto driver = create_playerone_filterwheel(0, 0, fake, clock);
    driver->set_connected(true);
    fake.set_fail_reads(true);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int closes = fake.call_count("close_wheel");

    alpacacore::test::disconnect_overtakes_connect(*driver);
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("close_wheel") == closes);
}
