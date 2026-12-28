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

// Mull survivors of #3274 in the ZWO EAF focuser, EFW filter wheel and CAA rotator drivers, over their fake SDKs and
// a FakeTaskClock (decision 0005: the status TTL and the staleness bound are stepped, never slept).

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/vendor/zwo/zwo_caa_sdk.h>
#include <alpacacore/vendor/zwo/zwo_filterwheel_driver.h>
#include <alpacacore/vendor/zwo/zwo_focuser_driver.h>
#include <alpacacore/vendor/zwo/zwo_rotator_driver.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_caa_sdk.h"
#include "fake_zwo_eaf_sdk.h"
#include "fake_zwo_efw_sdk.h"
#include "rotator_sync_offset_test_dir.h"
#include "zwo_mutation_helpers.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_until;
using alpacacore::test::zwo::Messages;
using FakeEAF = alpacacore::test::FakeZWOEAFSDK;
using FakeEFW = alpacacore::test::FakeZWOEFWSDK;
using FakeCAA = alpacacore::test::FakeZWOCAASDK;
namespace zwo = alpacacore::vendor::zwo;

using alpacacore::test::zwo::kPastTtl;
using alpacacore::test::zwo::lose_link_to_staleness;

// The message a connect fails with, or "" when it connects.
std::string connect_error(alpacacore::AlpacaDriver& driver, int* code = nullptr) {
    std::string message;
    const int c = error_code_of([&] { driver.set_connected(true); }, &message);
    if (code != nullptr) *code = c;
    return message;
}

// An async Connect that has finished: its connection thread has returned but is not joined yet.
void connect_async_and_wait(alpacacore::AlpacaDriver& driver) {
    driver.connect();
    REQUIRE(wait_until([&] { return !driver.get_connecting(); }));
    REQUIRE(driver.get_connected());
}

}  // namespace

// ==== EAF focuser (zwo_focuser_driver.cpp) ====

TEST_CASE("ZWO EAF Focuser Driver - the Name falls back to the unit's info name, then to ZWO EAF",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    sdk.fail_type = true;  // no type read: the name comes from EAF_INFO
    sdk.name = "EAF Pro";
    auto named = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    named->set_connected(true);
    CHECK(named->get_name() == "ZWO EAF Pro");
    named->set_connected(false);

    sdk.name = "";
    auto nameless = zwo::create_zwo_eaf_focuser(1, sdk.id, sdk, std::nullopt, clock);
    nameless->set_connected(true);
    CHECK(nameless->get_name() == "ZWO EAF");
}

TEST_CASE("ZWO EAF Focuser Driver - an id binding keeps its id and model across a Disconnect, an index binding not",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    sdk.serial = "";  // the UniqueID shows the id

    auto by_id = zwo::create_zwo_eaf_focuser(4, sdk.id, sdk, std::nullopt, clock);
    CHECK(by_id->get_unique_id() == "ZWO_EAF_ID_3");
    by_id->set_connected(true);
    by_id->set_connected(false);
    CHECK(by_id->get_unique_id() == "ZWO_EAF_ID_3");
    CHECK(by_id->get_name() == "ZWO EAFN");

    auto by_index = zwo::create_zwo_eaf_focuser_by_index(5, 0, sdk, std::nullopt, clock);
    by_index->set_connected(true);
    CHECK(by_index->get_unique_id() == "ZWO_EAF_ID_3");
    CHECK(by_index->get_name() == "ZWO EAFN");
    by_index->set_connected(false);
    CHECK(by_index->get_unique_id() == "ZWO_EAF_5");
    CHECK(by_index->get_name() == "ZWO EAF");

    sdk.fail_type = true;
    sdk.name = "EAF Pro";
    auto info_named = zwo::create_zwo_eaf_focuser_by_index(6, 0, sdk, std::nullopt, clock);
    info_named->set_connected(true);
    CHECK(info_named->get_name() == "ZWO EAF Pro");
    info_named->set_connected(false);
    CHECK(info_named->get_name() == "ZWO EAF");
}

TEST_CASE("ZWO EAF Focuser Driver - SetZero after a staleness loss is NotConnected, not the latched fault",
          "[zwo][mutation][focuser][unit][fake-sdk][link]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    auto driver = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    lose_link_to_staleness(*driver, sdk, clock, [&] { (void)driver->get_position(); });
    require_alpaca_error([&] { (void)driver->action("SetZero", ""); }, AlpacaError::NotConnected);
    CHECK(sdk.reset_position_calls == 0);
}

TEST_CASE("ZWO EAF Focuser Driver - the connect warns of a max step of 0 and a missing serial, not of a clamp it skips",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    {
        Messages log;
        FakeEAF sdk;
        sdk.max_step = 0;
        sdk.serial = "";
        auto driver = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
        driver->set_connected(true);
        CHECK(log.any_contains("EAF reports max step 0 and no Max Step is configured"));
        CHECK(log.any_contains("EAF serial number unavailable"));
    }
    {
        Messages log;
        FakeEAF sdk;  // step range 1000, serial EAF-SN-1
        auto driver = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, 1000, clock);
        driver->set_connected(true);
        CHECK(driver->get_max_step() == 1000);
        CHECK_FALSE(log.any_contains("is above the step range"));
        CHECK_FALSE(log.any_contains("serial number unavailable"));
        CHECK_FALSE(log.any_contains("max step 0"));
    }
}

TEST_CASE("ZWO EAF Focuser Driver - a rebind that finds only another unit says how many it found",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    auto driver = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    driver->set_connected(false);
    sdk.serial = "EAF-SN-9";  // another unit on the same id
    CHECK(connect_error(*driver).find("ZWO EAF EAF-SN-1 not attached (1 found)") != std::string::npos);
}

TEST_CASE("ZWO EAF Focuser Driver - an index binding with no unit attached is NotConnected",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    sdk.remove();
    auto driver = zwo::create_zwo_eaf_focuser_by_index(0, 0, sdk, std::nullopt, clock);
    int code = 0;
    CHECK(connect_error(*driver, &code) == "No ZWO EAF focusers detected");
    CHECK(code == AlpacaError::NotConnected);
}

TEST_CASE("ZWO EAF Focuser Driver - a removal names a unit with no serial by its id",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    sdk.serial = "";
    auto driver = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    sdk.remove();
    clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(driver->get_link_fault().rfind("ZWO EAF id 3 was removed from USB", 0) == 0);
}

// The space stays: only control characters are replaced.
// Falsified by: zwo_focuser_driver.cpp:44 printable() replacing `<= 0x20` (the space becomes '?' too)
TEST_CASE("ZWO EAF Focuser Driver - a serial with control characters reaches the loss reason printable",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    sdk.serial = std::string("EAF\x01 1");
    auto driver = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    sdk.remove();
    clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(driver->get_link_fault().rfind("ZWO EAF EAF? 1 was removed from USB", 0) == 0);
}

TEST_CASE("ZWO EAF Focuser Driver - a reconnect never closes another holder's open",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    auto first = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    auto second = zwo::create_zwo_eaf_focuser(1, sdk.id, sdk, std::nullopt, clock);
    first->set_connected(true);
    second->set_connected(true);
    second->set_connected(false);
    second->set_connected(true);
    clock.advance(kPastTtl);
    CHECK(first->get_position() == 500);
    CHECK(first->get_connected());
}

TEST_CASE("ZWO EAF Focuser Driver - destroying a driver after an async Connect joins its connection thread",
          "[zwo][mutation][focuser][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEAF sdk;
    auto driver = zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    connect_async_and_wait(*driver);
    driver.reset();
    CHECK(sdk.close_calls == 1);
}

// ==== EFW filter wheel (zwo_filterwheel_driver.cpp) ====

TEST_CASE("ZWO EFW Filter Wheel Driver - the Name falls back to the wheel's info name, then to ZWO EFW",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    sdk.name = "EFW Mini";
    auto named = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    named->set_connected(true);
    CHECK(named->get_name() == "ZWO EFW Mini");
    named->set_connected(false);

    sdk.name = "";
    auto nameless = zwo::create_zwo_efw_filterwheel(1, sdk.id, sdk, clock);
    nameless->set_connected(true);
    CHECK(nameless->get_name() == "ZWO EFW");
}

TEST_CASE("ZWO EFW Filter Wheel Driver - an empty SDK version is no version",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeEFW sdk;
    sdk.sdk_version = "";
    auto driver = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk);
    CHECK_FALSE(driver->get_device_sdk_version().has_value());
}

TEST_CASE("ZWO EFW Filter Wheel Driver - an id binding keeps its id across a Disconnect, an index binding not",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    sdk.serial = "";

    auto by_id = zwo::create_zwo_efw_filterwheel(4, sdk.id, sdk, clock);
    by_id->set_connected(true);
    by_id->set_connected(false);
    CHECK(by_id->get_unique_id() == "ZWO_EFW_ID_5");

    sdk.name = "EFW Mini";
    auto by_index = zwo::create_zwo_efw_filterwheel_by_index(6, 0, sdk, clock);
    by_index->set_connected(true);
    CHECK(by_index->get_unique_id() == "ZWO_EFW_ID_5");
    CHECK(by_index->get_name() == "ZWO EFW Mini");
    by_index->set_connected(false);
    CHECK(by_index->get_unique_id() == "ZWO_EFW_6");
    CHECK(by_index->get_name() == "ZWO EFW");
}

TEST_CASE("ZWO EFW Filter Wheel Driver - SetPosition after a staleness loss is NotConnected, not the latched fault",
          "[zwo][mutation][filterwheel][unit][fake-sdk][link]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    auto driver = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    lose_link_to_staleness(*driver, sdk, clock, [&] { (void)driver->get_position(); });
    require_alpaca_error([&] { driver->set_position(1); }, AlpacaError::NotConnected);
    CHECK(sdk.set_position_calls == 0);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a wheel with a serial connects without the no-serial warning",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    Messages log;
    FakeTaskClock clock;
    FakeEFW sdk;
    auto driver = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK_FALSE(log.any_contains("serial number unavailable"));
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a removal names a wheel with no serial by its id and logs its last position",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    sdk.serial = "";
    sdk.position = 2;
    auto driver = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 2);
    Messages log;
    sdk.remove();
    clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(driver->get_link_fault().rfind("ZWO EFW id 5 was removed from USB", 0) == 0);
    CHECK(log.any_contains("last position 2"));
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a serial with control characters reaches the loss reason printable",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    sdk.serial = std::string("EFW\x01 1");
    auto driver = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    sdk.remove();
    clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(driver->get_link_fault().rfind("ZWO EFW EFW? 1 was removed from USB", 0) == 0);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a Disconnect after the connection check refuses SetPosition before the SDK",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    auto driver = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);  // an id binding keeps the slot info
    driver->set_connected(true);
    zwo::seams_for_testing(*driver).after_connection_check.set([&] { driver->set_connected(false); });
    std::string message;
    CHECK(error_code_of([&] { driver->set_position(1); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Filter wheel not connected");
    CHECK(sdk.set_position_calls == 0);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a rebind that finds only another wheel says how many it found",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    auto driver = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->set_connected(false);
    sdk.serial = "EFW-SN-9";
    CHECK(connect_error(*driver).find("ZWO EFW EFW-SN-1 not attached (1 found)") != std::string::npos);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a reconnect never closes another holder's open",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    sdk.position = 3;
    auto first = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    auto second = zwo::create_zwo_efw_filterwheel(1, sdk.id, sdk, clock);
    first->set_connected(true);
    second->set_connected(true);
    second->set_connected(false);
    second->set_connected(true);
    clock.advance(kPastTtl);
    CHECK(first->get_position() == 3);
    CHECK(first->get_connected());
}

TEST_CASE("ZWO EFW Filter Wheel Driver - destroying a driver after an async Connect joins its connection thread",
          "[zwo][mutation][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeEFW sdk;
    auto driver = zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    connect_async_and_wait(*driver);
    driver.reset();
    CHECK(sdk.close_calls == 1);
}

// ==== CAA rotator (zwo_rotator_driver.cpp) ====

TEST_CASE("ZWO CAA Rotator Driver - the Name falls back to ZWO CAA when the info name is empty",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    sdk.name = "";
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_name() == "ZWO CAA");
}

TEST_CASE("ZWO CAA Rotator Driver - an empty SDK version is no version", "[zwo][mutation][rotator][unit][fake-sdk]") {
    FakeCAA sdk;
    sdk.sdk_version = "";
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    CHECK_FALSE(driver->get_device_sdk_version().has_value());
}

TEST_CASE("ZWO CAA Rotator Driver - an id binding keeps its id across a Disconnect, an index binding not",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    sdk.serial = "";

    auto by_id = zwo::create_zwo_caa_rotator(4, sdk.id, sdk, clock);
    by_id->set_connected(true);
    by_id->set_connected(false);
    CHECK(by_id->get_unique_id() == "ZWO_CAA_ID_7");

    sdk.name = "CAA Pro";
    auto by_index = zwo::create_zwo_caa_rotator_by_index(6, 0, sdk, clock);
    by_index->set_connected(true);
    CHECK(by_index->get_unique_id() == "ZWO_CAA_ID_7");
    CHECK(by_index->get_name() == "ZWO CAA Pro");
    by_index->set_connected(false);
    CHECK(by_index->get_unique_id() == "ZWO_CAA_6");
    CHECK(by_index->get_name() == "ZWO CAA");
}

TEST_CASE("ZWO CAA Rotator Driver - Reverse, MoveAbsolute and MoveMechanical after a staleness loss are NotConnected",
          "[zwo][mutation][rotator][unit][fake-sdk][link]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    lose_link_to_staleness(*driver, sdk, clock, [&] { (void)driver->get_position(); });
    require_alpaca_error([&] { driver->set_reverse(true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->move_absolute(10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->move_mechanical(10.0); }, AlpacaError::NotConnected);
    CHECK(sdk.move_calls == 0);
}

TEST_CASE("ZWO CAA Rotator Driver - Reverse reads back what was last set", "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->set_reverse(true);
    CHECK(driver->get_reverse());
    driver->set_reverse(false);
    CHECK_FALSE(driver->get_reverse());
}

TEST_CASE("ZWO CAA Rotator Driver - a relative move drops the angle cached during the move",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    sdk.degree = 20.0;
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->move(10.0);
    CHECK(sdk.last_move_absolute == 30.0);
    CHECK(driver->get_position() == 30.0);
}

TEST_CASE("ZWO CAA Rotator Driver - TargetPosition follows SetTargetPosition, MoveAbsolute and MoveMechanical",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    sdk.degree = 10.0;
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_target_position() == 0.0);
    driver->set_target_position(370.0);
    CHECK(driver->get_target_position() == 10.0);
    driver->move_absolute(100.0);
    CHECK(driver->get_target_position() == 100.0);

    driver->sync(40.0);  // the move left the fake at 100: offset -60
    CHECK(driver->get_target_position() == 40.0);
    driver->set_reverse(true);
    driver->move_mechanical(100.0);  // reversed: logical 260, plus the offset
    CHECK(driver->get_target_position() == 200.0);
    driver->set_reverse(false);
    driver->move_mechanical(100.0);
    CHECK(driver->get_target_position() == 40.0);
}

TEST_CASE("ZWO CAA Rotator Driver - a removal names a rotator with no serial by its id and logs its last angle",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    sdk.serial = "";
    sdk.degree = 123.0;
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 123.0);
    Messages log;
    sdk.remove();
    clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(driver->get_link_fault().rfind("ZWO CAA id 7 was removed from USB", 0) == 0);
    CHECK(log.any_contains("last angle 123"));
}

TEST_CASE("ZWO CAA Rotator Driver - a serial with control characters reaches the loss reason printable",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    sdk.serial = std::string("CAA\x01 1");
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    sdk.remove();
    clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(driver->get_link_fault().rfind("ZWO CAA CAA? 1 was removed from USB", 0) == 0);
}

TEST_CASE("ZWO CAA Rotator Driver - a rebind that finds only another rotator says how many it found",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->set_connected(false);
    sdk.serial = "CAA-SN-9";
    CHECK(connect_error(*driver).find("ZWO CAA CAA-SN-1 not attached (1 found)") != std::string::npos);
}

TEST_CASE("ZWO CAA Rotator Driver - an index binding with no rotator attached is NotConnected",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeCAA sdk;
    sdk.remove();
    auto driver = zwo::create_zwo_caa_rotator_by_index(0, 0, sdk, clock);
    int code = 0;
    CHECK(connect_error(*driver, &code) == "No ZWO CAA rotators detected");
    CHECK(code == AlpacaError::NotConnected);
}

TEST_CASE("ZWO CAA Rotator Driver - a reconnect never closes another holder's open",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    sdk.degree = 42.0;
    auto first = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    auto second = zwo::create_zwo_caa_rotator(1, sdk.id, sdk, clock);
    first->set_connected(true);
    second->set_connected(true);
    second->set_connected(false);
    second->set_connected(true);
    clock.advance(kPastTtl);
    CHECK(first->get_position() == 42.0);
    CHECK(first->get_connected());
}

TEST_CASE("ZWO CAA Rotator Driver - the rotation limit comes from the reported max degree, else the info, else before",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    {
        sdk.max_degree = 300.0;  // CAA_INFO says 300, CAAGetMaxDegree 0: the info stands
        sdk.reported_max_degree = 0.0;
        auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
        driver->set_connected(true);
        require_alpaca_error([&] { driver->move_mechanical(330.0); }, AlpacaError::InvalidValue);
        driver->move_mechanical(290.0);
        CHECK(sdk.last_move_mechanical == 290.0);
    }
    {
        sdk.reported_max_degree.reset();
        sdk.max_degree = 180.0;
        auto driver = zwo::create_zwo_caa_rotator(2, sdk.id, sdk, clock);
        driver->set_connected(true);
        driver->set_connected(false);
        sdk.max_degree = 0.0;  // neither reports one on the reconnect: the 180 from before stands
        driver->set_connected(true);
        require_alpaca_error([&] { driver->move_mechanical(200.0); }, AlpacaError::InvalidValue);
        driver->move_mechanical(170.0);
        CHECK(sdk.last_move_mechanical == 170.0);
    }
}

TEST_CASE("ZWO CAA Rotator Driver - the connect warns of a missing serial only",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    {
        Messages log;
        FakeCAA sdk;
        auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
        driver->set_connected(true);
        CHECK_FALSE(log.any_contains("CAA serial number unavailable"));
    }
    {
        Messages log;
        FakeCAA sdk;
        sdk.serial = "";
        auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
        driver->set_connected(true);
        CHECK(log.any_contains("CAA serial number unavailable"));
    }
}

TEST_CASE("ZWO CAA Rotator Driver - with no stored ID a connect reads the offset where its own ID saved it",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    {
        FakeCAA sdk;
        sdk.serial = "";
        sdk.degree = 10.0;
        REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save("ZWO_CAA_ID_7", 25.0));
        auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
        driver->set_connected(true);
        CHECK(driver->get_position() == 35.0);
    }
    {
        FakeCAA sdk;
        sdk.degree = 10.0;
        REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save("ZWO_CAA_SN_CAA-SN-1", 15.0));
        auto driver = zwo::create_zwo_caa_rotator(1, sdk.id, sdk, clock);
        driver->set_connected(true);
        CHECK(driver->get_position() == 25.0);
        CHECK(alpacacore::util::RotatorSyncOffsetStore::load("ZWO_CAA_SN_CAA-SN-1") == 15.0);  // left where it is
    }
}

TEST_CASE("ZWO CAA Rotator Driver - destroying a driver after an async Connect joins its connection thread",
          "[zwo][mutation][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeTaskClock clock;
    FakeCAA sdk;
    auto driver = zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    connect_async_and_wait(*driver);
    driver.reset();
    CHECK(sdk.close_calls == 1);
}
