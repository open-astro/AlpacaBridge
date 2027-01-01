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
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/unique_id.h>
#include <alpacacore/vendor/zwo/zwo_caa_sdk.h>
#include <alpacacore/vendor/zwo/zwo_rotator_driver.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <thread>
#include <typeinfo>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_caa_sdk.h"
#include "foreign_driver_stubs.h"
#include "getter_stall_probe.h"
#include "rotator_sync_offset_test_dir.h"

namespace {

using alpacacore::test::require_alpaca_error;

using FakeCAASDK = alpacacore::test::FakeZWOCAASDK;

}  // namespace

TEST_CASE("ZWO CAA Rotator Driver - Defaults", "[zwo][rotator][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Rotator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "ZWO CAA");
    CHECK(driver->get_can_reverse() == true);
}

TEST_CASE("ZWO CAA Rotator Driver - Disconnected Behavior", "[zwo][rotator][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(1, 0);

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_supported_actions().empty());

    // Platform 7 DeviceState: while disconnected the operational getters throw
    // and are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list; the old non-compliant "Connected"
    // entry is gone.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);

    require_alpaca_error([&]() { driver->get_reverse(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_reverse(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_mechanical_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_target_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_target_position(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move_mechanical(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->sync(10.0); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("ZWO CAA Rotator Driver - Device metadata", "[zwo][rotator][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "ZWO CAA Rotator Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore ZWO CAA Rotator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "ZWO_CAA_3");
}

TEST_CASE("ZWO CAA Rotator Driver - Device Number Assignment", "[zwo][rotator][unit]") {
    auto driver0 = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(0, 0);
    auto driver1 = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(1, 0);
    auto driver5 = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(5, 0);

    CHECK(driver0->get_device_number() == 0);
    CHECK(driver1->get_device_number() == 1);
    CHECK(driver5->get_device_number() == 5);
}

TEST_CASE("ZWO CAA Rotator Driver - Unique IDs", "[zwo][rotator][unit]") {
    auto driver0 = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(0, 0);
    auto driver1 = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(1, 0);

    CHECK(driver0->get_unique_id() != driver1->get_unique_id());
}

// Falsified by: zwo_rotator_driver.cpp get_step_size() dropping its
// ensure_connected() call, which would throw PropertyNotImplemented while
// disconnected instead of NotConnected. (Only the disconnected half is pinned
// here; the PropertyNotImplemented-when-connected half has no case.)
TEST_CASE("ZWO CAA Rotator Driver - StepSize checks the connection first", "[zwo][rotator][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(0, 0);
    require_alpaca_error([&]() { (void)driver->get_step_size(); }, alpacacore::AlpacaError::NotConnected);
}

// Falsified by: zwo_rotator_driver.cpp set_connected() dropping the
// RotatorSyncOffsetStore::load() after the serial is read (Position reads 10
// after the reconnect and in the new instance instead of 30).
TEST_CASE("ZWO CAA Rotator Driver - Sync offset survives reconnect and a new instance",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;

    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    CHECK(driver->get_position() == 10.0);
    driver->sync(30.0);
    CHECK(driver->get_position() == 30.0);

    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_position() == 30.0);

    auto second = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(1, 0, sdk);
    second->set_connected(true);
    CHECK(second->get_position() == 30.0);
    CHECK(second->get_mechanical_position() == 10.0);
}

// Falsified by: zwo_rotator_driver.cpp unique_id_for() skipping its serial
// branch (a second rotator with another serial inherits the stored 30).
TEST_CASE("ZWO CAA Rotator Driver - Sync offset is keyed by serial number", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    driver->sync(30.0);
    driver->set_connected(false);

    sdk.serial = "CAA-SN-2";
    auto other = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    other->set_connected(true);
    CHECK(other->get_position() == 10.0);
}

// Decision 0008 (#1473): a Sync that cannot store its offset fails and keeps the old one.
TEST_CASE("ZWO CAA Rotator Driver - Sync that cannot save throws and keeps the offset",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    driver->sync(30.0);
    REQUIRE(driver->get_position() == 30.0);

    const auto blocker = dir.file().parent_path().parent_path() / "blocker";
    { std::ofstream(blocker) << "x"; }
    alpacacore::util::RotatorSyncOffsetStore::set_default_path((blocker / "offsets.json").string());
    require_alpaca_error([&] { driver->sync(50.0); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_position() == 30.0);
}

// Decision 0018 (#1471): the serial-keyed offset moves to the assigned GUID at connect,
// which is the first moment the serial (and so the old key) is known.
TEST_CASE("ZWO CAA Rotator Driver - Connect adopts the offset saved under the serial-based ID",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    std::string legacy;
    {
        auto before_upgrade = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
        before_upgrade->set_connected(true);
        legacy = before_upgrade->get_unique_id();  // serial-based once connected
        before_upgrade->sync(30.0);
        before_upgrade->set_connected(false);
    }
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::load(legacy) == 20.0);  // offset = 30 - mechanical 10
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    const std::string guid = alpacacore::util::generate_unique_id();
    driver->assign_unique_id(guid);
    driver->set_connected(true);
    CHECK(driver->get_position() == 30.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(guid) == 20.0);
    // Sync now saves under the GUID.
    driver->sync(45.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(guid) == 35.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(legacy) == 0.0);
}

// A CAA without a serial saved its offset under an SDK-ID key, which names a
// slot, not a body. Only the router's call at the start that gives the stored
// entry its first GUID moves it; a connect never does, so a rotator added later
// cannot inherit it (decision 0018).
TEST_CASE("ZWO CAA Rotator Driver - Connect does not adopt an offset saved under an ID-based key",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    sdk.serial.clear();
    const std::string legacy = "ZWO_CAA_ID_" + std::to_string(sdk.id);
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save(legacy, 20.0));
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    const std::string guid = alpacacore::util::generate_unique_id();
    driver->assign_unique_id(guid);
    driver->set_connected(true);
    CHECK(driver->get_position() == 10.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(guid) == 0.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(legacy) == 20.0);
}

TEST_CASE("ZWO CAA Rotator Driver - adopt_legacy_state moves an offset saved under an ID-based key",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    sdk.serial.clear();
    const std::string legacy = "ZWO_CAA_ID_" + std::to_string(sdk.id);
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save(legacy, 20.0));
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    const std::string guid = alpacacore::util::generate_unique_id();
    driver->assign_unique_id(guid);
    driver->adopt_legacy_state();
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(guid) == 20.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(legacy) == 0.0);
    driver->set_connected(true);
    CHECK(driver->get_position() == 30.0);
}

// A client may connect before the router's upgrade-start adopt runs; the adopt
// then refreshes Position, not only the file (review of #1493).
TEST_CASE("ZWO CAA Rotator Driver - adopt_legacy_state while connected refreshes Position",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    sdk.serial.clear();
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save("ZWO_CAA_ID_" + std::to_string(sdk.id), 20.0));
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->assign_unique_id(alpacacore::util::generate_unique_id());
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 10.0);
    driver->adopt_legacy_state();
    CHECK(driver->get_position() == 30.0);
}

// Falsified by: zwo_rotator_driver.cpp get_mechanical_position() dropping the
// 360 - degree inversion for Reverse (reads 100 instead of 260).
TEST_CASE("ZWO CAA Rotator Driver - Reverse un-applies the SDK inversion", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 100.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(driver->get_reverse() == false);
    CHECK(driver->get_mechanical_position() == 100.0);
    driver->set_reverse(true);
    CHECK(sdk.reverse == true);
    CHECK(driver->get_reverse() == true);
    CHECK(driver->get_mechanical_position() == 260.0);
}

// Falsified by: zwo_rotator_driver.cpp move_absolute() passing the logical
// target to the SDK instead of to_mechanical_angle(target) (SDK sees 50, not 30).
TEST_CASE("ZWO CAA Rotator Driver - Move applies the Sync offset", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    driver->sync(30.0);  // offset 20

    driver->move_absolute(50.0);
    CHECK(sdk.last_move_absolute == 30.0);
    CHECK(driver->get_target_position() == 50.0);
    CHECK(driver->get_position() == 50.0);

    driver->move(10.0);  // relative to Position 50
    CHECK(sdk.last_move_absolute == 40.0);
    CHECK(driver->get_target_position() == 60.0);

    driver->move_absolute(370.0);  // wraps at 360
    CHECK(driver->get_target_position() == 10.0);
    require_alpaca_error([&]() { driver->move_absolute(std::nan("")); }, alpacacore::AlpacaError::InvalidValue);
}

// ASCOM Rotator: 0 <= x < 360, whatever the rotator's limit. A target a hair below zero must not round up to exactly
// 360.
TEST_CASE("ZWO CAA Rotator Driver - A tiny negative target stays below the wrap", "[zwo][rotator][unit][fake-sdk]") {
    for (const double limit : {360.0, 270.0}) {
        alpacacore::test::TempSyncOffsetDir dir;
        FakeCAASDK sdk;
        sdk.max_degree = limit;
        auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
        driver->set_connected(true);

        driver->set_target_position(-1e-15);
        CHECK(driver->get_target_position() < 360.0);
        CHECK(driver->get_target_position() >= 0.0);
    }
}

// Issue #3913: angles wrapped modulo the limit, so on a rotator with a 270 degree limit MoveAbsolute(300) turned it to
// 30 and reported success.
namespace {
struct LimitedCaa {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    std::unique_ptr<alpacacore::RotatorDriver> driver;

    explicit LimitedCaa(double at = 10.0, bool reversed = false) {
        sdk.max_degree = 270.0;
        sdk.degree = at;
        sdk.reverse = reversed;
        driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
        driver->set_connected(true);
        driver->set_target_position(5.0);
    }

    // InvalidValue, no SDK move, and TargetPosition still the value from before.
    void require_refused(const std::function<void()>& move) {
        const int moves = sdk.move_calls;
        const double target = driver->get_target_position();
        require_alpaca_error(move, alpacacore::AlpacaError::InvalidValue);
        CHECK(sdk.move_calls == moves);
        CHECK(driver->get_target_position() == target);
        CHECK_FALSE(driver->get_is_moving());
    }
};
}  // namespace

// Falsified by: zwo_rotator_driver.cpp move_mechanical() dropping refuse_past_limit(), send_move_absolute() dropping
// its first refuse_past_limit(), or normalize_angle() wrapping modulo max_degree_ (300 turns the rotator to 30).
TEST_CASE("ZWO CAA Rotator Driver - a target past the rotator's limit is refused and nothing moves",
          "[zwo][rotator][unit][fake-sdk]") {
    LimitedCaa rig;
    rig.require_refused([&] { rig.driver->move_absolute(300.0); });
    rig.require_refused([&] { rig.driver->move_absolute(-60.0); });
    rig.require_refused([&] { rig.driver->move_mechanical(300.0); });
    rig.require_refused([&] { rig.driver->move_mechanical(660.0); });
    rig.require_refused([&] { rig.driver->move(-20.0); });  // from 10, across 0 into the range past the limit

    // The limit itself is reachable, and an angle past a turn still wraps modulo 360.
    rig.driver->move_absolute(270.0);
    CHECK(rig.sdk.last_move_absolute == 270.0);
    CHECK(rig.driver->get_target_position() == 270.0);
    rig.driver->move_absolute(400.0);
    CHECK(rig.sdk.last_move_absolute == 40.0);
    rig.driver->move_mechanical(-100.0);
    CHECK(rig.sdk.last_move_mechanical == 260.0);
}

// Falsified by: zwo_rotator_driver.cpp send_move_absolute() checking the Position asked for instead of the angle less
// the Sync offset (300 is refused, 200 is sent), or normalize_angle() wrapping modulo max_degree_ (Position after the
// Sync reads 40).
TEST_CASE("ZWO CAA Rotator Driver - after a Sync the limit is on the mechanical angle, not on Position",
          "[zwo][rotator][unit][fake-sdk]") {
    LimitedCaa rig;
    rig.driver->sync(310.0);  // moves nothing; offset 300
    CHECK(rig.sdk.move_calls == 0);
    CHECK(rig.driver->get_position() == 310.0);
    CHECK(rig.driver->get_mechanical_position() == 10.0);

    rig.driver->move_absolute(300.0);  // mechanical 0
    CHECK(rig.sdk.last_move_absolute == 0.0);
    CHECK(rig.driver->get_position() == 300.0);
    rig.require_refused([&] { rig.driver->move_absolute(240.0); });  // mechanical 300
}

// Falsified by: zwo_rotator_driver.cpp send_move_absolute() dropping its reversed refuse_past_limit() (60 is sent,
// which is mechanical 300).
TEST_CASE("ZWO CAA Rotator Driver - with Reverse on a target past the limit is refused in either frame",
          "[zwo][rotator][unit][fake-sdk]") {
    LimitedCaa rig(200.0, true);
    CHECK(rig.driver->get_mechanical_position() == 160.0);
    rig.require_refused([&] { rig.driver->move_absolute(60.0); });   // mechanical 300
    rig.require_refused([&] { rig.driver->move_absolute(300.0); });  // mechanical 60, but the SDK is sent 300
    rig.require_refused([&] { rig.driver->move_mechanical(300.0); });
    rig.require_refused([&] { rig.driver->move(-140.0); });

    rig.driver->move_absolute(100.0);  // mechanical 260
    CHECK(rig.sdk.last_move_absolute == 100.0);
    rig.driver->move_mechanical(250.0);
    CHECK(rig.sdk.last_move_mechanical == 250.0);
    CHECK(rig.driver->get_target_position() == 110.0);

    rig.driver->set_reverse(false);  // the SDK now reads the same angle as mechanical
    rig.driver->move_absolute(60.0);
    CHECK(rig.sdk.last_move_absolute == 60.0);
}

// Falsified by: zwo_rotator_driver.cpp set_connected() dropping the
// close_rotator_link() in its catch(...) (open_calls 1, close_calls 0).
TEST_CASE("ZWO CAA Rotator Driver - Failed connect closes the handle", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.fail_info = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected() == false);
    CHECK(sdk.open_calls == 1);
    CHECK(sdk.close_calls == 1);
}

// open-astro#294: DeviceState and the position getters used to round-trip the
// device once per property. One refill now serves them all for a short TTL.
namespace {
void wait_past_status_ttl() { std::this_thread::sleep_for(std::chrono::milliseconds(150)); }
}  // namespace

// Falsified by: zwo_rotator_driver.cpp read_status() calling the SDK on every
// read instead of through status_cache_.get() (degree_calls 3, not 1).
TEST_CASE("ZWO CAA Rotator Driver - DeviceState is one device read, served from the TTL cache",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    sdk.motion_calls = sdk.degree_calls = sdk.reverse_calls = 0;

    CHECK(driver->get_device_state().size() == 4);  // IsMoving, MechanicalPosition, Position, TimeStamp
    CHECK(sdk.motion_calls == 1);
    CHECK(sdk.degree_calls == 1);
    CHECK(sdk.reverse_calls == 0);

    (void)driver->get_device_state();
    CHECK(sdk.degree_calls == 1);  // inside the TTL: no device I/O

    wait_past_status_ttl();
    (void)driver->get_device_state();
    CHECK(sdk.motion_calls == 2);
    CHECK(sdk.degree_calls == 2);
}

// Falsified by: zwo_rotator_driver.cpp get_reverse() calling sdk_.get_reverse()
// instead of returning reverse_ (reverse_calls 3, not 0).
TEST_CASE("ZWO CAA Rotator Driver - Reverse is read once at connect, not per getter",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.reverse = true;
    sdk.degree = 100.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    sdk.reverse_calls = 0;

    CHECK(driver->get_reverse() == true);
    CHECK(driver->get_mechanical_position() == 260.0);
    CHECK(driver->get_mechanical_position() == 260.0);
    CHECK(sdk.reverse_calls == 0);

    // Disconnect clears it; the reconnect reads the device again.
    driver->set_connected(false);
    sdk.reverse = false;
    driver->set_connected(true);
    CHECK(sdk.reverse_calls == 1);
    CHECK(driver->get_reverse() == false);
}

// Falsified by: zwo_rotator_driver.cpp move_absolute() dropping its
// status_cache_.invalidate() (Position keeps the pre-move 10 for a TTL).
TEST_CASE("ZWO CAA Rotator Driver - A move invalidates the cached frame", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(driver->get_position() == 10.0);
    driver->move_absolute(90.0);
    CHECK(driver->get_position() == 90.0);
}

// Falsified by: ttl_status_cache.h get() dropping its health_.faulted() throw
// (the third failure reports the raw SDK error, not "communications compromised").
TEST_CASE("ZWO CAA Rotator Driver - A dead link refuses reads instead of serving the cache",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    CHECK(driver->get_position() == 10.0);

    sdk.fail_reads = true;
    wait_past_status_ttl();
    for (int i = 0; i < 2; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    // Third consecutive failure latches the fault: the message names it.
    try {
        (void)driver->get_position();
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK(driver->get_connected() == true);
    CHECK(driver->get_device_state().empty());

    // Reverse is a writable setting held in memory: it refuses too while latched.
    try {
        (void)driver->get_reverse();
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }

    // Recovery needs no reconnect.
    sdk.fail_reads = false;
    CHECK(driver->get_position() == 10.0);
    CHECK(driver->get_reverse() == false);
}

// Falsified by: zwo_rotator_driver.cpp sync() dropping its pre-read
// status_cache_.invalidate() (the offset is taken against the cached 10, giving 40).
TEST_CASE("ZWO CAA Rotator Driver - Sync takes its offset from the live angle", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    CHECK(driver->get_position() == 10.0);
    sdk.degree = 50.0;
    driver->sync(0.0);
    wait_past_status_ttl();  // the offset must hold against the live angle, not the cached frame
    CHECK(driver->get_position() == 0.0);
}

// Falsified by: zwo_rotator_driver.cpp set_reverse() dropping its
// status_cache_.invalidate() (Position keeps the pre-reverse 10).
TEST_CASE("ZWO CAA Rotator Driver - Reverse change drops the cached frame", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    CHECK(driver->get_position() == 10.0);
    sdk.degree = 350.0;
    driver->set_reverse(true);
    CHECK(driver->get_position() == 350.0);
}

// Falsified by: zwo_rotator_driver.cpp move() dropping its pre-read
// status_cache_.invalidate() (the target is built from the cached 10, giving 20).
TEST_CASE("ZWO CAA Rotator Driver - Relative move starts from the live angle", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    CHECK(driver->get_position() == 10.0);
    sdk.degree = 50.0;
    driver->move(10.0);
    CHECK(sdk.last_move_absolute == 60.0);
}

// Falsified by: zwo_rotator_driver.cpp halt() dropping its
// status_cache_.invalidate() (IsMoving keeps answering true for a TTL).
TEST_CASE("ZWO CAA Rotator Driver - Halt drops the cached frame", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.moving = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(driver->get_is_moving() == true);
    driver->halt();
    CHECK(driver->get_is_moving() == false);
}

// Required case 7 (issue #1863). IsMoving is NotConnected while disconnected, false while idle, true as soon as
// MoveAbsolute returns while the unit reports motion (TargetPosition is then the target), and false after Halt;
// NotConnected again after a Disconnect. The fake task clock never ages the 100 ms status frame, so only the
// driver's own invalidation lets a read see a new state.
TEST_CASE("ZWO CAA Rotator Driver - State machine", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    require_alpaca_error([&] { (void)driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(true);
    CHECK_FALSE(driver->get_is_moving());
    CHECK(driver->get_position() == 10.0);

    sdk.moving = true;  // the fake settles a move at once; the unit reports the motion it is still making
    driver->move_absolute(90.0);
    CHECK(driver->get_is_moving());
    CHECK(driver->get_target_position() == 90.0);

    driver->halt();
    CHECK_FALSE(sdk.moving.load());
    CHECK_FALSE(driver->get_is_moving());

    driver->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
}

// The fake's scripted move (the ConformU host sets moving_reads, conformu_rotator_factories.h): IsMoving stays true
// for that many status reads after a move of any kind, then the unit has arrived; Halt ends the window.
// Falsified by: fake_zwo_caa_sdk.h get_motion_status() dropping its moving_left_ decrement (IsMoving never ends), or
// move_mechanical() dropping its moving_left_ = moving_reads (a mechanical move reports not moving).
TEST_CASE("FakeZWOCAASDK - moving_reads holds IsMoving for N status reads", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeTaskClock clock;
    FakeCAASDK sdk;
    sdk.moving_reads = 2;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_is_moving());

    driver->move_absolute(90.0);
    CHECK(driver->get_is_moving());  // read 1
    clock.advance(std::chrono::milliseconds(150));
    CHECK(driver->get_is_moving());  // read 2
    clock.advance(std::chrono::milliseconds(150));
    CHECK_FALSE(driver->get_is_moving());  // the unit has arrived
    CHECK(driver->get_position() == 90.0);

    driver->move_absolute(10.0);
    CHECK(driver->get_is_moving());
    driver->halt();
    CHECK_FALSE(driver->get_is_moving());

    driver->move_mechanical(45.0);
    CHECK(driver->get_is_moving());
}

// Falsified by: zwo_rotator_driver.cpp move_mechanical() dropping its
// status_cache_.invalidate() (Position keeps the pre-move angle for a TTL).
TEST_CASE("ZWO CAA Rotator Driver - A mechanical move drops the cached frame", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(driver->get_position() == 10.0);
    driver->move_mechanical(120.0);
    CHECK(driver->get_position() == 120.0);
}

// Decision 0016: Name and UniqueID need no device access, so a connect that holds the SDK open must not park them.
// Falsified by: zwo_rotator_driver.cpp set_connected(true) holding mutex_ across open_rotator_link() (get_name() then
// waits the whole 300 ms open).
TEST_CASE("ZWO CAA Rotator Driver - Name and UniqueID answer while a connect holds the SDK open",
          "[zwo][rotator][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.open_delay = kHoldOpen;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);

    driver->connect();
    REQUIRE(wait_for_flag(sdk.open_entered));

    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held([&] { (void)driver->get_unique_id(); }));
    CHECK(driver->get_connecting());  // the open is still in flight, so the timings above are not vacuous

    REQUIRE(wait_until_connected(*driver));
    CHECK(driver->get_name() == "ZWO CAA");
    CHECK(driver->get_unique_id() == "ZWO_CAA_SN_CAA-SN-1");
    driver->set_connected(false);
}

// Falsified by: zwo_rotator_driver.cpp get_name() or get_unique_id() taking io_mutex_ (the identity read then waits
// the 300 ms status refill).
TEST_CASE("ZWO CAA Rotator Driver - Identity answers while a status read is in flight",
          "[zwo][rotator][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    sdk.read_delay = kHoldOpen;

    std::thread reader([&] {
        try {
            (void)driver->get_is_moving();
        } catch (const std::exception&) {
        }
    });
    REQUIRE(wait_for_flag(sdk.read_entered));

    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held([&] { (void)driver->get_unique_id(); }));
    CHECK(answers_while_held([&] { CHECK(driver->get_can_reverse()); }));
    CHECK(sdk.busy.load() > 0);  // the refill is still in flight

    reader.join();
    driver->set_connected(false);
}

// A disconnect must wait for the exchange in flight, never close the handle under it (the I/O lock).
// Falsified by: zwo_rotator_driver.cpp set_connected(false) calling close_rotator_link() without io_mutex_, or
// move_absolute()/move()/move_mechanical()/set_reverse()/halt() reading the id and then calling the SDK without
// it (closed_while_busy is set; one section per write).
TEST_CASE("ZWO CAA Rotator Driver - A disconnect waits for the exchange in flight instead of closing under it",
          "[zwo][rotator][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);

    std::thread worker;
    SECTION("a status read") {
        sdk.read_delay = kHoldOpen;
        worker = std::thread([&] {
            try {
                (void)driver->get_is_moving();
            } catch (const std::exception&) {
            }
        });
        REQUIRE(wait_for_flag(sdk.read_entered));
    }
    SECTION("a move") {
        sdk.move_delay = kHoldOpen;
        worker = std::thread([&] {
            try {
                driver->move_absolute(90.0);
            } catch (const std::exception&) {
            }
        });
        REQUIRE(wait_for_flag(sdk.move_entered));
    }
    SECTION("a mechanical move") {
        sdk.move_delay = kHoldOpen;
        worker = std::thread([&] {
            try {
                driver->move_mechanical(90.0);
            } catch (const std::exception&) {
            }
        });
        REQUIRE(wait_for_flag(sdk.move_entered));
    }
    SECTION("a relative move") {
        sdk.move_delay = kHoldOpen;
        worker = std::thread([&] {
            try {
                driver->move(45.0);
            } catch (const std::exception&) {
            }
        });
        REQUIRE(wait_for_flag(sdk.move_entered));
    }
    SECTION("a reverse write") {
        sdk.move_delay = kHoldOpen;
        worker = std::thread([&] {
            try {
                driver->set_reverse(true);
            } catch (const std::exception&) {
            }
        });
        REQUIRE(wait_for_flag(sdk.move_entered));
    }
    SECTION("a halt") {
        sdk.move_delay = kHoldOpen;
        worker = std::thread([&] {
            try {
                driver->halt();
            } catch (const std::exception&) {
            }
        });
        REQUIRE(wait_for_flag(sdk.move_entered));
    }

    CHECK(timed([&] { driver->set_connected(false); }) < std::chrono::seconds(5));
    worker.join();
    CHECK_FALSE(sdk.closed_while_busy.load());
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.close_calls == 1);
}

// A disconnect that wins the I/O lock while status reads queue behind a write is not a link failure: every reader
// gets NotConnected, none the "communications compromised" fault that three counted failures would latch.
// Falsified by: zwo_rotator_driver.cpp read_status() throwing NotConnected inside the cache refill instead of returning
// the closed frame (the third queued reader then gets DriverException "communications compromised").
TEST_CASE("ZWO CAA Rotator Driver - A disconnect during queued status reads is not a link failure",
          "[zwo][rotator][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);

    sdk.move_delay = kHoldOpen;
    std::thread mover([&] {
        try {
            driver->move_absolute(90.0);
        } catch (const std::exception&) {
        }
    });
    REQUIRE(wait_for_flag(sdk.move_entered));

    constexpr int kReaders = 8;
    std::atomic<int> not_connected{0};
    std::atomic<int> other{0};
    std::vector<std::thread> readers;
    for (int i = 0; i < kReaders; ++i) {
        readers.emplace_back([&] {
            try {
                (void)driver->get_is_moving();
                ++other;
            } catch (const alpacacore::AlpacaException& e) {
                (e.error_code() == alpacacore::AlpacaError::NotConnected ? not_connected : other)++;
            } catch (const std::exception&) {
                ++other;
            }
        });
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // every reader is parked on the write
    driver->set_connected(false);
    mover.join();
    for (auto& reader : readers) {
        reader.join();
    }

    CHECK(other.load() == 0);
    CHECK(not_connected.load() == kReaders);
}

// Falsified by: the CAA driver dropping the firmware clear at Disconnect (the post-disconnect nullopt), reading the
// firmware from the SDK per hook call (the firmware_calls count), or dropping the serial reset at Disconnect (the id
// assertions).
TEST_CASE("ZWO CAA Rotator Driver - Firmware is read once at connect and cleared at disconnect",
          "[zwo][rotator][unit][fake-sdk]") {
    FakeCAASDK sdk;
    sdk.firmware = "2.3.4";
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(0, 0, sdk);
    CHECK_FALSE(driver->get_device_firmware().has_value());
    driver->set_connected(true);
    CHECK(driver->get_unique_id().find("_SN_") != std::string::npos);  // serial read at connect
    CHECK(sdk.firmware_calls == 1);
    for (int i = 0; i < 3; ++i) {
        CHECK(driver->get_device_firmware() == std::optional<std::string>("2.3.4"));
    }
    CHECK(sdk.firmware_calls == 1);  // the hook made no SDK call
    driver->set_connected(false);
    CHECK_FALSE(driver->get_device_firmware().has_value());
    // The rest of the Disconnect reset still runs: the serial is dropped, so the id falls back to the unit id.
    CHECK(driver->get_unique_id().find("_SN_") == std::string::npos);
}

// Falsified by: the CAA driver's connect letting a failed firmware read propagate (the connect then throws), or
// reporting an empty string as a firmware.
TEST_CASE("ZWO CAA Rotator Driver - A failed or empty firmware read does not fail the connect",
          "[zwo][rotator][unit][fake-sdk]") {
    FakeCAASDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    sdk.fail_firmware = true;
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    driver->set_connected(false);

    sdk.fail_firmware = false;
    sdk.firmware.clear();
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    driver->set_connected(false);
}

// Decision 0016 rule 3: only a finished connect reports a firmware.
// Falsified by: the CAA driver publishing firmware_ before its info read (the failed connect then reports 2.3.4),
// or not clearing firmware_ at the start of a connect (the failed reconnect after a lost link keeps the old
// session's 2.3.4).
TEST_CASE("ZWO CAA Rotator Driver - A connect that fails after the firmware read reports no firmware",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeCAASDK sdk;
    sdk.firmware = "2.3.4";
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    sdk.fail_info = true;
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(sdk.firmware_calls == 1);  // the firmware read answered before the info read failed
    CHECK_FALSE(driver->get_device_firmware().has_value());

    sdk.fail_info = false;
    driver->set_connected(true);
    REQUIRE(driver->get_device_firmware() == std::optional<std::string>("2.3.4"));
    sdk.remove();  // a lost link keeps the cache until the next Connect or Disconnect
    clock.advance(std::chrono::milliseconds(150));
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

// Decision 0016. Falsified by: get_device_firmware() in the CAA driver taking io_mutex_ or mutex_-then-I/O (the
// hook then waits the whole 300 ms status read).
TEST_CASE("ZWO CAA Rotator Driver - Firmware answers while a status read is in flight",
          "[zwo][rotator][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    FakeCAASDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    sdk.read_delay = kHoldOpen;
    std::thread reader([&] {
        try {
            (void)driver->get_is_moving();
        } catch (const std::exception&) {
        }
    });
    REQUIRE(wait_for_flag(sdk.read_entered));
    CHECK(answers_while_held([&] { CHECK(driver->get_device_firmware().has_value()); }));
    reader.join();
    driver->set_connected(false);
}

// Issue #3922: MechanicalPosition paired an angle read before a Reverse change with the new direction.
// Falsified by: zwo_rotator_driver.cpp get_mechanical_position() reading reverse_ instead of the frame's own direction
// (260 for an angle read as 100 with Reverse off).
TEST_CASE("ZWO CAA Rotator Driver - an angle keeps the direction it was read in", "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 100.0;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_mechanical_position() == 100.0);  // the frame the getter below is served
    double during = -1.0;
    alpacacore::vendor::zwo::seams_for_testing(*driver).reverse_before_invalidate.set(
        [&] { during = driver->get_mechanical_position(); });
    driver->set_reverse(true);
    CHECK(during == 100.0);
    CHECK(driver->get_mechanical_position() == 260.0);  // a fresh frame, read in the new direction
}

// Issue #3922: a Disconnect clears Reverse while a status read is still on the wire. That read keeps its direction.
// Falsified by: zwo_rotator_driver.cpp fetch_status() reading reverse_ after the SDK calls (100 for a reversed 100).
TEST_CASE("ZWO CAA Rotator Driver - an angle read during a Disconnect keeps its direction",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 100.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(0, 0, sdk);
    driver->set_connected(true);
    driver->set_reverse(true);
    const std::string connected_id = driver->get_unique_id();
    sdk.read_entered = false;
    sdk.read_delay = alpacacore::test::kHoldOpen;
    double angle = -1.0;
    std::thread reader([&] {
        try {
            angle = driver->get_mechanical_position();
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): angle stays -1 and the check fails
        }
    });
    const bool reading = alpacacore::test::wait_for_flag(sdk.read_entered);
    std::thread disconnect([&] { driver->set_connected(false); });
    // The serial goes in the same section as Reverse. The Disconnect then waits for the read.
    const bool cleared = alpacacore::test::wait_until([&] { return driver->get_unique_id() != connected_id; });
    const bool in_flight = sdk.busy.load() > 0;
    reader.join();
    disconnect.join();
    REQUIRE(reading);
    REQUIRE(cleared);
    REQUIRE(in_flight);
    CHECK(angle == 260.0);
}

// Issue #3922: a Halt could stop the CAA ahead of a move that was still waiting, and the rotator then turned.
// Falsified by: zwo_rotator_driver.cpp send_move_absolute() or move_mechanical() dropping refuse_cancelled_move(),
// initiate_move() reading the generation after initiator_mutex_, or halt() or set_connected() not counting it up.
TEST_CASE("ZWO CAA Rotator Driver - a Halt or a Disconnect cancels a move that was not sent yet",
          "[zwo][rotator][unit][fake-sdk][halt-race]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    auto& seams = alpacacore::vendor::zwo::seams_for_testing(*driver);
    const std::vector<std::function<void()>> moves{[&] { driver->move(20.0); }, [&] { driver->move_absolute(90.0); },
                                                   [&] { driver->move_mechanical(90.0); }};
    const std::size_t which = GENERATE(0U, 1U, 2U);
    CAPTURE(which);
    SECTION("Halt while the move waits for a Sync or another move") {
        seams.move_before_lock.set([&] { driver->halt(); });
        require_alpaca_error(moves[which], alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("Halt after the angle was worked out") {
        seams.move_before_send.set([&] { driver->halt(); });
        require_alpaca_error(moves[which], alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("Disconnect") {
        seams.move_before_send.set([&] { driver->set_connected(false); });
        require_alpaca_error(moves[which], alpacacore::AlpacaError::NotConnected);
    }
    SECTION("Disconnect and Connect") {
        seams.move_before_send.set([&] {
            driver->set_connected(false);
            driver->set_connected(true);
        });
        require_alpaca_error(moves[which], alpacacore::AlpacaError::InvalidOperation);
    }
    CHECK(sdk.move_calls == 0);

    seams.move_before_lock.set({});
    seams.move_before_send.set({});
    if (!driver->get_connected()) driver->set_connected(true);
    CHECK(driver->get_target_position() == 0.0);
    moves[which]();  // the next move is not affected
    CHECK(sdk.move_calls == 1);
}

// Issue #3922: Sync and the relative move read the angle and applied the offset in separate steps.
// Falsified by: zwo_rotator_driver.cpp set_reverse(), sync() or initiate_move() not taking initiator_mutex_ (the other
// call returns inside the hook).
TEST_CASE("ZWO CAA Rotator Driver - a Sync, a Reverse change and a move run one at a time",
          "[zwo][rotator][unit][fake-sdk][frame-lock]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    sdk.degree = 10.0;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    auto& seams = alpacacore::vendor::zwo::seams_for_testing(*driver);
    std::future<void> other;
    bool early = false;
    const auto during = [&](std::function<void()> call) {
        return [&, call = std::move(call)] {
            other = std::async(std::launch::async, call);
            early = other.wait_for(std::chrono::milliseconds(150)) == std::future_status::ready;
        };
    };
    double degree = 10.0;
    double position = 50.0;
    SECTION("Reverse during a Sync") {
        seams.sync_before_apply.set(during([&] { driver->set_reverse(true); }));
        driver->sync(50.0);
    }
    SECTION("a move during a Sync") {
        seams.sync_before_apply.set(during([&] { driver->move_absolute(60.0); }));
        driver->sync(50.0);  // offset 40
        degree = 20.0;
        position = 60.0;
    }
    SECTION("a Sync during a relative move") {
        seams.move_before_send.set(during([&] { driver->sync(100.0); }));
        driver->move(5.0);
        degree = 15.0;
        position = 100.0;
    }
    REQUIRE(other.valid());
    other.get();
    CHECK_FALSE(early);
    CHECK(sdk.degree == degree);
    CHECK(driver->get_position() == position);
}

// Falsified by: zwo_rotator_driver.cpp halt() taking initiator_mutex_ (it returns only once the Sync has ended).
TEST_CASE("ZWO CAA Rotator Driver - Halt does not wait for a Sync", "[zwo][rotator][unit][fake-sdk][frame-lock]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeCAASDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->set_connected(true);
    std::future<void> halt;
    bool returned = false;
    alpacacore::vendor::zwo::seams_for_testing(*driver).sync_before_apply.set([&] {
        halt = std::async(std::launch::async, [&] { driver->halt(); });
        returned = halt.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    });
    driver->sync(50.0);
    halt.get();
    CHECK(returned);
    CHECK(driver->get_position() == 50.0);
}

// Falsified by: zwo_rotator_driver.cpp seams_for_testing() casting without a check.
TEST_CASE("ZWO CAA Rotator Driver - the test seams refuse another vendor's rotator", "[zwo][rotator][unit]") {
    alpacacore::test::ForeignRotator other;
    CHECK_THROWS_AS(alpacacore::vendor::zwo::seams_for_testing(other), std::bad_cast);
}

// #3922: the frame is younger than its lifetime and from before the command, so it must not answer after one whose
// reply was lost.
TEST_CASE("ZWO CAA Rotator Driver - a move or a Halt whose reply is lost drops the cached frame",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeCAASDK sdk;
    sdk.moving_reads = 1;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    REQUIRE_FALSE(driver->get_is_moving());
    bool moving_after = true;
    std::function<void()> command;
    SECTION("MoveAbsolute") {
        command = [&] { driver->move_absolute(90.0); };
    }
    SECTION("MoveMechanical") {
        command = [&] { driver->move_mechanical(90.0); };
    }
    SECTION("Halt") {
        driver->move_absolute(90.0);
        REQUIRE(driver->get_is_moving());
        command = [&] { driver->halt(); };
        moving_after = false;
    }
    sdk.lose_command_reply = true;
    require_alpaca_error(command, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_is_moving() == moving_after);
    clock.advance(std::chrono::milliseconds(150));
    CHECK_FALSE(driver->get_is_moving());
}
