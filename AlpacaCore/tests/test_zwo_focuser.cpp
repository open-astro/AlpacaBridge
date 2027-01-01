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

#include <alpacacore/device_registry.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/zwo/zwo_focuser_driver.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_eaf_sdk.h"
#include "getter_stall_probe.h"

namespace {

// Every WARN logged while it lives; restores the previous sink on any exit.
struct WarnCapture {
    std::vector<std::string> messages;
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    WarnCapture() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) messages.emplace_back(message);
            });
    }
    ~WarnCapture() { alpacacore::logging::set_log_sink(previous); }
    WarnCapture(const WarnCapture&) = delete;
    WarnCapture& operator=(const WarnCapture&) = delete;
};

using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;

using FakeEAFSDK = alpacacore::test::FakeZWOEAFSDK;

// Ages a frame out of the 100 ms status TTL on the driver's fake task clock (decision 0005 rule 2: no real waits).
void wait_past_status_ttl(alpacacore::test::FakeTaskClock& clock) { clock.advance(std::chrono::milliseconds(150)); }

} // namespace

TEST_CASE("ZWO EAF Focuser Driver - Defaults", "[zwo][focuser][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "ZWO EAF");
}

TEST_CASE("ZWO EAF Focuser Driver - Disconnected Behavior", "[zwo][focuser][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(1, 0);

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_absolute() == true);
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::NotConnected);
    // open-astro#309: TempCompAvailable and TempComp are properties, so a
    // disconnected read refuses rather than answering. These used to assert
    // the value, which is what let the missing connection check survive.
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_supported_actions() == std::vector<std::string>{"SetZero"});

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

    require_alpaca_error([&]() { driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_step(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_increment(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(0); }, alpacacore::AlpacaError::NotConnected);

    // open-astro#309: the connection check precedes the not-implemented
    // answer, so a disconnected write refuses on connection grounds.
    require_alpaca_error([&]() { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->action("SetZero", ""); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->command_blind("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("ZWO EAF Focuser Driver - Device metadata", "[zwo][focuser][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "ZWO EAF Focuser Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore ZWO EAF Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "ZWO_EAF_3");
}

TEST_CASE("ZWO EAF Focuser Driver - Device Number Assignment", "[zwo][focuser][unit]") {
    auto driver0 = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(0, 0);
    auto driver1 = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(1, 0);
    auto driver5 = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(5, 0);

    CHECK(driver0->get_device_number() == 0);
    CHECK(driver1->get_device_number() == 1);
    CHECK(driver5->get_device_number() == 5);
}

TEST_CASE("ZWO EAF Focuser Driver - Unique IDs", "[zwo][focuser][unit]") {
    auto driver_a = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(0, 0);
    auto driver_b = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(1, 0);

    REQUIRE(!driver_a->get_unique_id().empty());
    REQUIRE(!driver_b->get_unique_id().empty());
    CHECK(driver_a->get_unique_id() != driver_b->get_unique_id());
}

// open-astro#294: DeviceState used to round-trip the device once per property.
// Falsified by: zwo_focuser_driver.cpp read_status() calling the SDK on every
// read instead of through status_cache_.get() (position_calls 2, not 1).
TEST_CASE("ZWO EAF Focuser Driver - DeviceState is one device read, served from the TTL cache",
          "[zwo][focuser][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);

    CHECK(driver->get_device_state().size() == 4);  // IsMoving, Position, Temperature, TimeStamp
    CHECK(sdk.moving_calls == 1);
    CHECK(sdk.position_calls == 1);
    CHECK(sdk.temperature_calls == 1);

    (void)driver->get_device_state();
    CHECK(driver->get_position() == 500);
    CHECK(sdk.position_calls == 1);  // inside the TTL: no device I/O

    wait_past_status_ttl(clock);
    (void)driver->get_device_state();
    CHECK(sdk.position_calls == 2);
}

// Decision 0024. EAF_INFO's name reads "EAF" on an EAFN too (rig 2026-11-11, SDK 1.8.1: EAFGetType answered "EAFN").
// Falsified by: zwo_focuser_driver.cpp get_name() returning focuser_info_.name ahead of model_.
TEST_CASE("ZWO EAF Focuser Driver - the Name is ZWO and the type read at connect", "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    CHECK(driver->get_name() == "ZWO EAF");
    SECTION("an EAFN") {
        driver->set_connected(true);
        CHECK(driver->get_name() == "ZWO EAFN");
    }
    SECTION("a unit whose type read fails is named from EAF_INFO") {
        sdk.fail_type = true;
        driver->set_connected(true);
        CHECK(driver->get_connected());
        CHECK(driver->get_name() == "ZWO EAF");
    }
    driver->set_connected(false);
}

// Falsified by: zwo_focuser_driver.cpp get_max_step() calling sdk_.get_max_step()
// instead of returning max_step_ (max_step_calls 3 after the reads, not 1).
TEST_CASE("ZWO EAF Focuser Driver - Static members are read at connect and reset on disconnect",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);
    CHECK(sdk.max_step_calls == 1);
    CHECK(sdk.step_range_calls == 1);

    for (int i = 0; i < 3; ++i) {
        CHECK(driver->get_max_step() == 60000);
        CHECK(driver->get_max_increment() == 1000);
        CHECK(driver->get_name() == "ZWO EAFN");
    }
    CHECK(sdk.max_step_calls == 1);
    CHECK(sdk.step_range_calls == 1);

    driver->set_connected(false);
    sdk.max_step = 30000;
    driver->set_connected(true);
    CHECK(driver->get_max_step() == 30000);
    CHECK(driver->get_max_increment() == 1000);
    CHECK(sdk.max_step_calls == 2);

    driver->move(100);
    driver->move(30001);  // clamped to the cached MaxStep (issue #2028)
    CHECK(sdk.position == 30000);
}

// Falsified by: zwo_focuser_driver.cpp move() dropping its
// status_cache_.invalidate() (Position keeps the pre-move 500 for a TTL).
TEST_CASE("ZWO EAF Focuser Driver - A move invalidates the cached frame", "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(driver->get_position() == 500);
    driver->move(900);
    CHECK(driver->get_position() == 900);
}

// Falsified by: ttl_status_cache.h get() dropping its health_.faulted() throw
// (the third failure reports the raw SDK error, not "communications compromised").
TEST_CASE("ZWO EAF Focuser Driver - A dead link refuses reads instead of serving the cache",
          "[zwo][focuser][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 500);

    sdk.fail_reads = true;
    wait_past_status_ttl(clock);
    for (int i = 0; i < 2; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    try {
        (void)driver->get_position();
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK(driver->get_connected() == true);
    CHECK(driver->get_device_state().empty());

    sdk.fail_reads = false;
    CHECK(driver->get_position() == 500);
}

// Falsified by: zwo_focuser_driver.cpp halt() dropping its
// status_cache_.invalidate() (IsMoving keeps answering true for a TTL).
TEST_CASE("ZWO EAF Focuser Driver - Halt drops the cached frame", "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.moving = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(driver->get_is_moving() == true);
    driver->halt();
    CHECK(driver->get_is_moving() == false);
}

// Required case 7 (issue #1863). IsMoving is NotConnected while disconnected, false while idle, true as soon as Move
// returns while the unit reports motion, and false after Halt; NotConnected again after a Disconnect. The fake task
// clock never ages the 100 ms status frame, so only the driver's own invalidation lets a read see a new state.
TEST_CASE("ZWO EAF Focuser Driver - State machine", "[zwo][focuser][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    require_alpaca_error([&] { (void)driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(true);
    CHECK_FALSE(driver->get_is_moving());
    CHECK(driver->get_position() == 500);

    sdk.moving = true;  // the fake settles a move at once; the unit reports the motion it is still making
    driver->move(900);
    CHECK(driver->get_is_moving());
    CHECK(driver->get_position() == 900);

    driver->halt();
    CHECK_FALSE(sdk.moving.load());
    CHECK_FALSE(driver->get_is_moving());

    driver->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ZWO EAF Focuser Driver - The SetZero action makes the current position 0 without moving",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    CHECK(driver->can_action("SetZero"));
    CHECK(driver->can_action("setzero"));
    driver->set_connected(true);
    CHECK(driver->get_position() == 500);  // cached frame: SetZero must drop it

    SECTION("an idle focuser is zeroed in place") {
        CHECK(driver->action("setZERO", "") == "");
        CHECK(sdk.reset_position_calls == 1);
        CHECK(sdk.last_move_id == -1);  // no move was sent
        CHECK(driver->get_position() == 0);
    }
    SECTION("a moving focuser is refused and keeps its position") {
        sdk.moving = true;
        require_alpaca_error([&]() { driver->action("SetZero", ""); }, alpacacore::AlpacaError::InvalidOperation);
        CHECK(sdk.reset_position_calls == 0);
        CHECK(sdk.position == 500);
    }
}

// Falsified by: zwo_focuser_driver.cpp read_status() letting the temperature
// failure escape the refill (Position stops answering) or dropping the SDK text.
TEST_CASE("ZWO EAF Focuser Driver - A temperature failure leaves Position answering",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.fail_temperature = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(driver->get_position() == 500);
    try {
        (void)driver->get_temperature();
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("temp sensor down") != std::string::npos);
    }
}

TEST_CASE("ZWO EAF Focuser Driver - A temperature error keeps its mapped code", "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.temperature_not_supported = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(driver->get_position() == 500);
    try {
        (void)driver->get_temperature();
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::NotImplemented);
    }
}

// Configured max step (open-astro#1152). The unit clamps moves at its stored max step
// silently, so the driver writes the configured value to the unit at connect.
// Falsified by: zwo_focuser_driver.cpp set_connected() skipping sdk.set_max_step()
// (max_step_calls stays 1 but get_max_step() reads 60000, not 40000).
TEST_CASE("ZWO EAF Focuser Driver - A configured max step that differs is written once and used",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;  // stored 60000, step range 1000... raised below so 40000 is in range
    sdk.step_range = 100000;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, 40000);
    driver->set_connected(true);

    CHECK(sdk.set_max_step_calls == 1);
    CHECK(sdk.last_set_max_step == 40000);
    CHECK(driver->get_max_step() == 40000);
    driver->move(40000);
    driver->move(40001);  // clamped to the configured MaxStep (issue #2028)
    CHECK(sdk.position == 40000);

    // A reconnect finds the unit already holding the value: no second write.
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(sdk.set_max_step_calls == 1);
    CHECK(driver->get_max_step() == 40000);
}

// Falsified by: zwo_focuser_driver.cpp set_connected() writing the configured
// value without comparing it to the stored one (set_max_step_calls 1, not 0).
TEST_CASE("ZWO EAF Focuser Driver - A configured max step equal to the stored one is not written",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.step_range = 100000;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, 60000);
    driver->set_connected(true);

    CHECK(sdk.set_max_step_calls == 0);
    CHECK(driver->get_max_step() == 60000);
}

// Falsified by: zwo_focuser_driver.cpp apply_configured_max_step() calling
// sdk.set_max_step(id, 64000) when no max step is configured (set_max_step_calls 1, not 0).
TEST_CASE("ZWO EAF Focuser Driver - Without a configured max step the stored value is left alone",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);

    CHECK(sdk.set_max_step_calls == 0);
    CHECK(driver->get_max_step() == 60000);
}

// Falsified by: zwo_focuser_driver.cpp set_connected() throwing on a stored max step
// of 0 again (the connect is refused instead of succeeding with MaxStep 0). Also covers the
// async LastConnectError path of the removed "stored-zero refusal reaches LastConnectError" case.
TEST_CASE("ZWO EAF Focuser Driver - A stored max step of 0 with none configured still connects",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.max_step = 0;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->connect();
    for (int i = 0; i < 400 && driver->get_connecting(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE_FALSE(driver->get_connecting());

    CHECK(driver->get_connected());
    CHECK(driver->get_last_connect_error().empty());
    CHECK(driver->get_max_step() == 0);
    CHECK(sdk.set_max_step_calls == 0);
    require_alpaca_error([&] { driver->move(0 + 1); }, alpacacore::AlpacaError::InvalidValue);
    // A Move to 0 is refused as well (#2028): the guard is the stored limit, not the position.
    require_alpaca_error([&] { driver->move(0); }, alpacacore::AlpacaError::InvalidValue);
}

// Falsified by: zwo_focuser_driver.cpp set_connected() skipping
// apply_configured_max_step() (MaxStep stays 0, set_max_step_calls 0).
TEST_CASE("ZWO EAF Focuser Driver - A configured max step repairs a stored max step of 0",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.max_step = 0;
    sdk.step_range = 100000;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, 50000);
    driver->set_connected(true);

    CHECK(driver->get_connected());
    CHECK(sdk.set_max_step_calls == 1);
    CHECK(driver->get_max_step() == 50000);
}

// Falsified by: zwo_focuser_driver.cpp apply_configured_max_step() throwing
// (or writing the unclamped value) instead of clamping to step_range_.
TEST_CASE("ZWO EAF Focuser Driver - A configured max step above the unit's step range is clamped to it",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;  // step range 1000
    WarnCapture capture;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, 1001);
    driver->set_connected(true);
    const auto& warnings = capture.messages;

    CHECK(driver->get_connected());
    CHECK(sdk.set_max_step_calls == 1);
    CHECK(sdk.last_set_max_step == 1000);
    CHECK(driver->get_max_step() == 1000);
    REQUIRE(warnings.size() == 1);
    CHECK(warnings[0].find("1001") != std::string::npos);
    CHECK(warnings[0].find("1000") != std::string::npos);
}

// Falsified by: zwo_focuser_driver.cpp apply_configured_max_step() clamping
// without the "step_range_ > 0" guard (an unavailable range clamps to 0, writing 0).
TEST_CASE("ZWO EAF Focuser Driver - An unavailable step range does not refuse a configured max step",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.step_range_fails = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, 40000);
    driver->set_connected(true);

    CHECK(sdk.set_max_step_calls == 1);
    CHECK(driver->get_max_step() == 40000);
}

// Decision 0016: Name and UniqueID need no device access, so a connect that holds the SDK open must not park them.
// Falsified by: zwo_focuser_driver.cpp set_connected(true) holding mutex_ across open_focuser_link() (get_name() then
// waits the whole 300 ms open).
TEST_CASE("ZWO EAF Focuser Driver - Name and UniqueID answer while a connect holds the SDK open",
          "[zwo][focuser][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    FakeEAFSDK sdk;
    sdk.open_delay = kHoldOpen;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);

    driver->connect();
    REQUIRE(wait_for_flag(sdk.open_entered));

    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held([&] { (void)driver->get_unique_id(); }));
    CHECK(driver->get_connecting());  // the open is still in flight, so the timings above are not vacuous

    REQUIRE(wait_until_connected(*driver));
    CHECK(driver->get_name() == "ZWO EAFN");
    CHECK(driver->get_unique_id() == "ZWO_EAF_SN_EAF-SN-1");
    driver->set_connected(false);
}

// Falsified by: zwo_focuser_driver.cpp get_max_step() or get_max_increment() taking io_mutex_ (the cached read then
// waits the 300 ms status refill).
TEST_CASE("ZWO EAF Focuser Driver - Identity and limits answer while a status read is in flight",
          "[zwo][focuser][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);
    sdk.read_delay = kHoldOpen;

    std::thread reader([&] {
        try {
            (void)driver->get_position();
        } catch (const std::exception&) {
        }
    });
    REQUIRE(wait_for_flag(sdk.read_entered));

    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held([&] { (void)driver->get_unique_id(); }));
    CHECK(answers_while_held([&] { CHECK(driver->get_max_step() == 60000); }));
    CHECK(answers_while_held([&] { CHECK(driver->get_max_increment() == 1000); }));
    CHECK(sdk.busy.load() > 0);  // the refill is still in flight

    reader.join();
    driver->set_connected(false);
}

// A disconnect must wait for the exchange in flight, never close the handle under it (the I/O lock).
// Falsified by: zwo_focuser_driver.cpp set_connected(false) calling close_focuser_link() without io_mutex_ (the move
// and halt sections; the status read section is also held back by status_cache_.reset()), or move() calling the SDK
// without it (closed_while_busy is set: the fake samples it before the table mutex, which would queue the close).
TEST_CASE("ZWO EAF Focuser Driver - A disconnect waits for the exchange in flight instead of closing under it",
          "[zwo][focuser][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);

    std::thread worker;
    SECTION("a status read") {
        sdk.read_delay = kHoldOpen;
        worker = std::thread([&] {
            try {
                (void)driver->get_position();
            } catch (const std::exception&) {
            }
        });
        REQUIRE(wait_for_flag(sdk.read_entered));
    }
    SECTION("a move") {
        sdk.move_delay = kHoldOpen;
        worker = std::thread([&] {
            try {
                driver->move(100);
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

// A disconnect that wins the I/O lock while status reads queue behind a move is not a link failure: every reader
// gets NotConnected, none the "communications compromised" fault that three counted failures would latch.
// Falsified by: zwo_focuser_driver.cpp read_status() throwing NotConnected inside the cache refill instead of
// returning the closed frame (the third queued reader then gets DriverException "communications compromised").
TEST_CASE("ZWO EAF Focuser Driver - A disconnect during queued status reads is not a link failure",
          "[zwo][focuser][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);

    sdk.move_delay = kHoldOpen;
    std::thread mover([&] {
        try {
            driver->move(100);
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
                (void)driver->get_position();
                ++other;
            } catch (const alpacacore::AlpacaException& e) {
                (e.error_code() == alpacacore::AlpacaError::NotConnected ? not_connected : other)++;
            } catch (const std::exception&) {
                ++other;
            }
        });
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // every reader is parked on the move
    driver->set_connected(false);
    mover.join();
    for (auto& reader : readers) {
        reader.join();
    }

    CHECK(other.load() == 0);
    CHECK(not_connected.load() == kReaders);
}

// Issue #1500: EAF_ERROR_REMOVED reaches the driver as NotConnected. Positive evidence the transport is gone
// (decision 0009 point 2a), so Connected reads false at once, not "communications compromised" after three polls.
// Falsified by: the status refill counting a NotConnected SDK error as one more failed poll. Also:
// zwo_focuser_driver.cpp call_locked() passing link_.mark_lost() another time than clock_.now() (a wrong loss stamp).
TEST_CASE("ZWO EAF Focuser Driver - A focuser removed from USB reads Connected false",
          "[zwo][focuser][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 500);

    sdk.remove();
    wait_past_status_ttl(clock);
    const auto lost_at = clock.now();
    CHECK_THROWS(driver->get_position());
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(alpacacore::vendor::zwo::consume_link_lost_at_for_testing(*driver) == lost_at);  // rule 3
}

// Issue #1500: the replug gives the EAF a new SDK id; one Connect finds it again and the reads work.
// Falsified by: connect opening the id the driver was created with.
TEST_CASE("ZWO EAF Focuser Driver - A replugged focuser is reopened by one Connect",
          "[zwo][focuser][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    sdk.remove();
    wait_past_status_ttl(clock);
    CHECK_THROWS(driver->get_position());
    sdk.replug(9);

    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(sdk.open_calls == 2);
    CHECK(sdk.last_open_id == 9);
    wait_past_status_ttl(clock);
    CHECK(driver->get_position() == 500);
}

// Issue #1500, the rig step: the client toggles Connected off and on across the replug. The Disconnect must
// not throw for the dead handle, and the Connect must find the focuser under its new id (decision 0009 point 4).
// Falsified by: Disconnect rethrowing the NotConnected close of a removed focuser, or Connect reopening the id
// the driver was created with.
TEST_CASE("ZWO EAF Focuser Driver - A Connected toggle across a replug reopens the focuser",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);

    sdk.remove();
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    sdk.replug(9);

    CHECK_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK(sdk.last_open_id == 9);
}

// Issue #1500: every Connect binds the serial the focuser had, so a replug while the client is disconnected that
// swaps two focusers' SDK ids still opens the same unit, and its reads go to that unit's new id.
// Falsified by: Connect opening the id the driver was created with, or the first enumerated focuser, or keeping
// the first candidate it opened.
TEST_CASE("ZWO EAF Focuser Driver - Two focusers swapped while disconnected are told apart by serial",
          "[zwo][focuser][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    sdk.second_id = 4;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    driver->set_connected(false);

    sdk.remove();
    sdk.second_id = 3;
    sdk.replug(4);

    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(sdk.last_open_id == 4);
    wait_past_status_ttl(clock);
    CHECK(driver->get_position() == 500);
    CHECK(sdk.last_read_id == 4);
}

// Issue #1500: Disconnect from the lost state clears the driver without throwing (invariant 5).
// Falsified by: Disconnect rethrowing the NotConnected close of a removed focuser.
TEST_CASE("ZWO EAF Focuser Driver - Disconnect after a removal does not throw",
          "[zwo][focuser][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    sdk.remove();
    wait_past_status_ttl(clock);
    CHECK_THROWS(driver->get_position());

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

// Issue #1500 (B7): two focusers, and a replug swaps their SDK ids while Y is idle (no call fails on it). X's
// Connect binds its own serial, now on Y's old id. Y must not keep talking to that id: its next read is
// NotConnected, Connected reads false, and none of its calls reach X's unit.
// Falsified by: the wrapper serving a holder whose id now names another unit (no serial check at the shared open).
TEST_CASE("ZWO EAF Focuser Driver - An idle focuser does not drive the unit that took its id",
          "[zwo][focuser][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    sdk.second_id = 4;
    auto y = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, 3, sdk, std::nullopt, clock);  // EAF-SN-1
    auto x = alpacacore::vendor::zwo::create_zwo_eaf_focuser(1, 4, sdk, std::nullopt, clock);  // EAF-SN-2
    y->set_connected(true);
    x->set_connected(true);

    sdk.remove();
    sdk.second_id = 3;  // X's unit (EAF-SN-2) comes back on id 3, Y's (EAF-SN-1) on id 4
    sdk.replug(4);
    x->set_connected(false);
    x->set_connected(true);
    REQUIRE(x->get_connected());
    wait_past_status_ttl(clock);
    CHECK(x->get_position() == 500);
    CHECK(sdk.last_read_id == 3);

    sdk.last_read_id = -1;
    sdk.last_move_id = -1;
    wait_past_status_ttl(clock);
    // Every check runs, so a red run shows each of Y's calls that reached X's unit.
    CHECK(error_code_of([&] { (void)y->get_position(); }) == alpacacore::AlpacaError::NotConnected);
    CHECK(sdk.last_read_id == -1);
    CHECK_FALSE(y->get_connected());
    CHECK(error_code_of([&] { y->move(100); }) == alpacacore::AlpacaError::NotConnected);
    CHECK(sdk.last_move_id == -1);
    CHECK_NOTHROW(y->set_connected(false));
    CHECK(x->get_connected());
}

// Issue #1500 (B7b): a focuser that reports no serial cannot be proven after a replug. Y holds such a unit on
// id 3 and a replug swaps it with X's unit. X's Connect must not share Y's open of id 3, which nothing proves,
// nor bind the unit on id 4, which is not X's serial: it refuses with NotConnected and names the recovery.
// Falsified by: a candidate scan sharing a held open whose unit reported no serial, or Connect opening the id
// the driver was created with.
TEST_CASE("ZWO EAF Focuser Driver - A held focuser with no serial is not shared after a swap",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FakeEAFSDK sdk;
    sdk.serial.clear();  // Y's unit reports no serial
    sdk.second_id = 4;
    auto y = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, 3, sdk);
    auto x = alpacacore::vendor::zwo::create_zwo_eaf_focuser(1, 4, sdk);  // EAF-SN-2
    y->set_connected(true);
    x->set_connected(true);

    sdk.remove();
    sdk.second_id = 3;  // X's unit (EAF-SN-2) comes back on id 3, Y's unit on id 4
    sdk.replug(4);
    x->set_connected(false);

    std::string refusal;
    try {
        x->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        refusal = e.what();
    }
    CHECK_FALSE(x->get_connected());
    CHECK(refusal.find("EAF-SN-2") != std::string::npos);
    CHECK(refusal.find("re-save") != std::string::npos);
}

// Issue #1500, decision 7: the bridge passes only enumerated ids, so EAF_ERROR_INVALID_ID on an open id means the id is
// gone (the wrapper maps it to NotConnected on a per-device call, the fake models that). One such read is a lost link.
// Falsified by: the status refill counting a NotConnected SDK error as one more failed poll.
TEST_CASE("ZWO EAF Focuser Driver - A read on an id the SDK no longer holds is a lost link",
          "[zwo][focuser][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 500);

    sdk.replug(9);  // between two polls the unit came back on id 9; id 3 answers EAF_ERROR_INVALID_ID
    wait_past_status_ttl(clock);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

// Issue #1500: a temperature read that reports the unit removed is positive evidence even though Position answered
// in the same refill; a step range read that does so fails the Connect and closes what it opened.
// Falsified by: the refill keeping a NotConnected temperature failure as an optional reading, or the connect
// accepting a NotConnected step range read as "range unavailable".
TEST_CASE("ZWO EAF Focuser Driver - A removed unit seen by an optional read is a lost link",
          "[zwo][focuser][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 500);

    sdk.temperature_removed = true;
    wait_past_status_ttl(clock);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());

    sdk.temperature_removed = false;
    sdk.step_range_removed = true;
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_calls == sdk.close_calls);
}

// Issue #2085: a failed open publishes no identity, so Name falls back like a disconnected driver.
// Falsified by: zwo_focuser_driver.cpp set_connected(true)'s failure path calling only release_open_locked()
// (Name keeps the enumerated "ZWO EAF5").
TEST_CASE("ZWO EAF Focuser Driver - Name keeps no enumerated identity after a failed open",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.name = "EAF5";  // apart from the "ZWO EAF" fallback, so a kept enumeration shows
    sdk.step_range_removed = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(0, 0, sdk);
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "ZWO EAF");
}

// Issue #1500, decision 4: the loss is logged once, with the serial and the last-known values. The serial is device
// text, so a control character in it never reaches the log raw (CWE-117).
// Falsified by: a WARN per failed read instead of one at the loss, or the serial logged unescaped.
TEST_CASE("ZWO EAF Focuser Driver - A lost link is logged once with its serial escaped",
          "[zwo][focuser][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    sdk.serial = "EAF\nSN-1";
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 500);

    WarnCapture capture;
    sdk.remove();
    wait_past_status_ttl(clock);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    REQUIRE(capture.messages.size() == 1);
    CHECK(capture.messages[0].find("EAF?SN-1") != std::string::npos);
    CHECK(capture.messages[0].find('\n') == std::string::npos);
    CHECK(capture.messages[0].find("500") != std::string::npos);    // last position
    CHECK(capture.messages[0].find("60000") != std::string::npos);  // max step
}

namespace {

constexpr auto kPastTtl = std::chrono::milliseconds(150);

// An EAF on a fake task clock (decision 0005) whose status reads fail with a generic error, the unit still attached:
// three failed reads latch the status cache's fault at the clock's current time. No real waits.
struct FaultedEaf {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    std::unique_ptr<alpacacore::FocuserDriver> driver;

    FaultedEaf() {
        driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
        driver->set_connected(true);
        REQUIRE(driver->get_position() == 500);
        latch();
    }

    // Ages the good frame out, then fails three reads in a row; the third reports the latched fault.
    void latch() {
        clock.advance(kPastTtl);
        sdk.fail_reads = true;
        CHECK(error_code_of([&] { (void)driver->get_position(); }) != 0);
        CHECK(error_code_of([&] { (void)driver->get_position(); }) != 0);
        CHECK(error_code_of([&] { (void)driver->get_position(); }) == alpacacore::AlpacaError::DriverException);
        REQUIRE(driver->get_link_fault().find("consecutive failures") != std::string::npos);
    }
};

}  // namespace

// Issue #1666, decision 0009 rule 2(b): a status fault that has stood for util::kLinkStalenessBound on the task clock
// is a lost link, found by the next failed read: Connected false, members NotConnected, DeviceState empty, the open
// closed at the loss, the reason kept (rule 5) and logged once. Nothing reopens it until the client's Connect.
// Falsified by: zwo_focuser_driver.cpp read_status() without the staleness check in its catch (the read throws
// DriverException and Connected stays true), or lose_link_if_fault_stale_locked() passing link_.mark_lost() another
// time than clock_.now() (a wrong loss stamp).
TEST_CASE("ZWO EAF Focuser Driver - A fault standing past the staleness bound loses the link on the next read",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FaultedEaf eaf;
    eaf.clock.advance(alpacacore::util::kLinkStalenessBound);
    CHECK(eaf.driver->get_connected());  // nothing loses it until a read fails
    CHECK(eaf.sdk.close_calls == 0);

    // The last position is its own INFO line (#3776): record it beside the captured warnings. Declared before the
    // capture, so both outlive the sink that uses them.
    std::string last_position_line;
    alpacacore::logging::LogSink warn_sink;
    WarnCapture capture;
    warn_sink = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink([&](alpacacore::logging::LogLevel level, std::string_view component,
                                          std::string_view message) {
        if (level == alpacacore::logging::LogLevel::Info && message.find("last position") != std::string_view::npos) {
            last_position_line = std::string(message);
        }
        warn_sink(level, component, message);
    });
    const auto lost_at = eaf.clock.now();
    require_alpaca_error([&] { (void)eaf.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(eaf.driver->get_connected());
    CHECK(eaf.driver->get_device_state().empty());
    CHECK(eaf.sdk.close_calls == 1);  // the unit is still attached: the driver closed its open
    const std::string reason = eaf.driver->get_link_fault();
    CHECK(reason.rfind("ZWO EAF EAF-SN-1 gave no good status reply for 30 s", 0) == 0);
    CHECK(reason.find("consecutive failures") != std::string::npos);
    REQUIRE(capture.messages.size() == 1);
    CHECK(capture.messages[0].find("EAF-SN-1") != std::string::npos);
    CHECK(last_position_line.find("EAF-SN-1 last position 500") != std::string::npos);

    require_alpaca_error([&] { (void)eaf.driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { eaf.driver->move(100); }, alpacacore::AlpacaError::NotConnected);
    CHECK(eaf.driver->get_link_fault() == reason);
    CHECK(eaf.sdk.open_calls == 1);  // nothing reopens it on its own (rule 4)
    CHECK(capture.messages.size() == 1);
    CHECK(alpacacore::vendor::zwo::consume_link_lost_at_for_testing(*eaf.driver) == lost_at);  // rule 3, once

    eaf.sdk.fail_reads = false;
    eaf.driver->set_connected(true);  // the client's Connect over the lost link reopens and clears the reason
    REQUIRE(eaf.driver->get_connected());
    CHECK(eaf.sdk.open_calls == 2);
    CHECK(eaf.driver->get_link_fault().empty());
    CHECK(eaf.driver->get_position() == 500);
}

// Just under the bound the fault is still only a fault (rule 1): DriverException, Connected true, the open kept.
// Falsified by: zwo_focuser_driver.cpp lose_link_if_fault_stale_locked() without its fault_stale() test (any latched
// fault loses the link).
TEST_CASE("ZWO EAF Focuser Driver - A fault just under the staleness bound does not lose the link",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FaultedEaf eaf;
    eaf.clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::milliseconds(1));
    CHECK(error_code_of([&] { (void)eaf.driver->get_position(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(eaf.driver->get_connected());
    CHECK(eaf.sdk.close_calls == 0);
    CHECK(eaf.driver->get_link_fault().find("consecutive failures") != std::string::npos);
}

// A good read ends the fault run; the next fault is timed from its own latch, not the first one's.
// Falsified by: ttl_status_cache.h get() not calling health_.on_reply() on a good refill (the first latch stays and
// its stamp is kept, so the second run loses the link 2 s after it latched).
TEST_CASE("ZWO EAF Focuser Driver - A good read starts the staleness clock again for the next fault",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FaultedEaf eaf;
    eaf.clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    eaf.sdk.fail_reads = false;
    CHECK(eaf.driver->get_position() == 500);  // restored with no reconnect
    CHECK(eaf.driver->get_link_fault().empty());

    eaf.latch();
    eaf.clock.advance(std::chrono::seconds(2));  // past the bound from the first latch, not from the second
    CHECK(error_code_of([&] { (void)eaf.driver->get_position(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(eaf.driver->get_connected());

    eaf.clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)eaf.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(eaf.driver->get_connected());
}

// A Disconnect after a staleness loss completes, does not close the open twice, and drops the kept reason (rule 5).
// Falsified by: zwo_focuser_driver.cpp set_connected(false) without link_.begin_disconnect() (the reason survives
// the Disconnect).
TEST_CASE("ZWO EAF Focuser Driver - A Disconnect after a staleness loss clears the kept reason",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FaultedEaf eaf;
    eaf.clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)eaf.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(eaf.driver->get_link_fault().empty());

    CHECK_NOTHROW(eaf.driver->set_connected(false));
    CHECK_FALSE(eaf.driver->get_connected());
    CHECK(eaf.sdk.close_calls == 1);
    CHECK(eaf.driver->get_link_fault().empty());
    require_alpaca_error([&] { (void)eaf.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
}

// Decision 0009 rule 1: while the fault is latched a move is refused with the fault text and never reaches the unit;
// Halt still does, so a runaway can always be stopped.
// Falsified by: zwo_focuser_driver.cpp move() without its status_cache_.fault() check (the move reaches the SDK and
// the position becomes 900).
TEST_CASE("ZWO EAF Focuser Driver - A latched fault refuses a move but not a Halt",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FaultedEaf eaf;
    try {
        eaf.driver->move(900);
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find(eaf.driver->get_link_fault()) != std::string::npos);
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK(eaf.sdk.position == 500);

    eaf.sdk.moving = true;
    CHECK_NOTHROW(eaf.driver->halt());
    CHECK_FALSE(eaf.sdk.moving);
    CHECK(eaf.driver->get_connected());
}

// Falsified by: the EAF driver dropping the firmware clear at Disconnect (the post-disconnect nullopt), reading the
// firmware from the SDK per hook call (the firmware_calls count), or dropping the serial reset at Disconnect (the id
// assertions).
TEST_CASE("ZWO EAF Focuser Driver - Firmware is read once at connect and cleared at disconnect",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.firmware = "2.3.4";
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser_by_index(0, 0, sdk);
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

// Falsified by: the EAF driver's connect letting a failed firmware read propagate (the connect then throws), or
// reporting an empty string as a firmware.
TEST_CASE("ZWO EAF Focuser Driver - A failed or empty firmware read does not fail the connect",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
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
// Falsified by: the EAF driver publishing firmware_ before its info read (the failed connect then reports 2.3.4),
// or not clearing firmware_ at the start of a connect (the failed reconnect after a lost link keeps the old
// session's 2.3.4).
TEST_CASE("ZWO EAF Focuser Driver - A connect that fails after the firmware read reports no firmware",
          "[zwo][focuser][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    sdk.firmware = "2.3.4";
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    sdk.fail_info = true;
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(sdk.firmware_calls == 1);  // the firmware read answered before the info read failed
    CHECK_FALSE(driver->get_device_firmware().has_value());

    sdk.fail_info = false;
    driver->set_connected(true);
    REQUIRE(driver->get_device_firmware() == std::optional<std::string>("2.3.4"));
    sdk.replug(9);  // a lost link keeps the cache until the next Connect or Disconnect
    wait_past_status_ttl(clock);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    sdk.fail_info = true;
    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

// Decision 0016. Falsified by: get_device_firmware() in the EAF driver taking io_mutex_ or mutex_-then-I/O (the
// hook then waits the whole 300 ms status read).
TEST_CASE("ZWO EAF Focuser Driver - Firmware answers while a status read is in flight",
          "[zwo][focuser][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    FakeEAFSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);
    sdk.read_delay = kHoldOpen;
    std::thread reader([&] {
        try {
            (void)driver->get_position();
        } catch (const std::exception&) {
        }
    });
    REQUIRE(wait_for_flag(sdk.read_entered));
    CHECK(answers_while_held([&] { CHECK(driver->get_device_firmware().has_value()); }));
    reader.join();
    driver->set_connected(false);
}

// The configureddevices listing reads Firmware through DeviceRegistry's driver and AlpacaDriver::get_device_firmware()
// only (router.cpp emits the key when the hook has a value; test_routing_configureddevices_and_static_files.cpp pins
// that), so the registered ZWO focuser supplies the listed value with no router change. Falsified by:
// zwo_focuser_driver.cpp not overriding get_device_firmware() (the registry's driver reports nullopt).
TEST_CASE("ZWO EAF Focuser Driver - The registered driver supplies the listing's Firmware value",
          "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    sdk.firmware = "3.1";
    std::shared_ptr<alpacacore::FocuserDriver> driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk);
    driver->set_connected(true);
    auto& registry = alpacacore::management::DeviceRegistry::instance();
    struct ClearRegistry {
        ~ClearRegistry() { alpacacore::management::DeviceRegistry::instance().clear(); }
    } clear_registry;  // the singleton is emptied even when a REQUIRE below fails
    REQUIRE(registry.register_device(driver));
    const auto listed = registry.get_device(alpacacore::DeviceType::Focuser, 0);
    REQUIRE(listed);
    CHECK(listed->get_device_firmware() == std::optional<std::string>("3.1"));
    driver->set_connected(false);
}

// Rig, EAFN firmware 3.8.2, SDK 1.8.1, Raspberry Pi 5 (2026-11-29): the unit travels about 500 steps/s (28 steps per
// 56 ms poll, for 100, 500 and 2000 step moves), EAFIsMoving is true until it arrives, a move to the current position
// never reports moving, EAFMove during a move answers EAF_ERROR_MOVING and the first target wins, EAFStop coasts 13
// steps and reports moving for 160 ms more, and a target below 0 stops at 0 with EAF_SUCCESS.
TEST_CASE("FakeZWOEAFSDK - with a motion clock a move travels at the measured rate", "[zwo][focuser][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;
    FakeEAFSDK sdk;
    sdk.motion_clock = &clock;
    sdk.position = 100;
    const auto opened = sdk.open_focuser_link(sdk.id);
    const auto on_link = [&](const std::function<void()>& fn) { sdk.with_link(sdk.id, opened.link, fn); };
    bool moving = false;
    int position = -1;
    const auto read = [&] {
        on_link([&] {
            moving = sdk.is_moving(sdk.id);
            position = sdk.get_position(sdk.id);
        });
    };

    SECTION("500 steps take a second and report moving until the end") {
        on_link([&] { sdk.move(sdk.id, 600); });
        read();
        CHECK(moving);
        CHECK(position == 100);
        clock.advance(std::chrono::milliseconds(500));
        read();
        CHECK(moving);
        CHECK(position == 350);
        clock.advance(std::chrono::milliseconds(500));
        read();
        CHECK_FALSE(moving);
        CHECK(position == 600);
    }
    SECTION("a move to the current position never reports moving") {
        on_link([&] { sdk.move(sdk.id, 100); });
        read();
        CHECK_FALSE(moving);
    }
    SECTION("a move during a move is refused and the first target wins") {
        on_link([&] { sdk.move(sdk.id, 1100); });
        clock.advance(std::chrono::milliseconds(200));
        const auto code = error_code_of([&] { on_link([&] { sdk.move(sdk.id, 200); }); });
        CHECK(code == alpacacore::AlpacaError::InvalidOperation);
        clock.advance(std::chrono::seconds(2));
        read();
        CHECK(position == 1100);
    }
    SECTION("a stop coasts 13 steps and reports moving for 160 ms") {
        on_link([&] { sdk.move(sdk.id, 2100); });
        clock.advance(std::chrono::milliseconds(400));
        on_link([&] { sdk.stop(sdk.id); });
        read();
        CHECK(moving);
        CHECK(position == 300);
        clock.advance(std::chrono::milliseconds(160));
        read();
        CHECK_FALSE(moving);
        CHECK(position == 313);
    }
    SECTION("a target below 0 stops at 0") {
        on_link([&] { sdk.move(sdk.id, -50); });
        clock.advance(std::chrono::seconds(1));
        read();
        CHECK_FALSE(moving);
        CHECK(position == 0);
    }
    sdk.close_focuser_link(sdk.id, opened.link);
}

// Falsified by: zwo_focuser_driver.cpp read_status() not refilling `moving` from is_moving() (IsMoving stays false).
TEST_CASE("ZWO EAF Focuser Driver - IsMoving holds until a timed move arrives", "[zwo][focuser][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;
    FakeEAFSDK sdk;
    sdk.motion_clock = &clock;
    sdk.max_step = 23000;
    sdk.position = 100;
    auto driver = alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->move(1100);
    CHECK(driver->get_is_moving());
    wait_past_status_ttl(clock);
    clock.advance(std::chrono::milliseconds(850));  // 1 s into the 2 s move
    CHECK(driver->get_is_moving());
    CHECK(driver->get_position() == 600);
    clock.advance(std::chrono::seconds(1));
    CHECK_FALSE(driver->get_is_moving());
    CHECK(driver->get_position() == 1100);
    driver->set_connected(false);
}

// ---- #2895: the paths no case reached ----

namespace {

bool logged(const WarnCapture& capture, const std::string& text) {
    for (const auto& message : capture.messages) {
        if (message.find(text) != std::string::npos) return true;
    }
    return false;
}

// A FakeEAFSDK focuser on a fake clock, built by its SDK id.
struct Eaf {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeEAFSDK sdk;
    std::unique_ptr<alpacacore::FocuserDriver> driver =
        alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, sdk.id, sdk, std::nullopt, clock);
};

}  // namespace

TEST_CASE("FakeZWOEAFSDK - open_failures, close_failures and sdk_version", "[zwo][focuser][unit][fake-sdk]") {
    FakeEAFSDK sdk;
    CHECK(sdk.get_sdk_version() == "1, 7, 0, 0");
    sdk.sdk_version = "unknown";
    CHECK(sdk.get_sdk_version() == "unknown");

    sdk.open_failures = 1;
    CHECK(error_code_of([&] { (void)sdk.open_focuser_link(sdk.id); }) == alpacacore::AlpacaError::DriverException);
    CHECK(sdk.open_calls == 0);
    const auto opened = sdk.open_focuser_link(sdk.id);  // one failure only
    CHECK(sdk.open_calls == 1);

    sdk.close_failures = 1;
    CHECK(error_code_of([&] { sdk.close_focuser_link(sdk.id, opened.link); }) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(sdk.close_calls == 1);
    const auto reopened = sdk.open_focuser_link(sdk.id);  // the table dropped the entry before the close failed
    CHECK(sdk.open_calls == 2);
    CHECK_NOTHROW(sdk.close_focuser_link(sdk.id, reopened.link));
    CHECK(sdk.close_calls == 2);
}

TEST_CASE("ZWO EAF Focuser Driver - an SDK version the library cannot name is no version",
          "[zwo][focuser][unit][fake-sdk]") {
    Eaf rig;
    CHECK(rig.driver->get_device_sdk_version() == std::optional<std::string>("1.7.0.0"));
    rig.sdk.sdk_version = "unknown";
    CHECK_FALSE(rig.driver->get_device_sdk_version().has_value());
    rig.sdk.sdk_version.clear();
    CHECK_FALSE(rig.driver->get_device_sdk_version().has_value());
}

TEST_CASE("ZWO EAF Focuser Driver - StepSize and temperature compensation answer while connected",
          "[zwo][focuser][unit][fake-sdk]") {
    Eaf rig;
    rig.driver->set_connected(true);
    require_alpaca_error([&] { (void)rig.driver->get_step_size(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK_FALSE(rig.driver->get_temp_comp_available());
    CHECK_FALSE(rig.driver->get_temp_comp());
    require_alpaca_error([&] { rig.driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotImplemented);
}

TEST_CASE("ZWO EAF Focuser Driver - MaxIncrement is MaxStep when the step range is unavailable",
          "[zwo][focuser][unit][fake-sdk]") {
    Eaf rig;
    rig.sdk.step_range_fails = true;
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_max_step() == 60000);
    CHECK(rig.driver->get_max_increment() == 60000);
}

TEST_CASE("ZWO EAF Focuser Driver - a latched fault refuses SetZero with its text",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FaultedEaf eaf;
    try {
        (void)eaf.driver->action("SetZero", "");
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find(eaf.driver->get_link_fault()) != std::string::npos);
    }
    CHECK(eaf.sdk.reset_position_calls == 0);
}

TEST_CASE("ZWO EAF Focuser Driver - a Disconnect whose close fails surfaces the error and reads disconnected",
          "[zwo][focuser][unit][fake-sdk]") {
    Eaf rig;
    rig.driver->set_connected(true);
    rig.sdk.close_failures = 1;
    require_alpaca_error([&] { rig.driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.sdk.close_calls == 1);
    rig.driver->set_connected(true);  // nothing is left half-open: the next Connect opens afresh
    CHECK(rig.sdk.open_calls == 2);
}

TEST_CASE("ZWO EAF Focuser Driver - the destructor of a connected focuser whose close fails logs and does not throw",
          "[zwo][focuser][unit][fake-sdk]") {
    Eaf rig;
    rig.driver->set_connected(true);
    rig.sdk.close_failures = 1;
    WarnCapture capture;
    CHECK_NOTHROW(rig.driver.reset());
    CHECK(rig.sdk.close_calls == 1);
    CHECK(logged(capture, "Error during EAF destruction"));
}

TEST_CASE("ZWO EAF Focuser Driver - a close that fails at a staleness loss still loses the link",
          "[zwo][focuser][unit][fake-sdk][link]") {
    FaultedEaf eaf;
    eaf.clock.advance(alpacacore::util::kLinkStalenessBound);
    eaf.sdk.close_failures = 1;
    WarnCapture capture;
    require_alpaca_error([&] { (void)eaf.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(eaf.driver->get_connected());
    CHECK(eaf.sdk.close_calls == 1);
    CHECK(logged(capture, "Close at a lost link failed"));
}

TEST_CASE("ZWO EAF Focuser Driver - a Connect scan skips a unit that will not open", "[zwo][focuser][unit][fake-sdk]") {
    Eaf rig;
    rig.driver->set_connected(true);  // binds EAF-SN-1 on id 3
    rig.driver->set_connected(false);
    rig.sdk.second_id = 1;      // enumerated first
    rig.sdk.open_failures = 1;  // its open fails
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.sdk.last_open_id == 3);
    CHECK(rig.sdk.open_calls == 2);
}

TEST_CASE("ZWO EAF Focuser Driver - a Connect scan whose close of another unit fails still binds its own",
          "[zwo][focuser][unit][fake-sdk]") {
    Eaf rig;
    rig.driver->set_connected(true);  // binds EAF-SN-1 on id 3
    rig.driver->set_connected(false);
    rig.sdk.second_id = 1;  // EAF-SN-2, enumerated first: opened, not ours, closed
    rig.sdk.close_failures = 1;
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.sdk.last_open_id == 3);
    CHECK(rig.sdk.close_calls == 2);  // the first Disconnect, then the scan's close of id 1
    wait_past_status_ttl(rig.clock);
    CHECK(rig.driver->get_position() == 500);
    CHECK(rig.sdk.last_read_id == 3);
}

// Issue #3308, decision 0009 rule 5: a Disconnect racing a staleness loss. The loss closed the link word, then built
// its reason and published it in a second step; a Disconnect that saw the closed link before the reason took the
// no-op branch, and the old reason outlived it. A long fault text holds that window open for the Disconnect.
// Falsified by: zwo_focuser_driver.cpp lose_link_if_fault_stale_locked() closing the link before it publishes the
// reason, instead of through util::LostLinkLatch::mark_lost() (the reason survives the Disconnect).
TEST_CASE("ZWO EAF Focuser Driver - a Disconnect racing a staleness loss is not followed by the old reason",
          "[zwo][focuser][unit][fake-sdk][link]") {
    struct QuietLog {  // the long fault text stays out of the test log
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        QuietLog() {
            alpacacore::logging::set_log_sink([](alpacacore::logging::LogLevel, std::string_view, std::string_view) {});
        }
        ~QuietLog() { alpacacore::logging::set_log_sink(previous); }
    } quiet;
    Eaf eaf;
    eaf.driver->set_connected(true);
    REQUIRE(eaf.driver->get_position() == 500);
    eaf.sdk.read_failure_text = std::string(std::size_t{8} << 20U, 'x');
    eaf.sdk.fail_reads = true;
    wait_past_status_ttl(eaf.clock);
    for (int i = 0; i < 3; ++i) {
        CHECK(error_code_of([&] { (void)eaf.driver->get_position(); }) != 0);
    }
    REQUIRE_FALSE(eaf.driver->get_link_fault().empty());  // latched
    eaf.clock.advance(alpacacore::util::kLinkStalenessBound);

    std::thread loss([&] { (void)error_code_of([&] { (void)eaf.driver->get_position(); }); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (eaf.driver->get_connected() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::yield();
    }
    const bool lost = !eaf.driver->get_connected();
    eaf.driver->set_connected(false);  // lands while the loss may still be building its reason
    loss.join();
    REQUIRE(lost);

    CHECK_FALSE(eaf.driver->get_connected());
    std::string refusal;
    try {
        (void)eaf.driver->get_position();
    } catch (const alpacacore::AlpacaException& e) {
        refusal = e.what();
    }
    // Booleans, so a failure does not print the 8 MiB reason.
    const bool reason_cleared = eaf.driver->get_link_fault().empty();
    const bool default_refusal = refusal == "Focuser not connected";
    CHECK(reason_cleared);
    CHECK(default_refusal);
}

// Issue #3922: a Halt could stop the EAF ahead of a move that was still waiting for the I/O lock, and it then moved.
// Falsified by: zwo_focuser_driver.cpp move() dropping refuse_cancelled_move() or reading the generation after the
// seam, or halt() or set_connected() not counting it up (the SDK gets the move).
TEST_CASE("ZWO EAF Focuser Driver - a Halt or a Disconnect cancels a move that was not sent yet",
          "[zwo][focuser][unit][fake-sdk][halt-race]") {
    Eaf eaf;
    eaf.driver->set_connected(true);
    auto& during_move = alpacacore::vendor::zwo::seams_for_testing(*eaf.driver).move_before_send;
    const auto move = [&] { eaf.driver->move(700); };
    SECTION("Halt") {
        during_move.set([&] { eaf.driver->halt(); });
        require_alpaca_error(move, alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("Disconnect") {
        during_move.set([&] { eaf.driver->set_connected(false); });
        require_alpaca_error(move, alpacacore::AlpacaError::NotConnected);
    }
    SECTION("Disconnect and Connect") {
        during_move.set([&] {
            eaf.driver->set_connected(false);
            eaf.driver->set_connected(true);
        });
        require_alpaca_error(move, alpacacore::AlpacaError::InvalidOperation);
    }
    CHECK(eaf.sdk.last_move_id == -1);  // no move reached the SDK

    during_move.set({});
    if (!eaf.driver->get_connected()) eaf.driver->set_connected(true);
    move();  // the next move is not affected
    CHECK(eaf.driver->get_position() == 700);
}

// #3922: the frame is younger than its lifetime and from before the command, so it must not answer after one whose
// reply was lost.
TEST_CASE("ZWO EAF Focuser Driver - a Move or a Halt whose reply is lost drops the cached frame",
          "[zwo][focuser][unit][fake-sdk]") {
    Eaf eaf;
    eaf.sdk.motion_clock = &eaf.clock;
    eaf.driver->set_connected(true);
    SECTION("Move") {
        REQUIRE_FALSE(eaf.driver->get_is_moving());
        eaf.sdk.lose_command_reply = true;
        require_alpaca_error([&] { eaf.driver->move(1500); }, alpacacore::AlpacaError::DriverException);
        CHECK(eaf.driver->get_is_moving());
        eaf.clock.advance(std::chrono::seconds(3));
        CHECK_FALSE(eaf.driver->get_is_moving());
        CHECK(eaf.driver->get_position() == 1500);
    }
    SECTION("Halt") {
        eaf.sdk.moving = true;
        REQUIRE(eaf.driver->get_is_moving());
        eaf.sdk.lose_command_reply = true;
        require_alpaca_error([&] { eaf.driver->halt(); }, alpacacore::AlpacaError::DriverException);
        CHECK_FALSE(eaf.driver->get_is_moving());
    }
}
