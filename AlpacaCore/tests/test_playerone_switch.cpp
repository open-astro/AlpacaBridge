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
#include <alpacacore/vendor/playerone/playerone_switch_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_switch_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_playerone_sdk.h"
#include "fake_task_clock.h"
#include "getter_stall_probe.h"

namespace {

using alpacacore::test::require_alpaca_error;

using alpacacore::test::FakePlayerOneSDK;

// The default fake camera (id 17, serial fake-17) is an uncooled guide camera;
// a cooled camera with a heater and fan enumerates after it at index 1.
void add_cooled_camera(FakePlayerOneSDK& sdk, int camera_id, const std::string& name, const std::string& serial) {
    FakePlayerOneSDK::CameraInfo info;
    info.camera_id = camera_id;
    info.name = name;
    info.serial_number = serial;
    info.has_cooler = true;
    FakePlayerOneSDK::ConfigCaps caps;
    caps.has_heater_power = true;
    caps.heater_power_writable = true;
    caps.heater_power_max = 100;
    caps.has_fan_power = true;
    caps.fan_power_writable = true;
    caps.fan_power_max = 100;
    sdk.add_listed_camera(info, caps);
}

std::string connect_refusal(alpacacore::SwitchDriver& driver, int expected_code) {
    try {
        driver.set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == expected_code);
        return e.what();
    }
    FAIL("Expected AlpacaException");
    return {};
}

}  // namespace

TEST_CASE("Player One Switch Driver - Defaults", "[playerone][switch][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0);

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Switch);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE(driver->get_name() == "Player One Thermal Switch");
    // Disconnected, the bound is the potential element count (dew heater +
    // fan); the per-model count is probed at connect.
    REQUIRE(driver->get_max_switch() == 2);
}

TEST_CASE("Player One Switch Driver - Device metadata", "[playerone][switch][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Player One camera dew heater and fan switch");
    CHECK(driver->get_driver_info() == "AlpacaCore Player One Thermal Switch");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    // Without a connected camera the serial number is unknown, so the unique
    // id falls back to the device number.
    CHECK(driver->get_unique_id() == "PLAYERONE_SW_3");
}

TEST_CASE("Player One Switch Driver - Not connected throws", "[playerone][switch][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0);

    require_alpaca_error([&]() { driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch_value(0, 0.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(0, false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_name(1); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_can_write(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_min_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_switch_value(1); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Player One Switch Driver - Unsupported actions", "[playerone][switch][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("anything"));

    require_alpaca_error([&] { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->command_string("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Player One Switch Driver - Invalid Switch ID", "[playerone][switch][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0);

    // ID validation must run before the connection check: an out-of-range ID
    // throws InvalidValue even while disconnected (ASCOM spec), not NotConnected.
    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->get_switch(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_value(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(2, 50.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_state_change_complete(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_name(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_can_write(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_step(2); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Player One Switch Driver - Async not supported", "[playerone][switch][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0);

    // Async members validate the ID, then require a connection. Out-of-range
    // ID still wins.
    require_alpaca_error([&]() { driver->set_async(2, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_async_value(2, 50.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_async(0, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_async_value(0, 50.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_can_async(0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Player One Switch Driver - State machine", "[playerone][switch][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0);

    REQUIRE_FALSE(driver->get_connected());
    REQUIRE_FALSE(driver->get_connecting());
    // DeviceState is empty while disconnected per the DeviceState contract.
    {
        // DeviceState is the empty list while disconnected: the SwitchDriver
        // base builds it from the public getters, which throw NotConnected and
        // are omitted, and TimeStamp itself is withheld too (ASCOM read-all FAQ).
        const auto state = driver->get_device_state();
        REQUIRE(state.empty());
    }
    // StateChangeComplete requires a connection (per-element state lives on
    // the camera).
    require_alpaca_error([&]() { driver->get_state_change_complete(0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Player One Switch Driver - Connect fails on invalid camera index", "[playerone][switch][unit]") {
    // Index 999 can never enumerate: with no camera attached connect throws
    // NotConnected, with cameras attached it throws InvalidValue. Either way
    // it must throw and never silently report connected — and the absurd
    // index keeps this test hardware-independent (a dev machine with a real
    // camera at index 0 must not have the test open the live device).
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 999);

    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Player One Switch Driver - Auto binds the one camera with a heater or fan",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    add_cooled_camera(sdk, 18, "Uranus-C Pro", "POA-18");
    auto driver =
        alpacacore::vendor::playerone::create_playerone_switch(0, alpacacore::util::kAutoThermalCamera, "", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_max_switch() == 2);
    CHECK(driver->get_unique_id() == "PLAYERONE_SW_SN_POA-18");
    CHECK(driver->get_switch_value(0) == 0.0);
    // The listing opened and closed each cooled camera; only the switch's own open is left.
    CHECK(sdk.open_refs(18) == 1);
    CHECK(sdk.open_refs(17) == 0);
    driver->set_connected(false);
    CHECK(sdk.open_refs(18) == 0);
    CHECK(sdk.operation_after_close() == false);
}

// Decision 0024. Falsified by: playerone_switch_driver.cpp get_name() returning "Player One Thermal Switch" while
// connected.
TEST_CASE("Player One Switch Driver - the Name is the camera model and Thermal Switch",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    add_cooled_camera(sdk, 18, "Uranus-C Pro", "POA-18");
    auto driver =
        alpacacore::vendor::playerone::create_playerone_switch(0, alpacacore::util::kAutoThermalCamera, "", sdk);
    CHECK(driver->get_name() == "Player One Thermal Switch");
    driver->set_connected(true);
    CHECK(driver->get_name() == "Player One Uranus-C Pro Thermal Switch");
    driver->set_connected(false);
}

TEST_CASE("Player One Switch Driver - a serial binds its camera whatever the index",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    add_cooled_camera(sdk, 18, "Uranus-C Pro", "POA-18");
    add_cooled_camera(sdk, 19, "Poseidon-M Pro", "POA-19");
    // Index 1 is the Uranus; the serial names the Poseidon at index 2.
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 1, "POA-19", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_unique_id() == "PLAYERONE_SW_SN_POA-19");
    CHECK(sdk.open_refs(19) == 1);
    CHECK(sdk.open_refs(18) == 0);
    driver->set_connected(false);

    auto absent = alpacacore::vendor::playerone::create_playerone_switch(1, 1, "POA-99", sdk);
    const auto message = connect_refusal(*absent, alpacacore::AlpacaError::NotConnected);
    CHECK(message.find("serial POA-99 is not attached") != std::string::npos);
    CHECK_FALSE(absent->get_connected());
}

TEST_CASE("Player One Switch Driver - Auto refuses two cameras with a heater or fan",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    add_cooled_camera(sdk, 18, "Uranus-C Pro", "POA-18");
    add_cooled_camera(sdk, 19, "Poseidon-M Pro", "POA-19");
    auto driver =
        alpacacore::vendor::playerone::create_playerone_switch(0, alpacacore::util::kAutoThermalCamera, "", sdk);
    const auto message = connect_refusal(*driver, alpacacore::AlpacaError::InvalidValue);
    CHECK(message.find("Uranus-C Pro (index 1), Poseidon-M Pro (index 2)") != std::string::npos);
    CHECK(sdk.open_refs(18) == 0);
    CHECK(sdk.open_refs(19) == 0);
}

TEST_CASE("Player One Switch Driver - a pinned camera with no heater or fan names the one that has them",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    add_cooled_camera(sdk, 18, "Uranus-C Pro", "POA-18");
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    const auto message = connect_refusal(*driver, alpacacore::AlpacaError::NotImplemented);
    CHECK(message.find("Camera index 0 is the Fake Player One Camera") != std::string::npos);
    CHECK(message.find("Uranus-C Pro (index 1)") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_refs(17) == 0);
}

TEST_CASE("Player One thermal camera listing - probes cooled cameras and closes them",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    add_cooled_camera(sdk, 18, "Uranus-C Pro", "POA-18");
    const auto cameras = alpacacore::vendor::playerone::list_playerone_thermal_cameras(sdk);
    REQUIRE(cameras.size() == 2);
    CHECK(cameras[0].index == 0);
    CHECK(cameras[0].serial == "fake-17");
    CHECK(cameras[0].has_thermal == false);
    CHECK(cameras[1].index == 1);
    CHECK(cameras[1].name == "Uranus-C Pro");
    CHECK(cameras[1].serial == "POA-18");
    CHECK(cameras[1].has_thermal == true);
    CHECK(sdk.open_refs(17) == 0);
    CHECK(sdk.open_refs(18) == 0);
    // The uncooled camera is never opened for the probe.
    CHECK(sdk.open_count() == 1);
}

// FakePlayerOneSDK thermal controls (#2697): POA_HEATER_POWER and POA_FAN_POWER keep what was written, per camera, so
// a client reads back its own write (the fake ConformU switch row needs it). Falsified by: the fake's
// set_heater_power_percent or set_fan_power_percent dropping the value, or thermal_locked() returning the default
// camera's values for a listed camera.
TEST_CASE("FakePlayerOneSDK - the heater and fan keep the value written, per camera",
          "[playerone][switch][unit][fakesdk][fake]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    add_cooled_camera(sdk, 18, "Uranus-C Pro", "POA-18");
    sdk.open_camera(17);
    sdk.open_camera(18);
    CHECK(sdk.get_heater_power_percent(17) == 0);
    CHECK(sdk.get_fan_power_percent(17) == 0);

    sdk.set_heater_power_percent(17, 40);
    sdk.set_fan_power_percent(17, 70);
    sdk.set_heater_power_percent(18, 5);
    CHECK(sdk.get_heater_power_percent(17) == 40);
    CHECK(sdk.get_fan_power_percent(17) == 70);
    CHECK(sdk.get_heater_power_percent(18) == 5);
    CHECK(sdk.get_fan_power_percent(18) == 0);
    sdk.close_camera(18);
    sdk.close_camera(17);
}

// The fake refuses what POASetConfig refuses (decision 0015 rule 4): a value outside the control's range
// (POA_ERROR_OUT_OF_LIMIT, InvalidValue), a read-only control (POA_ERROR_CONF_CANNOT_WRITE, NotImplemented) and a
// control the camera does not have (POA_ERROR_INVALID_CONFIG, InvalidValue). A refused write keeps the old value.
// Falsified by: deleting the range check, the writable check or either require_control() call in
// fake_playerone_sdk.h.
TEST_CASE("FakePlayerOneSDK - the heater and fan refuse what POASetConfig refuses",
          "[playerone][switch][unit][fakesdk][fake]") {
    FakePlayerOneSDK sdk;
    FakePlayerOneSDK::CameraInfo info;
    info.camera_id = 18;
    info.name = "Uranus-C Pro";
    info.serial_number = "POA-18";
    info.has_cooler = true;
    FakePlayerOneSDK::ConfigCaps caps;
    caps.has_heater_power = true;
    caps.heater_power_writable = true;
    caps.heater_power_max = 100;
    caps.has_fan_power = true;
    caps.fan_power_writable = false;  // read-only
    caps.fan_power_min = 1;
    caps.fan_power_max = 100;
    caps.fan_power_default = 50;
    sdk.add_listed_camera(info, caps);
    sdk.open_camera(17);  // the default camera has neither control
    sdk.open_camera(18);

    sdk.set_heater_power_percent(18, 30);
    require_alpaca_error([&] { sdk.set_heater_power_percent(18, 101); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { sdk.set_heater_power_percent(18, -1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.get_heater_power_percent(18) == 30);
    require_alpaca_error([&] { sdk.set_fan_power_percent(18, 60); }, alpacacore::AlpacaError::NotImplemented);
    CHECK(sdk.get_fan_power_percent(18) == 50);

    require_alpaca_error([&] { (void)sdk.get_heater_power_percent(17); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)sdk.get_fan_power_percent(17); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { sdk.set_heater_power_percent(17, 10); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { sdk.set_fan_power_percent(17, 10); }, alpacacore::AlpacaError::InvalidValue);
    sdk.close_camera(18);
    sdk.close_camera(17);
}

// ---- open-astro#294: one status burst per DeviceState, static members free ----

namespace {

struct FakeThermalSdk final : alpacacore::vendor::playerone::PlayerOneThermalSdk {
    std::atomic<int> reads{0};
    std::atomic<bool> fail_reads{false};
    // Test hooks: a slow connect handshake, a slow heater read or write, and whether the camera was closed while
    // one was in the SDK.
    std::atomic<int> init_delay_ms{0};
    std::atomic<int> read_delay_ms{0};
    std::atomic<int> write_delay_ms{0};
    std::atomic<bool> read_started{false};
    std::atomic<bool> write_started{false};
    std::atomic<int> busy{0};
    std::atomic<int> closes{0};
    std::atomic<bool> fail_close{false};
    std::atomic<bool> closed_while_busy{false};
    int heater{40};
    int fan{70};
    // Issue #3639, as on the rig (Uranus-C PRO, SDK 3.11.0): a pulled camera keeps answering the heater and fan with
    // their last values and POA_OK, and POA_TEMPERATURE with -300, until something re-enumerates; after that every
    // call fails POA_ERROR_INVALID_ID, which the wrapper maps to NotConnected (`unlisted`). `refuse_temperature`
    // models a camera that refuses the temperature read (POA_ERROR_CONF_CANNOT_READ: NotImplemented).
    std::atomic<double> temperature{18.5};
    std::atomic<bool> refuse_temperature{false};
    std::atomic<bool> unlisted{false};
    std::atomic<int> temperature_reads{0};
    // A write the SDK refuses with an ordinary error (POA_ERROR_OPERATION_FAILED: DriverException), not a removal.
    std::atomic<bool> fail_writes{false};

    std::vector<alpacacore::vendor::playerone::PlayerOneCameraInfo> enumerate_cameras() override {
        alpacacore::vendor::playerone::PlayerOneCameraInfo info;
        info.camera_id = 7;
        info.name = "Fake Poseidon";
        info.serial_number = "FAKE1";
        return {info};
    }
    void open_camera(int) override {}
    void init_camera(int) override {
        if (init_delay_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(init_delay_ms.load()));
        }
    }
    void close_camera(int) override {
        ++closes;
        if (busy > 0) {
            closed_while_busy = true;
        }
        if (fail_close) {
            throw alpacacore::AlpacaException("close failed", alpacacore::AlpacaError::DriverException);
        }
    }
    alpacacore::vendor::playerone::PlayerOneConfigCaps probe_config_caps(int) override {
        alpacacore::vendor::playerone::PlayerOneConfigCaps caps;
        caps.has_heater_power = true;
        caps.heater_power_writable = true;
        caps.heater_power_max = 100;
        caps.has_fan_power = true;
        caps.fan_power_writable = true;
        caps.fan_power_max = 100;
        return caps;
    }
    int get_heater_power_percent(int id) override {
        require_camera(id);
        require_listed("POAGetConfig(int)");
        ++reads;
        ++busy;
        read_started = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(read_delay_ms.load()));
        --busy;
        if (fail_reads) {
            throw alpacacore::AlpacaException("usb gone", alpacacore::AlpacaError::DriverException);
        }
        return heater;
    }
    int get_fan_power_percent(int id) override {
        require_camera(id);
        require_listed("POAGetConfig(int)");
        ++reads;
        if (fail_reads) {
            throw alpacacore::AlpacaException("usb gone", alpacacore::AlpacaError::DriverException);
        }
        return fan;
    }
    void set_heater_power_percent(int id, int percent) override {
        require_camera(id);
        require_listed("POASetConfig");
        if (fail_writes) {
            throw alpacacore::AlpacaException("POASetConfig: operation failed",
                                              alpacacore::AlpacaError::DriverException);
        }
        ++busy;
        write_started = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(write_delay_ms.load()));
        heater = percent;
        --busy;
    }
    void set_fan_power_percent(int id, int percent) override {
        require_camera(id);
        require_listed("POASetConfig");
        fan = percent;
    }
    double get_temperature_c(int id) override {
        require_camera(id);
        require_listed("POAGetConfig(float)");
        ++temperature_reads;
        if (refuse_temperature) {
            throw alpacacore::AlpacaException("POAGetConfig(float): config cannot read",
                                              alpacacore::AlpacaError::NotImplemented);
        }
        return temperature;
    }
    void require_listed(const std::string& call) const {
        if (unlisted) {
            throw alpacacore::AlpacaException(call + ": invalid camera id", alpacacore::AlpacaError::NotConnected);
        }
    }

    // Like the SDK, an id that is not the open camera (a closed driver passes -1) fails as a link error.
    static void require_camera(int id) {
        if (id != 7) {
            throw alpacacore::AlpacaException("invalid camera id", alpacacore::AlpacaError::DriverException);
        }
    }
};

// Past the driver's 100 ms status TTL on the fake clock.
void advance_past_status_ttl(alpacacore::test::FakeTaskClock& clock) { clock.advance(std::chrono::milliseconds(150)); }

}  // namespace

TEST_CASE("Player One Switch Driver - DeviceState reads the camera once per status frame",
          "[playerone][switch][unit]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_switch_value(0) == 40.0);
    CHECK(driver->get_switch_value(1) == 70.0);
    CHECK(driver->get_switch(0));
    const int after_values = sdk.reads;
    // One refill reads each element once; before the cache this was 2 reads per switch per getter.
    CHECK(after_values == 2);

    const auto state = driver->get_device_state();
    CHECK_FALSE(state.empty());
    CHECK(sdk.reads == after_values);

    advance_past_status_ttl(clock);
    (void)driver->get_device_state();
    CHECK(sdk.reads == after_values + 2);
}

TEST_CASE("Player One Switch Driver - static members cost no camera reads", "[playerone][switch][unit]") {
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk);
    driver->set_connected(true);

    for (int i = 0; i < 3; ++i) {
        CHECK(driver->get_max_switch() == 2);
        CHECK(driver->get_switch_name(0) == "DewHeater");
        CHECK_FALSE(driver->get_switch_description(1).empty());
        CHECK(driver->get_min_switch_value(0) == 0.0);
        CHECK(driver->get_max_switch_value(0) == 100.0);
        CHECK(driver->get_switch_step(0) == 1.0);
        CHECK(driver->get_can_write(1));
    }
    CHECK(sdk.reads == 0);
}

TEST_CASE("Player One Switch Driver - a write and a reconnect drop the cached frame", "[playerone][switch][unit]") {
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(0) == 40.0);

    driver->set_switch_value(0, 10.0);
    CHECK(driver->get_switch_value(0) == 10.0);

    sdk.heater = 55;
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(0) == 55.0);
}

// Falsified by: playerone_switch_driver.cpp dropping its get_link_fault() override (decision 0009 rule 5: the
// latched fault text reads empty while reads throw "communications compromised").
TEST_CASE("Player One Switch Driver - a dead link is not served from the cache", "[playerone][switch][unit]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(0) == 40.0);

    sdk.fail_reads = true;
    advance_past_status_ttl(clock);
    for (int i = 0; i < 3; ++i) {
        // Two raw SDK failures, then the latch: all DriverException.
        require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::DriverException);
    }
    // Latched: the error names the compromised link, and the old frame is gone.
    try {
        (void)driver->get_switch_value(0);
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        // Decision 0009 rule 5: get_link_fault() is the one fault text, the one the getter throws.
        REQUIRE_FALSE(driver->get_link_fault().empty());
        CHECK(std::string(ex.what()).find(driver->get_link_fault()) != std::string::npos);
    }
    CHECK(driver->get_connected());

    sdk.fail_reads = false;
    CHECK(driver->get_switch_value(0) == 40.0);
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("Player One thermal switch refuses both writes during a link fault",
          "[playerone][switch][unit][link][4168]") {
    using alpacacore::test::latch_status_fault;
    using alpacacore::test::thrown_by;
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk);
    driver->set_connected(true);
    sdk.fail_reads = true;
    const auto fault = latch_status_fault(*driver, [&] { driver->get_switch_value(0); });
    sdk.fail_reads = false;

    CHECK(thrown_by([&] { driver->set_switch(0, false); }) == fault);
    CHECK(thrown_by([&] { driver->set_switch_value(0, 25); }) == fault);
    CHECK_FALSE(sdk.write_started.load());
    CHECK(driver->get_switch_value(0) == 40);
    driver->set_switch_value(0, 25);
    CHECK(sdk.heater == 25);
}

// Decision 0009 rule 2(b), issue #3253: a latched status fault that has stood for util::kLinkStalenessBound on the
// task clock is a lost link, found by the next failed read (the driver has no poll).
// Falsified by: playerone_switch_driver.cpp get_switch_value() without lose_link_if_fault_stale_locked() in its catch
// (the fault stands for ever with Connected true), or that function passing link_.mark_lost() another time than
// clock_.now() (a wrong loss stamp), or not closing the camera at the loss (close_camera not called), or a Connect
// that leaves the loss reason in get_link_fault().
TEST_CASE("Player One Switch Driver - a status fault standing for the staleness bound loses the link",
          "[playerone][switch][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(0) == 40.0);

    sdk.fail_reads = true;
    advance_past_status_ttl(clock);
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::DriverException);
    }
    clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());  // just under the bound: a fault (rule 1)

    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();
    const int closes = sdk.closes;
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("gave no good status reply for 30 s") != std::string::npos);
    CHECK(sdk.closes == closes + 1);  // the camera may still be attached
    require_alpaca_error([&] { driver->set_switch_value(0, 10.0); }, AlpacaError::NotConnected);
    clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    CHECK(alpacacore::vendor::playerone::consume_link_lost_at_for_testing(*driver) == lost_at);  // once (rule 3)

    // The next Connect relinks and clears the reason.
    sdk.fail_reads = false;
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_switch_value(0) == 40.0);
    driver->set_connected(false);
}

// Falsified by: playerone_switch_driver.cpp lose_link_if_fault_stale_locked() letting a close_camera failure escape
// (the loss would surface as the close error, not NotConnected), or not marking the link lost before the close.
TEST_CASE("Player One Switch Driver - a failing close at the loss does not undo the loss",
          "[playerone][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    sdk.fail_reads = true;
    advance_past_status_ttl(clock);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_switch_value(0));
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    sdk.fail_close = true;
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    sdk.fail_close = false;
}

// A read that began before a Disconnect and Connect finds a stale fault after them: the new link stays up.
// Falsified by: link_epoch.h mark_lost() storing the reason before its CAS check on the captured word
// (a refused loss leaves the old session's reason on the new one: the read says NotConnected, not DriverException).
TEST_CASE("Player One Switch Driver - a stale fault met by a read from before a relink keeps the new link",
          "[playerone][switch][unit][link][timing]") {
    alpacacore::test::FakeTaskClock clock;
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    sdk.fail_reads = true;
    advance_past_status_ttl(clock);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_switch_value(0));
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    const int before = sdk.reads;
    sdk.read_delay_ms = 300;  // the read below holds the I/O lock for the delay, then fails
    auto read = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { (void)driver->get_switch_value(0); });
    });
    REQUIRE(alpacacore::test::wait_until([&] { return sdk.reads > before; }));
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });  // new epoch at once
    CHECK(read.get() == alpacacore::AlpacaError::DriverException);  // not the loss: that link was already gone
    disconnect.get();
    sdk.read_delay_ms = 0;
    sdk.fail_reads = false;
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// A read whose refill failed finds a stale fault only after a Disconnect and Connect ran in its gap (the read-gap
// seam): the fault is the new session's own, but mark_lost() refuses the word the read captured, so the new session
// stays up. The [timing] case above reaches that refusal only when its read wins the I/O lock over the Disconnect's
// reset (CI run 48690993813 missed it); this one reaches it on every run.
TEST_CASE("Player One Switch Driver - a stale fault met after a relink in the read's gap keeps the new link",
          "[playerone][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    bool relinked = false;
    int closes = 0;
    alpacacore::vendor::playerone::seams_for_testing(*driver).read_gap.set([&] {
        if (relinked) return;  // the new session's own failed reads below pass through here too
        relinked = true;
        sdk.fail_reads = false;
        driver->set_connected(false);
        driver->set_connected(true);
        sdk.fail_reads = true;
        advance_past_status_ttl(clock);  // past a frame the connect may have left
        // The third failed read latches the new session's fault.
        for (int i = 0; i < 3; ++i) {
            CHECK_THROWS(driver->get_switch_value(0));
        }
        clock.advance(alpacacore::util::kLinkStalenessBound);
        closes = sdk.closes;
    });
    sdk.fail_reads = true;
    advance_past_status_ttl(clock);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(relinked);
    CHECK(driver->get_connected());
    // The new session's own fault stands, but no loss reason: the refused loss left the link alone.
    CHECK(driver->get_link_fault().find("gave no good status reply") == std::string::npos);
    CHECK(sdk.closes == closes);  // the new session's camera stays open
    CHECK_FALSE(alpacacore::vendor::playerone::consume_link_lost_at_for_testing(*driver).has_value());
    alpacacore::vendor::playerone::seams_for_testing(*driver).read_gap.set(nullptr);
    sdk.fail_reads = false;
    CHECK(driver->get_switch_value(0) == 40.0);
    driver->set_connected(false);
}

// Decision 0009 rule 5, issue #3253: a Disconnect of a lost link still runs although Connected already reads false;
// it drops the kept loss reason and does not close the camera a second time.
// Falsified by: playerone_switch_driver.cpp set_connected() early return without
// `&& (connected || link_.reason().empty())` (the Disconnect returns at once and get_link_fault() keeps the loss
// reason).
TEST_CASE("Player One Switch Driver - a Disconnect of a lost link clears the loss reason",
          "[playerone][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    sdk.fail_reads = true;
    advance_past_status_ttl(clock);
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(driver->get_switch_value(0));
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int closes = sdk.closes;

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(sdk.closes == closes);  // the loss already closed it

    sdk.fail_reads = false;
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_switch_value(0) == 40.0);
    driver->set_connected(false);
}

TEST_CASE("Player One Switch Driver - no-I/O getters do not wait behind the connect handshake",
          "[playerone][switch][unit]") {
    FakeThermalSdk sdk;
    sdk.init_delay_ms = 300;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk);
    std::thread connect([&] { driver->set_connected(true); });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // connect is inside init_camera

    CHECK(alpacacore::test::answers_while_held([&] {
        CHECK_FALSE(driver->get_unique_id().empty());
        CHECK(driver->get_max_switch() == 2);
        CHECK_FALSE(driver->get_connected());
        require_alpaca_error([&] { (void)driver->get_switch_name(5); }, alpacacore::AlpacaError::InvalidValue);
    }));

    connect.join();
    CHECK(driver->get_connected());
}

// A disconnect waits for the exchange in flight and never closes the camera under it (the I/O lock).
TEST_CASE("Player One Switch Driver - a disconnect waits for the exchange in flight instead of closing under it",
          "[playerone][switch][unit]") {
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk);
    driver->set_connected(true);

    std::thread worker;
    SECTION("a status read") {
        sdk.read_delay_ms = 100;
        worker = std::thread([&] {
            try {
                (void)driver->get_switch_value(0);
            } catch (const alpacacore::AlpacaException&) {
            }
        });
        while (!sdk.read_started) {
            std::this_thread::yield();
        }
    }
    SECTION("a write") {
        sdk.write_delay_ms = 100;
        worker = std::thread([&] {
            try {
                driver->set_switch_value(0, 20.0);
            } catch (const alpacacore::AlpacaException&) {
            }
        });
        while (!sdk.write_started) {
            std::this_thread::yield();
        }
    }

    const auto start = std::chrono::steady_clock::now();
    driver->set_connected(false);
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(5));
    worker.join();
    CHECK_FALSE(sdk.closed_while_busy.load());
    CHECK_FALSE(driver->get_connected());
}

// A disconnect that wins the I/O lock while status reads queue behind a write is not a link failure: every reader
// gets NotConnected, none the "communications compromised" fault that three counted failures would latch.
TEST_CASE("Player One Switch Driver - a disconnect during queued status reads is not a link failure",
          "[playerone][switch][unit]") {
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk);
    driver->set_connected(true);

    sdk.write_delay_ms = 200;
    std::thread writer([&] {
        try {
            driver->set_switch_value(0, 20.0);
        } catch (const alpacacore::AlpacaException&) {
        }
    });
    while (!sdk.write_started) {
        std::this_thread::yield();
    }

    constexpr int kReaders = 8;
    std::atomic<int> not_connected{0};
    std::atomic<int> other{0};
    std::vector<std::thread> readers;
    for (int i = 0; i < kReaders; ++i) {
        readers.emplace_back([&] {
            try {
                (void)driver->get_switch_value(0);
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
    writer.join();
    for (auto& reader : readers) {
        reader.join();
    }

    CHECK(other.load() == 0);
    CHECK(not_connected.load() == kReaders);
}

// --- #2886 ------------------------------------------------------------------

// A cooled camera that fails to open, or to init once open, is listed without a heater or fan, and the one opened is
// closed again.
TEST_CASE("Player One thermal camera listing - a camera that fails to open or init is listed without controls",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    add_cooled_camera(sdk, 18, "Uranus-C Pro", "POA-18");
    add_cooled_camera(sdk, 19, "Poseidon-M Pro", "POA-19");
    std::atomic<int> opens{0};
    sdk.before_call = [&](const std::string& call) {
        if (call == "open_camera" && opens.fetch_add(1) == 0) throw std::runtime_error("scripted open failure");
        if (call == "init_camera") throw std::runtime_error("scripted init failure");
    };

    const auto cameras = alpacacore::vendor::playerone::list_playerone_thermal_cameras(sdk);
    REQUIRE(cameras.size() == 3);
    CHECK_FALSE(cameras[1].has_thermal);
    CHECK_FALSE(cameras[2].has_thermal);
    CHECK(sdk.open_count() == 1);
    CHECK(sdk.open_refs(18) == 0);
    CHECK(sdk.open_refs(19) == 0);
}

// The listing catches the SDK's std::exception failures only: a non-standard exception reaches the caller, and a
// switch connect it ends stays disconnected.
TEST_CASE("Player One thermal camera listing - a non-standard SDK exception is not swallowed",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    sdk.before_call = [](const std::string& call) {
        if (call == "open_camera") throw 42;
    };

    CHECK_THROWS_AS(alpacacore::vendor::playerone::list_playerone_thermal_cameras(sdk), int);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    CHECK_THROWS_AS(driver->set_connected(true), int);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Player One thermal camera listing - the production lister answers with no camera attached",
          "[playerone][switch][unit]") {
    std::vector<alpacacore::util::ThermalCameraCandidate> cameras;
    REQUIRE_NOTHROW(cameras = alpacacore::vendor::playerone::list_playerone_thermal_cameras());
    CHECK(cameras.size() == alpacacore::vendor::playerone::PlayerOneSDKWrapper::instance().enumerate_cameras().size());
}

TEST_CASE("Player One Switch Driver - destruction survives a close that throws", "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    std::atomic<bool> fail_close{false};
    sdk.before_call = [&](const std::string& call) {
        if (call == "close_camera" && fail_close.load()) throw std::runtime_error("scripted close failure");
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    fail_close = true;

    REQUIRE_NOTHROW(driver.reset());
    CHECK(sdk.open_refs(17) == 1);  // the close threw before the fake counted it
}

// A read-only element refuses a write with NotImplemented; a value that is not finite or is outside the element's
// range is InvalidValue, and none of them reaches the camera.
TEST_CASE("Player One Switch Driver - a write is refused when read-only, not finite or out of range",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.fan_power_writable = false; });
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_max_switch() == 2);

    CHECK_FALSE(driver->get_can_write(1));
    CHECK(alpacacore::test::error_code_of([&] { driver->set_switch(1, true); }) ==
          alpacacore::AlpacaError::NotImplemented);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_switch_value(1, 10.0); }, &message) ==
          alpacacore::AlpacaError::NotImplemented);
    CHECK(message == "Fan is read-only");
    CHECK(alpacacore::test::error_code_of([&] { driver->set_switch_value(0, std::nan("")); }, &message) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(message == "Switch value must be a finite number");
    CHECK(alpacacore::test::error_code_of([&] { driver->set_switch_value(0, 101.0); }, &message) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(message == "DewHeater value out of range");
    CHECK(driver->get_switch_value(0) == 0.0);
    driver->set_connected(false);
}

// Connected, the async members are refused with NotImplemented and CanAsync is false; SetSwitchName renames the
// element until the disconnect rebuilds the list.
TEST_CASE("Player One Switch Driver - async members and SetSwitchName while connected",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);

    CHECK_FALSE(driver->get_can_async(0));
    require_alpaca_error([&] { driver->set_async(0, true); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_async_value(1, 5.0); }, alpacacore::AlpacaError::NotImplemented);
    driver->set_switch_name(1, "Radiator");
    CHECK(driver->get_switch_name(1) == "Radiator");
    CHECK(driver->get_switch_name(0) == "DewHeater");
    driver->set_connected(false);
    require_alpaca_error([&] { driver->set_switch_name(1, "Radiator"); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    CHECK(driver->get_switch_name(1) == "Fan");
    driver->set_connected(false);
}

// --- #2959 ------------------------------------------------------------------

namespace {

// Holds the switch's connect task at its entry log line until release(), so a Disconnect can be sent while it is in
// flight.
struct HeldConnectEntry {
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink{alpacacore::logging::LogLevel::Trace,
                                       [this](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       }};
};

}  // namespace

// Falsified by: playerone_switch_driver.cpp:107 `has_thermal` assigned true (a cooled camera with neither a heater nor
// a fan is listed with them).
TEST_CASE("Player One thermal camera listing - a cooled camera without a heater or fan is listed without controls",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    FakePlayerOneSDK::CameraInfo info;
    info.camera_id = 18;
    info.name = "Ares-C Pro";
    info.serial_number = "POA-18";
    info.has_cooler = true;
    sdk.add_listed_camera(info, FakePlayerOneSDK::ConfigCaps{});

    const auto cameras = alpacacore::vendor::playerone::list_playerone_thermal_cameras(sdk);
    REQUIRE(cameras.size() == 2);
    CHECK_FALSE(cameras[1].has_thermal);
    CHECK(sdk.open_count() == 1);  // it was probed
    CHECK(sdk.open_refs(18) == 0);
}

// Falsified by: playerone_switch_driver.cpp:202 record_disconnect_if_connect_in_flight() is passed false (a sync
// Disconnect of a connected switch is only recorded, and the switch stays connected until the connect task ends).
TEST_CASE("Player One Switch Driver - a sync Disconnect while a connect task is held tears down at once",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    HeldConnectEntry entry;
    driver->connect();
    REQUIRE(entry.held.wait_entered());
    driver->set_connected(false);
    const bool connected_on_return = driver->get_connected();
    const int refs_on_return = sdk.open_refs(17);
    entry.held.release();
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(connected_on_return);
    CHECK(refs_on_return == 0);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: playerone_switch_driver.cpp:205 consume_pending_disconnect() is passed true (a held connect of a
// disconnected switch opens the camera before the recorded Disconnect runs).
TEST_CASE("Player One Switch Driver - a Disconnect recorded against a held connect wins",
          "[playerone][switch][unit][fakesdk]") {
    for (const bool connected_before : {false, true}) {
        CAPTURE(connected_before);
        FakePlayerOneSDK sdk;
        sdk.set_thermal_controls(true, true);
        auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
        if (connected_before) driver->set_connected(true);
        const int opens_before = sdk.open_count();
        {
            HeldConnectEntry entry;
            driver->connect();
            REQUIRE(entry.held.wait_entered());
            driver->disconnect();
            entry.held.release();
            CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
        }
        CHECK_FALSE(driver->get_connected());
        CHECK(sdk.open_count() == opens_before);
        CHECK(sdk.open_refs(17) == 0);
    }
}

// Falsified by: playerone_switch_driver.cpp:263 `close_id >= 0` becomes `>` (a camera with SDK id 0 is never closed);
// also :321 `camera_id < 0` becomes `<=` (its status read says the camera is closed).
TEST_CASE("Player One Switch Driver - a camera with SDK id 0 reads and is closed on Disconnect",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_camera_id(0);
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(0) == 0.0);
    driver->set_connected(false);
    CHECK(sdk.open_refs(0) == 0);
}

// Falsified by: playerone_switch_driver.cpp:272 the connected check reads false (a camera with a heater only reports
// MaxSwitch 2).
TEST_CASE("Player One Switch Driver - a camera with a heater only has one switch",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, false);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    CHECK(driver->get_max_switch() == 1);
    driver->set_connected(false);
}

// Falsified by: playerone_switch_driver.cpp:285 dropping validate_switch_id() in get_can_async() (a disconnected
// out-of-range id is NotConnected); also :308 dropping ensure_connected() in get_switch_value() (a disconnected read
// says "Camera ID not available").
TEST_CASE("Player One Switch Driver - disconnected CanAsync checks the id first and a read says Switch not connected",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    require_alpaca_error([&] { (void)driver->get_can_async(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_can_async(-1); }, alpacacore::AlpacaError::InvalidValue);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_switch_value(0); }, &message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(message == "Switch not connected");
}

// Falsified by: playerone_switch_driver.cpp:291 get_switch() reading a constant 42 (a heater at 0 reads on); :292
// `value > min` becomes `>=` (a heater at its minimum reads on); :296 set_switch() writing a constant 42 (on writes
// 42, not the maximum).
TEST_CASE("Player One Switch Driver - SetSwitch writes the maximum and the minimum and GetSwitch reads them back",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_switch(0));
    driver->set_switch(0, true);
    CHECK(driver->get_switch_value(0) == 100.0);
    CHECK(driver->get_switch(0));
    driver->set_switch(0, false);
    CHECK(driver->get_switch_value(0) == 0.0);
    CHECK_FALSE(driver->get_switch(0));
    driver->set_connected(false);
}

// Falsified by: playerone_switch_driver.cpp:387, :395, :402 and :408 dropping validate_switch_id() in SetSwitchName,
// GetSwitchDescription, MinSwitchValue and MaxSwitchValue (a disconnected out-of-range id is NotConnected); also :415
// dropping ensure_connected() in SwitchStep (a disconnected SwitchStep answers 1).
TEST_CASE(
    "Player One Switch Driver - disconnected name and limit members check the id first and SwitchStep says "
    "Switch not connected",
    "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    require_alpaca_error([&] { driver->set_switch_name(2, "x"); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_switch_description(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_min_switch_value(2); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_max_switch_value(2); }, alpacacore::AlpacaError::InvalidValue);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_switch_step(0); }, &message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(message == "Switch not connected");
}

// Falsified by: playerone_switch_driver.cpp:430 the connected check reads false, or the element count reads 42 (an id
// past a connected heater-only camera's one switch is NotConnected, not out of range).
TEST_CASE("Player One Switch Driver - an id past a connected heater-only camera's one switch is out of range",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, false);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_switch_value(1); }, &message) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(message == "Switch ID out of range");
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_switch_name(1); }, &message) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(message == "Switch ID out of range");
    driver->set_connected(false);
}

// Falsified by: playerone_switch_driver.cpp:458 `camera_id_ < 0` becomes `<=` (a write to a camera with SDK id 0 says
// "Camera ID not available").
TEST_CASE("Player One Switch Driver - a camera with SDK id 0 takes a heater write",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_camera_id(0);
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    driver->set_switch_value(0, 10.0);
    CHECK(driver->get_switch_value(0) == 10.0);
    driver->set_connected(false);
}

// Falsified by: playerone_switch_driver.cpp:474 the heater's writable flag assigned true (a read-only heater takes
// writes); also :485 and :486 the fan's minimum and maximum assigned 42.
TEST_CASE("Player One Switch Driver - the heater's write flag and the fan's range come from the camera",
          "[playerone][switch][unit][fakesdk]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) {
        caps.heater_power_writable = false;
        caps.fan_power_min = 10;
        caps.fan_power_max = 80;
    });
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_can_write(0));
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_switch_value(0, 10.0); }, &message) ==
          alpacacore::AlpacaError::NotImplemented);
    CHECK(message == "DewHeater is read-only");
    CHECK(driver->get_min_switch_value(1) == 10.0);
    CHECK(driver->get_max_switch_value(1) == 80.0);
    driver->set_connected(false);
}

namespace {

// Issue #3639: the loss on removal evidence, as decision 0009 rule 3 shapes it, then a relink once the camera is back.
void check_lost_on_removal(alpacacore::SwitchDriver& driver, FakeThermalSdk& sdk, int closes_before,
                           const std::string& evidence) {
    namespace AlpacaError = alpacacore::AlpacaError;
    CHECK_FALSE(driver.get_connected());
    CHECK(driver.get_device_state().empty());
    CHECK(driver.get_link_fault().find("Player One camera FAKE1 was removed") != std::string::npos);
    CHECK(driver.get_link_fault().find(evidence) != std::string::npos);
    CHECK(sdk.closes == closes_before + 1);
    require_alpaca_error([&] { (void)driver.get_switch_value(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver.set_switch_value(1, 10.0); }, AlpacaError::NotConnected);
}

}  // namespace

// Issue #3639, decision 0009 rule 2a: the SDK answers the heater and fan of a pulled camera with their last values
// and POA_OK, and its temperature with -300 (rig, Uranus-C PRO, SDK 3.11.0). The refill's temperature read is the
// device check: a reading below absolute zero is a lost link at once, never a fault that waits for the bound, and the
// stale heater value is never served.
// Falsified by: playerone_switch_driver.cpp fetch_status() without its get_temperature_c() read (the switch keeps
// serving 40 with Connected true), or that read's evidence handed to the cache as a failed read instead of
// lose_link_locked() (a DriverException fault, Connected true).
TEST_CASE("Player One Switch Driver - a camera that reads below absolute zero is lost at once",
          "[playerone][switch][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeThermalSdk sdk;
    sdk.temperature = -273.15;  // absolute zero itself is still a reading, at connect and at the refill
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(0) == 40.0);

    sdk.temperature = -300.0;  // the cable is out; the heater still reads 40 with success
    advance_past_status_ttl(clock);
    const auto lost_at = clock.now();
    const int closes = sdk.closes;
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    check_lost_on_removal(*driver, sdk, closes, "CCD temperature of -300");
    clock.advance(std::chrono::seconds(5));
    CHECK(alpacacore::vendor::playerone::consume_link_lost_at_for_testing(*driver) == lost_at);  // once (rule 3)

    sdk.temperature = 18.5;  // replugged: the next Connect relinks and clears the reason
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_switch_value(0) == 40.0);
    driver->set_connected(false);
}

// Issue #3639: after anything re-enumerates, the SDK answers the pulled camera's id with POA_ERROR_INVALID_ID, which
// the wrapper maps to NotConnected. That is removal evidence: lost at once, not the cache's fault path.
// Falsified by: playerone_switch_driver.cpp fetch_status()'s catch rethrowing a NotConnected instead of calling
// lose_link_locked() (the read throws NotConnected while Connected stays true).
TEST_CASE("Player One Switch Driver - a NotConnected from a status read is a lost link at once",
          "[playerone][switch][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(1) == 70.0);

    sdk.unlisted = true;
    advance_past_status_ttl(clock);
    const int closes = sdk.closes;
    require_alpaca_error([&] { (void)driver->get_switch_value(1); }, AlpacaError::NotConnected);
    check_lost_on_removal(*driver, sdk, closes, "invalid camera id");

    sdk.unlisted = false;
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Issue #3639: a heater or fan write that the SDK answers with NotConnected (an invalid camera id after a
// re-enumeration) loses the link at once, as a read does.
// Falsified by: playerone_switch_driver.cpp set_switch_value()'s catch rethrowing a NotConnected instead of calling
// lose_link_locked() (the write throws NotConnected while Connected stays true).
TEST_CASE("Player One Switch Driver - a NotConnected from a heater write is a lost link at once",
          "[playerone][switch][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);

    sdk.unlisted = true;
    const int closes = sdk.closes;
    require_alpaca_error([&] { driver->set_switch_value(0, 10.0); }, AlpacaError::NotConnected);
    check_lost_on_removal(*driver, sdk, closes, "invalid camera id");
    CHECK(sdk.heater == 40);  // the write never reached the camera
    sdk.unlisted = false;
}

// Issue #3639: only a NotConnected from a write is removal evidence. A write the SDK refuses with any other error
// reaches the client as that error, and the switch stays connected with the camera open.
// Falsified by: playerone_switch_driver.cpp set_switch_value()'s catch losing the link for every AlpacaException, not
// only a link loss (Connected turns false and the camera is closed).
TEST_CASE("Player One Switch Driver - a heater write the SDK refuses keeps the link",
          "[playerone][switch][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);

    sdk.fail_writes = true;
    const int closes = sdk.closes;
    require_alpaca_error([&] { driver->set_switch_value(0, 10.0); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());
    CHECK(sdk.closes == closes);
    CHECK(sdk.heater == 40);
    sdk.fail_writes = false;
    CHECK_NOTHROW(driver->set_switch_value(0, 10.0));
    CHECK(sdk.heater == 10);
    driver->set_connected(false);
}

// Issue #3639: the device check is asked once at connect. A camera that refuses the temperature read is read without
// it, so a refusal is never taken for a pulled cable (and its -300 is not looked at either).
// Falsified by: playerone_switch_driver.cpp fetch_status() reading the temperature when temperature_check_ is false
// (the refused read makes every status read a failed one), or set_connected() publishing temperature_check_ true
// whatever temperature_check_usable() said.
TEST_CASE("Player One Switch Driver - a camera that refuses the temperature read at connect is read without it",
          "[playerone][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;
    FakeThermalSdk sdk;
    sdk.refuse_temperature = true;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int asked = sdk.temperature_reads;
    CHECK(asked == 1);  // asked once, at connect

    for (int i = 0; i < 4; ++i) {
        advance_past_status_ttl(clock);
        CHECK(driver->get_switch_value(0) == 40.0);
    }
    CHECK(sdk.temperature_reads == asked);
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Issue #3639: a camera that already reads below absolute zero at connect (an uncooled model whose firmware answers the
// sentinel, or a sick link that still answers heater and fan) keeps its switch: the check is skipped, never taken for
// a pull at the first refill.
// Falsified by: playerone_switch_driver.cpp temperature_check_usable() `if (celsius >= kAbsoluteZeroC)` becoming
// `if (true)` (the first refill reads -300 and loses the link).
TEST_CASE("Player One Switch Driver - a camera that reads below absolute zero at connect is read without the check",
          "[playerone][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;
    FakeThermalSdk sdk;
    sdk.temperature = -300.0;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(sdk.temperature_reads == 1);  // asked once, at connect

    for (int i = 0; i < 4; ++i) {
        advance_past_status_ttl(clock);
        CHECK(driver->get_switch_value(0) == 40.0);
    }
    CHECK(sdk.temperature_reads == 1);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Issue #3639, the production adapter: the switch reaches the temperature through the camera SDK seam
// (ThermalSdkOverCameraSdk), on the camera it bound, so a pulled cooled camera is found through FakePlayerOneSDK too.
// Falsified by: playerone_switch_driver.cpp ThermalSdkOverCameraSdk::get_temperature_c() not forwarding to the camera
// SDK (returning a constant: the -300 is never seen and the switch stays Connected).
TEST_CASE("Player One Switch Driver - a pulled camera is found through the camera SDK seam",
          "[playerone][switch][unit][fakesdk][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;
    FakePlayerOneSDK sdk;
    add_cooled_camera(sdk, 0, "Uranus-C Pro", "POA-0");  // 0 is an id the loss must close too
    auto driver =
        alpacacore::vendor::playerone::create_playerone_switch(0, alpacacore::util::kAutoThermalCamera, "", sdk, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_switch_value(0) == 0.0);

    sdk.set_temperature(-300.0);
    advance_past_status_ttl(clock);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("Player One camera POA-0 was removed") != std::string::npos);
    CHECK(sdk.open_refs(0) == 0);  // the switch closed its own open
    CHECK_FALSE(sdk.operation_after_close());
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Player One Switch Driver - the test seams refuse another vendor's driver",
          "[playerone][switch][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_switch(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::playerone::seams_for_testing(*other), std::bad_cast);
}
#endif

// Issue #3922. Falsified by: playerone_switch_driver.cpp set_switch_value() checking the connection before the value.
TEST_CASE("Player One Switch Driver - a value that is not finite is InvalidValue while disconnected",
          "[playerone][switch][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", sdk);
    require_alpaca_error([&] { driver->set_switch_value(0, std::nan("")); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(0, 10.0); }, alpacacore::AlpacaError::NotConnected);
}

// Issue #3922: the newer Disconnect wins, and of a lost link it still drops the reason (decision 0009 rule 5).
// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call.
TEST_CASE("Player One Switch Driver - a Disconnect that overtakes a lost switch's Connect clears the loss (#3922)",
          "[playerone][switch][unit][link][issue3922]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeThermalSdk sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_switch(0, 0, sdk, clock);
    driver->set_connected(true);
    sdk.fail_reads = true;
    advance_past_status_ttl(clock);
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(driver->get_switch_value(0));
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int closes = sdk.closes;

    alpacacore::test::disconnect_overtakes_connect(*driver);
    CHECK(driver->get_link_fault().empty());
    CHECK(sdk.closes == closes);
}
