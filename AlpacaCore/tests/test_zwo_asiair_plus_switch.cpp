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
#include <alpacacore/util/logging.h>
#include <alpacacore/util/power_port_state_store.h>
#include <alpacacore/vendor/zwo/zwo_asiair_plus_switch_driver.h>
#include <alpacacore/version.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "../src/vendors/zwo/pwm_gpio_misc_backend.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_zwo_asiair_plus_ioctl.h"
#include "power_port_test_dir.h"

// The backend's PWM_GPIO_SET_MODE, ENABLE and SET_LEVEL writes, and its compat GET_LEVEL reads, land in the ioctl stub
// of fake_zwo_asiair_plus_ioctl.h when the device path is a StubDeviceFile; the default /dev/pwm-gpio-misc still
// reaches the real ioctl().
namespace {

using alpacacore::test::ioctl_stub;
using alpacacore::test::IoctlStub;
using alpacacore::test::StubDeviceFile;

using alpacacore::test::alpaca_error_message;
using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("ZWO ASIAIR Plus Switch Driver - Defaults", "[zwo][switch][asiair-plus][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(
        0, alpacacore::vendor::zwo::default_asiair_plus_rk3568_config());

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Switch);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE(driver->get_name() == "ZWO ASIAIR Plus Switch");
    REQUIRE(driver->get_max_switch() == 4);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - Device metadata",
          "[zwo][switch][asiair-plus][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(
        3, alpacacore::vendor::zwo::default_asiair_plus_rk3568_config());

    REQUIRE(driver != nullptr);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() ==
          "ZWO ASIAIR Plus (RK3568) 12V power switch (/dev/pwm-gpio-misc)");
    CHECK(driver->get_driver_info() == "AlpacaCore ZWO ASIAIR Plus Switch");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "ZWO_ASIAIR_PLUS_RK3568_3");
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - Not connected throws",
          "[zwo][switch][asiair-plus][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(
        0, alpacacore::vendor::zwo::default_asiair_plus_rk3568_config());

    REQUIRE_FALSE(driver->get_connected());

    require_alpaca_error([&]() { driver->get_switch(0); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(0, true); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_value(2); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch_value(2, 1.0); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_state_change_complete(0); },
                         alpacacore::AlpacaError::NotConnected);
}

// Issue #2264: the value checks precede the connection check (ASCOM precedence), as on the iMate.
TEST_CASE("ZWO ASIAIR Plus Switch Driver - value range is InvalidValue while disconnected",
          "[zwo][switch][asiair-plus][unit]") {
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.ports[3].pwm_enabled = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    REQUIRE_FALSE(driver->get_connected());

    // An on/off port takes 0-1.
    require_alpaca_error([&]() { driver->set_switch_value(2, 2.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(2, -1.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(2, std::nan("")); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(2, std::numeric_limits<double>::infinity()); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(2, 1.0); }, alpacacore::AlpacaError::NotConnected);
    // A PWM port takes 0-100.
    require_alpaca_error([&]() { driver->set_switch_value(3, 101.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(3, 100.0); }, alpacacore::AlpacaError::NotConnected);
}

// Falsified by: zwo_asiair_plus_switch_driver.cpp asiair_plus_profile() editing not_connected_message or a port's
// range_error.
TEST_CASE("ZWO ASIAIR Plus Switch Driver - error texts", "[zwo][switch][asiair-plus][unit]") {
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.ports[3].pwm_enabled = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    REQUIRE_FALSE(driver->get_connected());

    CHECK(alpaca_error_message([&]() { driver->get_switch(0); }, alpacacore::AlpacaError::NotConnected) ==
          "ASIAIR Plus switch not connected");
    CHECK(alpaca_error_message([&]() { driver->set_switch_value(2, 2.0); }, alpacacore::AlpacaError::InvalidValue) ==
          "Switch value out of range");
    CHECK(alpaca_error_message([&]() { driver->set_switch_value(3, 101.0); }, alpacacore::AlpacaError::InvalidValue) ==
          "Switch value out of range");
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - Unsupported actions",
          "[zwo][switch][asiair-plus][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(
        0, alpacacore::vendor::zwo::default_asiair_plus_rk3568_config());

    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("anything"));

    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - Per-port metadata",
          "[zwo][switch][asiair-plus][unit]") {
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.ports[3].pwm_enabled = true; // mark Port 4 (DC port 4) as a PWM channel
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);

    REQUIRE(driver->get_max_switch() == 4);

    for (int i = 0; i < 4; ++i) {
        CHECK(driver->get_can_write(i));
        CHECK_FALSE(driver->get_can_async(i));
        CHECK(driver->get_switch_step(i) == Catch::Approx(1.0));
        CHECK(driver->get_min_switch_value(i) == Catch::Approx(0.0));
    }

    CHECK(driver->get_switch_name(0) == "Port 1");
    CHECK(driver->get_switch_name(1) == "Port 2");
    CHECK(driver->get_switch_name(2) == "Port 3");
    CHECK(driver->get_switch_name(3) == "Port 4");

    // Boolean channels have range [0, 1]; the PWM channel exposes [0, 100].
    CHECK(driver->get_max_switch_value(0) == Catch::Approx(1.0));
    CHECK(driver->get_max_switch_value(1) == Catch::Approx(1.0));
    CHECK(driver->get_max_switch_value(2) == Catch::Approx(1.0));
    CHECK(driver->get_max_switch_value(3) == Catch::Approx(100.0));

    CHECK(driver->get_switch_description(0) == "ASIAIR Plus DC port 1 (on/off)");
    CHECK(driver->get_switch_description(1) == "ASIAIR Plus DC port 2 (on/off)");
    CHECK(driver->get_switch_description(2) == "ASIAIR Plus DC port 3 (on/off)");
    CHECK(driver->get_switch_description(3) == "ASIAIR Plus DC port 4 (PWM 0-100%)");

    // User-renamed switches persist for the lifetime of the driver instance.
    driver->set_switch_name(0, "Mount Power");
    CHECK(driver->get_switch_name(0) == "Mount Power");
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - Switch ID range validation",
          "[zwo][switch][asiair-plus][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(
        0, alpacacore::vendor::zwo::default_asiair_plus_rk3568_config());

    require_alpaca_error([&]() { driver->get_switch_name(-1); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_name(4); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_can_write(99); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_description(4); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_min_switch_value(4); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_max_switch_value(4); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_step(4); },
                         alpacacore::AlpacaError::InvalidValue);

    // ID validation must run before the connection check: an out-of-range ID
    // throws InvalidValue even while disconnected (ASCOM spec), not NotConnected.
    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->get_switch(4); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_value(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_state_change_complete(4); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - State machine when disconnected",
          "[zwo][switch][asiair-plus][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(
        0, alpacacore::vendor::zwo::default_asiair_plus_rk3568_config());

    // ASCOM contract: a disconnected switch reports get_connected() = false,
    // get_connecting() = false, and get_device_state() returns the empty list.
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_connecting());
    {
        // DeviceState is the empty list while disconnected: the SwitchDriver
        // base builds it from the public getters, which throw NotConnected and
        // are omitted, and TimeStamp itself is withheld too (ASCOM read-all FAQ).
        const auto state = driver->get_device_state();
        REQUIRE(state.empty());
    }
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - Unsupported method error codes",
          "[zwo][switch][asiair-plus][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(
        0, alpacacore::vendor::zwo::default_asiair_plus_rk3568_config());

    // Async mutation isn't implemented; the disconnected-state check fires first
    // because ASCOM contract requires NotConnected before any other validation.
    require_alpaca_error([&]() { driver->set_async(0, true); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_async_value(0, 1.0); },
                         alpacacore::AlpacaError::NotConnected);

    // Action/Command surfaces are unsupported on this device.
    require_alpaca_error([&]() { driver->action("test", ""); },
                         alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); },
                         alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::NotImplemented);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - Constructor rejects invalid configs",
          "[zwo][switch][asiair-plus][unit]") {
    // Empty ports list rejected at construction.
    alpacacore::vendor::zwo::AsiairPlusSwitchConfig empty_cfg;
    empty_cfg.ports.clear();
    require_alpaca_error(
        [&]() { alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, empty_cfg); },
        alpacacore::AlpacaError::InvalidValue);

    // More than four ports rejected (the hardware only has four DC outputs).
    auto too_many = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    too_many.ports.push_back({"Port 5", false});
    require_alpaca_error(
        [&]() { alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, too_many); },
        alpacacore::AlpacaError::InvalidValue);

    // PWM frequency of 0 Hz is rejected (would divide by zero in the period calc).
    auto zero_freq = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    zero_freq.pwm_frequency_hz = 0;
    require_alpaca_error(
        [&]() { alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, zero_freq); },
        alpacacore::AlpacaError::InvalidValue);

    // Absurdly high PWM frequency is rejected (above the empirically validated range).
    auto huge_freq = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    huge_freq.pwm_frequency_hz = 1000001;
    require_alpaca_error(
        [&]() { alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, huge_freq); },
        alpacacore::AlpacaError::InvalidValue);
}

// A PWM worker stops wherever it is in the cycle; close() must leave the port at
// the steady level of its duty. Raw SET_LEVEL polarity is inverted: 0 = ON.
TEST_CASE("ZWO ASIAIR Plus Switch Driver - close settles a partial-duty PWM port ON",
          "[zwo][switch][asiair-plus][unit]") {
    char tmpl[] = "/tmp/asiair-plus-stub-XXXXXX";
    const int tfd = ::mkstemp(tmpl);
    REQUIRE(tfd >= 0);
    ::close(tfd);
    auto& st = ioctl_stub();
    // Clear the stub and remove the temp file even when a REQUIRE below throws.
    struct Cleanup {
        const char* path;
        IoctlStub& stub;
        ~Cleanup() {
            {
                std::lock_guard<std::mutex> lock(stub.m);
                stub.path.clear();
            }
            ::unlink(path);
        }
    } cleanup{tmpl, st};
    {
        std::lock_guard<std::mutex> lock(st.m);
        st.path = tmpl;
        st.levels.clear();
        st.off_writes = 0;
    }

    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = tmpl;
    cfg.ports[3].pwm_enabled = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    driver->set_connected(true);
    driver->set_switch_value(3, 50.0);

    // Close right after an OFF write: the worker is in the off half of its
    // cycle and exits at the top of the loop without another write.
    {
        std::unique_lock<std::mutex> lock(st.m);
        REQUIRE(st.cv.wait_for(lock, std::chrono::seconds(5), [&] { return st.off_writes >= 1; }));
    }
    driver->set_connected(false);

    std::vector<std::int32_t> levels;
    {
        std::lock_guard<std::mutex> lock(st.m);
        levels = st.levels;
    }
    REQUIRE_FALSE(levels.empty());
    CHECK(levels.back() == 0);  // duty 50 settles logically ON (raw 0)
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - off at server start writes OFF to every port without connecting",
          "[zwo][switch][asiair-plus][unit][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    char tmpl[] = "/tmp/asiair-plus-stub-XXXXXX";
    const int tfd = ::mkstemp(tmpl);
    REQUIRE(tfd >= 0);
    ::close(tfd);
    auto& st = ioctl_stub();
    struct Cleanup {
        const char* path;
        IoctlStub& stub;
        ~Cleanup() {
            {
                std::lock_guard<std::mutex> lock(stub.m);
                stub.path.clear();
            }
            ::unlink(path);
        }
    } cleanup{tmpl, st};
    {
        std::lock_guard<std::mutex> lock(st.m);
        st.path = tmpl;
        st.levels.clear();
        st.off_writes = 0;
    }

    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = tmpl;
    auto leave = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    leave->apply_power_on_state(true);
    {
        std::lock_guard<std::mutex> lock(st.m);
        CHECK(st.levels.empty());  // the default, Leave, writes nothing
    }

    cfg.power_on_state = alpacacore::util::PowerOnState::Off;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(1, cfg);
    driver->apply_power_on_state(true);
    CHECK_FALSE(driver->get_connected());
    {
        std::lock_guard<std::mutex> lock(st.m);
        CHECK(st.off_writes == 4);  // raw level 1 = logical OFF, once per port
    }
    driver->set_connected(true);
    for (int i = 0; i < 4; ++i) {
        CHECK_FALSE(driver->get_switch(i));
    }
    driver->set_connected(false);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - a client's write is saved per UniqueID and port",
          "[zwo][switch][asiair-plus][unit][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile stub;
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = stub.path;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    driver->set_connected(true);
    driver->set_switch(0, false);
    driver->set_switch(2, true);
    CHECK(alpacacore::util::PowerPortStateStore::load(driver->get_unique_id()) ==
          std::map<int, double>{{0, 0.0}, {2, 100.0}});
    driver->set_connected(false);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - a Disconnect before any Connect keeps the fd a start opened",
          "[zwo][switch][asiair-plus][unit][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile stub;
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = stub.path;
    cfg.power_on_state = alpacacore::util::PowerOnState::Off;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    driver->apply_power_on_state(true);
    REQUIRE(stub.open_fds() == 1);
    // A client's Disconnect with nothing connected must not close it (decision 0021 rule 5).
    driver->set_connected(false);
    CHECK(stub.open_fds() == 1);
    driver->set_connected(true);
    driver->set_connected(false);
    CHECK(stub.open_fds() == 0);
}

// Decision 0021 rule 1: a connect must not drive a PWM port to the cached 100 before a client sets it.
TEST_CASE("ZWO ASIAIR Plus Switch Driver - connect writes nothing to a PWM port no client set",
          "[zwo][switch][asiair-plus][unit][power-on]") {
    StubDeviceFile stub;
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = stub.path;
    cfg.ports[3].pwm_enabled = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    driver->set_connected(true);
    // Bounded wait for a write that must not come (the worker's first pass is immediate).
    auto& st = ioctl_stub();
    int requests = 0;
    {
        std::unique_lock<std::mutex> lock(st.m);
        st.cv.wait_for(lock, std::chrono::milliseconds(300), [&] { return st.requests > 0; });
        requests = st.requests;
    }
    driver->set_connected(false);
    CHECK(requests == 0);
    // Disconnect must not drive the unset line either: close() settles only a port a client armed.
    {
        std::lock_guard<std::mutex> lock(st.m);
        CHECK(st.requests == 0);
    }
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - a client's PWM write still reaches the fd after connect",
          "[zwo][switch][asiair-plus][unit][power-on]") {
    StubDeviceFile stub;
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = stub.path;
    cfg.ports[3].pwm_enabled = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    driver->set_connected(true);
    driver->set_switch_value(3, 50.0);
    auto& st = ioctl_stub();
    bool wrote = false;
    {
        std::unique_lock<std::mutex> lock(st.m);
        wrote = st.cv.wait_for(lock, std::chrono::seconds(5), [&] { return !st.levels.empty(); });
    }
    driver->set_connected(false);
    CHECK(wrote);
}

// Falsified by: pwm_gpio_misc_backend.cpp write() sending SET_MODE and ENABLE before every SET_LEVEL (dropping the
// initialized_ guard).
TEST_CASE("ZWO ASIAIR Plus Switch Driver - SET_MODE and ENABLE go once per line, SET_LEVEL on every write",
          "[zwo][switch][asiair-plus][unit]") {
    StubDeviceFile stub;
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = stub.path;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    driver->set_connected(true);
    driver->set_switch(0, false);
    driver->set_switch(0, true);
    driver->set_connected(false);
    auto& st = ioctl_stub();
    std::lock_guard<std::mutex> lock(st.m);
    CHECK(st.set_modes == std::vector<std::int32_t>{4});
    CHECK(st.enables == std::vector<std::int32_t>{4});
    CHECK(st.levels.size() == 2);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - connect with no PWM port writes nothing",
          "[zwo][switch][asiair-plus][unit][power-on]") {
    StubDeviceFile stub;
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = stub.path;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    driver->set_connected(true);
    auto& st = ioctl_stub();
    int requests = 0;
    {
        std::unique_lock<std::mutex> lock(st.m);
        st.cv.wait_for(lock, std::chrono::milliseconds(300), [&] { return st.requests > 0; });
        requests = st.requests;
    }
    driver->set_connected(false);
    CHECK(requests == 0);
}

// Decision 0021 rule 1: close() settles a PWM line to its steady level, so the next connect reports that level.
TEST_CASE("ZWO ASIAIR Plus Switch Driver - a reconnect reports the level close settled and writes nothing",
          "[zwo][switch][asiair-plus][unit][power-on]") {
    StubDeviceFile stub;
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = stub.path;
    cfg.ports[3].pwm_enabled = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    auto& st = ioctl_stub();
    driver->set_connected(true);
    driver->set_switch_value(3, 50.0);
    {
        std::unique_lock<std::mutex> lock(st.m);
        REQUIRE(st.cv.wait_for(lock, std::chrono::seconds(5), [&] { return !st.levels.empty(); }));
    }
    driver->set_connected(false);
    {
        std::lock_guard<std::mutex> lock(st.m);
        st.requests = 0;
    }
    driver->set_connected(true);
    int requests = 0;
    {
        std::unique_lock<std::mutex> lock(st.m);
        st.cv.wait_for(lock, std::chrono::milliseconds(300), [&] { return st.requests > 0; });
        requests = st.requests;
    }
    const double reported = driver->get_switch_value(3);
    driver->set_connected(false);
    CHECK(requests == 0);
    CHECK(reported == 100.0);
}

namespace {

// The raw SET_LEVEL the stub last saw for a kernel index, or -1 when none reached it (0 = ON, 1 = OFF).
int last_raw_level(std::int32_t kernel_index) {
    auto& st = ioctl_stub();
    std::lock_guard<std::mutex> lock(st.m);
    const auto it = st.last_level.find(kernel_index);
    return it == st.last_level.end() ? -1 : it->second;
}

}  // namespace

// Issue #1862: every ISwitchV3 member while connected, each value checked against the ioctl stub. The DC ports are
// kernel indices 4..7; Port 4 is a PWM port.
TEST_CASE("ZWO ASIAIR Plus Switch Driver - every ISwitchV3 member answers while connected",
          "[zwo][switch][asiair-plus][unit][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile stub;
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.device_path = stub.path;
    cfg.ports[3].pwm_enabled = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(stub.open_fds() == 1);

    REQUIRE(driver->get_max_switch() == 4);
    for (int i = 0; i < 4; ++i) {
        CHECK(driver->get_can_write(i));
        CHECK_FALSE(driver->get_can_async(i));
        CHECK(driver->get_min_switch_value(i) == 0.0);
        CHECK(driver->get_max_switch_value(i) == (i == 3 ? 100.0 : 1.0));
        CHECK(driver->get_switch_step(i) == 1.0);
        CHECK(driver->get_state_change_complete(i));
        CHECK(driver->get_switch_name(i) == "Port " + std::to_string(i + 1));
        // The stock module cannot read its pads, so the connect keeps the "on" cache (ascom-contract GPIO rules).
        CHECK(driver->get_switch(i));
    }
    CHECK(driver->get_switch_value(0) == 1.0);
    CHECK(driver->get_switch_value(3) == 100.0);
    CHECK(driver->get_switch_description(3) == "ASIAIR Plus DC port 4 (PWM 0-100%)");

    // Writes reach the module (raw polarity inverted) and read back.
    driver->set_switch(0, false);
    CHECK(last_raw_level(4) == 1);
    CHECK_FALSE(driver->get_switch(0));
    CHECK(driver->get_switch_value(0) == 0.0);
    driver->set_switch_value(1, 1.0);
    CHECK(last_raw_level(5) == 0);
    CHECK(driver->get_switch(1));
    driver->set_switch_value(3, 40.0);
    CHECK(driver->get_switch_value(3) == 40.0);
    CHECK(driver->get_switch(3));

    // Out of range while connected: InvalidValue, and the value stays.
    require_alpaca_error([&] { driver->set_switch_value(0, 2.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(3, 101.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(3, std::numeric_limits<double>::quiet_NaN()); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch(4, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_switch_value(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_name(4, "X"); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_switch_value(0) == 0.0);
    CHECK(driver->get_switch_value(3) == 40.0);

    // Async writes are not implemented on a connected driver.
    require_alpaca_error([&] { driver->set_async(0, true); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_async_value(3, 50.0); }, alpacacore::AlpacaError::NotImplemented);

    // DeviceState carries the three members of every port, then TimeStamp.
    const auto state = driver->get_device_state();
    REQUIRE(state.size() == 13);
    CHECK(state[0].name == "GetSwitch0");
    CHECK(std::get<bool>(state[0].value) == false);
    CHECK(state[10].name == "GetSwitchValue3");
    CHECK(std::get<double>(state[10].value) == 40.0);
    CHECK(state[12].name == "TimeStamp");

    driver->set_switch_name(2, "Flat Panel");
    CHECK(driver->get_switch_name(2) == "Flat Panel");

    // Disconnect leaves every port at its steady level: the boolean ports as commanded, the 40 % port settled ON,
    // and Port 3, which no client wrote, untouched. The fd is closed.
    driver->set_connected(false);
    CHECK(stub.open_fds() == 0);
    CHECK(last_raw_level(4) == 1);
    CHECK(last_raw_level(5) == 0);
    CHECK(last_raw_level(6) == -1);
    CHECK(last_raw_level(7) == 0);
    CHECK(driver->get_switch_name(2) == "Flat Panel");

    // A client that turns every port off before it disconnects finds every port off.
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_switch_value(3) == 100.0);  // the level close settled, not the duty
    for (int i = 0; i < 4; ++i) {
        driver->set_switch(i, false);
    }
    driver->set_connected(false);
    for (std::int32_t index = 4; index <= 7; ++index) {
        CHECK(last_raw_level(index) == 1);
    }
}

// ---- The two ioctl numberings (pwm_gpio.h): pwm_gpio_compat gets the corrected one, anything else the legacy one ----
//
// The OpenAstro mainline image replaces ZWO's pwm_gpio.ko with the clean-room pwm_gpio_compat, which implements the
// module's real command numbers. The backend picks the numbering at open() from the device's sysfs driver link; these
// cases point it at a fake /sys/dev/char tree through the factory's sysfs overload, and the stub plays the module the
// tree names (fake_zwo_asiair_plus_ioctl.h). The legacy cases above run on the default factory and are unchanged.
namespace {

using alpacacore::test::compat_device;
using alpacacore::test::IoctlCall;
using alpacacore::test::kAbiPwmEnable;
using alpacacore::test::kAbiSetLevel;
using alpacacore::test::kAbiSetMode;
using alpacacore::test::kGetLevel;
using alpacacore::test::kLegacyEnable;
using alpacacore::test::kLegacySetLevel;
using alpacacore::test::kLegacySetMode;
using alpacacore::test::StubDeviceOptions;
using alpacacore::test::StubModule;
using alpacacore::test::writes_in;

std::unique_ptr<alpacacore::SwitchDriver> make_on(const StubDeviceFile& device,
                                                  alpacacore::vendor::zwo::AsiairPlusSwitchConfig cfg =
                                                      alpacacore::vendor::zwo::default_asiair_plus_rk3568_config()) {
    cfg.device_path = device.path;
    return alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, cfg, device.sysfs_root());
}

std::vector<IoctlCall> stub_calls() {
    auto& st = ioctl_stub();
    std::lock_guard<std::mutex> lock(st.m);
    return st.calls;
}

// What a compat open() sends (#3567): one GET_LEVEL per DC port, kernel indices 4..7, each answering the pad (the
// stub's default pad is 1, ON).
std::vector<IoctlCall> compat_open_reads(std::int32_t p4 = 1, std::int32_t p5 = 1, std::int32_t p6 = 1,
                                         std::int32_t p7 = 1) {
    return {{kGetLevel, 4, p4, false}, {kGetLevel, 5, p5, false}, {kGetLevel, 6, p6, false}, {kGetLevel, 7, p7, false}};
}

std::vector<IoctlCall> concat(std::vector<IoctlCall> a, const std::vector<IoctlCall>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

void set_pad(std::int32_t kernel_index, std::int32_t level) {
    auto& st = ioctl_stub();
    std::lock_guard<std::mutex> lock(st.m);
    st.pad[kernel_index] = level;
}

std::int32_t pad_of(std::int32_t kernel_index) {
    auto& st = ioctl_stub();
    std::lock_guard<std::mutex> lock(st.m);
    const auto it = st.pad.find(kernel_index);
    return it != st.pad.end() ? it->second : st.default_pad;
}

// The legacy stream for a first ON write to DC port 1 (kernel index 4): SET_MODE(GPIO), ENABLE, SET_LEVEL(raw 0).
// Stock open() reads nothing, so it is the whole stream.
const std::vector<IoctlCall> kLegacyFirstOnPort1 = {
    {kLegacySetMode, 4, 1, false},
    {kLegacyEnable, 4, 0, false},
    {kLegacySetLevel, 4, 0, false},
};

StubDeviceOptions legacy_device(bool char_device, std::string sysfs_driver) {
    StubDeviceOptions options;
    options.module = StubModule::Legacy;
    options.char_device = char_device;
    options.sysfs_driver = std::move(sysfs_driver);
    return options;
}

// Connects a default driver on a fresh @p options device, sets Port @p port + 1 to @p on, reads it back and
// disconnects; returns every ioctl the stub saw.
std::vector<IoctlCall> calls_of_one_write(const StubDeviceOptions& options, int port, bool on) {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile device(options);
    auto driver = make_on(device);
    driver->set_connected(true);
    driver->set_switch(port, on);
    CHECK(driver->get_switch(port) == on);
    driver->set_connected(false);
    return stub_calls();
}

}  // namespace

TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: ON sends SET_MODE(GPIO), then SET_LEVEL(1)",
          "[zwo][switch][asiair-plus][unit][compat]") {
    CHECK(calls_of_one_write(compat_device(), 0, true) ==
          concat(compat_open_reads(), {{kAbiSetMode, 4, 1, false}, {kAbiSetLevel, 4, 1, false}}));
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: OFF sends SET_LEVEL(0)",
          "[zwo][switch][asiair-plus][unit][compat]") {
    CHECK(calls_of_one_write(compat_device(), 1, false) ==
          concat(compat_open_reads(), {{kAbiSetMode, 5, 1, false}, {kAbiSetLevel, 5, 0, false}}));
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: no PWM ENABLE or other command reaches the module",
          "[zwo][switch][asiair-plus][unit][compat]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile device(compat_device());
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.ports[3].pwm_enabled = true;
    auto driver = make_on(device, cfg);
    driver->set_connected(true);
    for (int i = 0; i < 3; ++i) {
        driver->set_switch(i, false);
        driver->set_switch(i, true);
    }
    driver->set_switch_value(3, 0.0);
    driver->set_switch_value(3, 100.0);
    driver->set_connected(false);
    const auto calls = stub_calls();
    REQUIRE_FALSE(calls.empty());
    for (const auto& call : calls) {
        CHECK(call.request != kAbiPwmEnable);
        CHECK((call.request == kAbiSetMode || call.request == kAbiSetLevel || call.request == kGetLevel));
        CHECK_FALSE(call.refused);
    }
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: SET_MODE once per line since open, SET_LEVEL every write",
          "[zwo][switch][asiair-plus][unit][compat]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile device(compat_device());
    auto driver = make_on(device);
    driver->set_connected(true);
    driver->set_switch(0, false);
    driver->set_switch(0, true);
    driver->set_switch(0, false);
    driver->set_switch(2, true);
    driver->set_connected(false);
    CHECK(stub_calls() == concat(compat_open_reads(), {
                                                          {kAbiSetMode, 4, 1, false},
                                                          {kAbiSetLevel, 4, 0, false},
                                                          {kAbiSetLevel, 4, 1, false},
                                                          {kAbiSetLevel, 4, 0, false},
                                                          {kAbiSetMode, 6, 1, false},
                                                          {kAbiSetLevel, 6, 1, false},
                                                      }));
    // A new open() starts over: it reads the levels the writes left, and the module is told the mode again before the
    // line's next level.
    {
        auto& st = ioctl_stub();
        std::lock_guard<std::mutex> lock(st.m);
        st.calls.clear();
    }
    driver->set_connected(true);
    CHECK_FALSE(driver->get_switch(0));  // read back off, as the last write left it
    driver->set_switch(0, true);
    driver->set_connected(false);
    CHECK(stub_calls() ==
          concat(compat_open_reads(0, 1, 1, 1), {{kAbiSetMode, 4, 1, false}, {kAbiSetLevel, 4, 1, false}}));
}

// Decision 0021 rule 1 and the RK3568 open() rule (zwo.instructions.md): a connect reads each port (#3567) and
// writes nothing. A PWM port the read armed is settled at close at the level it holds, so no pad changes either way.
// Falsified by: pwm_gpio_misc_backend.cpp open() returning no levels on Compat (ports 2 and 4 read on), or
// read_levels_compat() writing a level (a SET_LEVEL among the connect's calls).
TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: connect reads each port's pad, and no pad changes",
          "[zwo][switch][asiair-plus][unit][compat][power-on]") {
    StubDeviceFile device(compat_device());
    set_pad(5, 0);
    set_pad(7, 0);
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.ports[3].pwm_enabled = true;
    auto driver = make_on(device, cfg);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(device.open_fds() == 1);
    auto& st = ioctl_stub();
    std::vector<IoctlCall> at_connect;
    {
        // Bounded wait for a write that must not come (a PWM worker's first pass is immediate).
        std::unique_lock<std::mutex> lock(st.m);
        st.cv.wait_for(lock, std::chrono::milliseconds(300), [&] { return !writes_in(st.calls).empty(); });
        at_connect = st.calls;
    }
    CHECK(at_connect == compat_open_reads(1, 0, 1, 0));
    CHECK(driver->get_switch(0));
    CHECK_FALSE(driver->get_switch(1));
    CHECK(driver->get_switch(2));
    CHECK_FALSE(driver->get_switch(3));
    CHECK(driver->get_switch_value(3) == 0.0);  // a PWM port reads its steady duty
    driver->set_connected(false);
    CHECK(device.open_fds() == 0);
    CHECK(pad_of(4) == 1);
    CHECK(pad_of(5) == 0);
    CHECK(pad_of(6) == 1);
    CHECK(pad_of(7) == 0);
    // Only the armed PWM port is settled, at the level it read: its first write since the open.
    CHECK(writes_in(stub_calls()) == std::vector<IoctlCall>{{kAbiSetMode, 7, 1, false}, {kAbiSetLevel, 7, 0, false}});
}

// #3567, the rig's case: a port turned off, then a service restart (a new driver on the same device). Before the fix
// the new driver read every port on while port 2 was off.
// Falsified by: pwm_gpio_misc_backend.cpp open() returning no levels on Compat (port 2 reads on after the restart).
TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: a port turned off reads off after a restart",
          "[zwo][switch][asiair-plus][unit][compat][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile device(compat_device());
    {
        auto driver = make_on(device);
        driver->set_connected(true);
        driver->set_switch(1, false);
        driver->set_connected(false);
    }
    auto restarted = make_on(device);
    restarted->set_connected(true);
    CHECK(restarted->get_switch(0));
    CHECK_FALSE(restarted->get_switch(1));
    CHECK(restarted->get_switch(2));
    CHECK(restarted->get_switch(3));
    restarted->set_connected(false);
}

// A level the module will not give keeps the old behaviour, the "on" cache, and the Connect: SoftPwmPorts refuses a
// shorter vector, so the read is all or nothing.
// Falsified by: pwm_gpio_misc_backend.cpp read_levels_compat() skipping a failed read in place of returning none (the
// Connect fails on the short vector), or throwing on it (the Connect fails).
TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: a failed level read keeps the on cache and the Connect",
          "[zwo][switch][asiair-plus][unit][compat][power-on]") {
    StubDeviceFile device(compat_device());
    set_pad(5, 0);
    {
        auto& st = ioctl_stub();
        std::lock_guard<std::mutex> lock(st.m);
        st.fail_request = kGetLevel;
        st.fail_index = 6;
        st.fail_errno = EIO;
    }
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.find("PWM_GPIO_ABI_GET_LEVEL failed on kernel index 6") != std::string_view::npos) {
            ++warnings;
        }
    });
    auto driver = make_on(device);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    for (int i = 0; i < 4; ++i) {
        CHECK(driver->get_switch(i));  // port 2 too: no level was taken
    }
    CHECK(warnings.load() == 1);
    CHECK(writes_in(stub_calls()).empty());
    driver->set_connected(false);
}

// A connect whose read fails after one that read: the 30 % close kept for a reconnect is reported at the level close
// settled (100), not as a duty no worker drives, and nothing is written.
// Falsified by: soft_pwm_ports.cpp open() without the partial-duty collapse on an unread line (the port reports 30).
TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: a failed read after a kept duty reports the settled level",
          "[zwo][switch][asiair-plus][unit][compat][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile device(compat_device());
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.ports[3].pwm_enabled = true;
    auto driver = make_on(device, cfg);
    driver->set_connected(true);
    driver->set_switch_value(3, 30.0);
    driver->set_connected(false);
    REQUIRE(pad_of(7) == 1);  // duty 30 settles ON
    auto& st = ioctl_stub();
    {
        std::lock_guard<std::mutex> lock(st.m);
        st.fail_request = kGetLevel;
        st.fail_index = 5;
        st.calls.clear();
    }
    driver->set_connected(true);
    CHECK(driver->get_switch_value(3) == 100.0);
    {
        // Bounded wait for a write that must not come: the port is unarmed.
        std::unique_lock<std::mutex> lock(st.m);
        CHECK_FALSE(st.cv.wait_for(lock, std::chrono::milliseconds(300), [&] { return !writes_in(st.calls).empty(); }));
    }
    driver->set_connected(false);
    CHECK(writes_in(stub_calls()).empty());
}

// Decision 0021: a cache whose steady level matches the line is kept, so a reconnect resumes a PWM duty, as on the
// libgpiod boards. Close settled the 50 % port ON; the reconnect reads 1 and keeps 50.
// Falsified by: pwm_gpio_misc_backend.cpp open() returning no levels on Compat (the reconnect reports the 100 close
// wrote into the cache and sends no edge).
TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: a reconnect keeps a partial duty and resumes it",
          "[zwo][switch][asiair-plus][unit][compat]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile device(compat_device());
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.ports[3].pwm_enabled = true;
    auto driver = make_on(device, cfg);
    driver->set_connected(true);
    driver->set_switch_value(3, 50.0);
    driver->set_connected(false);
    CHECK(pad_of(7) == 1);  // duty 50 settles ON
    auto& st = ioctl_stub();
    int off_before = 0;
    {
        std::lock_guard<std::mutex> lock(st.m);
        off_before = st.off_writes;
    }
    driver->set_connected(true);
    CHECK(driver->get_switch_value(3) == 50.0);
    {
        std::unique_lock<std::mutex> lock(st.m);
        CHECK(st.cv.wait_for(lock, std::chrono::seconds(5), [&] { return st.off_writes > off_before; }));
    }
    driver->set_connected(false);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: soft-PWM edges are SET_LEVEL only and close settles ON",
          "[zwo][switch][asiair-plus][unit][compat]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile device(compat_device());
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.ports[3].pwm_enabled = true;
    auto driver = make_on(device, cfg);
    driver->set_connected(true);
    driver->set_switch_value(3, 50.0);
    auto& st = ioctl_stub();
    {
        // Several edges of the 50 Hz waveform, both levels among them.
        std::unique_lock<std::mutex> lock(st.m);
        REQUIRE(
            st.cv.wait_for(lock, std::chrono::seconds(5), [&] { return st.off_writes >= 2 && st.levels.size() >= 4; }));
    }
    driver->set_connected(false);
    const auto calls = writes_in(stub_calls());
    REQUIRE(calls.size() >= 5);
    CHECK(calls.front() == IoctlCall{kAbiSetMode, 7, 1, false});
    for (std::size_t i = 1; i < calls.size(); ++i) {
        CHECK(calls[i].request == kAbiSetLevel);
        CHECK(calls[i].index == 7);
        CHECK((calls[i].value == 0 || calls[i].value == 1));
        CHECK_FALSE(calls[i].refused);
    }
    CHECK(calls.back().value == 1);  // duty 50 settles ON, level 1 on this module
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - pwm_gpio_compat: off at server start sends SET_LEVEL(0) to every port",
          "[zwo][switch][asiair-plus][unit][compat][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    StubDeviceFile device(compat_device());
    auto cfg = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
    cfg.power_on_state = alpacacore::util::PowerOnState::Off;
    auto driver = make_on(device, cfg);
    driver->apply_power_on_state(true);
    CHECK_FALSE(driver->get_connected());
    for (std::int32_t index = 4; index <= 7; ++index) {
        CHECK(last_raw_level(index) == 0);
    }
    {
        auto& st = ioctl_stub();
        std::lock_guard<std::mutex> lock(st.m);
        CHECK(st.off_writes == 4);
        CHECK(st.refused.empty());
    }
    driver->set_connected(true);
    for (int i = 0; i < 4; ++i) {
        CHECK_FALSE(driver->get_switch(i));
    }
    driver->set_connected(false);
}

// Fail toward stock: only a character device whose sysfs driver is exactly pwm_gpio_compat gets the corrected
// numbering.
TEST_CASE("ZWO ASIAIR Plus Switch Driver - a plain file keeps the legacy numbering whatever sysfs names",
          "[zwo][switch][asiair-plus][unit][compat]") {
    CHECK(calls_of_one_write(legacy_device(false, "pwm_gpio_compat"), 0, true) == kLegacyFirstOnPort1);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - a character device driven by ZWO's pwm_gpio keeps the legacy numbering",
          "[zwo][switch][asiair-plus][unit][compat]") {
    CHECK(calls_of_one_write(legacy_device(true, "pwm_gpio"), 0, true) == kLegacyFirstOnPort1);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - a character device with no sysfs driver link keeps the legacy numbering",
          "[zwo][switch][asiair-plus][unit][compat]") {
    CHECK(calls_of_one_write(legacy_device(true, ""), 0, true) == kLegacyFirstOnPort1);
}

TEST_CASE("ZWO ASIAIR Plus Switch Driver - a driver name that only begins with pwm_gpio_compat keeps the legacy one",
          "[zwo][switch][asiair-plus][unit][compat]") {
    CHECK(calls_of_one_write(legacy_device(true, "pwm_gpio_compat_old"), 0, true) == kLegacyFirstOnPort1);
}

// ---- #2895: the pwm_gpio backend's failure paths, at its own seam ----

namespace {

// One write through a backend opened on @p device for line 0, with @p failing answered -1 by the module.
bool write_with_failing(const alpacacore::test::StubDeviceOptions& device, unsigned long failing) {
    StubDeviceFile dev(device);
    alpacacore::vendor::zwo::PwmGpioMiscBackend backend(dev.sysfs_root());
    (void)backend.open(dev.path, {0});
    {
        std::lock_guard<std::mutex> lock(ioctl_stub().m);
        ioctl_stub().fail_request = failing;
    }
    const bool failed_write = backend.write(0, true);
    {
        std::lock_guard<std::mutex> lock(ioctl_stub().m);
        ioctl_stub().fail_request = 0;
    }
    // A line whose setup failed is set up again on the next write.
    const bool next = backend.write(0, true);
    CHECK(next);
    return failed_write;
}

}  // namespace

TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - a refused SET_MODE, ENABLE or SET_LEVEL fails the write",
          "[zwo][switch][asiair-plus][unit]") {
    const alpacacore::test::StubDeviceOptions legacy;
    CHECK_FALSE(write_with_failing(legacy, alpacacore::test::kLegacySetMode));
    CHECK_FALSE(write_with_failing(legacy, alpacacore::test::kLegacyEnable));
    CHECK_FALSE(write_with_failing(legacy, alpacacore::test::kLegacySetLevel));
    CHECK_FALSE(write_with_failing(alpacacore::test::compat_device(), alpacacore::test::kAbiSetMode));
    CHECK_FALSE(write_with_failing(alpacacore::test::compat_device(), alpacacore::test::kAbiSetLevel));
}

// #3567: what open() reports. pwm_gpio_compat's GET_LEVEL reads the pad, so open() answers one 0/1 level per line in
// the order given; a value the module should never give (negative) is treated as a failed read; stock's GET_LEVEL is
// its last-write cache (0 at boot), so on stock open() reads nothing at all.
// Falsified by: pwm_gpio_misc_backend.cpp read_levels_compat() pushing level.level unnormalised (2 is returned), or
// without the negative check (the -5 pad reads as on and four levels are returned), or open() reading on Legacy too
// (stock's cache answers four zeros).
TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - open() reports compat pads as 0 or 1, and nothing on stock",
          "[zwo][switch][asiair-plus][unit][compat]") {
    {
        StubDeviceFile dev(alpacacore::test::compat_device());
        set_pad(5, 0);
        set_pad(6, 2);
        alpacacore::vendor::zwo::PwmGpioMiscBackend backend(dev.sysfs_root());
        CHECK(backend.open(dev.path, {0, 1, 2, 3}) == std::vector<int>{1, 0, 1, 1});
        CHECK(writes_in(stub_calls()).empty());
        backend.close();
        set_pad(6, -5);
        CHECK(backend.open(dev.path, {0, 1, 2, 3}).empty());
        backend.close();
        CHECK(backend.open(dev.path, {3, 1}) == std::vector<int>{1, 0});  // in the order given
    }
    {
        StubDeviceFile dev;  // stock pwm_gpio.ko
        alpacacore::vendor::zwo::PwmGpioMiscBackend backend(dev.sysfs_root());
        CHECK(backend.open(dev.path, {0, 1, 2, 3}).empty());
        CHECK(stub_calls().empty());
    }
}

TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - an unknown line, a closed backend and a missing device",
          "[zwo][switch][asiair-plus][unit]") {
    StubDeviceFile dev;
    alpacacore::vendor::zwo::PwmGpioMiscBackend backend(dev.sysfs_root());
    CHECK_FALSE(backend.write(0, true));  // never opened
    (void)backend.open(dev.path, {0});
    CHECK_FALSE(backend.write(1, true));  // one line was opened
    CHECK(backend.write(0, true));

    alpacacore::vendor::zwo::PwmGpioMiscBackend missing(dev.sysfs_root());
    require_alpaca_error([&] { (void)missing.open(std::string(dev.path) + "-missing", {0}); },
                         alpacacore::AlpacaError::NotConnected);
}
