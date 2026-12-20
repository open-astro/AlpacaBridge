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
#include <alpacacore/vendor/skywatcher/skywatcher_synlink_switch_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_synlink_sysfs.h"
#include "fake_task_clock.h"

namespace {

using alpacacore::test::FakeSynlinkSysfs;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::vendor::skywatcher::create_synlink_switch;
using alpacacore::vendor::skywatcher::SynlinkSwitchConfig;
using Catch::Approx;

constexpr auto kBound = std::chrono::seconds(5);
const std::string kChip0 = "/sys/class/pwm/pwmchip0/pwm0/";
const std::string kChip1 = "/sys/class/pwm/pwmchip1/pwm0/";

// The fake, the clock and the driver, destroyed driver first.
struct Rig {
    FakeTaskClock clock;
    FakeSynlinkSysfs sysfs;
    std::unique_ptr<alpacacore::SwitchDriver> driver;

    explicit Rig(int device_number = 0, SynlinkSwitchConfig config = {})
        : driver(create_synlink_switch(device_number, config, sysfs, clock)) {}

    void connect() { REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound)); }
    void poll() { alpacacore::test::tick(clock, std::chrono::seconds(1), kBound); }
};

}  // namespace

TEST_CASE("Sky-Watcher SynLink Switch Driver - Defaults", "[skywatcher][switch][unit]") {
    Rig rig;
    auto& d = *rig.driver;
    REQUIRE(d.get_device_type() == alpacacore::DeviceType::Switch);
    REQUIRE(d.get_device_number() == 0);
    REQUIRE_FALSE(d.get_connected());
    CHECK(d.get_name() == "Sky-Watcher SynLink");
    REQUIRE(d.get_max_switch() == 5);
    CHECK(d.get_can_write(0));
    CHECK(d.get_can_write(1));
    CHECK_FALSE(d.get_can_write(2));
    CHECK_FALSE(d.get_can_write(3));
    CHECK_FALSE(d.get_can_write(4));
    for (int id = 0; id < 5; ++id) CHECK_FALSE(d.get_can_async(id));
    CHECK(d.get_switch_name(0) == "Dew Heater 1");
    CHECK(d.get_switch_name(1) == "Dew Heater 2");
    CHECK(d.get_switch_name(2) == "Input Voltage");
    CHECK(d.get_switch_name(3) == "Ambient Temperature");
    CHECK(d.get_switch_name(4) == "SoC Temperature");
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - Device metadata", "[skywatcher][switch][unit]") {
    Rig rig(3);
    auto& d = *rig.driver;
    CHECK(d.get_device_number() == 3);
    CHECK(d.get_description() ==
          "Sky-Watcher SynLink dew heaters and sensors (/sys/class/pwm/pwmchip0, /sys/class/pwm/pwmchip1, "
          "/sys/bus/iio/devices/iio:device0)");
    CHECK(d.get_driver_info() == "AlpacaCore Sky-Watcher SynLink Switch");
    CHECK(d.get_driver_version() == alpacacore::kVersion);
    CHECK(d.get_interface_version() == 3);
    CHECK(d.get_unique_id() == "SkyWatcher_SynLink_3");
    CHECK(d.get_switch_description(0) == "SynLink dew heater (port 11, nearer the power input, PWM 0-100%)");
    CHECK(d.get_switch_description(3) == "Temperature probe on the sensor port, 10k NTC (degC, read-only)");
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - Per-port ranges", "[skywatcher][switch][unit]") {
    Rig rig;
    auto& d = *rig.driver;
    CHECK(d.get_min_switch_value(0) == 0.0);
    CHECK(d.get_max_switch_value(0) == 100.0);
    CHECK(d.get_switch_step(0) == 1.0);
    CHECK(d.get_min_switch_value(2) == 0.0);
    CHECK(d.get_max_switch_value(2) == 30.0);
    CHECK(d.get_switch_step(2) == 0.01);
    CHECK(d.get_min_switch_value(3) == -40.0);
    CHECK(d.get_max_switch_value(3) == 125.0);
    CHECK(d.get_min_switch_value(4) == -40.0);
    CHECK(d.get_max_switch_value(4) == 125.0);
}

TEST_CASE(
    "Sky-Watcher SynLink Switch Driver - a connect after boot takes a disabled heater over at 0 in the safe order",
    "[skywatcher][switch][unit]") {
    Rig rig;
    rig.connect();
    CHECK(rig.driver->get_switch_value(0) == 0.0);
    const std::vector<std::string> expected{kChip0 + "duty_cycle=0", kChip0 + "period=2000000000",
                                            kChip0 + "polarity=normal", kChip0 + "enable=1", kChip0 + "duty_cycle=0"};
    const auto writes = rig.sysfs.writes();
    REQUIRE(writes.size() == 10);
    CHECK(std::vector<std::string>(writes.begin(), writes.begin() + 5) == expected);
    CHECK(rig.sysfs.get(kChip1 + "polarity") == "normal");
    CHECK(rig.sysfs.get(kChip1 + "enable") == "1");
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - an inversed running heater is taken over at the level on its jack",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.sysfs.set(kChip0 + "period", "1000000");
    rig.sysfs.set(kChip0 + "duty_cycle", "250000");
    rig.sysfs.set(kChip0 + "enable", "1");
    rig.connect();
    // Inversed at 25 % duty drives the jack 75 % of the time.
    CHECK(rig.driver->get_switch_value(0) == 75.0);
    CHECK(rig.sysfs.get(kChip0 + "duty_cycle") == "1500000000");
    CHECK(rig.sysfs.get(kChip0 + "period") == "2000000000");
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - a heater already at the stock setup is not rewritten",
          "[skywatcher][switch][unit]") {
    Rig rig;
    for (const auto& chip : {kChip0, kChip1}) {
        rig.sysfs.set(chip + "period", "2000000000");
        rig.sysfs.set(chip + "duty_cycle", "800000000");
        rig.sysfs.set(chip + "polarity", "normal");
        rig.sysfs.set(chip + "enable", "1");
    }
    rig.connect();
    CHECK(rig.sysfs.writes().empty());
    CHECK(rig.driver->get_switch_value(1) == 40.0);
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - a heater write sets its duty and a disconnect keeps it",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.connect();
    rig.driver->set_switch_value(1, 40);
    CHECK(rig.sysfs.get(kChip1 + "duty_cycle") == "800000000");
    CHECK(rig.driver->get_switch_value(1) == 40.0);
    CHECK(rig.driver->get_switch(1));
    rig.driver->set_switch(0, true);
    CHECK(rig.sysfs.get(kChip0 + "duty_cycle") == "2000000000");
    rig.sysfs.clear_writes();
    rig.driver->set_connected(false);
    CHECK(rig.sysfs.writes().empty());
    CHECK(rig.sysfs.get(kChip1 + "duty_cycle") == "800000000");
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - sensors read the input voltage and temperatures",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.connect();
    CHECK(rig.driver->get_switch_value(2) == Approx(12.77).margin(0.01));
    CHECK(rig.driver->get_switch_value(3) == Approx(21.7).margin(0.1));
    CHECK(rig.driver->get_switch_value(4) == Approx(31.875));
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage1_raw", "400");
    rig.poll();
    CHECK(rig.driver->get_switch_value(2) == Approx(11.28).margin(0.01));
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - no probe in the sensor port is a DriverException on that switch only",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage2_raw", "895");
    rig.connect();
    require_alpaca_error([&] { (void)rig.driver->get_switch_value(3); }, alpacacore::AlpacaError::DriverException);
    CHECK(rig.driver->get_switch_value(2) > 0.0);
    bool has_ambient = false;
    for (const auto& entry : rig.driver->get_device_state()) {
        if (entry.name == "GetSwitchValue3") has_ambient = true;
    }
    CHECK_FALSE(has_ambient);
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - NTC and input conversions match the stock firmware",
          "[skywatcher][switch][unit]") {
    using alpacacore::vendor::skywatcher::synlink_input_volts;
    using alpacacore::vendor::skywatcher::synlink_ntc_celsius;
    CHECK(synlink_input_volts(453, 1.7578125) == Approx(12.770).margin(0.005));
    REQUIRE(synlink_ntc_celsius(550).has_value());
    CHECK(*synlink_ntc_celsius(550) == Approx(21.7).margin(0.1));
    REQUIRE(synlink_ntc_celsius(512).has_value());
    CHECK(*synlink_ntc_celsius(512) == Approx(25.0).margin(0.01));
    CHECK_FALSE(synlink_ntc_celsius(895).has_value());
    CHECK_FALSE(synlink_ntc_celsius(10).has_value());
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - an unexported channel is exported at connect",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.sysfs.unexport_pwm("/sys/class/pwm/pwmchip1");
    rig.connect();
    const auto writes = rig.sysfs.writes();
    CHECK(std::find(writes.begin(), writes.end(), "/sys/class/pwm/pwmchip1/export=0") != writes.end());
    CHECK(rig.sysfs.get(kChip1 + "enable") == "1");
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - a channel the service cannot write fails the connect",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.sysfs.refuse_writes_to(kChip0 + "duty_cycle");
    require_alpaca_error([&] { rig.driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - a board that is not a SynLink fails the connect",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/name", "fe720000.adc");
    require_alpaca_error([&] { rig.driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.sysfs.writes().empty());
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - Value range validation", "[skywatcher][switch][unit]") {
    Rig rig;
    auto& d = *rig.driver;
    // Disconnected: the range precedes the connection.
    require_alpaca_error([&] { d.set_switch_value(0, 101); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(0, -1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(2, 31); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(3, -41); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(1, std::numeric_limits<double>::quiet_NaN()); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(5, 0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(2, 12); }, alpacacore::AlpacaError::NotConnected);
    rig.connect();
    require_alpaca_error([&] { d.set_switch_value(0, 100.6); }, alpacacore::AlpacaError::InvalidValue);
    // A sensor in range: read-only.
    require_alpaca_error([&] { d.set_switch_value(2, 12); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { d.set_switch(4, true); }, alpacacore::AlpacaError::NotImplemented);
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - State machine", "[skywatcher][switch][unit]") {
    Rig rig;
    auto& d = *rig.driver;
    CHECK(d.get_device_state().empty());
    rig.connect();
    CHECK(d.get_connected());
    CHECK(d.get_state_change_complete(0));
    CHECK_FALSE(d.get_device_state().empty());
    d.set_connected(false);
    CHECK_FALSE(d.get_connected());
    require_alpaca_error([&] { (void)d.get_switch_value(2); }, alpacacore::AlpacaError::NotConnected);
    rig.connect();
    CHECK(d.get_switch_value(4) == Approx(31.875));
}

TEST_CASE("Sky-Watcher SynLink Switch Driver - Unsupported methods", "[skywatcher][switch][unit]") {
    Rig rig;
    rig.connect();
    require_alpaca_error([&] { rig.driver->set_async(0, true); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { rig.driver->set_async_value(0, 50); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)rig.driver->action("anything", ""); },
                         alpacacore::AlpacaError::ActionNotImplemented);
}
