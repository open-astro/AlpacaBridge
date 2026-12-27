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
#include <alpacacore/vendor/skywatcher/skywatcher_synlink_switch_driver.h>
#include <alpacacore/version.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_synlink_sysfs.h"
#include "fake_task_clock.h"
#include "power_port_test_dir.h"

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
    CHECK(d.get_description() == "Sky-Watcher SynLink dew heaters and sensors");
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
    CHECK(d.get_min_switch_value(3) == -11.0);
    CHECK(d.get_max_switch_value(3) == 131.0);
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

TEST_CASE("Sky-Watcher SynLink Switch Driver - every probe reading lies in its range, and past it the error says so",
          "[skywatcher][switch][unit]") {
    const std::string kNtc = "/sys/bus/iio/devices/iio:device0/in_voltage2_raw";
    Rig rig;
    rig.sysfs.set(kNtc, "879");  // the coldest count read as a probe
    rig.connect();
    auto& d = *rig.driver;
    CHECK(d.get_switch_value(3) == Approx(-10.7).margin(0.1));
    CHECK(d.get_switch_value(3) >= d.get_min_switch_value(3));
    rig.sysfs.set(kNtc, "31");  // the hottest
    rig.poll();
    CHECK(d.get_switch_value(3) == Approx(130.7).margin(0.1));
    CHECK(d.get_switch_value(3) <= d.get_max_switch_value(3));

    rig.sysfs.set(kNtc, "880");
    rig.poll();
    CHECK(alpacacore::test::alpaca_error_message([&] { (void)d.get_switch_value(3); },
                                                 alpacacore::AlpacaError::DriverException) ==
          "The SynLink sensor port has no temperature probe, or one colder than about -10 degC");
}

// Issue #3922. Falsified by: power_port_switch_driver.h get_switch() comparing with 0 instead of the port's minimum.
TEST_CASE("Sky-Watcher SynLink Switch Driver - GetSwitch is true for a temperature below 0 degC",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage2_raw", "820");
    rig.sysfs.set("/sys/class/thermal/thermal_zone0/temp", "-5000");
    rig.connect();
    REQUIRE(rig.driver->get_switch_value(3) < 0.0);
    CHECK(rig.driver->get_switch(3));
    CHECK(rig.driver->get_switch_value(4) == Approx(-5.0));
    CHECK(rig.driver->get_switch(4));
    CHECK_FALSE(rig.driver->get_switch(0));  // a heater at 0 %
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

// Falsified by: alpacadriver.h command_blind() returning an empty string instead of throwing.
TEST_CASE("Sky-Watcher SynLink Switch Driver - Commands and Actions are refused and write nothing",
          "[skywatcher][switch][unit]") {
    const bool connected = GENERATE(false, true);
    CAPTURE(connected);
    Rig rig;
    auto& d = *rig.driver;
    if (connected) rig.connect();
    rig.sysfs.clear_writes();
    CHECK(d.get_supported_actions().empty());
    CHECK_FALSE(d.can_action("anything"));
    require_alpaca_error([&] { (void)d.action("anything", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    for (const bool raw : {false, true}) {
        require_alpaca_error([&] { (void)d.command_blind("x", raw); }, alpacacore::AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { (void)d.command_bool("x", raw); }, alpacacore::AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { (void)d.command_string("x", raw); }, alpacacore::AlpacaError::MethodNotImplemented);
    }
    CHECK(rig.sysfs.writes().empty());
}

// Falsified by: switch_driver.h cancel_async() without its Connected check (CancelAsync while disconnected is not
// NotConnected).
TEST_CASE("Sky-Watcher SynLink Switch Driver - the async members check the id, then the connection",
          "[skywatcher][switch][unit]") {
    Rig rig;
    auto& d = *rig.driver;
    const auto refuse_all = [&](int id, int code) {
        CAPTURE(id);
        require_alpaca_error([&] { d.set_async(id, true); }, code);
        require_alpaca_error([&] { d.set_async_value(id, 1.0); }, code);
        require_alpaca_error([&] { d.cancel_async(id); }, code);
    };
    for (const int id : {-1, 5}) {
        refuse_all(id, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)d.get_can_async(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)d.get_state_change_complete(id); }, alpacacore::AlpacaError::InvalidValue);
    }
    refuse_all(0, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_state_change_complete(0); }, alpacacore::AlpacaError::NotConnected);

    rig.connect();
    rig.sysfs.clear_writes();
    refuse_all(0, alpacacore::AlpacaError::MethodNotImplemented);  // a heater
    refuse_all(2, alpacacore::AlpacaError::MethodNotImplemented);  // a sensor
    CHECK(d.get_state_change_complete(2));
    CHECK(rig.sysfs.writes().empty());
}

// Falsified by: power_port_switch_driver.h set_switch_name() storing the name under id 0 (switch 3 keeps its default).
TEST_CASE("Sky-Watcher SynLink Switch Driver - a SwitchName is kept for its own switch across a reconnect",
          "[skywatcher][switch][unit]") {
    Rig rig;
    auto& d = *rig.driver;
    for (const int id : {-1, 5}) {
        require_alpaca_error([&] { d.set_switch_name(id, "x"); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)d.get_switch_name(id); }, alpacacore::AlpacaError::InvalidValue);
    }
    d.set_switch_name(3, "Dew probe");  // the names need no connection
    rig.connect();
    d.set_switch_name(1, "Guide scope");
    d.set_connected(false);
    rig.connect();
    CHECK(d.get_switch_name(0) == "Dew Heater 1");
    CHECK(d.get_switch_name(1) == "Guide scope");
    CHECK(d.get_switch_name(3) == "Dew probe");
}

// Falsified by: async_connectable.h disconnect() starting a connect task (Connected stays true).
TEST_CASE("Sky-Watcher SynLink Switch Driver - Connect and Disconnect run in the background and Connecting shows it",
          "[skywatcher][switch][unit]") {
    alpacacore::test::Latch connecting;
    alpacacore::test::Latch disconnecting;
    Rig rig;
    auto& d = *rig.driver;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "run_connection_task: entry connect=true")
                                                     connecting.block();
                                                 if (message == "run_connection_task: entry connect=false")
                                                     disconnecting.block();
                                             });
    const alpacacore::test::ReleaseLatchOnExit release_connect{connecting};
    const alpacacore::test::ReleaseLatchOnExit release_disconnect{disconnecting};
    const auto idle = [&] { return !d.get_connecting(); };
    CHECK_FALSE(d.get_connecting());

    d.connect();
    REQUIRE(connecting.wait_entered());
    CHECK(d.get_connecting());
    CHECK_FALSE(d.get_connected());
    connecting.release();
    REQUIRE(alpacacore::test::wait_until(idle, kBound));
    REQUIRE(d.get_connected());
    d.set_switch_value(0, 40);

    d.disconnect();
    REQUIRE(disconnecting.wait_entered());
    CHECK(d.get_connecting());
    disconnecting.release();
    REQUIRE(alpacacore::test::wait_until(idle, kBound));
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_last_connect_error().empty());
    require_alpaca_error([&] { (void)d.get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.sysfs.get(kChip0 + "duty_cycle") == "800000000");  // the heater keeps its 40% of the 2 s period
}

namespace {

// A SynLink sysfs layout in a temporary directory, for the real file reader and writer. The heaters start at the
// stock setup (enabled, 2 s period, normal polarity, off), so a connect writes nothing; every value ends in a newline,
// as the kernel's attributes do.
class SynlinkSysfsTree {
public:
    SynlinkSysfsTree() {
        static std::atomic<int> counter{0};
        dir_ = std::filesystem::temp_directory_path() /
               ("synlink_sysfs_" + std::to_string(::getpid()) + "_" + std::to_string(counter++));
        for (const char* chip : {"pwmchip0", "pwmchip1"}) {
            const auto pwm = dir_ / chip / "pwm0";
            put(pwm / "enable", "1");
            put(pwm / "period", "2000000000");
            put(pwm / "duty_cycle", "0");
            put(pwm / "polarity", "normal");
        }
        put(dir_ / "saradc" / "name", "fe720000.saradc");
        put(dir_ / "saradc" / "in_voltage_scale", "1.757812500");
        put(dir_ / "saradc" / "in_voltage1_raw", "453");
        put(dir_ / "saradc" / "in_voltage2_raw", "550");
        put(dir_ / "thermal" / "type", "cpu-thermal");
        put(dir_ / "thermal" / "temp", "31875");
    }
    ~SynlinkSysfsTree() {
        std::error_code ec;
        std::filesystem::remove_all(dir_, ec);
    }
    SynlinkSysfsTree(const SynlinkSysfsTree&) = delete;
    SynlinkSysfsTree& operator=(const SynlinkSysfsTree&) = delete;

    SynlinkSwitchConfig config() const {
        SynlinkSwitchConfig config;
        config.pwm_chips = {(dir_ / "pwmchip0").string(), (dir_ / "pwmchip1").string()};
        config.saradc = (dir_ / "saradc").string();
        config.thermal_zone = (dir_ / "thermal").string();
        return config;
    }

    std::filesystem::path path(const std::string& relative) const { return dir_ / relative; }

    std::string read(const std::string& relative) const {
        std::ifstream in(dir_ / relative);
        std::stringstream text;
        text << in.rdbuf();
        return text.str();
    }

private:
    static void put(const std::filesystem::path& file, const std::string& value) {
        std::filesystem::create_directories(file.parent_path());
        std::ofstream(file) << value << "\n";
    }

    std::filesystem::path dir_;
};

}  // namespace

// Falsified by: RealSynlinkSysfs::read() keeping the kernel's trailing newline (the SARADC name check fails and the
// connect is refused), or RealSynlinkSysfs::write() not reaching the file (the duty_cycle file keeps 0).
TEST_CASE("Sky-Watcher SynLink Switch Driver - the real sysfs reader and writer serve the heaters and sensors",
          "[skywatcher][switch][unit]") {
    SynlinkSysfsTree tree;
    auto driver = create_synlink_switch(0, tree.config());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_switch_value(2) == Approx(453 * 1.7578125 / 1000.0 * 16.0376));
    CHECK(driver->get_switch_value(4) == Approx(31.875));
    driver->set_switch_value(0, 50);
    CHECK(tree.read("pwmchip0/pwm0/duty_cycle") == "1000000000");
    CHECK(driver->get_switch_value(0) == Approx(50));
    driver->set_connected(false);
}

// Falsified by: RealSynlinkSysfs::write() taking a short or failed write(2) as success (the heater reads 50 while the
// kernel never took the duty), or SynlinkPorts::set_value() not raising the refused write.
TEST_CASE("Sky-Watcher SynLink Switch Driver - a heater write the kernel fails is a DriverException",
          "[skywatcher][switch][unit]") {
    SynlinkSysfsTree tree;
    auto driver = create_synlink_switch(0, tree.config());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    // /dev/full fails every write(2) with ENOSPC, after the connect has read the channel.
    const auto duty = tree.path("pwmchip1/pwm0/duty_cycle");
    std::filesystem::remove(duty);
    std::filesystem::create_symlink("/dev/full", duty);
    require_alpaca_error([&] { driver->set_switch_value(1, 50); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_switch_value(1) == Approx(0));
    driver->set_connected(false);
}

// Falsified by: SynlinkPorts::claim_heater() going on when the export write cannot even open the file (the connect
// succeeds over a channel that does not exist).
TEST_CASE("Sky-Watcher SynLink Switch Driver - a channel that cannot be exported fails the connect",
          "[skywatcher][switch][unit]") {
    SynlinkSysfsTree tree;
    std::filesystem::remove_all(tree.path("pwmchip1/pwm0"));
    auto driver = create_synlink_switch(0, tree.config());
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: RealSynlinkSysfs::read() answering "" for a path that opens but cannot be read (EISDIR), or
// claim_all() not checking the thermal zone (the connect succeeds on a board without the SoC zone).
TEST_CASE("Sky-Watcher SynLink Switch Driver - an unreadable thermal zone fails the connect",
          "[skywatcher][switch][unit]") {
    SynlinkSysfsTree tree;
    std::filesystem::remove(tree.path("thermal/type"));
    std::filesystem::create_directories(tree.path("thermal/type"));
    auto driver = create_synlink_switch(0, tree.config());
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: claim_heater() taking an unparsable PWM attribute as 0 (the connect claims a channel it cannot read).
TEST_CASE("Sky-Watcher SynLink Switch Driver - an unparsable PWM attribute fails the connect",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.sysfs.set(kChip0 + "enable", "x");
    require_alpaca_error([&] { rig.driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
}

// Falsified by: probe() taking an unparsable SARADC scale as a reading, or open() connecting when the first sensor
// read fails.
TEST_CASE("Sky-Watcher SynLink Switch Driver - an unparsable sensor reading fails the connect",
          "[skywatcher][switch][unit]") {
    Rig rig;
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage_scale", "abc");
    require_alpaca_error([&] { rig.driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
}

// Falsified by: synlink_profile() not passing config.power_on_state to the profile (the heaters are left as they are
// at server start, so neither duty is written).
TEST_CASE("Sky-Watcher SynLink Switch Driver - off at server start turns both heaters off without connecting",
          "[skywatcher][switch][unit][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    SynlinkSwitchConfig config;
    config.power_on_state = alpacacore::util::PowerOnState::Off;
    Rig rig(0, config);
    rig.sysfs.set(kChip0 + "enable", "1");
    rig.sysfs.set(kChip0 + "period", "2000000000");
    rig.sysfs.set(kChip0 + "polarity", "normal");
    rig.sysfs.set(kChip0 + "duty_cycle", "1000000000");
    rig.driver->apply_power_on_state(true);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.sysfs.get(kChip0 + "duty_cycle") == "0");
    CHECK(rig.sysfs.get(kChip1 + "duty_cycle") == "0");
    CHECK(alpacacore::util::PowerPortStateStore::load(rig.driver->get_unique_id()) ==
          std::map<int, double>{{0, 0.0}, {1, 0.0}});
    rig.connect();
    CHECK(rig.driver->get_switch_value(0) == Approx(0));
    rig.driver->set_connected(false);
}

// Falsified by: synlink_profile() not passing config.power_on_state to the profile (the saved 35% is never written).
TEST_CASE("Sky-Watcher SynLink Switch Driver - restore at server start puts back the saved heater duty",
          "[skywatcher][switch][unit][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    SynlinkSwitchConfig config;
    config.power_on_state = alpacacore::util::PowerOnState::Restore;
    Rig rig(0, config);
    REQUIRE(alpacacore::util::PowerPortStateStore::save(rig.driver->get_unique_id(), 1, 35.0));
    rig.driver->apply_power_on_state(true);
    CHECK(rig.sysfs.get(kChip1 + "duty_cycle") == "700000000");
    rig.connect();
    CHECK(rig.driver->get_switch_value(1) == Approx(35));
    CHECK(rig.driver->get_switch_value(0) == Approx(0));  // nothing saved: left at its takeover level
    rig.driver->set_connected(false);
}

namespace {

// Fails every sensor read, then steps the clock a second at a time until the poll latches the loss (past
// util::kLinkStalenessBound) or a bound of steps runs out. True when the driver reads disconnected.
bool lose_sensor_poll(Rig& rig) {
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage_scale", "abc");
    for (int i = 0; i < 60 && rig.driver->get_connected(); ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    }
    return !rig.driver->get_connected();
}

}  // namespace

// Falsified by: PowerPortSwitchDriver::get_connected() reading only connected_ (Connected stays true over a dead
// sensor poll and the Connect below returns at once, so the sensors never come back).
TEST_CASE("Sky-Watcher SynLink Switch Driver - a lost sensor poll reads disconnected and the next Connect relinks",
          "[skywatcher][switch][unit][link-loss]") {
    Rig rig;
    rig.connect();
    REQUIRE(lose_sensor_poll(rig));
    // While lost (decision 0009 rule 3): every member throws NotConnected and DeviceState is empty.
    require_alpaca_error([&] { (void)rig.driver->get_switch_value(2); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)rig.driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->set_switch_value(0, 10); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.driver->get_device_state().empty());
    CHECK_FALSE(rig.driver->get_link_fault().empty());

    // The client's Connect closes the dead wrapper and opens it again.
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage_scale", "1.757812500");
    rig.connect();
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_switch_value(2) == Approx(453 * 1.7578125 / 1000.0 * 16.0376));
    CHECK(rig.driver->get_link_fault().empty());
    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_connected());
}

// Falsified by: PowerPortSwitchDriver::set_connected() taking a lost wrapper held since the server start over as it
// is (is_open() is true, so the dead poll stays and the sensors answer NotConnected while Connected reads true).
TEST_CASE("Sky-Watcher SynLink Switch Driver - a poll lost before any Connect is restarted by the first Connect",
          "[skywatcher][switch][unit][link-loss][power-on]") {
    alpacacore::test::TempPowerPortDir dir;
    SynlinkSwitchConfig config;
    config.power_on_state = alpacacore::util::PowerOnState::Off;
    Rig rig(0, config);
    rig.driver->apply_power_on_state(true);
    // The power-on opened the wrapper and spawned its poll: wait for it to park, or a loaded runner takes every step
    // below before the poll waits, the loss never latches and the Connect takes the silent wrapper over.
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage_scale", "abc");
    for (int i = 0; i < 60; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    }
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage_scale", "1.757812500");
    rig.connect();
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_switch_value(4) == Approx(31.875));
    rig.driver->set_connected(false);
}

// Falsified by: PowerPortSwitchDriver::set_connected() gating a Disconnect on get_connected() (a lost link reads
// disconnected, so the Disconnect returns early and leaves the wrapper open).
TEST_CASE("Sky-Watcher SynLink Switch Driver - a Disconnect over a lost sensor poll releases the wrapper",
          "[skywatcher][switch][unit][link-loss]") {
    Rig rig;
    rig.connect();
    REQUIRE(lose_sensor_poll(rig));
    rig.driver->set_connected(false);
    // The wrapper was closed: the next Connect reads the channels again (a reopen writes nothing on a stock channel,
    // so count the reads through a heater that changed while released).
    rig.sysfs.set("/sys/bus/iio/devices/iio:device0/in_voltage_scale", "1.757812500");
    rig.sysfs.set(kChip0 + "duty_cycle", "500000000");
    rig.connect();
    CHECK(rig.driver->get_switch_value(0) == Approx(25));
    rig.driver->set_connected(false);
}
