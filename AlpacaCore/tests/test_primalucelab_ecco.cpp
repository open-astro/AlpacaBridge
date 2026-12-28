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

// The PrimaLuceLab ECCO2 ObservingConditions driver over FakePrimaLuceLabEcco (fake_primalucelab_ecco.h). The driver
// runs on a FakeTaskClock, so a poll tick is an advance(), not a sleep. Cases 3 and 4 come from the contract sweep
// entry (contract_sweep.h, primalucelab_observingconditions).

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_observingconditions_source.h"
#include "fake_primalucelab_ecco.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::error_code_of;
using alpacacore::test::FakePrimaLuceLabEcco;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace pll = alpacacore::vendor::primalucelab;
using namespace std::chrono_literals;

constexpr auto kTick = 2100ms;  // longer than the 2 s poll period
constexpr auto kBound = 5000ms;

// The rig's module, firmware 2.0, all three probes plugged in (2026-12-07).
constexpr const char* kRigPacket =
    "#ECCO2;FW 2.0;Ls 1;Sn ECCO2....;St 0;Ta 2212;Ha 3951;Pa 97226;T1 2115;T2 2236;T3 2203; ER 0000 0000 0000!";

struct EccoRig : alpacacore::test::PolledRig<FakePrimaLuceLabEcco, alpacacore::ObservingConditionsDriver> {
    EccoRig()
        : PolledRig({kTick, kBound}, [](FakePrimaLuceLabEcco& fake, FakeTaskClock& clock) {
              return pll::create_primalucelab_ecco(0, fake.slave_path(), clock);
          }) {}
};

}  // namespace

// --- The packet ---

// Falsified by: primalucelab_ecco_driver.cpp parse_ecco_reply() reading the firmware 2.0 probes as {"T1","T2","T3"}
// (port 5 gets T1).
TEST_CASE("PrimaLuceLab ECCO packet - the rig's reply", "[primalucelab][ecco][unit]") {
    const auto reading = pll::parse_ecco_reply(std::string(kRigPacket) + "\r\n");
    REQUIRE(reading.has_value());
    CHECK(reading->model == "ECCO2");
    CHECK(reading->firmware == "2.0");
    CHECK(reading->serial == "ECCO2....");
    CHECK(*reading->temperature_c == Catch::Approx(22.12));
    CHECK(*reading->humidity == Catch::Approx(39.51));
    CHECK(*reading->pressure_hpa == Catch::Approx(972.26));
    CHECK(reading->status == 0);
    // Firmware 2.0: port 5 is T3, port 6 is T2, port 7 is T1 (rig, 2026-12-07).
    CHECK(reading->probes[0].port == 5);
    CHECK(*reading->probes[0].temperature_c == Catch::Approx(22.03));
    CHECK(reading->probes[1].port == 6);
    CHECK(*reading->probes[1].temperature_c == Catch::Approx(22.36));
    CHECK(reading->probes[2].port == 7);
    CHECK(*reading->probes[2].temperature_c == Catch::Approx(21.15));
    for (const auto& probe : reading->probes) CHECK(probe.state == pll::EccoProbeState::Ok);
}

// Falsified by: primalucelab_ecco_driver.cpp kProbeBits giving port 5 the 0x008 missing bit (port 7's).
TEST_CASE("PrimaLuceLab ECCO packet - St bits per probe port", "[primalucelab][ecco][unit]") {
    auto with_status = [](int st) {
        auto reading = pll::parse_ecco_reply("#ECCO2;FW 2.0;St " + std::to_string(st) +
                                             ";Ta 2212;Ha 3951;Pa 97226;T1 2115;T2 2236;T3 2203!");
        REQUIRE(reading.has_value());
        return *reading;
    };
    // Port 5 unplugged on the rig: St 288 = 0x020 (missing) | 0x100 (uncalibrated). Missing wins.
    auto r = with_status(288);
    CHECK(r.probes[0].state == pll::EccoProbeState::Missing);
    CHECK(r.probes[1].state == pll::EccoProbeState::Ok);
    CHECK(r.probes[2].state == pll::EccoProbeState::Ok);
    // Port 7 unplugged on the rig: St 72 = 0x008 | 0x040.
    r = with_status(72);
    CHECK(r.probes[0].state == pll::EccoProbeState::Ok);
    CHECK(r.probes[2].state == pll::EccoProbeState::Missing);
    // Uncalibrated alone.
    r = with_status(0x080);
    CHECK(r.probes[1].state == pll::EccoProbeState::Uncalibrated);
    r = with_status(0x010);
    CHECK(r.probes[1].state == pll::EccoProbeState::Missing);
    // An unplugged probe still sends a number; the parser keeps it, the action hides it.
    CHECK(*with_status(288).probes[0].temperature_c == Catch::Approx(22.03));
}

// Falsified by: primalucelab_ecco_driver.cpp integer() without the kMaxFieldDigits bound.
TEST_CASE("PrimaLuceLab ECCO packet - an over-long St trusts no probe", "[primalucelab][ecco][unit]") {
    // 4294967296 wraps to 0 in the cast to int: every probe would read Ok.
    auto noise = pll::parse_ecco_reply("#ECCO2;FW 2.0;St 4294967296;Ta 2212;T1 2115;T2 2236;T3 2203!");
    REQUIRE(noise.has_value());
    CHECK_FALSE(noise->status.has_value());
    for (const auto& probe : noise->probes) CHECK(probe.state == pll::EccoProbeState::Missing);
    // Six digits still parse.
    auto padded = pll::parse_ecco_reply("#ECCO2;FW 2.0;St 000072;Ta 2212;T1 2115;T2 2236;T3 2203!");
    REQUIRE(padded.has_value());
    CHECK(padded->status == 72);
}

// Falsified by: primalucelab_ecco_driver.cpp hundredths() without the kMaxFieldDigits bound.
TEST_CASE("PrimaLuceLab ECCO packet - an over-long reading is no reading", "[primalucelab][ecco][unit]") {
    // Line noise in a field. Zero-padded past six digits, each value is in range, so only the length bound drops it.
    auto noise = pll::parse_ecco_reply(
        "#ECCO2;FW 2.0;St 0;Ta 000002212;Ha +0003951;Pa +0097226;T1 2115;T2 00000000000000002236;T3 2203!");
    REQUIRE(noise.has_value());
    CHECK_FALSE(noise->temperature_c.has_value());
    CHECK_FALSE(noise->humidity.has_value());
    CHECK_FALSE(noise->pressure_hpa.has_value());
    CHECK_FALSE(noise->probes[1].temperature_c.has_value());
    // The other fields still parse.
    CHECK(*noise->probes[0].temperature_c == Catch::Approx(22.03));
    // Six digits, signed or not, are still a reading: the widest real field is Pa.
    auto wide = pll::parse_ecco_reply("#ECCO2;FW 2.0;St 0;Ta -002212;Pa 103500;T1 2115;T2 2236;T3 +2203!");
    REQUIRE(wide.has_value());
    CHECK(*wide->temperature_c == Catch::Approx(-22.12));
    CHECK(*wide->pressure_hpa == Catch::Approx(1035.0));
    CHECK(*wide->probes[0].temperature_c == Catch::Approx(22.03));
}

// Falsified by: primalucelab_ecco_driver.cpp parse_ecco_reply() reading Ta, Ha, Pa and the probes without in_range().
TEST_CASE("PrimaLuceLab ECCO packet - a reading out of its range is no reading", "[primalucelab][ecco][unit]") {
    auto parse = [](const std::string& ta, const std::string& ha, const std::string& pa, const std::string& t3) {
        auto reading = pll::parse_ecco_reply("#ECCO2;FW 2.0;St 0;Ta " + ta + ";Ha " + ha + ";Pa " + pa +
                                             ";T1 2115;T3 " + t3 + "!");
        REQUIRE(reading.has_value());
        return *reading;
    };
    // At each limit: still a reading.
    auto low = parse("-5000", "0", "30000", "-5000");
    CHECK(*low.temperature_c == Catch::Approx(-50.0));
    CHECK(*low.humidity == Catch::Approx(0.0));
    CHECK(*low.pressure_hpa == Catch::Approx(300.0));
    CHECK(*low.probes[0].temperature_c == Catch::Approx(-50.0));
    auto high = parse("8500", "10500", "110000", "8500");
    CHECK(*high.temperature_c == Catch::Approx(85.0));
    CHECK(*high.humidity == Catch::Approx(100.0));  // Ha goes to 105 %, served as 100
    CHECK(*high.pressure_hpa == Catch::Approx(1100.0));
    CHECK(*high.probes[0].temperature_c == Catch::Approx(85.0));
    CHECK(*parse("2212", "10000", "97226", "2203").humidity == Catch::Approx(100.0));
    CHECK(*parse("2212", "9999", "97226", "2203").humidity == Catch::Approx(99.99));
    // One hundredth past each limit: no reading. The other fields of the packet still read.
    for (const auto& out : {parse("-5001", "-1", "29999", "-5001"), parse("8501", "10501", "110001", "8501")}) {
        CHECK_FALSE(out.temperature_c.has_value());
        CHECK_FALSE(out.humidity.has_value());
        CHECK_FALSE(out.pressure_hpa.has_value());
        CHECK_FALSE(out.probes[0].temperature_c.has_value());
        CHECK(*out.probes[2].temperature_c == Catch::Approx(21.15));
    }
}

TEST_CASE("PrimaLuceLab ECCO packet - firmware 1.0 probe keys, missing values and other lines",
          "[primalucelab][ecco][unit]") {
    auto v1 = pll::parse_ecco_reply("#ECCO;FW 1.0;St 0;Ta 1500;Ha N.A.;Pa --;T5 1001;T6 1002;T7 ---!");
    REQUIRE(v1.has_value());
    CHECK(v1->model == "ECCO");
    CHECK(*v1->temperature_c == Catch::Approx(15.0));
    CHECK_FALSE(v1->humidity.has_value());
    CHECK_FALSE(v1->pressure_hpa.has_value());
    CHECK(*v1->probes[0].temperature_c == Catch::Approx(10.01));
    CHECK(*v1->probes[1].temperature_c == Catch::Approx(10.02));
    CHECK_FALSE(v1->probes[2].temperature_c.has_value());

    // A negative temperature.
    auto cold = pll::parse_ecco_reply("#ECCO2;FW 2.0;St 0;Ta -512;Ha 9000;Pa 101325!");
    REQUIRE(cold.has_value());
    CHECK(*cold->temperature_c == Catch::Approx(-5.12));

    // No St: no probe is trusted.
    auto no_status = pll::parse_ecco_reply("#ECCO2;FW 2.0;Ta 2212");
    REQUIRE(no_status.has_value());
    CHECK_FALSE(no_status->status.has_value());
    for (const auto& probe : no_status->probes) CHECK(probe.state == pll::EccoProbeState::Missing);

    // A field with no value is kept as an empty one and does not stop the parse.
    auto bare = pll::parse_ecco_reply("#ECCO2;FW 2.0;Ls;Ta 2212!");
    REQUIRE(bare.has_value());
    CHECK(*bare->temperature_c == Catch::Approx(22.12));

    CHECK_FALSE(pll::parse_ecco_reply("").has_value());
    CHECK_FALSE(pll::parse_ecco_reply("{\"res\":{\"get\":{\"SN\":\"ESATTO\"}}}").has_value());
    CHECK_FALSE(pll::parse_ecco_reply("ECCO2;FW 2.0").has_value());
}

// Falsified by: primalucelab_ecco_driver.cpp parse_ecco_reply() choosing the probe keys by `FW == "2.0"` (a 2.1
// packet with T1..T3 reads no probe temperature).
TEST_CASE("PrimaLuceLab ECCO packet - the probe keys the packet carries pick the mapping",
          "[primalucelab][ecco][unit]") {
    auto later = pll::parse_ecco_reply("#ECCO2;FW 2.1;St 0;Ta 2212;T1 1001;T2 1002;T3 1003!");
    REQUIRE(later.has_value());
    REQUIRE(later->probes[0].temperature_c.has_value());
    CHECK(*later->probes[0].temperature_c == Catch::Approx(10.03));  // port 5 is T3, as on 2.0
    CHECK(*later->probes[1].temperature_c == Catch::Approx(10.02));
    CHECK(*later->probes[2].temperature_c == Catch::Approx(10.01));
}

// Falsified by: primalucelab_ecco_driver.cpp ecco_dew_point_c() using b = 234.12 instead of 243.12.
TEST_CASE("PrimaLuceLab ECCO dew point - Magnus formula", "[primalucelab][ecco][unit]") {
    CHECK(*pll::ecco_dew_point_c(22.12, 39.51) == Catch::Approx(7.70).margin(0.01));
    CHECK(*pll::ecco_dew_point_c(10.0, 100.0) == Catch::Approx(10.0).margin(1e-9));
    CHECK(*pll::ecco_dew_point_c(-5.0, 80.0) == Catch::Approx(-7.92).margin(0.02));
    CHECK_FALSE(pll::ecco_dew_point_c(20.0, 0.0).has_value());
    CHECK_FALSE(pll::ecco_dew_point_c(20.0, -1.0).has_value());
    CHECK_FALSE(pll::ecco_dew_point_c(std::nan(""), 50.0).has_value());
}

// --- Required cases ---

TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - Defaults",
          "[primalucelab][ecco][observingconditions][unit]") {
    auto driver = pll::create_primalucelab_ecco(0, "/dev/ttyUSB0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::ObservingConditions);
    CHECK(driver->get_device_number() == 0);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "PrimaLuceLab ECCO");
    CHECK(driver->get_average_period() == 0.0);
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - Device metadata",
          "[primalucelab][ecco][observingconditions][unit]") {
    auto driver = pll::create_primalucelab_ecco(3, "/dev/ttyUSB0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "PrimaLuceLab ECCO environmental sensor (USB serial, 9600 baud)");
    CHECK(driver->get_driver_info() == "AlpacaCore PrimaLuceLab ECCO ObservingConditions Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "PRIMALUCELAB_ECCO_3");
    require_alpaca_error([] { (void)pll::create_primalucelab_ecco(0, ""); }, AlpacaError::InvalidValue);
}

// Falsified by: primalucelab_ecco_driver.cpp served() returning reading_.temperature_c for every member.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - Device specifics once connected",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    CHECK(d.get_name() == "PrimaLuceLab ECCO2");
    CHECK(d.get_device_firmware() == std::optional<std::string>("2.0"));
    CHECK(d.get_description() == "PrimaLuceLab ECCO sensor on " + rig.fake().slave_path() + ", serial ECCO2FAKE01");
    CHECK(d.get_temperature() == Catch::Approx(22.12));
    CHECK(d.get_humidity() == Catch::Approx(39.51));
    CHECK(d.get_pressure() == Catch::Approx(972.26));
    CHECK(d.get_dew_point() == Catch::Approx(7.70).margin(0.01));
    CHECK(d.get_sensor_description("Temperature").find("Ta") != std::string::npos);
    CHECK(d.get_sensor_description("pressure").find("not reduced to sea level") != std::string::npos);
    CHECK(d.get_sensor_description("DewPoint").find("computed") != std::string::npos);

    // A poll picks up new values.
    rig.fake().set_ambient("1850", "6000", "96000");
    rig.tick();
    CHECK(d.get_temperature() == Catch::Approx(18.5));
    CHECK(d.get_humidity() == Catch::Approx(60.0));
    CHECK(d.get_pressure() == Catch::Approx(960.0));

    // Refresh reads now, between polls (once the last reading is 1.5 s old: see the read spacing cases).
    rig.fake().set_ambient("1700", "6000", "96000");
    rig.clock().advance(1500ms);  // the next poll is at 4.2 s
    d.refresh();
    CHECK(d.get_temperature() == Catch::Approx(17.0));
}

// Falsified by: primalucelab_ecco_driver.cpp action() serving the probe's temperature whatever its state.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - the eccoprobes action",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    REQUIRE(d.get_supported_actions() == std::vector<std::string>{"eccoprobes"});
    CHECK(d.can_action("EccoProbes"));
    CHECK(d.action("eccoprobes", "") ==
          "{\"probes\":[{\"port\":5,\"state\":\"ok\",\"temperature\":22.03},"
          "{\"port\":6,\"state\":\"ok\",\"temperature\":22.36},"
          "{\"port\":7,\"state\":\"ok\",\"temperature\":21.15}]}");

    rig.fake().set_status(288);  // port 5 unplugged
    rig.tick();
    CHECK(d.action("ECCOPROBES", "") ==
          "{\"probes\":[{\"port\":5,\"state\":\"missing\",\"temperature\":null},"
          "{\"port\":6,\"state\":\"ok\",\"temperature\":22.36},"
          "{\"port\":7,\"state\":\"ok\",\"temperature\":21.15}]}");

    rig.fake().set_status(0x080);  // port 6 uncalibrated
    rig.tick();
    CHECK(d.action("eccoprobes", "").find("{\"port\":6,\"state\":\"uncalibrated\",\"temperature\":null}") !=
          std::string::npos);

    require_alpaca_error([&] { (void)d.action("calibrate", ""); }, AlpacaError::ActionNotImplemented);
}

TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - Value range validation",
          "[primalucelab][ecco][observingconditions][unit]") {
    auto offline = pll::create_primalucelab_ecco(0, "/dev/ttyUSB0");
    // InvalidValue precedes NotConnected.
    require_alpaca_error([&] { offline->set_average_period(1.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { offline->set_average_period(-1.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)offline->get_time_since_last_update("Bogus"); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)offline->get_sensor_description("Bogus"); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)offline->get_sensor_description(""); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)offline->get_time_since_last_update("Temperature"); }, AlpacaError::NotConnected);
    offline->set_average_period(0.0);
    CHECK(offline->get_average_period() == 0.0);
}

// #3922: ASCOM wants SensorDescription answered while disconnected, and every ECCO has the same four sensors.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - SensorDescription answers while disconnected",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    auto& d = rig.driver();
    const auto check_answers = [&d] {
        CHECK(d.get_sensor_description("Temperature").find("Ta") != std::string::npos);
        CHECK(d.get_sensor_description("Humidity").find("Ha") != std::string::npos);
        CHECK(d.get_sensor_description("Pressure").find("not reduced to sea level") != std::string::npos);
        CHECK(d.get_sensor_description("DewPoint").find("computed") != std::string::npos);
        for (const char* name : {"CloudCover", "RainRate", "SkyBrightness", "SkyQuality", "SkyTemperature", "StarFWHM",
                                 "WindDirection", "WindGust", "WindSpeed"}) {
            INFO(name);
            require_alpaca_error([&] { (void)d.get_sensor_description(name); }, AlpacaError::PropertyNotImplemented);
        }
    };
    check_answers();
    REQUIRE(rig.connect());
    check_answers();
    d.set_connected(false);
    check_answers();
    require_alpaca_error([&] { (void)d.get_temperature(); }, AlpacaError::NotConnected);
}

TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - State machine",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    auto& d = rig.driver();
    require_alpaca_error([&] { (void)d.get_temperature(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_dew_point(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.refresh(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.action("eccoprobes", ""); }, AlpacaError::NotConnected);

    REQUIRE(rig.connect());
    CHECK(d.get_time_since_last_update("") == Catch::Approx(0.0));
    rig.clock().advance(1s);  // short of a poll
    CHECK(d.get_time_since_last_update("Temperature") == Catch::Approx(1.0));
    rig.tick();
    CHECK(d.get_time_since_last_update("Humidity") == Catch::Approx(0.0));

    d.set_connected(false);
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_name() == "PrimaLuceLab ECCO");
    CHECK_FALSE(d.get_device_firmware().has_value());
    require_alpaca_error([&] { (void)d.get_temperature(); }, AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));

    // Reconnect reads the module again.
    REQUIRE(rig.connect());
    CHECK(d.get_temperature() == Catch::Approx(22.12));
}

TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - Unsupported sensors",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    const int not_impl = AlpacaError::PropertyNotImplemented;
    CHECK(error_code_of([&] { (void)d.get_cloud_cover(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_rain_rate(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_sky_brightness(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_sky_quality(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_sky_temperature(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_star_fwhm(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_wind_direction(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_wind_gust(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_wind_speed(); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_sensor_description("SkyQuality"); }) == not_impl);
    CHECK(error_code_of([&] { (void)d.get_time_since_last_update("WindSpeed"); }) == not_impl);
}

// --- What the module sends, and what the driver never sends ---

// Falsified by: primalucelab_ecco_driver.cpp served() returning 0.0 for a value the module sent as N.A.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a value the module does not report",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_ambient("2212", "N.A.", "97226");
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_temperature() == Catch::Approx(22.12));
    require_alpaca_error([&] { (void)d.get_humidity(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)d.get_dew_point(); }, AlpacaError::DriverException);
}

// Falsified by: primalucelab_ecco_driver.cpp parse_ecco_reply() reading Ha without in_range() (110.00 % is served
// as 100).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a value out of its range is not served",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_ambient("2212", "11000", "97226");
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_temperature() == Catch::Approx(22.12));
    CHECK(d.get_pressure() == Catch::Approx(972.26));
    require_alpaca_error([&] { (void)d.get_humidity(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)d.get_dew_point(); }, AlpacaError::DriverException);
    CHECK(d.get_connected());
    CHECK(d.get_link_fault().empty());  // one bad field is not a link fault
}

// Falsified by: primalucelab_ecco_driver.cpp parse_ecco_reply() without the kHumidityMax clamp (100.50 % is served).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a humidity overshoot near saturation reads 100 %",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_ambient("2212", "10050", "97226");
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_humidity() == Catch::Approx(100.0));
    CHECK(d.get_dew_point() == Catch::Approx(22.12));  // saturated air: the dew point is the air temperature
    CHECK(d.get_temperature() == Catch::Approx(22.12));
    CHECK(d.get_link_fault().empty());
}

TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - firmware 1.0 probe keys",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_firmware("1.0");
    rig.fake().set_probe_fields("1001", "1002", "1003");
    REQUIRE(rig.connect());
    CHECK(rig.driver().action("eccoprobes", "") ==
          "{\"probes\":[{\"port\":5,\"state\":\"ok\",\"temperature\":10.01},"
          "{\"port\":6,\"state\":\"ok\",\"temperature\":10.02},"
          "{\"port\":7,\"state\":\"ok\",\"temperature\":10.03}]}");
}

// Falsified by: primalucelab_ecco_driver.cpp kReadAll sent as "#CA!\r" (the calibrate command).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - only #GW! goes on the wire",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    rig.tick(2);
    rig.clock().advance(1500ms);
    rig.driver().refresh();
    (void)rig.driver().action("eccoprobes", "");
    rig.driver().set_connected(false);
    CHECK(rig.fake().count("#GW") >= 4);
    CHECK(rig.fake().other_requests() == 0);
}

// --- The read spacing: a #GW! within about 1 s of the last one reads Ta low (rig, 2026-12-07) ---

// The wait is wire time in primalucelab_ecco_protocol_wrapper.cpp (decision 0005 rule 6): it spaces reads across links
// (an auto-detect probe, the link a Disconnect closed), which no driver's task clock sees, so the case measures it on
// the steady clock.
// Falsified by: primalucelab_ecco_driver.cpp open_and_identify() without ecco_wait_read_spacing() (the handshake's
// #GW! follows the last poll's, or an auto-detect probe's, at once).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a reconnect waits out the read spacing",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_quick_read_error(true);
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_temperature() == Catch::Approx(22.12));
    d.set_connected(false);
    const auto started = std::chrono::steady_clock::now();
    REQUIRE(rig.connect());
    CHECK(std::chrono::steady_clock::now() - started >= 1s);
    CHECK(d.get_temperature() == Catch::Approx(22.12));  // 20.89 had the handshake gone out at once
}

// Falsified by: primalucelab_ecco_driver.cpp open_and_identify() calling ecco_wait_read_spacing() once, before the
// handshake loop (the retry follows the lost try after only the 1 s reply timeout).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a handshake retry waits out the read spacing",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    // The module takes the first #GW! and its reply is lost. The retry follows the 1 s reply timeout; a module that
    // counts a read within 1.3 s as quick answers it Ta low unless the driver waits out the 1.5 s spacing.
    rig.fake().set_quick_read_error(true, 1300ms);
    rig.fake().lose_replies(1);
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_temperature() == Catch::Approx(22.12));  // 20.89 with the retry at once
}

// Falsified by: primalucelab_ecco_driver.cpp read_now() without the read_spaced_locked() check.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a Refresh right after a reading sends nothing",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    const int reads = rig.fake().count("#GW");
    rig.fake().set_ambient("1700", "6000", "96000");
    d.refresh();
    rig.clock().advance(1400ms);
    d.refresh();
    CHECK(rig.fake().count("#GW") == reads);
    CHECK(d.get_temperature() == Catch::Approx(22.12));  // the connect's reading, kept
    CHECK(d.get_time_since_last_update("") == Catch::Approx(1.4));

    rig.clock().advance(100ms);  // 1.5 s: Refresh reads
    d.refresh();
    CHECK(rig.fake().count("#GW") == reads + 1);
    CHECK(d.get_temperature() == Catch::Approx(17.0));
}

// Falsified by: primalucelab_ecco_driver.cpp read_now() stamping last_send_ only for a good reading (a Refresh right
// after a poll that got no answer sends #GW! at once).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a Refresh right after an unanswered poll sends nothing",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    rig.fake().set_muted(true);
    rig.tick();  // the poll sends #GW! and gets no answer
    const int reads = rig.fake().count("#GW");
    rig.fake().set_muted(false);
    rig.fake().set_ambient("1700", "6000", "96000");

    rig.clock().advance(1400ms);
    d.refresh();
    CHECK(rig.fake().count("#GW") == reads);
    CHECK(d.get_temperature() == Catch::Approx(22.12));  // the connect's reading, kept

    rig.clock().advance(100ms);  // 1.5 s after the unanswered #GW!: Refresh reads
    d.refresh();
    CHECK(rig.fake().count("#GW") == reads + 1);
    CHECK(d.get_temperature() == Catch::Approx(17.0));
    CHECK(d.get_link_fault().empty());
}

// Falsified by: primalucelab_ecco_driver.cpp refresh() committing without its link_generation check (the reading the
// Refresh took before the reconnect replaces the reconnect's newer one).
TEST_CASE(
    "PrimaLuceLab ECCO ObservingConditions Driver - a Refresh read before a reconnect keeps the Connect's reading",
    "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    rig.fake().set_ambient("1700", "6000", "96000");
    rig.clock().advance(1500ms);
    bool reconnected = false;
    pll::seams_for_testing(d).after_refresh_read.set([&] {
        if (reconnected) return;
        d.set_connected(false);
        rig.fake().set_ambient("1850", "6000", "96000");
        reconnected = rig.connect();
    });
    d.refresh();  // read 17.00, then the hook reconnects, which reads 18.50
    pll::seams_for_testing(d).after_refresh_read.set(nullptr);
    REQUIRE(reconnected);
    CHECK(d.get_connected());
    CHECK(d.get_temperature() == Catch::Approx(18.5));
}

// Falsified by: primalucelab_ecco_driver.cpp poll_loop() treating the skipped read as a failed poll, or reading anyway.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a poll right after a Refresh sends nothing",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    rig.clock().advance(1600ms);
    d.refresh();
    const int reads = rig.fake().count("#GW");

    alpacacore::test::tick(rig.clock(), 500ms, kBound);  // the poll wakes at 2.1 s, 0.5 s after the Refresh
    CHECK(rig.fake().count("#GW") == reads);
    CHECK(d.get_connected());
    CHECK(d.get_link_fault().empty());

    rig.tick();  // 4.2 s: 2.6 s after the Refresh
    CHECK(rig.fake().count("#GW") == reads + 1);

    // The skipped poll is not a failed one: a Refresh, a skipped poll, then two silent polls do not latch the fault
    // (three would).
    rig.clock().advance(1600ms);  // 5.8 s
    d.refresh();
    alpacacore::test::tick(rig.clock(), 500ms, kBound);  // 6.3 s: skipped
    rig.fake().set_muted(true);
    rig.tick(2);
    CHECK(d.get_link_fault().empty());
    rig.fake().set_muted(false);
}

// --- Identity ---

// Falsified by: primalucelab_ecco_driver.cpp open_and_identify() accepting any reply line as the handshake.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - Identity refusals",
          "[primalucelab][ecco][observingconditions][fake]") {
    SECTION("another device answers") {
        FakeTaskClock clock;
        FakePrimaLuceLabEcco fake;
        REQUIRE(fake.ok());
        fake.set_foreign_reply("{\"res\":{\"get\":{\"SN\":\"ESATTO30001\"}}}");
        auto driver = pll::create_primalucelab_ecco(0, fake.slave_path(), clock);
        const auto message = alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
        CHECK(message.find("is not a PrimaLuceLab ECCO") != std::string::npos);
        CHECK_FALSE(driver->get_connected());
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    }
    SECTION("nothing answers") {
        FakeTaskClock clock;
        FakePrimaLuceLabEcco fake;
        REQUIRE(fake.ok());
        fake.set_muted(true);
        auto driver = pll::create_primalucelab_ecco(0, fake.slave_path(), clock);
        const auto message = alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
        CHECK(message.find("No PrimaLuceLab ECCO answered") != std::string::npos);
        CHECK(fake.count("#GW") == 3);  // the handshake's three attempts
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    }
}

// --- Fault and loss (decision 0009) ---

// Falsified by: primalucelab_ecco_driver.cpp require_serving_locked() not calling require_not_faulted_locked().
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a silent module faults the link and a reply restores it",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    rig.fake().set_muted(true);
    rig.tick(2);
    CHECK(d.get_link_fault().empty());  // two misses do not latch
    CHECK(d.get_temperature() == Catch::Approx(22.12));
    rig.tick();
    CHECK(d.get_connected());
    CHECK_FALSE(d.get_link_fault().empty());
    const auto read = alpaca_error_message([&] { (void)d.get_temperature(); }, AlpacaError::DriverException);
    CHECK(read.find("communications compromised") != std::string::npos);
    require_alpaca_error([&] { (void)d.get_dew_point(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)d.action("eccoprobes", ""); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)d.get_time_since_last_update("Temperature"); }, AlpacaError::DriverException);
    // Static metadata keeps answering.
    CHECK(d.get_sensor_description("Temperature").find("Ta") != std::string::npos);

    rig.fake().set_muted(false);
    rig.tick();
    CHECK(d.get_link_fault().empty());
    CHECK(d.get_temperature() == Catch::Approx(22.12));
}

// Falsified by: primalucelab_ecco_driver.cpp note_poll_failure() never treating a stale fault as a loss.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a fault past the link-loss bound drops Connected",
          "[primalucelab][ecco][observingconditions][fake][link-lost]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    rig.fake().set_muted(true);
    rig.tick(3);
    CHECK(d.get_connected());
    rig.clock().advance(31s);
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    CHECK_FALSE(d.get_connected());
    require_alpaca_error([&] { (void)d.get_temperature(); }, AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
    CHECK(d.get_link_fault().find("stopped answering") != std::string::npos);

    // No autonomous relink; the next Connect reads the module again and clears the fault.
    rig.fake().set_muted(false);
    REQUIRE(rig.connect());
    CHECK(d.get_temperature() == Catch::Approx(22.12));
    CHECK(d.get_link_fault().empty());
}

// Falsified by: primalucelab_ecco_driver.cpp lose_link_locked() without its link_lost_at_.note(clock_.now()) call.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a lost link is stamped once and the next Connect clears it",
          "[primalucelab][ecco][observingconditions][fake][link-lost]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    CHECK_FALSE(pll::consume_ecco_link_lost_at_for_testing(rig.driver()).has_value());

    const auto lose = [&] {
        rig.fake().set_muted(true);
        rig.tick(3);
        rig.clock().advance(31s);
        const auto lost_at = rig.clock().now();
        REQUIRE(rig.clock().wait_for_woken_settled(kBound));
        REQUIRE_FALSE(rig.driver().get_connected());
        return lost_at;
    };

    lose();
    rig.clock().advance(5s);
    rig.fake().set_muted(false);
    REQUIRE(rig.connect());
    CHECK_FALSE(pll::consume_ecco_link_lost_at_for_testing(rig.driver()).has_value());

    const auto lost_at = lose();
    rig.clock().advance(5s);
    CHECK(pll::consume_ecco_link_lost_at_for_testing(rig.driver()) == lost_at);
    CHECK_FALSE(pll::consume_ecco_link_lost_at_for_testing(rig.driver()).has_value());
}

// Falsified by: primalucelab_ecco_driver.cpp read_now() treating a dead link as a failed poll (DriverException).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a cable pulled during a poll loses the link at once",
          "[primalucelab][ecco][observingconditions][fake][link-lost]") {
    FakeTaskClock clock;
    auto fake = std::make_unique<FakePrimaLuceLabEcco>();
    REQUIRE(fake->ok());
    alpacacore::test::ReplugPort port{*fake};
    const std::string node = fake->slave_path();
    auto driver = pll::create_primalucelab_ecco(0, port.path.string(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));

    fake->gate_next();
    clock.advance(kTick);
    REQUIRE(fake->wait_gate_reached(kBound));
    fake->sever_link();
    REQUIRE(clock.wait_for_woken_settled(kBound));
    CHECK(clock.waiter_count() == 0);  // the poll ended in that tick
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_temperature(); }, AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
    CHECK(driver->get_link_fault().find("serial link lost") != std::string::npos);

    // A replugged module comes back on the next Connect.
    auto replugged = std::make_unique<FakePrimaLuceLabEcco>();
    REQUIRE(replugged->ok());
    port.replug(*replugged);
    fake = std::move(replugged);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(driver->get_temperature() == Catch::Approx(22.12));
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
}

// Falsified by: primalucelab_ecco_protocol_wrapper.cpp ecco_read_all() not reporting the link dead when the #GW!
// write fails (the Refresh fails DriverException and Connected stays true on an unplugged module).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a Refresh on an unplugged module loses the link",
          "[primalucelab][ecco][observingconditions][fake][link-lost]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    const std::string node = rig.fake().slave_path();

    rig.fake().sever_link();
    rig.clock().advance(1500ms);  // past the read spacing, short of the next poll
    require_alpaca_error([&] { d.refresh(); }, AlpacaError::NotConnected);
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_link_fault().find("serial link lost") != std::string::npos);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
    // A Refresh after the loss names it.
    CHECK(alpaca_error_message([&] { d.refresh(); }, AlpacaError::NotConnected).find("link lost") != std::string::npos);
}

// Falsified by: primalucelab_ecco_driver.cpp read_now() returning a reply parse_ecco_reply() refused.
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a reply that is not an ECCO packet fails the Refresh",
          "[primalucelab][ecco][observingconditions][fake]") {
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    rig.fake().set_foreign_reply("{\"res\":{\"get\":{\"SN\":\"ESATTO30001\"}}}");
    rig.clock().advance(1500ms);
    const auto message = alpaca_error_message([&] { d.refresh(); }, AlpacaError::DriverException);
    CHECK(message.find("Unexpected reply") != std::string::npos);
    CHECK(d.get_connected());
    CHECK(d.get_temperature() == Catch::Approx(22.12));  // the last reading is kept
}

// #2894: a Connect whose poll thread the OS refuses fails, releases the port and leaves the driver disconnected.
// Falsified by: primalucelab_ecco_driver.cpp connect_locked() without its catch around start_polling() (Connected
// reads true with no poll, and the port stays held).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a refused poll thread fails the Connect",
          "[primalucelab][ecco][observingconditions][fake]") {
    FakeTaskClock clock;
    FakePrimaLuceLabEcco fake;
    REQUIRE(fake.ok());
    auto driver = pll::create_primalucelab_ecco(0, fake.slave_path(), clock);
    pll::seams_for_testing(*driver).poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_code_of([&] { driver->set_connected(true); }) == AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    CHECK(clock.waiter_count() == 0);

    pll::seams_for_testing(*driver).poll_spawn.set(
        [](std::function<void()> body) { return std::thread(std::move(body)); });
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(driver->get_temperature() == Catch::Approx(22.12));
}

// Falsified by: primalucelab_ecco_driver.cpp handshake() treating a dead link as no reply (the connect retries a
// closed port and fails without naming the loss).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a module unplugged during the connect fails it",
          "[primalucelab][ecco][observingconditions][fake][link-lost]") {
    FakeTaskClock clock;
    FakePrimaLuceLabEcco fake;
    REQUIRE(fake.ok());
    const std::string node = fake.slave_path();
    auto driver = pll::create_primalucelab_ecco(0, node, clock);

    fake.gate_next();
    driver->connect();
    REQUIRE(fake.wait_gate_reached(kBound));
    fake.sever_link();
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, kBound));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_last_connect_error().find("went away during the connect") != std::string::npos);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
}

// Falsified by: primalucelab_ecco_driver.cpp read_now() without its require_connected() before the I/O lock (the
// Refresh waits for the Connect's handshake, then fails).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a Refresh during a connect is refused at once",
          "[primalucelab][ecco][observingconditions][fake]") {
    FakeTaskClock clock;
    FakePrimaLuceLabEcco fake;
    REQUIRE(fake.ok());
    auto driver = pll::create_primalucelab_ecco(0, fake.slave_path(), clock);
    fake.gate_next();
    driver->connect();
    REQUIRE(fake.wait_gate_reached(kBound));  // the handshake holds the I/O lock, waiting for its reply

    const auto t0 = std::chrono::steady_clock::now();
    require_alpaca_error([&] { driver->refresh(); }, AlpacaError::NotConnected);
    const auto call = std::chrono::steady_clock::now() - t0;
    fake.release_gate();
    CHECK(call < std::chrono::milliseconds(100));
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, kBound));
    CHECK(driver->get_connected());
}

// Falsified by: primalucelab_ecco_driver.cpp set_connected() without its record_disconnect_if_connect_in_flight()
// check (the Disconnect waits for the held handshake).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - a Disconnect during a connect returns at once (#1757)",
          "[primalucelab][ecco][observingconditions][fake][issue1757]") {
    FakeTaskClock clock;
    FakePrimaLuceLabEcco fake;
    REQUIRE(fake.ok());
    auto driver = pll::create_primalucelab_ecco(0, fake.slave_path(), clock);
    fake.gate_next();
    driver->connect();
    REQUIRE(driver->get_connecting());
    REQUIRE(fake.wait_gate_reached(kBound));
    std::promise<void> checked;
    std::thread opener([&fake, done = checked.get_future()] {
        (void)done.wait_for(alpacacore::test::ConnectHoldGate::kCap);
        fake.release_gate();
    });
    const auto t0 = std::chrono::steady_clock::now();
    driver->disconnect();
    const auto call = std::chrono::steady_clock::now() - t0;
    const bool connecting_on_return = driver->get_connecting();
    checked.set_value();
    opener.join();
    CHECK(call < std::chrono::milliseconds(100));
    CHECK(connecting_on_return);
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, kBound));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: primalucelab_ecco_driver.cpp set_connected() without its record_disconnect_if_connect_in_flight()
// check (the queued connect task runs after the client's Disconnect and connects).
TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - Connected = false while a connect task is queued cancels it",
          "[primalucelab][ecco][observingconditions][fake]") {
    alpacacore::test::Latch held;
    EccoRig rig;
    REQUIRE(rig.fake().ok());
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&held](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "run_connection_task: entry connect=true") held.block();
                                             });
    const alpacacore::test::ReleaseLatchOnExit release{held};
    rig.driver().connect();
    REQUIRE(held.wait_entered());
    rig.driver().set_connected(false);
    CHECK(rig.driver().get_connecting());  // it returned with the connect task still held
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver().get_connecting(); }, kBound));
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.fake().count("#GW") == 0);
}

TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - destruction while connected releases the port",
          "[primalucelab][ecco][observingconditions][fake]") {
    FakeTaskClock clock;
    FakePrimaLuceLabEcco fake;
    REQUIRE(fake.ok());
    auto driver = pll::create_primalucelab_ecco(0, fake.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    REQUIRE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));

    driver.reset();

    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    CHECK(fake.other_requests() == 0);
}

// --- Auto-detect ---

namespace {

using Info = pll::EccoConnectionConfig;

Info spawn(std::unique_ptr<FakePrimaLuceLabEcco>& fake) {
    auto next = std::make_unique<FakePrimaLuceLabEcco>();
    fake = std::move(next);
    return Info{fake->slave_path()};
}

alpacacore::test::DeferredFactory<Info> make_deferred() {
    return [](alpacacore::util::ConnectionResolver<Info> resolver) -> std::unique_ptr<alpacacore::AlpacaDriver> {
        return pll::create_primalucelab_ecco_deferred(0, std::move(resolver));
    };
}

std::string canonical(const std::string& path) { return std::filesystem::canonical(path).string(); }

}  // namespace

TEST_CASE("PrimaLuceLab ECCO auto-detect - a failed scan refuses the connect, not construction",
          "[primalucelab][ecco][observingconditions][unit]") {
    alpacacore::test::check_deferred_connect_refused<Info>(make_deferred(), "no PrimaLuceLab ECCO found");
}

TEST_CASE("PrimaLuceLab ECCO auto-detect - resolves at connect and reuses the endpoint",
          "[primalucelab][ecco][observingconditions][fake]") {
    std::unique_ptr<FakePrimaLuceLabEcco> fake;
    alpacacore::test::check_deferred_connect_reuses_endpoint<Info>(make_deferred(), [&fake] { return spawn(fake); });
}

TEST_CASE("PrimaLuceLab ECCO auto-detect - re-scans when the resolved endpoint dies",
          "[primalucelab][ecco][observingconditions][fake]") {
    // Each endpoint is a link to its fake's /dev/pts node, and the old endpoint dies by removing its link. Destroying
    // the old fake instead would free its pts number: a test in another ctest process could get it, and the retry of
    // the old path would then connect to that test's fake (no second scan here, stray requests there). The fakes live
    // until the case ends, so no number is freed while the driver may still retry one.
    std::vector<std::unique_ptr<FakePrimaLuceLabEcco>> fakes;
    std::unique_ptr<alpacacore::test::ReplugPort> link;
    alpacacore::test::check_deferred_connect_re_resolves<Info>(make_deferred(), [&fakes, &link] {
        link.reset();  // the old node vanishes
        fakes.push_back(std::make_unique<FakePrimaLuceLabEcco>());
        link = std::make_unique<alpacacore::test::ReplugPort>(*fakes.back());
        return Info{link->path.string()};
    });
}

TEST_CASE("PrimaLuceLab ECCO auto-detect - the production factory constructs with no hardware",
          "[primalucelab][ecco][observingconditions][unit]") {
    std::unique_ptr<alpacacore::ObservingConditionsDriver> driver;
    REQUIRE_NOTHROW(driver = pll::create_primalucelab_ecco_by_index(0, 0));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error(
        [] { (void)pll::create_primalucelab_ecco_deferred(0, alpacacore::util::ConnectionResolver<Info>{}); },
        AlpacaError::InvalidValue);
}

// Falsified by: primalucelab_ecco_driver.cpp probe_ecco_port() returning true for any reply (the focuser-like port
// is listed).
TEST_CASE("PrimaLuceLab ECCO scan - finds the ECCO among FTDI ports and never probes other vendors",
          "[primalucelab][ecco][autodetect][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakePrimaLuceLabEcco ecco;
    FakePrimaLuceLabEcco foreign;
    FakePrimaLuceLabEcco unrelated;
    foreign.set_foreign_reply("{\"res\":{\"get\":{\"SN\":\"ESATTO30001\"}}}");
    tree.add_by_id_link("usb-FTDI_FT230X_Basic_UART_D30ECCO1-if00-port0", ecco.slave_path());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART_A10OTHER-if00-port0", foreign.slave_path());
    tree.add_linked_port("ttyUSB3", unrelated.slave_path(), "1a86", "", "USB Serial");

    const auto ports = pll::enumerate_ecco_ports(tree.roots());
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].port_path == canonical(ecco.slave_path()));
    CHECK(ports[0].model == "ECCO2");
    CHECK(ports[0].device_id == "usb-FTDI_FT230X_Basic_UART_D30ECCO1-if00-port0");
    CHECK(foreign.count("#GW") >= 1);  // probed, and refused
    CHECK(unrelated.requests().empty());
    CHECK(ecco.other_requests() == 0);

    CHECK(pll::resolve_ecco_by_index(0, tree.roots()).serial_port == canonical(ecco.slave_path()));
    require_alpaca_error([&] { (void)pll::resolve_ecco_by_index(1, tree.roots()); }, AlpacaError::InvalidValue);
}

// Falsified by: primalucelab_ecco_driver.cpp enumerate_ecco_ports() probing a port another device holds, probing the
// port of a connected ECCO instead of counting it, or listing a port that never answered.
TEST_CASE("PrimaLuceLab ECCO scan - skips held and silent ports, counts a connected ECCO, finds raw nodes",
          "[primalucelab][ecco][autodetect][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakePrimaLuceLabEcco raw;      // no by-id name: found through /dev/ttyACM15
    FakePrimaLuceLabEcco held;     // another device's link: never opened
    FakePrimaLuceLabEcco mute;     // never answers
    FakePrimaLuceLabEcco session;  // a connected ECCO holds it: counted, never probed
    mute.set_muted(true);
    tree.add_linked_port("ttyACM15", raw.slave_path(), "0403", "FTDI", "FT230X Basic UART");
    tree.add_by_id_link("usb-FTDI_FT230X_Basic_UART_D30HELD1-if00-port0", held.slave_path());
    tree.add_by_id_link("usb-FTDI_FT230X_Basic_UART_D30MUTE1-if00-port0", mute.slave_path());
    tree.add_by_id_link("usb-FTDI_FT230X_Basic_UART_D30SESS1-if00-port0", session.slave_path());
    tree.add_port("ttyUSB2", "0403", "FTDI", "FT230X Basic UART");  // a plain file: the probe cannot open it

    auto other =
        alpacacore::util::SerialPortClaim::acquire(held.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other");
    REQUIRE(other.held());
    FakeTaskClock clock;
    auto driver = pll::create_primalucelab_ecco(0, session.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    const int session_reads = session.count("#GW");

    const auto ports = pll::enumerate_ecco_ports(tree.roots());
    std::vector<std::string> found;
    for (const auto& p : ports) found.push_back(p.port_path + "|" + p.model);
    INFO(found.size());
    CHECK(std::count(found.begin(), found.end(), canonical(raw.slave_path()) + "|ECCO2") == 1);
    CHECK(std::count(found.begin(), found.end(), canonical(session.slave_path()) + "|") == 1);
    CHECK(ports.size() == 2);
    CHECK(held.requests().empty());
    CHECK(mute.count("#GW") >= 1);
    CHECK(session.count("#GW") == session_reads);
    driver->set_connected(false);
}

TEST_CASE("PrimaLuceLab ECCO scan - nothing found refuses NotConnected", "[primalucelab][ecco][autodetect][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    CHECK(pll::enumerate_ecco_ports(tree.roots()).empty());
    require_alpaca_error([&] { (void)pll::resolve_ecco_by_index(0, tree.roots()); }, AlpacaError::NotConnected);
}

TEST_CASE("PrimaLuceLab ECCO scan - USB tokens", "[primalucelab][ecco][autodetect][unit]") {
    const auto& tokens = pll::ecco_usb_tokens();
    CHECK(std::find(tokens.begin(), tokens.end(), "0403") != tokens.end());
    CHECK(std::find(tokens.begin(), tokens.end(), "FTDI") != tokens.end());
}

TEST_CASE("PrimaLuceLab ECCO ObservingConditions Driver - the test seams refuse another vendor's driver",
          "[primalucelab][ecco][unit][test-seams]") {
    alpacacore::test::FakeObservingConditionsSource other;  // this executable links no other vendor
    CHECK_THROWS_AS(alpacacore::vendor::primalucelab::seams_for_testing(other), std::bad_cast);
}
