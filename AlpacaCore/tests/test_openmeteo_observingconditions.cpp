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

// Open-Meteo's request, parser and sensor list, and the driver contract over them. The poll, fault and loss rules are
// util::make_http_weather_driver(), whose cases are in test_openweather_observingconditions.cpp.

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/openmeteo/openmeteo_observingconditions_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_OPENWEATHER
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>
#endif

#include <chrono>
#include <cmath>
#include <ctime>
#include <functional>
#include <memory>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"

namespace {

namespace om = alpacacore::vendor::openmeteo;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;

constexpr std::chrono::milliseconds kRendezvous{5000};

long long now_s() { return static_cast<long long>(std::time(nullptr)); }

// A forecast reply as Open-Meteo sends it: the units object comes first and names the same keys with string values.
std::string reply(const std::string& values, long long age_s = 0) {
    return R"({"latitude":52.52,"longitude":13.419998,"generationtime_ms":0.05,"utc_offset_seconds":0,)"
           R"("timezone":"GMT","elevation":38.0,"current_units":{"time":"unixtime","interval":"seconds",)"
           R"("temperature_2m":"°C","precipitation":"mm","wind_speed_10m":"m/s"},"current":{"time":)" +
           std::to_string(now_s() - age_s) + R"(,"interval":900,)" + values + "}}";
}

std::string full_reply(long long age_s = 0) {
    return reply(R"("temperature_2m":7.8,"relative_humidity_2m":84,"dew_point_2m":5.3,"surface_pressure":1002.4,)"
                 R"("pressure_msl":1007.0,"cloud_cover":100,"precipitation":0.20,"wind_speed_10m":5.39,)"
                 R"("wind_direction_10m":220,"wind_gusts_10m":11.40)",
                 age_s);
}

om::OpenMeteoConfig config_for(std::chrono::seconds poll = std::chrono::seconds(1)) {
    om::OpenMeteoConfig config;
    config.latitude = 52.52;
    config.longitude = -13.405;
    config.poll_interval = poll;
    config.timeout = std::chrono::milliseconds(300);
    return config;
}

bool near(double a, double b, double tolerance = 1e-6) { return std::abs(a - b) < tolerance; }

void connect_parked(alpacacore::AlpacaDriver& driver, alpacacore::test::FakeTaskClock& clock) {
    REQUIRE(alpacacore::test::connect_and_park(driver, clock, kRendezvous));
    REQUIRE(driver.get_connected());
}

void poll_once(alpacacore::test::FakeTaskClock& clock, std::chrono::nanoseconds by = std::chrono::seconds(1)) {
    clock.advance(by);
    REQUIRE(clock.wait_for_woken_settled(kRendezvous));
}

}  // namespace

// Pressure is the one at the site, and 0.20 mm in 900 s is 0.8 mm/h.
// Falsified by: parse_openmeteo_current() serving "precipitation" unscaled (RainRate reads 0.2).
TEST_CASE("Open-Meteo current parsing", "[openmeteo]") {
    const auto values = om::parse_openmeteo_current(full_reply());
    REQUIRE(values.has_value());
    CHECK(near(values->temperature_c, 7.8));
    CHECK(near(values->humidity, 84.0));
    CHECK(near(values->dewpoint_c, 5.3));
    CHECK(near(values->pressure_hpa, 1002.4));
    CHECK(near(values->wind_speed_ms, 5.39));
    CHECK(near(values->wind_direction_deg, 220.0));
    CHECK(near(values->wind_gust_ms, 11.40));
    CHECK(near(values->cloud_cover_pct, 100.0));
    CHECK(near(values->rain_rate_mmh, 0.8));
    CHECK(values->observed_epoch_s > 1.0e9);
}

// A null or missing value is unset, never 0, and so is a rain sum over an unknown or zero interval.
// Falsified by: parse_openmeteo_current() without its interval > 0 check (an interval of 0 gives an infinite rate).
TEST_CASE("Open-Meteo current parsing - missing values are unset", "[openmeteo]") {
    const auto sparse = om::parse_openmeteo_current(reply(R"("temperature_2m":-3.5,"cloud_cover":null)"));
    REQUIRE(sparse.has_value());
    CHECK(near(sparse->temperature_c, -3.5));
    for (const double unset :
         {sparse->humidity, sparse->dewpoint_c, sparse->pressure_hpa, sparse->wind_speed_ms, sparse->wind_direction_deg,
          sparse->wind_gust_ms, sparse->cloud_cover_pct, sparse->rain_rate_mmh}) {
        CHECK(std::isnan(unset));
    }
    for (const char* body :
         {R"({"current":{"precipitation":0.2}})", R"({"current":{"interval":0,"precipitation":0.2}})",
          R"({"current":{"interval":null,"precipitation":0.2}})"}) {
        INFO(body);
        const auto values = om::parse_openmeteo_current(body);
        REQUIRE(values.has_value());
        CHECK(std::isnan(values->rain_rate_mmh));
        CHECK(std::isnan(values->observed_epoch_s));
    }
}

// Falsified by: parse_openmeteo_current() serving wind_direction_10m whatever the speed (calm air reads 220).
TEST_CASE("Open-Meteo current parsing - the wind direction of calm air is 0", "[openmeteo]") {
    const auto calm = om::parse_openmeteo_current(reply(R"("wind_speed_10m":0.00,"wind_direction_10m":220)"));
    REQUIRE(calm.has_value());
    CHECK(calm->wind_direction_deg == 0.0);
}

// Falsified by: parse_openmeteo_current() reading "current_units" (a units-only reply is taken for weather).
TEST_CASE("Open-Meteo current parsing - a reply with no current object is refused", "[openmeteo]") {
    CHECK_FALSE(om::parse_openmeteo_current(R"({"error":true,"reason":"Latitude must be in range"})").has_value());
    CHECK_FALSE(om::parse_openmeteo_current(R"({"current_units":{"temperature_2m":"C"}})").has_value());
    CHECK_FALSE(om::parse_openmeteo_current(R"({"current":{"temperature_2m":10.0,)").has_value());
    CHECK_FALSE(om::parse_openmeteo_current("<html/>").has_value());
    CHECK_FALSE(om::parse_openmeteo_current("").has_value());
}

// Falsified by: openmeteo_request_url() without wind_speed_unit=ms (Open-Meteo then answers in km/h).
TEST_CASE("Open-Meteo request URL", "[openmeteo]") {
    CHECK(om::openmeteo_request_url(config_for()) ==
          "https://api.open-meteo.com/v1/forecast?latitude=52.52000&longitude=-13.40500"
          "&current=temperature_2m,relative_humidity_2m,dew_point_2m,surface_pressure,cloud_cover,precipitation,"
          "wind_speed_10m,wind_direction_10m,wind_gusts_10m&wind_speed_unit=ms&timeformat=unixtime");
}

TEST_CASE("Open-Meteo ObservingConditions Driver - Defaults", "[openmeteo]") {
    auto driver = om::create_openmeteo_observingconditions(7, config_for());  // the production libcurl client
    REQUIRE(driver);
    CHECK(driver->get_device_type() == alpacacore::DeviceType::ObservingConditions);
    CHECK(driver->get_device_number() == 7);
    CHECK(driver->get_connected() == false);
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_name() == "Open-Meteo Current Weather");
    CHECK(driver->get_average_period() == 0.0);
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("Open-Meteo ObservingConditions Driver - Device metadata", "[openmeteo]") {
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = om::create_openmeteo_observingconditions(3, config_for(), fake.client());
    REQUIRE(driver);
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Open-Meteo current weather at 52.5200, -13.4050");
    CHECK(driver->get_driver_info() == "AlpacaCore Open-Meteo ObservingConditions Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "OPENMETEO_OC_3");
    CHECK(fake.calls() == 0);
}

TEST_CASE("Open-Meteo ObservingConditions Driver - Unsupported actions and methods", "[openmeteo]") {
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = om::create_openmeteo_observingconditions(0, config_for(), fake.client());
    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    alpacacore::test::require_alpaca_error([&]() { driver->action("foo", "bar"); }, AlpacaError::ActionNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_blind("foo", false); },
                                           AlpacaError::MethodNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_bool("foo", false); },
                                           AlpacaError::MethodNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_string("foo", false); },
                                           AlpacaError::MethodNotImplemented);
    CHECK(error_code_of([&] {
              (void)om::create_openmeteo_observingconditions(0, config_for(),
                                                             std::shared_ptr<alpacacore::util::HttpClient>{});
          }) == AlpacaError::InvalidValue);
}

// Every member not connected, then over a full reply; the four sensors Open-Meteo never serves are NotImplemented.
// Falsified by: the sensor list giving "windgust" the wind_speed_ms member (the gust reads 5.39).
TEST_CASE("Open-Meteo ObservingConditions Driver - every member, not connected and connected", "[openmeteo]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(600); }};
    auto driver = om::create_openmeteo_observingconditions(0, config_for(), fake.client(), clock);
    const std::vector<std::pair<std::function<double()>, double>> served = {
        {[&] { return driver->get_temperature(); }, 7.8}, {[&] { return driver->get_humidity(); }, 84.0},
        {[&] { return driver->get_dew_point(); }, 5.3},   {[&] { return driver->get_pressure(); }, 1002.4},
        {[&] { return driver->get_wind_speed(); }, 5.39}, {[&] { return driver->get_wind_direction(); }, 220.0},
        {[&] { return driver->get_wind_gust(); }, 11.40}, {[&] { return driver->get_cloud_cover(); }, 100.0},
        {[&] { return driver->get_rain_rate(); }, 0.8},
    };
    const std::vector<std::function<double()>> unserved = {
        [&] { return driver->get_sky_brightness(); }, [&] { return driver->get_sky_quality(); },
        [&] { return driver->get_sky_temperature(); }, [&] { return driver->get_star_fwhm(); }};
    for (const auto& [read, value] : served) {
        CHECK(error_code_of([&] { (void)read(); }) == AlpacaError::NotConnected);
    }
    for (const auto& read : unserved) {
        CHECK(error_code_of([&] { (void)read(); }) == AlpacaError::NotConnected);
    }
    CHECK(error_code_of([&] { driver->refresh(); }) == AlpacaError::NotConnected);

    connect_parked(*driver, clock);
    const auto requests = fake.requests();
    REQUIRE(requests.size() == 1);
    CHECK(requests[0].method == "GET");
    CHECK(requests[0].url == om::openmeteo_request_url(config_for()));
    CHECK(requests[0].timeout == std::chrono::milliseconds(300));
    for (const auto& [read, value] : served) {
        CHECK(near(read(), value));
    }
    for (const auto& read : unserved) {
        CHECK(error_code_of([&] { (void)read(); }) == AlpacaError::PropertyNotImplemented);
    }
    // The age counts from the model time in the reply, not from the fetch.
    const double age = driver->get_time_since_last_update("Temperature");
    CHECK(age >= 599.0);
    CHECK(age < 640.0);
    CHECK(driver->get_sensor_description("Pressure") == "Model pressure at ground level (Open-Meteo)");
    driver->set_connected(false);
}

TEST_CASE("Open-Meteo ObservingConditions Driver - Value range validation", "[openmeteo]") {
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = om::create_openmeteo_observingconditions(0, config_for(), fake.client());
    const int invalid = AlpacaError::InvalidValue;
    CHECK(error_code_of([&] { driver->set_average_period(0.5); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(-1.0); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(0.0); }) == 0);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("NoSuchSensor"); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description(""); }) == invalid);
}

// Falsified by: fetch_current() without its status >= 400 check (a 400 reads as "no current weather").
TEST_CASE("Open-Meteo ObservingConditions Driver - Connect reports the refusal", "[openmeteo]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return std::string(R"({"error":true,"reason":"Latitude"})"); }};
    auto driver = om::create_openmeteo_observingconditions(0, config_for(), fake.client(), clock);
    const auto refusal = [&](long status) {
        fake.set_status(status);
        std::string message;
        CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == AlpacaError::DriverException);
        CHECK_FALSE(driver->get_connected());
        return message;
    };
    CHECK(refusal(429) == "Open-Meteo call limit reached (HTTP 429); raise pollIntervalSeconds");
    CHECK(refusal(400) == "Open-Meteo answered HTTP 400");
    CHECK(refusal(200) == "Open-Meteo reply carries no current weather");
    CHECK(clock.waiter_count() == 0);
}

// The shared poll under this vendor's name: three failed polls latch the fault, the bound loses the feed and stamps
// it, a new Connect relinks.
TEST_CASE("Open-Meteo ObservingConditions Driver - State machine contracts", "[openmeteo]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = om::create_openmeteo_observingconditions(0, config_for(), fake.client(), clock);
    connect_parked(*driver, clock);
    driver->set_connected(true);  // idempotent
    CHECK(fake.calls() == 1);

    fake.fail_next(1000);
    for (int i = 0; i < 3; ++i) poll_once(clock);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == AlpacaError::DriverException);
    CHECK_FALSE(om::consume_link_lost_at_for_testing(*driver).has_value());

    poll_once(clock, alpacacore::util::kLinkStalenessBound);
    CHECK_FALSE(driver->get_connected());
    CHECK(om::consume_link_lost_at_for_testing(*driver).has_value());
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == AlpacaError::NotConnected);

    fake.fail_next(0);
    connect_parked(*driver, clock);
    CHECK(near(driver->get_temperature(), 7.8));
    driver->set_connected(false);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
}

#ifdef ALPACACORE_ENABLE_OPENWEATHER
// Both vendors build the same class, so the seams tell them apart by the service name.
// Falsified by: http_weather_driver.cpp impl_of() without its service_name() comparison (no throw).
TEST_CASE("Open-Meteo ObservingConditions Driver - the test seams refuse an OpenWeather driver",
          "[openmeteo][openweather][unit][test-seams]") {
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    alpacacore::vendor::openweather::OpenWeatherConfig config;
    config.api_key = "0123456789abcdef";
    auto other = alpacacore::vendor::openweather::create_openweather_observingconditions(0, config, fake.client());
    CHECK_THROWS_AS(om::seams_for_testing(*other), std::bad_cast);
    CHECK_THROWS_AS(om::consume_link_lost_at_for_testing(*other), std::bad_cast);
    auto own = om::create_openmeteo_observingconditions(0, config_for(), fake.client());
    CHECK_NOTHROW(om::seams_for_testing(*own));
}
#endif
