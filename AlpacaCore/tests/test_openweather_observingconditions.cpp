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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_observingconditions_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"

namespace {

namespace ow = alpacacore::vendor::openweather;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;

constexpr const char* kKey = "0123456789abcdef0123456789abcdef";
constexpr std::chrono::milliseconds kRendezvous{5000};

long long now_s() { return static_cast<long long>(std::time(nullptr)); }

// A Current Weather reply (units=metric) as OpenWeather sends it. `extra` goes inside the top-level object after
// "main"; the observation time `dt` is `age_s` seconds ago unless `dt` is given.
std::string reply(const std::string& extra = R"("wind":{"speed":3.5,"deg":220,"gust":7.25},"clouds":{"all":40},)",
                  long long age_s = 0, std::optional<std::string> dt = std::nullopt) {
    return R"({"coord":{"lon":13.405,"lat":52.52},"weather":[{"id":803,"main":"Clouds","description":"broken clouds"}],)"
           R"("base":"stations","main":{"temp":10.0,"feels_like":8.9,"pressure":1021,"humidity":50,)"
           R"("sea_level":1021,"grnd_level":962},"visibility":10000,)" +
           extra + R"("dt":)" + dt.value_or(std::to_string(now_s() - age_s)) + R"(,"sys":{"country":"DE"},"cod":200})";
}

// Every sensor, raining.
std::string full_reply(long long age_s = 0) {
    return reply(R"("wind":{"speed":3.5,"deg":220,"gust":7.25},"rain":{"1h":0.8},"clouds":{"all":40},)", age_s);
}

ow::OpenWeatherConfig config_for(std::chrono::seconds poll = std::chrono::seconds(1)) {
    ow::OpenWeatherConfig config;
    config.api_key = kKey;
    config.latitude = 52.52;
    config.longitude = 13.405;
    config.poll_interval = poll;
    config.timeout = std::chrono::milliseconds(300);
    return config;
}

std::unique_ptr<alpacacore::ObservingConditionsDriver> make_driver(
    alpacacore::test::FakeHttpClient& fake, alpacacore::test::FakeTaskClock& clock,
    std::chrono::seconds poll = std::chrono::seconds(1)) {
    return ow::create_openweather_observingconditions(0, config_for(poll), fake.client(), clock);
}

std::string alpaca_message_of(const std::function<void()>& fn) {
    try {
        fn();
        return {};
    } catch (const alpacacore::AlpacaException& ex) {
        return ex.what();
    }
}

void connect_parked(alpacacore::AlpacaDriver& driver, alpacacore::test::FakeTaskClock& clock) {
    REQUIRE(alpacacore::test::connect_and_park(driver, clock, kRendezvous));
    REQUIRE(driver.get_connected());
}

// One poll: the interval passes on the fake clock and the woken poll fetches and parks again (or, after a loss, ends).
void poll_once(alpacacore::test::FakeTaskClock& clock, std::chrono::nanoseconds by = std::chrono::seconds(1)) {
    clock.advance(by);
    REQUIRE(clock.wait_for_woken_settled(kRendezvous));
}

// Three failed polls `period` apart: the third latches the fault. The fake client must be failing.
void latch_fault(alpacacore::test::FakeTaskClock& clock, std::chrono::nanoseconds period = std::chrono::seconds(1)) {
    for (int i = 0; i < 3; ++i) {
        poll_once(clock, period);
    }
}

// Latches the fault, then one failed poll past the 30 s bound loses the feed (a 1 s poll interval).
void lose_feed(alpacacore::test::FakeTaskClock& clock) {
    latch_fault(clock);
    poll_once(clock, alpacacore::util::kLinkStalenessBound);
}

bool near(double a, double b, double tolerance = 1e-6) { return std::abs(a - b) < tolerance; }

}  // namespace

// The reply's fields in Alpaca units: temperature, humidity, ground-level pressure (ASCOM's Pressure is the pressure
// at the site, not main.pressure, which OpenWeather reduces to sea level), wind, gust, clouds, rain and dt.
// Falsified by: openweather_observingconditions_driver.cpp parse_openweather_current() reading "pressure" instead of
// "grnd_level" (Pressure reads 1021, the sea-level value).
TEST_CASE("OpenWeather current parsing", "[openweather]") {
    const auto values = ow::parse_openweather_current(
        reply(R"("wind":{"speed":3.5,"deg":220,"gust":7.25},"rain":{"1h":0.8},"clouds":{"all":40},)", 0, "1700000000"));
    REQUIRE(values.has_value());
    CHECK(near(values->temperature_c, 10.0));
    CHECK(near(values->humidity, 50.0));
    CHECK(near(values->pressure_hpa, 962.0));
    CHECK(near(values->dewpoint_c, ow::openweather_dew_point(10.0, 50.0)));
    CHECK(near(values->wind_speed_ms, 3.5));
    CHECK(near(values->wind_direction_deg, 220.0));
    CHECK(near(values->wind_gust_ms, 7.25));
    CHECK(near(values->cloud_cover_pct, 40.0));
    CHECK(near(values->rain_rate_mmh, 0.8));
    CHECK(near(values->observed_epoch_s, 1700000000.0));
}

// OpenWeather leaves out a block it has no data for: no wind, no clouds and no rain block (a dry hour) leave wind and
// clouds unset and the rain rate 0; an unreadable value is unset.
// Falsified by: precipitation_rate() answering NaN when the reply has no such block (RainRate never
// becomes supported on a dry night).
TEST_CASE("OpenWeather current parsing - blocks the reply leaves out", "[openweather]") {
    const auto dry = ow::parse_openweather_current(reply(""));
    REQUIRE(dry.has_value());
    CHECK(std::isnan(dry->wind_speed_ms));
    CHECK(std::isnan(dry->wind_direction_deg));
    CHECK(std::isnan(dry->wind_gust_ms));
    CHECK(std::isnan(dry->cloud_cover_pct));
    CHECK(dry->rain_rate_mmh == 0.0);

    const auto calm = ow::parse_openweather_current(reply(R"("wind":{"speed":0.4,"deg":null},)"));
    REQUIRE(calm.has_value());
    CHECK(near(calm->wind_speed_ms, 0.4));
    CHECK(std::isnan(calm->wind_direction_deg));
    CHECK(std::isnan(calm->wind_gust_ms));

    const auto no_dt = ow::parse_openweather_current(R"({"main":{"temp":1.5}})");
    REQUIRE(no_dt.has_value());
    CHECK(near(no_dt->temperature_c, 1.5));
    CHECK(std::isnan(no_dt->humidity));
    CHECK(std::isnan(no_dt->pressure_hpa));
    CHECK(std::isnan(no_dt->dewpoint_c));
    CHECK(std::isnan(no_dt->observed_epoch_s));
}

// #3916: RainRate is all precipitation in mm/h. Snow alone counts, sleet is rain plus snow, a 1 h figure is the rate
// and a 3 h total is divided by 3. A block with no number leaves the rate unset, unless the other block has some
// falling. Falsified by: parse_openweather_current() not adding the snow block (a snow-only reply reads 0).
TEST_CASE("OpenWeather current parsing - RainRate is rain plus snow", "[openweather]") {
    const auto rate = [](const std::string& blocks) {
        const auto values = ow::parse_openweather_current(reply(blocks));
        REQUIRE(values.has_value());
        return values->rain_rate_mmh;
    };
    CHECK(near(rate(R"("snow":{"1h":0.6},)"), 0.6));
    CHECK(near(rate(R"("rain":{"1h":0.8},"snow":{"1h":0.6},)"), 1.4));
    CHECK(near(rate(R"("snow":{"3h":1.5},)"), 0.5));
    CHECK(near(rate(R"("rain":{"3h":1.5},)"), 0.5));
    CHECK(near(rate(R"("rain":{"1h":0.8,"3h":9.0},)"), 0.8));
    CHECK(rate(R"("snow":{"1h":0},)") == 0.0);
    CHECK(std::isnan(rate(R"("snow":{},)")));
    CHECK(std::isnan(rate(R"("rain":{"1h":0},"snow":{"1h":null},)")));
    CHECK(near(rate(R"("rain":{"1h":null},"snow":{"1h":0.6},)"), 0.6));
    CHECK(near(rate(R"("rain":{"1h":0.8},"snow":{},)"), 0.8));
}

// #3922: ASCOM wants a WindDirection of 0 in calm air; the last vane reading or no reading at all does not matter.
// Falsified by: parse_openweather_current() serving wind.deg whatever the speed (calm air reads 220).
TEST_CASE("OpenWeather current parsing - the wind direction of calm air is 0", "[openweather]") {
    for (const char* wind : {R"("wind":{"speed":0,"deg":220},)", R"("wind":{"speed":0.0},)"}) {
        INFO(wind);
        const auto calm = ow::parse_openweather_current(reply(wind));
        REQUIRE(calm.has_value());
        CHECK(calm->wind_direction_deg == 0.0);
    }
    const auto light = ow::parse_openweather_current(reply(R"("wind":{"speed":0.1,"deg":220},)"));
    REQUIRE(light.has_value());
    CHECK(near(light->wind_direction_deg, 220.0));
}

// The weather array's "main" is a string and comes before the main object, so the parser skips a key whose value is
// not an object; a reply with no main object, or one cut off inside it, is not current weather.
// Falsified by: http_weather_driver.cpp json_object_block() returning nullopt at the first key whose value is not an
// object (every real reply, whose weather array names "main" first, is refused).
TEST_CASE("OpenWeather current parsing - the main object, not the weather array's main", "[openweather]") {
    const auto values =
        ow::parse_openweather_current(R"({"weather":[{"main":"Rain"}],"main" : {"temp" : -3.25,"humidity":90}})");
    REQUIRE(values.has_value());
    CHECK(near(values->temperature_c, -3.25));
    CHECK(near(values->humidity, 90.0));

    CHECK_FALSE(ow::parse_openweather_current(R"({"weather":[{"main":"Rain"}]})").has_value());
    CHECK_FALSE(ow::parse_openweather_current(R"({"cod":401,"message":"Invalid API key."})").has_value());
    CHECK_FALSE(ow::parse_openweather_current(R"({"main":{"temp":10.0,)").has_value());
    CHECK_FALSE(ow::parse_openweather_current("").has_value());
    CHECK_FALSE(ow::parse_openweather_current(R"({"main")").has_value());
}

// #3483 (the WeeWX parser's sibling): a brace inside a string in the main object does not end it, and a string that
// never closes is a cut-off reply.
// Falsified by: http_weather_driver.cpp json_object_block() counting a brace inside a string (the main object ends at
// "}" in the note, so Temperature reads NaN).
TEST_CASE("OpenWeather current parsing - a brace inside a string does not end the object", "[openweather]") {
    const auto values = ow::parse_openweather_current(R"({"main":{"note":"} \"{","temp":5.5,"humidity":40}})");
    REQUIRE(values.has_value());
    CHECK(near(values->temperature_c, 5.5));
    CHECK(near(values->humidity, 40.0));

    CHECK_FALSE(ow::parse_openweather_current(R"({"main":{"temp":5.5,"note":"}})").has_value());
}

// Magnus with the Sonntag constants: 10 C at 50 % is about 0.04 C, 20 C at 50 % about 9.26 C; no humidity, no
// temperature or a humidity of 0 gives no dew point.
// Falsified by: openweather_dew_point() returning a number for humidity 0 (log(0) is -inf: DewPoint reads -243 C).
TEST_CASE("OpenWeather dew point", "[openweather]") {
    CHECK(near(ow::openweather_dew_point(20.0, 50.0), 9.26, 0.01));
    CHECK(near(ow::openweather_dew_point(10.0, 50.0), 0.04, 0.01));
    CHECK(near(ow::openweather_dew_point(5.0, 100.0), 5.0, 1e-9));
    CHECK(std::isnan(ow::openweather_dew_point(10.0, 0.0)));
    CHECK(std::isnan(ow::openweather_dew_point(10.0, -5.0)));
    CHECK(std::isnan(ow::openweather_dew_point(std::nan(""), 50.0)));
    CHECK(std::isnan(ow::openweather_dew_point(10.0, std::nan(""))));
}

// The request names the site with five decimals, metric units and the key; a character a key cannot hold is dropped,
// so nothing else reaches the query string.
// Falsified by: openweather_request_url() appending api_key unfiltered (the injected parameter reaches the URL).
TEST_CASE("OpenWeather request URL", "[openweather]") {
    ow::OpenWeatherConfig config;
    config.api_key = "abc123&units=imperial";
    config.latitude = 52.52;
    config.longitude = -13.375;
    CHECK(ow::openweather_request_url(config) ==
          "https://api.openweathermap.org/data/2.5/weather?lat=52.52000&lon=-13.37500&units=metric&appid="
          "abc123unitsimperial");
}

TEST_CASE("OpenWeather ObservingConditions Driver - Defaults", "[openweather]") {
    auto driver = ow::create_openweather_observingconditions(7, config_for());  // the production libcurl client
    REQUIRE(driver);

    CHECK(driver->get_device_type() == alpacacore::DeviceType::ObservingConditions);
    CHECK(driver->get_device_number() == 7);
    CHECK(driver->get_connected() == false);
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_name() == "OpenWeather Current Weather");
    CHECK(driver->get_average_period() == 0.0);
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("OpenWeather ObservingConditions Driver - Device metadata", "[openweather]") {
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = ow::create_openweather_observingconditions(3, config_for(), fake.client());
    REQUIRE(driver);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "OpenWeather current weather at 52.5200, 13.4050");
    CHECK(driver->get_driver_info() == "AlpacaCore OpenWeather ObservingConditions Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "OPENWEATHER_OC_3");
    CHECK(fake.calls() == 0);  // metadata asks nothing of OpenWeather
}

TEST_CASE("OpenWeather ObservingConditions Driver - Unsupported actions", "[openweather]") {
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = ow::create_openweather_observingconditions(0, config_for(), fake.client());

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    alpacacore::test::require_alpaca_error([&]() { driver->action("foo", "bar"); }, AlpacaError::ActionNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_blind("foo", false); },
                                           AlpacaError::MethodNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_bool("foo", false); },
                                           AlpacaError::MethodNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_string("foo", false); },
                                           AlpacaError::MethodNotImplemented);
}

// Falsified by: create_openweather_observingconditions() without its api_key check (an empty key builds a driver whose
// every fetch OpenWeather refuses).
TEST_CASE("OpenWeather ObservingConditions Driver - an empty key or no HTTP client is refused at construction",
          "[openweather]") {
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    ow::OpenWeatherConfig no_key = config_for();
    no_key.api_key.clear();
    CHECK(error_code_of([&] { (void)ow::create_openweather_observingconditions(0, no_key, fake.client()); }) ==
          AlpacaError::InvalidValue);
    CHECK(error_code_of([&] {
              (void)ow::create_openweather_observingconditions(0, config_for(),
                                                               std::shared_ptr<alpacacore::util::HttpClient>{});
          }) == AlpacaError::InvalidValue);
    CHECK(fake.calls() == 0);
}

// The Connect fetch asks for the configured site, in metric units, with the key and the configured timeout.
// Falsified by: fetch_current() passing a fixed timeout instead of config.timeout (the request carries 5000 ms).
TEST_CASE("OpenWeather ObservingConditions Driver - the Connect fetch asks for the configured site", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    const auto requests = fake.requests();
    REQUIRE(requests.size() == 1);
    CHECK(requests[0].method == "GET");
    CHECK(requests[0].url ==
          std::string("https://api.openweathermap.org/data/2.5/weather?lat=52.52000&lon=13.40500&units=metric&appid=") +
              kKey);
    CHECK(requests[0].timeout == std::chrono::milliseconds(300));
    driver->set_connected(false);
}

// Every member over a reply with every sensor, and the four sensors OpenWeather never serves: NotImplemented while
// connected, NotConnected while not (ASCOM precedence).
// Falsified by: get_wind_gust() serving wind.speed (the gust reads 3.5).
TEST_CASE("OpenWeather ObservingConditions Driver - every member connected over a full reply", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock);
    const int not_connected = AlpacaError::NotConnected;
    const int not_impl = AlpacaError::PropertyNotImplemented;

    for (const auto& member : std::vector<std::function<void()>>{
             [&] { (void)driver->get_temperature(); }, [&] { (void)driver->get_humidity(); },
             [&] { (void)driver->get_dew_point(); }, [&] { (void)driver->get_pressure(); },
             [&] { (void)driver->get_wind_speed(); }, [&] { (void)driver->get_wind_direction(); },
             [&] { (void)driver->get_wind_gust(); }, [&] { (void)driver->get_cloud_cover(); },
             [&] { (void)driver->get_rain_rate(); }, [&] { (void)driver->get_sky_brightness(); },
             [&] { (void)driver->get_sky_quality(); }, [&] { (void)driver->get_sky_temperature(); },
             [&] { (void)driver->get_star_fwhm(); }}) {
        CHECK(error_code_of(member) == not_connected);
    }

    connect_parked(*driver, clock);
    CHECK(near(driver->get_temperature(), 10.0));
    CHECK(near(driver->get_humidity(), 50.0));
    CHECK(near(driver->get_dew_point(), ow::openweather_dew_point(10.0, 50.0)));
    CHECK(near(driver->get_pressure(), 962.0));
    CHECK(near(driver->get_wind_speed(), 3.5));
    CHECK(near(driver->get_wind_direction(), 220.0));
    CHECK(near(driver->get_wind_gust(), 7.25));
    CHECK(near(driver->get_cloud_cover(), 40.0));
    CHECK(near(driver->get_rain_rate(), 0.8));
    CHECK(error_code_of([&] { (void)driver->get_sky_brightness(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_sky_quality(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_sky_temperature(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_star_fwhm(); }) == not_impl);

    CHECK(driver->get_sensor_description("Temperature") == "Air temperature (OpenWeather main.temp)");
    CHECK(driver->get_sensor_description("Pressure") == "Pressure at ground level (OpenWeather main.grnd_level)");
    CHECK(driver->get_sensor_description("wind gust") == "Wind gust (OpenWeather wind.gust)");
    CHECK(driver->get_sensor_description("RainRate") == "Rain and snow rate (OpenWeather rain and snow)");
    for (const char* unserved : {"SkyBrightness", "SkyQuality", "SkyTemperature", "StarFWHM"}) {
        INFO(unserved);
        CHECK(error_code_of([&] { (void)driver->get_sensor_description(unserved); }) == not_impl);
        CHECK(error_code_of([&] { (void)driver->get_time_since_last_update(unserved); }) == not_impl);
    }
    driver->set_connected(false);
}

// A sensor becomes supported with its first value and stays supported: a gust OpenWeather reports only on a windy
// night is NotImplemented until then, and ValueNotSet (never a stale number) once a later reply leaves it out.
// Falsified by: commit_snapshot_locked() rebuilding supported_properties_ from each reply (the gust that drops out
// reads NotImplemented instead of ValueNotSet).
TEST_CASE("OpenWeather ObservingConditions Driver - a sensor is supported from its first value", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    std::atomic<int> shape{0};
    alpacacore::test::FakeHttpClient fake{
        [&] { return shape.load() == 1 ? full_reply() : reply(R"("wind":{"speed":1.0,"deg":90},)"); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    const int not_impl = AlpacaError::PropertyNotImplemented;

    CHECK(error_code_of([&] { (void)driver->get_wind_gust(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_cloud_cover(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("WindGust"); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("WindGust"); }) == not_impl);
    CHECK(driver->get_rain_rate() == 0.0);  // dry: no rain block, a rate of 0

    shape.store(1);
    driver->refresh();
    CHECK(near(driver->get_wind_gust(), 7.25));
    CHECK(near(driver->get_cloud_cover(), 40.0));

    shape.store(0);
    driver->refresh();
    CHECK(error_code_of([&] { (void)driver->get_wind_gust(); }) == AlpacaError::ValueNotSet);
    CHECK(error_code_of([&] { (void)driver->get_cloud_cover(); }) == AlpacaError::ValueNotSet);
    CHECK(alpaca_message_of([&] { (void)driver->get_wind_gust(); }) ==
          "Value not set: not in the last OpenWeather reply");
    CHECK(driver->get_sensor_description("WindGust") == "Wind gust (OpenWeather wind.gust)");
    driver->set_connected(false);
}

// TimeSinceLastUpdate counts from OpenWeather's observation time dt, so a model run published ten minutes ago reads
// ten minutes old; an empty name is the latest update of any sensor.
// Falsified by: to_snapshot() stamping every snapshot with the fetch time (the age reads 0).
TEST_CASE("OpenWeather ObservingConditions Driver - TimeSinceLastUpdate counts from the observation time",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(600); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);

    const double age = driver->get_time_since_last_update("Temperature");
    INFO("age=" << age);
    CHECK(age >= 599.0);
    CHECK(age < 640.0);
    CHECK(driver->get_time_since_last_update("") >= 599.0);
    CHECK(driver->get_time_since_last_update("RainRate") >= 599.0);
    driver->set_connected(false);
}

// Issue #3025's rule, as in WeeWX: a dt ahead of the bridge clock (a few seconds, or one too large for system_clock),
// no dt, or a dt of 0 stamps the reply at the fetch, never a negative age.
// Falsified by: to_snapshot() without its epoch <= now comparison (a dt 5 s ahead reads a negative age).
TEST_CASE("OpenWeather ObservingConditions Driver - an unusable observation time falls back to the fetch time",
          "[openweather]") {
    for (const std::string& dt :
         {std::to_string(now_s() + 5), std::string("500000000000"), std::string("0"), std::string("null")}) {
        alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
        alpacacore::test::FakeHttpClient fake{[&] { return reply("", 0, dt); }};
        auto driver = make_driver(fake, clock);
        connect_parked(*driver, clock);
        const double age = driver->get_time_since_last_update("Temperature");
        INFO("dt=" << dt << " age=" << age);
        CHECK(age >= 0.0);
        CHECK(age < 60.0);
        driver->set_connected(false);
    }
}

// #4327: a feed that stopped serves its last observation for ever. With the host clock 10 h behind the feed's, that
// time is ahead of the host clock at every fetch, and the age still grows by the time between the fetches. It also
// survives a reconnect: the observation is still the same one.
// Falsified by: AlpacaCore/src/core/util/http_weather_driver.cpp
// commit_snapshot_locked(): stamping through a new util::ObservationAge (the age after the three polls reads 0).
TEST_CASE("OpenWeather ObservingConditions Driver - a stopped feed grows old while the host clock is behind it",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[body = full_reply(/*age_s=*/-36000)] { return body; }};
    const auto poll = std::chrono::seconds(900);
    auto driver = make_driver(fake, clock, poll);
    connect_parked(*driver, clock);
    CHECK(driver->get_time_since_last_update("") == 0.0);
    for (int i = 0; i < 3; ++i) poll_once(clock, poll);
    CHECK(driver->get_time_since_last_update("") == 2700.0);
    CHECK(driver->get_time_since_last_update("Temperature") == 2700.0);

    driver->set_connected(false);
    connect_parked(*driver, clock);
    CHECK(driver->get_time_since_last_update("") == 2700.0);
    driver->set_connected(false);
}

// A feed that still updates reads fresh with the host clock behind it: each new observation time starts a new age. A
// sensor the new reply leaves out keeps the age of its last value, and an empty name asks for the youngest.
// Falsified by: AlpacaCore/src/core/util/http_weather_driver.cpp
// get_time_since_last_update(): taking the largest sensor age for an empty name (it reads 900 s, not 0).
TEST_CASE("OpenWeather ObservingConditions Driver - a new observation reads fresh while the host clock is behind it",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[body = full_reply(/*age_s=*/-36000)] { return body; }};
    const auto poll = std::chrono::seconds(900);
    auto driver = make_driver(fake, clock, poll);
    connect_parked(*driver, clock);
    fake.set_body_source(
        [body = R"({"main":{"temp":10.0},"dt":)" + std::to_string(now_s() + 36900) + "}"] { return body; });
    poll_once(clock, poll);
    CHECK(driver->get_time_since_last_update("Temperature") == 0.0);
    CHECK(driver->get_time_since_last_update("Humidity") == 900.0);
    CHECK(driver->get_time_since_last_update("") == 0.0);
    driver->set_connected(false);
}

// A reply with no sensor value at all (an empty main object, an empty rain block) has no update time:
// TimeSinceLastUpdate("") is -1.
// Falsified by: get_time_since_last_update("") returning 0 when no sensor has a time (a client takes the empty feed
// for fresh).
TEST_CASE("OpenWeather ObservingConditions Driver - no sensor value means no update time", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return std::string(R"({"main":{},"rain":{},"dt":1})"); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    CHECK(driver->get_time_since_last_update("") == -1.0);
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

// A name outside IObservingConditions is InvalidValue before anything else, connected or not; matching ignores case,
// spaces and punctuation; an empty name is valid only for TimeSinceLastUpdate.
// Falsified by: get_sensor_description() checking the connection before the name (a bad name while disconnected
// reads NotConnected).
TEST_CASE("OpenWeather ObservingConditions Driver - Value range validation", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock);
    const int invalid = AlpacaError::InvalidValue;

    // InvalidValue precedes the connection check, so these hold while disconnected.
    CHECK(error_code_of([&] { driver->set_average_period(0.5); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(-0.001); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(std::nan("")); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(1e9); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(0.0); }) == 0);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("Rain"); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("temperature extra"); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description(""); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("NoSuchSensor"); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("Temperature"); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("Temperature"); }) == AlpacaError::NotConnected);

    connect_parked(*driver, clock);
    CHECK(driver->get_time_since_last_update("WIND_SPEED") >= 0.0);
    CHECK(driver->get_time_since_last_update("Cloud Cover") >= 0.0);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("dew-point!"); }) == 0);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("NoSuchSensor"); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("Rain"); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(1.0); }) == invalid);
    CHECK(driver->get_average_period() == 0.0);
    driver->set_connected(false);
}

// #3922: ASCOM wants SensorDescription answered while disconnected. OpenWeather may leave any value out of a reply, so
// a sensor is known from its first value: NotConnected before that, its description after a Disconnect or a loss. One
// OpenWeather never provides is NotImplemented at any time. No answer makes a request.
TEST_CASE("OpenWeather ObservingConditions Driver - SensorDescription answers while disconnected", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return reply(R"("wind":{"speed":3.5,"deg":220},)"); }};
    auto driver = make_driver(fake, clock);
    const auto code = [&](const char* name) {
        return error_code_of([&] { (void)driver->get_sensor_description(name); });
    };
    const auto check_never_provided = [&] {
        for (const char* name : {"SkyBrightness", "SkyQuality", "SkyTemperature", "StarFWHM"}) {
            INFO(name);
            CHECK(code(name) == AlpacaError::PropertyNotImplemented);
        }
    };

    check_never_provided();
    CHECK(code("Temperature") == AlpacaError::NotConnected);
    CHECK(code("WindGust") == AlpacaError::NotConnected);
    CHECK(fake.calls() == 0);

    connect_parked(*driver, clock);
    check_never_provided();
    CHECK(code("WindGust") == AlpacaError::PropertyNotImplemented);
    const auto check_after = [&] {
        REQUIRE_FALSE(driver->get_connected());
        const int calls = fake.calls();
        check_never_provided();
        CHECK(driver->get_sensor_description("Temperature") == "Air temperature (OpenWeather main.temp)");
        CHECK(driver->get_sensor_description("WindSpeed") == "Wind speed (OpenWeather wind.speed)");
        CHECK(code("WindGust") == AlpacaError::NotConnected);
        CHECK(code("NoSuchSensor") == AlpacaError::InvalidValue);
        CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == AlpacaError::NotConnected);
        CHECK(fake.calls() == calls);
    };
    SECTION("after a Disconnect") {
        driver->set_connected(false);
        check_after();
    }
    SECTION("after a loss") {
        fake.fail_next(1000);
        lose_feed(clock);
        check_after();
    }
}

// OpenWeather's refusals reach the Connect with their reason, and no message names the key (decision 0007 rule 8):
// 401 a refused key, 429 the call limit, any other error status by number, a reply that is not current weather.
// Falsified by: fetch_current() appending the request URL to its status message (the key reaches LastConnectError).
TEST_CASE("OpenWeather ObservingConditions Driver - Connect reports OpenWeather's refusal without the key",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return std::string(R"({"cod":401,"message":"Invalid API key."})"); }};
    auto driver = make_driver(fake, clock);

    const auto refusal = [&](long status) {
        fake.set_status(status);
        std::string message;
        CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == AlpacaError::DriverException);
        CHECK_FALSE(driver->get_connected());
        CHECK(message.find(kKey) == std::string::npos);
        return message;
    };
    CHECK(refusal(401) == "OpenWeather refused the API key (HTTP 401); a new key can take two hours to activate");
    CHECK(refusal(429) == "OpenWeather call limit reached (HTTP 429); raise pollIntervalSeconds");
    CHECK(refusal(404) == "OpenWeather answered HTTP 404");
    CHECK(refusal(500) == "OpenWeather answered HTTP 500");
    CHECK(refusal(200) == "OpenWeather reply carries no current weather");

    // The async Connect keeps the reason for LastConnectError, still without the key.
    driver->connect();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_last_connect_error().find("no current weather") != std::string::npos);
    CHECK(driver->get_last_connect_error().find(kKey) == std::string::npos);
    CHECK(clock.waiter_count() == 0);  // no poll started
}

// The poll waits a full interval on the task clock before its first fetch (the Connect has just fetched, and a second
// call at once spends the free plan's budget), fetches once per interval, and a Disconnect while it waits ends it.
// Falsified by: poll_loop() fetching before its first wait (two calls before the first interval passes).
TEST_CASE("OpenWeather ObservingConditions Driver - the poll fetches once per interval on the task clock",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock, std::chrono::seconds(600));
    connect_parked(*driver, clock);
    CHECK(fake.calls() == 1);  // the Connect's fetch only

    clock.advance(std::chrono::seconds(599));
    REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    CHECK(fake.calls() == 1);
    poll_once(clock);
    CHECK(fake.calls() == 2);
    poll_once(clock, std::chrono::seconds(600));
    CHECK(fake.calls() == 3);

    const auto t0 = std::chrono::steady_clock::now();
    driver->set_connected(false);
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(1));
    CHECK_FALSE(driver->get_connected());
    CHECK(clock.waiter_count() == 0);
}

// Decision 0009 rule 1: fewer than three failed polls serve the last value; the third latches a fault (Connected
// holds, reads and TimeSinceLastUpdate refuse with DriverException) and a good poll clears it with no reconnect.
// Falsified by: value() without require_not_faulted_locked() (a latched fault still serves the last temperature).
TEST_CASE("OpenWeather ObservingConditions Driver - three failed polls latch a fault that refuses reads",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    const int driver_exception = AlpacaError::DriverException;

    fake.fail_next(1000);
    poll_once(clock);
    poll_once(clock);
    CHECK(driver->get_link_fault().empty());
    CHECK(near(driver->get_temperature(), 10.0));

    poll_once(clock);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault() == "scripted HTTP request failure (3 consecutive failures)");
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == driver_exception);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("Temperature"); }) == driver_exception);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update(""); }) == driver_exception);
    CHECK(alpaca_message_of([&] { (void)driver->get_humidity(); }) ==
          "OpenWeather feed communications compromised: scripted HTTP request failure (3 consecutive failures)");
    CHECK(driver->get_sensor_description("Temperature") == "Air temperature (OpenWeather main.temp)");
    driver->set_connected(true);  // a Connect while connected (faulted) changes nothing
    CHECK_FALSE(driver->get_link_fault().empty());

    fake.fail_next(0);
    poll_once(clock);
    CHECK(driver->get_link_fault().empty());
    CHECK(near(driver->get_temperature(), 10.0));
    driver->set_connected(false);
}

// Every kind of failed poll fetch counts as one failed exchange: no reply, an error status and a reply that is not
// current weather; a good fetch in between resets the count.
// Falsified by: note_poll_reply() not calling link_health_.on_reply() (the good fetch does not reset the count).
TEST_CASE("OpenWeather ObservingConditions Driver - every kind of failed poll fetch counts as one failed exchange",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client state outlive the driver
    std::atomic<bool> garbage{false};
    alpacacore::test::FakeHttpClient fake{[&] { return garbage.load() ? std::string("<html/>") : full_reply(); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);

    fake.fail_next(1);
    poll_once(clock);
    fake.set_status(503);
    poll_once(clock);
    fake.set_status(200);
    garbage.store(true);
    poll_once(clock);
    CHECK(driver->get_link_fault() == "OpenWeather reply carries no current weather (3 consecutive failures)");

    garbage.store(false);
    poll_once(clock);
    CHECK(driver->get_link_fault().empty());
    for (int pair = 0; pair < 2; ++pair) {
        fake.fail_next(2);
        poll_once(clock);
        poll_once(clock);
        poll_once(clock);  // good
    }
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// A fetch that throws something other than a std::exception is still one failed poll; three latch the fault.
// Falsified by: poll_loop() without its catch (...) (the exception ends the poll body; no fault ever latches).
TEST_CASE("OpenWeather ObservingConditions Driver - a fetch that throws a non-std exception counts as a failed poll",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client state outlive the driver
    std::atomic<bool> failing{false};
    alpacacore::test::FakeHttpClient fake{[&]() -> std::string {
        if (failing.load()) {
            throw 42;  // not a std::exception
        }
        return full_reply();
    }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);

    failing.store(true);
    latch_fault(clock);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault() == "OpenWeather fetch failed (3 consecutive failures)");
    failing.store(false);
    driver->set_connected(false);
}

// Decision 0009 rule 1: a failed Refresh reaches the caller and does not count; a good one clears a standing fault.
// Falsified by: refresh() not calling link_health_.on_reply() (the fault survives the good Refresh).
TEST_CASE("OpenWeather ObservingConditions Driver - a failed Refresh does not count, a good one clears the fault",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    std::atomic<double> temp{10.0};
    alpacacore::test::FakeHttpClient fake{[&] {
        std::string body = full_reply();
        const auto at = body.find("\"temp\":10.0");
        return body.replace(at, 11, "\"temp\":" + std::to_string(temp.load()));
    }};
    auto driver = make_driver(fake, clock);
    CHECK(error_code_of([&] { driver->refresh(); }) == AlpacaError::NotConnected);
    connect_parked(*driver, clock);

    temp.store(12.5);
    driver->refresh();  // a new reading at once, without waiting for the poll
    CHECK(near(driver->get_temperature(), 12.5));

    fake.fail_next(3);
    for (int i = 0; i < 3; ++i) {
        CHECK(error_code_of([&] { driver->refresh(); }) == AlpacaError::DriverException);
    }
    CHECK(driver->get_link_fault().empty());
    fake.fail_next(3);
    latch_fault(clock);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    driver->refresh();
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// A Refresh whose fetch outlives the connection serves nothing: the Disconnect lands during the fetch, and the reply
// that arrives after it is NotConnected, not committed.
// Falsified by: refresh() without require_connected_locked() after the fetch (the Refresh returns normally).
TEST_CASE("OpenWeather ObservingConditions Driver - a Refresh that outlives the connection serves nothing",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock, std::chrono::seconds(600));
    connect_parked(*driver, clock);
    fake.set_responder([&](const alpacacore::test::FakeHttpClient::Request&) {
        driver->set_connected(false);  // on the Refresh's own thread, while its fetch is out
        return alpacacore::util::HttpResponse{200, full_reply(), {}};
    });
    CHECK(error_code_of([&] { driver->refresh(); }) == AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

// A poll fetch a Disconnect overtakes changes nothing: its reply is neither committed nor counted.
// Falsified by: http_weather_driver.cpp poll_loop() without its stop_reason() check after the
// fetch (the overtaken reply clears the standing fault and logs "OpenWeather feed restored").
TEST_CASE("OpenWeather ObservingConditions Driver - a poll fetch a Disconnect overtakes changes nothing",
          "[openweather]") {
    using alpacacore::logging::LogLevel;
    alpacacore::test::FakeTaskClock clock;  // first: it, the fake client and the sink outlive the driver
    std::atomic<int> restored{0};
    alpacacore::test::CaseLogSink sink(LogLevel::Info, [&](LogLevel, std::string_view m) {
        if (m.rfind("OpenWeather feed restored", 0) == 0) restored.fetch_add(1);
    });
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    fake.fail_next(3);
    latch_fault(clock);  // a standing fault: a committed reply would log "feed restored"
    REQUIRE_FALSE(driver->get_link_fault().empty());

    std::atomic<bool> in_fetch{false};
    fake.set_responder([&](const alpacacore::test::FakeHttpClient::Request&) {
        in_fetch.store(true);
        // Real time for the test thread's Disconnect to mark this poll cancelled before the fetch returns: nothing
        // the Disconnect does before it joins the poll is observable.
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        return alpacacore::util::HttpResponse{200, full_reply(), {}};
    });
    clock.advance(std::chrono::seconds(1));
    REQUIRE(alpacacore::test::wait_until([&] { return in_fetch.load(); }));
    driver->set_connected(false);  // returns once the overtaken poll has
    CHECK(fake.calls() == 5);      // the Connect, three failed polls and the overtaken one
    CHECK_FALSE(driver->get_connected());
    CHECK(restored.load() == 0);
    CHECK(clock.waiter_count() == 0);
}

// Decision 0009 point 2(b): the loss bound is max(30 s, 2 x poll interval), from the latch stamp.
// Falsified by: loss_bound() returning util::kLinkStalenessBound alone (a 20 s poll loses the feed 39.999 s after
// the latch).
TEST_CASE("OpenWeather ObservingConditions Driver - the feed is lost only at the staleness bound", "[openweather]") {
    SECTION("a 1 s poll: 30 s after the latch") {
        alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
        alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
        auto driver = make_driver(fake, clock);
        connect_parked(*driver, clock);
        fake.fail_next(1000);
        latch_fault(clock);
        for (int i = 0; i < 29; ++i) {
            poll_once(clock);
        }
        CHECK(driver->get_connected());
        poll_once(clock);  // 30 s after the latch
        CHECK_FALSE(driver->get_connected());
    }
    SECTION("a 20 s poll: 40 s after the latch") {
        alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
        alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
        auto driver = make_driver(fake, clock, std::chrono::seconds(20));
        connect_parked(*driver, clock);
        fake.fail_next(1000);
        latch_fault(clock, std::chrono::seconds(20));
        poll_once(clock, std::chrono::milliseconds(39999));
        CHECK(driver->get_connected());
        poll_once(clock, std::chrono::seconds(20));
        CHECK_FALSE(driver->get_connected());
    }
}

// Decision 0009 rules 3 to 5: a lost feed reads Connected false, every value throws NotConnected with the kept fault
// in the message, DeviceState is empty, the poll has ended, and the fault text stays until the next Connect or
// Disconnect. Only the client's Connect relinks, and a sensor the reconnected feed no longer reports has no time.
// Falsified by: lose_feed_locked() not clearing property_last_update_ (the gust keeps its pre-loss time after the
// reconnect).
TEST_CASE("OpenWeather ObservingConditions Driver - a lost feed and the Connect that relinks it", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client state outlive the driver
    std::atomic<bool> gust{true};
    alpacacore::test::FakeHttpClient fake{
        [&] { return gust.load() ? full_reply() : reply(R"("wind":{"speed":3.5,"deg":220},"clouds":{"all":40},)"); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    REQUIRE(driver->get_time_since_last_update("WindGust") >= 0.0);
    const int not_connected = AlpacaError::NotConnected;

    fake.fail_next(1000);
    lose_feed(clock);
    CHECK_FALSE(driver->get_connected());
    const std::string fault = driver->get_link_fault();
    CHECK(fault == "scripted HTTP request failure (3 consecutive failures)");
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update(""); }) == not_connected);
    CHECK(alpaca_message_of([&] { (void)driver->get_temperature(); }) ==
          "OpenWeather feed lost (" + fault + "); Connect again when it answers");
    const int calls = fake.calls();
    CHECK(error_code_of([&] { driver->refresh(); }) == not_connected);
    CHECK(driver->get_device_state().empty());
    CHECK(clock.waiter_count() == 0);
    clock.advance(std::chrono::minutes(10));
    CHECK(fake.calls() == calls);
    CHECK(driver->get_link_fault() == fault);

    // Still down: the Connect fails with its own error, and the kept text ends.
    CHECK(error_code_of([&] { driver->set_connected(true); }) == AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());

    // Back, without its gust: the gust stays supported but has no time and no value.
    fake.fail_next(0);
    gust.store(false);
    connect_parked(*driver, clock);
    CHECK(driver->get_time_since_last_update("Temperature") >= 0.0);
    CHECK(driver->get_time_since_last_update("WindGust") == -1.0);
    CHECK(error_code_of([&] { (void)driver->get_wind_gust(); }) == AlpacaError::ValueNotSet);

    // A Disconnect over a lost feed completes and ends the kept text.
    fake.fail_next(1000);
    lose_feed(clock);
    REQUIRE(driver->get_link_fault() == fault);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(alpaca_message_of([&] { (void)driver->get_temperature(); }) == "Device not connected");
    fake.fail_next(0);
}

// #2894: a Connect whose poll thread the OS refuses fails and leaves the driver disconnected; a later Connect works.
// Falsified by: set_connected(true) without its catch around start_polling() (Connected reads true with no poll).
TEST_CASE("OpenWeather ObservingConditions Driver - a refused poll thread fails the Connect", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock);
    ow::seams_for_testing(*driver).poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_code_of([&] { driver->set_connected(true); }) == AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(clock.waiter_count() == 0);

    ow::seams_for_testing(*driver).poll_spawn.set(
        [](std::function<void()> body) { return std::thread(std::move(body)); });
    connect_parked(*driver, clock);
    CHECK(near(driver->get_temperature(), 10.0));
    driver->set_connected(false);
}

// Sync and async Connect and Disconnect settle to the requested state, both idempotent, and DeviceState is empty
// while disconnected.
TEST_CASE("OpenWeather ObservingConditions Driver - State machine contracts", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock);

    CHECK(driver->get_device_state().empty());
    driver->set_connected(false);  // idempotent while disconnected
    CHECK_FALSE(driver->get_connected());

    connect_parked(*driver, clock);
    driver->set_connected(true);  // idempotent while connected
    CHECK(fake.calls() == 1);
    CHECK_FALSE(driver->get_device_state().empty());

    driver->disconnect();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting() && !driver->get_connected(); }));
    CHECK(driver->get_device_state().empty());
    driver->connect();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting() && driver->get_connected(); }));
    CHECK(near(driver->get_temperature(), 10.0));
    driver->set_connected(false);
}

namespace {

// The OpenWeather log lines one case sees, from the test thread and the poll thread.
struct OpenWeatherLogLines {
    std::mutex mutex;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> lines;

    void add(alpacacore::logging::LogLevel level, std::string_view message) {
        if (message.rfind("OpenWeather feed", 0) == 0 || message.rfind("Polling failed", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            lines.emplace_back(level, std::string(message));
        }
    }
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> snapshot() {
        std::lock_guard<std::mutex> lock(mutex);
        return lines;
    }
};

}  // namespace

// Each failed poll logs its count at Warn, the latching one the fault at Error, the loss names its bound, and "feed
// restored" is logged once when a good poll or Refresh clears a fault, never on a good fetch with none standing.
// Falsified by: note_poll_reply() logging "restored" on every good poll (two extra Info lines).
TEST_CASE("OpenWeather ObservingConditions Driver - the poll logs failures, the latch, the loss and the restore",
          "[openweather]") {
    using alpacacore::logging::LogLevel;
    alpacacore::test::FakeTaskClock clock;  // first: it, the fake client and the sink outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    OpenWeatherLogLines log;
    alpacacore::test::CaseLogSink sink(LogLevel::Info, [&](LogLevel l, std::string_view m) { log.add(l, m); });
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    poll_once(clock);
    driver->refresh();
    CHECK(log.snapshot().empty());

    fake.fail_next(3);
    latch_fault(clock);
    poll_once(clock);
    fake.fail_next(3);
    latch_fault(clock);
    driver->refresh();
    fake.fail_next(1000);
    lose_feed(clock);
    CHECK_FALSE(driver->get_connected());

    const auto lines = log.snapshot();
    REQUIRE(lines.size() == 12);
    CHECK(lines[0] ==
          std::pair{LogLevel::Warn, std::string("Polling failed (1 in a row): scripted HTTP request failure")});
    CHECK(lines[1] ==
          std::pair{LogLevel::Warn, std::string("Polling failed (2 in a row): scripted HTTP request failure")});
    CHECK(lines[2] == std::pair{LogLevel::Error, std::string("OpenWeather feed faulted: scripted HTTP request failure "
                                                             "(3 consecutive failures)")});
    CHECK(lines[3] == std::pair{LogLevel::Info, std::string("OpenWeather feed restored: the poll answered again")});
    CHECK(lines[7] == std::pair{LogLevel::Info, std::string("OpenWeather feed restored: Refresh answered")});
    CHECK(lines[11].first == LogLevel::Error);
    CHECK(lines[11].second.rfind("OpenWeather feed lost: no good fetch for 30 s after the fault latched (", 0) == 0);
    fake.fail_next(0);
}

// Decision 0009 rule 3: the poll that loses the feed stamps it once on the task clock, a later read of the lost feed
// does not move the stamp, and the next Connect consumes it.
// Falsified by: http_weather_driver.cpp note_poll_failure() delete the link_lost_at_.note(now) call
// (no stamp at the loss), or set_connected() not consuming the stamp on Connect (the last case finds the second
// loss's).
TEST_CASE(
    "OpenWeather ObservingConditions Driver - a lost feed is stamped once on the task clock and the next Connect "
    "clears it",
    "[openweather][link]") {
    using alpacacore::vendor::openweather::consume_link_lost_at_for_testing;
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());  // a Connect stamps nothing

    fake.fail_next(1000);
    lose_feed(clock);
    const auto lost_at = clock.now();
    REQUIRE_FALSE(driver->get_connected());
    clock.advance(std::chrono::seconds(60));
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == AlpacaError::NotConnected);
    CHECK(consume_link_lost_at_for_testing(*driver) == lost_at);  // the second sight did not move it

    fake.fail_next(0);
    connect_parked(*driver, clock);
    fake.fail_next(1000);
    lose_feed(clock);  // a second loss, stamped
    REQUIRE_FALSE(driver->get_connected());
    fake.fail_next(0);
    connect_parked(*driver, clock);
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());  // the Connect consumed it
}

// Decision 0009 rule 5: after a loss, a Disconnect recorded against a held reconnect (Connected already false, so it
// returns without a teardown) still ends the kept fault text; the reconnect then finds it at entry and stays down.
TEST_CASE("OpenWeather ObservingConditions Driver - a Disconnect recorded against a reconnect ends the kept fault",
          "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_reply(); }};
    alpacacore::test::Latch held;  // before the driver: its task blocks on it
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);
    fake.fail_next(1000);
    lose_feed(clock);
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE_FALSE(driver->get_link_fault().empty());

    fake.fail_next(0);
    const auto calls = fake.calls();
    ow::seams_for_testing(*driver).connection_spawn.set([&held](std::function<void()> body) {
        return std::thread([&held, body = std::move(body)] {
            held.block();
            body();
        });
    });
    driver->connect();
    REQUIRE(driver->get_connecting());
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.calls() == calls);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("OpenWeather ObservingConditions Driver - the test seams refuse another vendor's driver",
          "[openweather][observingconditions][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_observingconditions(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::openweather::seams_for_testing(*other), std::bad_cast);
}
#endif

// #3922: a Refresh whose fetch started before a poll's and ends after it serves nothing: the poll's newer reply stays,
// and so does a fault latched since. The poll runs inside the Refresh's fetch, so the order is fixed.
// Falsified by: http_weather_driver.cpp commit_snapshot_locked() without its fetch_serial check (the
// Refresh puts 10 C back over 20 C and clears the fault).
TEST_CASE("OpenWeather ObservingConditions Driver - a slow Refresh never overwrites a newer poll", "[openweather]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    const auto at = [](int c) { return R"({"main":{"temp":)" + std::to_string(c) + "}}"; };
    alpacacore::test::FakeHttpClient fake{[&] { return at(10); }};
    auto driver = make_driver(fake, clock);
    connect_parked(*driver, clock);

    bool with_fault = false;
    const auto slow_refresh = [&] {
        std::atomic<bool> first{true};
        fake.set_body_source([&] {
            if (!first.exchange(false)) return at(20);  // the poll's fetch
            poll_once(clock);
            if (with_fault) {
                fake.fail_next(3);
                latch_fault(clock);
            }
            return at(10);
        });
        driver->refresh();
        fake.set_body_source([&] { return at(20); });
    };
    slow_refresh();
    CHECK(near(driver->get_temperature(), 20.0));

    with_fault = true;
    slow_refresh();
    CHECK_FALSE(driver->get_link_fault().empty());
    driver->refresh();  // one that starts now is newer than everything served
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}
