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
#include <alpacacore/vendor/weewx/weewx_observingconditions_driver.h>
#include <alpacacore/version.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"
#include "loopback_http_server.h"

namespace {

// The WeeWX JSON feed over real HTTP on loopback (the shared helper, issue #1753).
using FakeWeeWxFeed = alpacacore::test::LoopbackHttpServer;
using alpacacore::test::error_code_of;

// The scripted HTTP client's canned feed: temperature (50 F = 10 C) and humidity, observed now.
std::string canned_feed() {
    const long long now = static_cast<long long>(std::time(nullptr));
    return R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},"outHumidity":{"value":40.0},"dateTime":{"value":)" +
           std::to_string(now) + "}}}}";
}

// Temperature and humidity only, observed now.
std::string weewx_payload() {
    const long long now = static_cast<long long>(std::time(nullptr));
    return R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},"outHumidity":{"value":40.0},"dateTime":{"value":)" +
           std::to_string(now) + "}}}}";
}

// Every sensor the driver can serve, observed `age_s` seconds ago.
std::string full_payload(long long age_s = 0) {
    const long long at = static_cast<long long>(std::time(nullptr)) - age_s;
    return R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},"outHumidity":{"value":40.0},)"
           R"("dewpoint":{"value":32.0},"wind_speed":{"value":10.0},"barometer":{"value":30.0},)"
           R"("sqm":{"value":21.3},"sqmTemp":{"value":41.0},"dateTime":{"value":)" +
           std::to_string(at) + "}}}}";
}

std::unique_ptr<alpacacore::ObservingConditionsDriver> make_driver(
    const FakeWeeWxFeed& feed, std::chrono::milliseconds timeout = std::chrono::milliseconds(300),
    std::chrono::seconds poll = std::chrono::seconds(1)) {
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = feed.url();
    config.timeout = timeout;
    config.poll_interval = poll;
    return alpacacore::vendor::weewx::create_weewx_observingconditions(0, config);
}

std::string alpaca_message_of(const std::function<void()>& fn) {
    try {
        fn();
        return {};
    } catch (const alpacacore::AlpacaException& ex) {
        return ex.what();
    }
}

// The link-loss cases (#1984) run the poll on the fake clock: each poll_once() is one poll, and the case waits until
// the woken poll has parked again or, after a loss, ended (decision 0005 rule 2).
constexpr std::chrono::milliseconds kRendezvous{5000};

std::unique_ptr<alpacacore::ObservingConditionsDriver> make_fake_driver(
    alpacacore::test::FakeHttpClient& fake, alpacacore::test::FakeTaskClock& clock,
    std::chrono::seconds poll = std::chrono::seconds(1)) {
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://localhost:9999/dummy";
    config.poll_interval = poll;
    return alpacacore::vendor::weewx::create_weewx_observingconditions(0, config, fake.client(), clock);
}

void connect_parked(alpacacore::AlpacaDriver& driver, alpacacore::test::FakeTaskClock& clock) {
    REQUIRE(alpacacore::test::connect_and_park(driver, clock, kRendezvous));
    REQUIRE(driver.get_connected());
}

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

}  // namespace

TEST_CASE("WeeWX current parsing", "[weewx]") {
    const std::string payload = R"json(
{
    "lcd_datasheet": {
        "current": {
            "outTemp": {"value": 50.0, "units": "\u00b0F"},
            "outHumidity": {"value": 40.0, "units": "%"},
            "dewpoint": {"value": 32.0, "units": "\u00b0F"},
            "wind_speed": {"value": 10.0, "units": "mph"},
            "barometer": {"value": 30.0, "units": "inHg"},
            "sqm": {"value": 21.3},
            "sqmTemp": {"value": 41.0}
        },
        "daily_captures": {
            "rows": [
                [1, 2, , 4]
            ]
        }
    }
}
)json";

    auto values = alpacacore::vendor::weewx::parse_weewx_current(payload);
    REQUIRE(values.has_value());

    const auto& v = values.value();
    REQUIRE(std::abs(v.temperature_c - 10.0) < 1e-6);
    REQUIRE(std::abs(v.humidity - 40.0) < 1e-6);
    REQUIRE(std::abs(v.dewpoint_c - 0.0) < 1e-6);
    REQUIRE(std::abs(v.wind_speed_ms - 4.4704) < 1e-4);
    REQUIRE(std::abs(v.pressure_hpa - 1015.9166) < 1e-3);
    REQUIRE(std::abs(v.sky_quality - 21.3) < 1e-6);
    REQUIRE(std::abs(v.sky_temperature_c - 5.0) < 1e-6);
}

// #2894: a payload with no lcd_datasheet object, or a key with no object after it, has no current block.
TEST_CASE("WeeWX current parsing - a payload with no lcd_datasheet object is refused", "[weewx]") {
    using alpacacore::vendor::weewx::parse_weewx_current;
    CHECK_FALSE(parse_weewx_current("garbage").has_value());
    CHECK_FALSE(parse_weewx_current(R"({"lcd_datasheet":1})").has_value());
}

// #2894: a value the parser cannot read (null, a string, a key with no "value", a "value" with no colon) is unset,
// never a number.
TEST_CASE("WeeWX current parsing - an unreadable value is unset", "[weewx]") {
    using alpacacore::vendor::weewx::parse_weewx_current;
    const auto values =
        parse_weewx_current(R"({"lcd_datasheet":{"current":{"outTemp":{"value":null},"outHumidity":{"value":"abc"},)"
                            R"("dewpoint":{"value":32.0},"barometer":30.0}}})");
    REQUIRE(values.has_value());
    CHECK(std::isnan(values->temperature_c));
    CHECK(std::isnan(values->humidity));
    CHECK(std::abs(values->dewpoint_c - 0.0) < 1e-6);
    CHECK(std::isnan(values->pressure_hpa));  // "barometer" has no "value" after it

    const auto no_colon = parse_weewx_current(R"({"lcd_datasheet":{"current":{"sqm":{"value"}}}})");
    REQUIRE(no_colon.has_value());
    CHECK(std::isnan(no_colon->sky_quality));
}

TEST_CASE("WeeWX ObservingConditions Driver - Defaults", "[weewx]") {
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://localhost:9999/dummy";

    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(7, config);
    REQUIRE(driver);

    CHECK(driver->get_device_type() == alpacacore::DeviceType::ObservingConditions);
    CHECK(driver->get_device_number() == 7);
    CHECK(driver->get_connected() == false);
    CHECK(driver->get_name() == "WeeWX ObservingConditions");
}

TEST_CASE("WeeWX ObservingConditions Driver - Device metadata", "[weewx]") {
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://localhost:9999/dummy";

    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(3, config);
    REQUIRE(driver);

    CHECK(driver->get_description() == "WeeWX ObservingConditions from HTTP JSON");
    CHECK(driver->get_driver_info() == "AlpacaCore WeeWX ObservingConditions Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "WEEWX_OC_3");
}

TEST_CASE("WeeWX ObservingConditions Driver - Unsupported actions", "[weewx]") {
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://localhost:9999/dummy";

    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config);
    REQUIRE(driver);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    alpacacore::test::require_alpaca_error([&]() { driver->action("foo", "bar"); },
                                           alpacacore::AlpacaError::ActionNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_blind("foo", false); },
                                           alpacacore::AlpacaError::MethodNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_bool("foo", false); },
                                           alpacacore::AlpacaError::MethodNotImplemented);
    alpacacore::test::require_alpaca_error([&]() { driver->command_string("foo", false); },
                                           alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("WeeWX ObservingConditions Driver - ASCOM Error Codes", "[weewx]") {
    using alpacacore::test::require_alpaca_error;
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://localhost:9999/dummy";

    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config);
    REQUIRE(driver);

    require_alpaca_error([&]() { (void)driver->get_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_humidity(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_dew_point(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_pressure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_wind_speed(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("WeeWX ObservingConditions Driver - AveragePeriod is 0 for instantaneous readings", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(weewx_payload());
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = feed.url();
    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_average_period() == 0.0);
    CHECK(error_code_of([&] { driver->set_average_period(0.0); }) == 0);
    CHECK(error_code_of([&] { driver->set_average_period(1.0); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { driver->set_average_period(-1.0); }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_average_period() == 0.0);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - TimeSinceLastUpdate empty name is the latest sensor update", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(weewx_payload());
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = feed.url();
    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    const double named = driver->get_time_since_last_update("Temperature");
    const double any = driver->get_time_since_last_update("");
    INFO("Temperature=" << named << " any=" << any);
    REQUIRE(named >= 0.0);
    REQUIRE(named < 30.0);
    CHECK(any >= 0.0);
    CHECK(any < 30.0);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - TimeSinceLastUpdate is NotConnected after disconnect", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(weewx_payload());
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = feed.url();
    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config);
    const int not_connected = alpacacore::AlpacaError::NotConnected;

    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("Temperature"); }) == not_connected);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_time_since_last_update("Temperature") >= 0.0);
    driver->set_connected(false);

    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("Temperature"); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update(""); }) == not_connected);
}

TEST_CASE("WeeWX ObservingConditions Driver - Unknown sensor name is InvalidValue", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(weewx_payload());
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = feed.url();
    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config);

    // Disconnected: the name is validated before anything else.
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("NoSuchSensor"); }) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("NoSuchSensor"); }) ==
          alpacacore::AlpacaError::InvalidValue);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("NoSuchSensor"); }) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("NoSuchSensor"); }) ==
          alpacacore::AlpacaError::InvalidValue);
    // A sensor IObservingConditions defines but this station does not serve stays NotImplemented.
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("CloudCover"); }) ==
          alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("CloudCover"); }) ==
          alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(driver->get_sensor_description("Temperature") == "Outdoor temperature (WeeWX outTemp)");
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - every member connected over a full feed", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(full_payload());
    auto driver = make_driver(feed);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    CHECK(std::abs(driver->get_humidity() - 40.0) < 1e-6);
    CHECK(std::abs(driver->get_dew_point() - 0.0) < 1e-6);
    CHECK(std::abs(driver->get_wind_speed() - 4.4704) < 1e-4);
    CHECK(std::abs(driver->get_pressure() - 1015.9166) < 1e-3);
    CHECK(std::abs(driver->get_sky_quality() - 21.3) < 1e-6);
    CHECK(std::abs(driver->get_sky_temperature() - 5.0) < 1e-6);

    const int not_impl = alpacacore::AlpacaError::PropertyNotImplemented;
    CHECK(error_code_of([&] { (void)driver->get_cloud_cover(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_rain_rate(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_wind_direction(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_wind_gust(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_sky_brightness(); }) == not_impl);
    CHECK(error_code_of([&] { (void)driver->get_star_fwhm(); }) == not_impl);

    CHECK(driver->get_sensor_description("DewPoint") == "Dew point (WeeWX dewpoint)");
    CHECK(driver->get_sensor_description("wind speed") == "Wind speed (WeeWX wind_speed)");
    CHECK(driver->get_sensor_description("SkyQuality") == "Sky quality (WeeWX sqm)");
    CHECK(driver->get_sensor_description("SkyTemperature") == "Sky sensor temperature (WeeWX sqmTemp)");
    for (const char* unserved : {"CloudCover", "RainRate", "WindDirection", "WindGust", "SkyBrightness", "StarFWHM"}) {
        INFO(unserved);
        CHECK(error_code_of([&] { (void)driver->get_sensor_description(unserved); }) == not_impl);
        CHECK(error_code_of([&] { (void)driver->get_time_since_last_update(unserved); }) == not_impl);
    }
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - sensors the feed lacks are NotImplemented", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(weewx_payload());  // temperature and humidity only
    auto driver = make_driver(feed);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_temperature() > 0.0);
    CHECK(error_code_of([&] { (void)driver->get_dew_point(); }) == alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(error_code_of([&] { (void)driver->get_pressure(); }) == alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(error_code_of([&] { (void)driver->get_wind_speed(); }) == alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(error_code_of([&] { (void)driver->get_sky_quality(); }) == alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("Pressure"); }) ==
          alpacacore::AlpacaError::PropertyNotImplemented);

    // A sensor that gains data later (SQM after sunset) becomes supported via Refresh.
    feed.set_body(full_payload());
    driver->refresh();
    CHECK(std::abs(driver->get_sky_quality() - 21.3) < 1e-6);
    CHECK(driver->get_sensor_description("SkyQuality") == "Sky quality (WeeWX sqm)");

    // A supported sensor that then drops out of the feed has no value: ValueNotSet, never a stale number.
    feed.set_body(weewx_payload());
    driver->refresh();
    CHECK(error_code_of([&] { (void)driver->get_sky_quality(); }) == alpacacore::AlpacaError::ValueNotSet);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - Refresh pulls a new reading", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(full_payload());
    auto driver = make_driver(feed);  // 1 s poll: Refresh must not wait for it
    REQUIRE(error_code_of([&] { driver->refresh(); }) == alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);

    feed.set_body(
        R"({"lcd_datasheet":{"current":{"outTemp":{"value":68.0},"outHumidity":{"value":55.0},"dateTime":{"value":)" +
        std::to_string(static_cast<long long>(std::time(nullptr))) + "}}}}");
    driver->refresh();
    CHECK(std::abs(driver->get_temperature() - 20.0) < 1e-6);
    CHECK(std::abs(driver->get_humidity() - 55.0) < 1e-6);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - stale observation time is reported as age", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(full_payload(/*age_s=*/600));  // station frozen ten minutes ago, feed still answering
    auto driver = make_driver(feed);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const double age = driver->get_time_since_last_update("Temperature");
    INFO("age=" << age);
    CHECK(age >= 599.0);
    CHECK(age < 640.0);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - a future observation time falls back to the fetch time", "[weewx]") {
    // Issue #3025: a station clock a few seconds ahead, one far ahead, and an epoch between 9.3e9 and 1e12 s (past
    // the int64 nanosecond range of system_clock, below the 1e12 milliseconds rescale) all give a small age, never a
    // negative one.
    const long long now = static_cast<long long>(std::time(nullptr));
    for (const long long epoch : {now + 5, now + 3'000'000'000LL, 500'000'000'000LL}) {
        FakeWeeWxFeed feed;
        feed.set_body(R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},"dateTime":{"value":)" +
                      std::to_string(epoch) + "}}}}");
        auto driver = make_driver(feed);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        const double age = driver->get_time_since_last_update("Temperature");
        INFO("epoch=" << epoch << " age=" << age);
        CHECK(age >= 0.0);
        CHECK(age < 60.0);
        driver->set_connected(false);
    }
}

// #4327: a feed that stopped serves its last observation for ever. With the host clock 10 h behind the feed's, that
// time is ahead of the host clock at every fetch, and the age still grows by the time between the fetches. It also
// survives a reconnect: the observation is still the same one.
// Falsified by: AlpacaCore/src/vendors/weewx/weewx_observingconditions_driver.cpp
// commit_snapshot_locked(): stamping through a new util::ObservationAge (the age after the three polls reads 0).
TEST_CASE("WeeWX ObservingConditions Driver - a stopped feed grows old while the host clock is behind it", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[body = full_payload(/*age_s=*/-36000)] { return body; }};
    const auto poll = std::chrono::seconds(900);
    auto driver = make_fake_driver(fake, clock, poll);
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
// Falsified by: AlpacaCore/src/vendors/weewx/weewx_observingconditions_driver.cpp
// get_time_since_last_update(): taking the largest sensor age for an empty name (it reads 900 s, not 0).
TEST_CASE("WeeWX ObservingConditions Driver - a new observation reads fresh while the host clock is behind it",
          "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[body = full_payload(/*age_s=*/-36000)] { return body; }};
    const auto poll = std::chrono::seconds(900);
    auto driver = make_fake_driver(fake, clock, poll);
    connect_parked(*driver, clock);
    fake.set_body_source([body = std::string(R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},"dateTime":)") +
                                 std::to_string(std::time(nullptr) + 36900) + "}}}"] { return body; });
    poll_once(clock, poll);
    CHECK(driver->get_time_since_last_update("Temperature") == 0.0);
    CHECK(driver->get_time_since_last_update("Humidity") == 900.0);
    CHECK(driver->get_time_since_last_update("") == 0.0);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - connect refuses a feed that never answers", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_mode(FakeWeeWxFeed::Mode::Stall);
    auto driver = make_driver(feed, std::chrono::milliseconds(300));
    const auto start = std::chrono::steady_clock::now();
    CHECK(error_code_of([&] { driver->set_connected(true); }) == alpacacore::AlpacaError::DriverException);
    const auto took = std::chrono::steady_clock::now() - start;
    CHECK(took < std::chrono::seconds(3));  // bounded by the configured timeout
    CHECK(driver->get_connected() == false);
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == alpacacore::AlpacaError::NotConnected);
    CHECK(feed.requests() >= 1);
}

TEST_CASE("WeeWX ObservingConditions Driver - connect refuses malformed replies", "[weewx]") {
    FakeWeeWxFeed feed;
    auto driver = make_driver(feed);
    using Mode = FakeWeeWxFeed::Mode;
    const int driver_exception = alpacacore::AlpacaError::DriverException;

    feed.set_body("<html>not json</html>");
    CHECK(error_code_of([&] { driver->set_connected(true); }) == driver_exception);
    feed.set_body(R"({"lcd_datasheet":{"current":)");  // truncated
    CHECK(error_code_of([&] { driver->set_connected(true); }) == driver_exception);
    feed.set_body(R"({"lcd_datasheet":{"other":{"outTemp":{"value":50.0}}}})");  // no current block
    CHECK(error_code_of([&] { driver->set_connected(true); }) == driver_exception);
    feed.set_body("");
    CHECK(error_code_of([&] { driver->set_connected(true); }) == driver_exception);
    feed.set_body(weewx_payload());
    feed.set_mode(Mode::ServerError);
    CHECK(error_code_of([&] { driver->set_connected(true); }) == driver_exception);
    feed.set_mode(Mode::DropAfterAccept);
    CHECK(error_code_of([&] { driver->set_connected(true); }) == driver_exception);
    CHECK(driver->get_connected() == false);

    // Every refusal left the driver reusable: a healthy feed connects.
    feed.set_mode(Mode::Answer);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - connect refuses a non-HTTP feed URL", "[weewx]") {
    // The feed URL is user-set, and libcurl accepts every protocol it was built with
    // (file://, ldap://, ...). A file:// URL holding a valid payload is the observable
    // case: it connects unless the fetch is limited to http and https.
    // The process id keeps a parallel copy of this binary (Mull runs several) from removing the file first (#3274).
    const auto path = std::filesystem::temp_directory_path() /
                      ("alpacabridge-weewx-scheme-test-" + std::to_string(::getpid()) + ".json");
    {
        std::ofstream out(path);
        out << full_payload();
    }
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "file://" + path.string();
    config.timeout = std::chrono::milliseconds(300);
    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config);
    CHECK(error_code_of([&] { driver->set_connected(true); }) == alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected() == false);
    std::filesystem::remove(path);
}

// The poll interval is waited out on the fake clock (decision 0005 rule 2): each advance() is one poll.
// Falsified by: weewx_observingconditions_driver.cpp note_poll_failure() never latching (kFailuresToLatch raised to
// 1000): the third failed poll serves the last value instead of refusing it, and Connected never drops.
TEST_CASE(
    "WeeWX ObservingConditions Driver - feed stalls after connect: the third failure latches a fault that refuses "
    "reads, the staleness bound drops Connected",
    "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);
    const double before = driver->get_time_since_last_update("Temperature");
    const double temp = driver->get_temperature();

    fake.fail_next(1000);

    // Fewer than three failed polls: the last good reading is served and its age is not reset, so a client can
    // tell it is stale.
    const int calls = fake.calls();
    poll_once(clock);
    poll_once(clock);
    CHECK(fake.calls() == calls + 2);
    const double after = driver->get_time_since_last_update("Temperature");
    INFO("before=" << before << " after=" << after);
    CHECK(after >= before);
    CHECK(driver->get_connected());
    CHECK(driver->get_temperature() == temp);
    CHECK(driver->get_link_fault().empty());
    // An explicit Refresh against the failing feed throws, keeps the last reading and does not count.
    CHECK_THROWS(driver->refresh());
    CHECK(driver->get_temperature() == temp);
    CHECK(driver->get_link_fault().empty());

    // The third failed poll latches: Connected holds, reads refuse with the fault text.
    poll_once(clock);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == alpacacore::AlpacaError::DriverException);

    // A feed that comes back before the bound restores fresh data with no reconnect.
    fake.fail_next(0);
    poll_once(clock);
    CHECK(fake.calls() == calls + 5);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);

    // Stalled again past the bound: the feed is lost.
    fake.fail_next(1000);
    latch_fault(clock);
    poll_once(clock, alpacacore::util::kLinkStalenessBound);
    CHECK_FALSE(driver->get_connected());
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == alpacacore::AlpacaError::NotConnected);

    // Disconnect and destruction do not wait on a stalled request beyond the request itself.
    fake.fail_next(0);
    connect_parked(*driver, clock);
    fake.set_delay(std::chrono::milliseconds(300));
    clock.advance(std::chrono::seconds(1));
    const auto t0 = std::chrono::steady_clock::now();
    driver->set_connected(false);
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(3));
    CHECK(driver->get_connected() == false);
}

// Decision 0009 rule 1 (#1984): no HTTP failure is positive evidence the feed is gone. A connection the server drops
// (a libcurl error), a 500 and a body that does not parse each count as one failed exchange, through the real
// libcurl fetch; three in a row of any kind latch, and one good fetch in between starts the count again.
// Falsified by: weewx_observingconditions_driver.cpp fetch_snapshot() refusing only a status above 500 (the 500 replies
// never count, so they never latch); also note_poll_reply() not calling link_health_.on_reply() (a good fetch in
// between does not reset the count).
TEST_CASE("WeeWX ObservingConditions Driver - every kind of failed poll fetch counts as one failed exchange",
          "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the feed outlive the driver
    FakeWeeWxFeed feed;
    feed.set_body(full_payload());
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = feed.url();
    config.timeout = std::chrono::milliseconds(300);
    config.poll_interval = std::chrono::seconds(1);
    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config, clock);
    connect_parked(*driver, clock);

    using Mode = FakeWeeWxFeed::Mode;
    const auto fail_by = [&](int kind) {
        feed.set_mode(Mode::Answer);
        feed.set_body(full_payload());
        if (kind == 0) {
            feed.set_mode(Mode::DropAfterAccept);  // libcurl: "HTTP request failed: ..."
        } else if (kind == 1) {
            feed.set_mode(Mode::ServerError);  // "HTTP request returned status 500"
        } else {
            feed.set_body("<html>not json</html>");  // "WeeWX payload missing lcd_datasheet"
        }
    };
    const auto heal = [&] {
        feed.set_mode(Mode::Answer);
        feed.set_body(full_payload());
        poll_once(clock);
        REQUIRE(driver->get_link_fault().empty());
    };
    const char* const texts[] = {"HTTP request failed", "HTTP request returned status 500", "lcd_datasheet"};

    // Each kind alone: two failures are not a fault, the third is, and its text names the failure.
    for (int kind = 0; kind < 3; ++kind) {
        INFO("kind=" << kind);
        fail_by(kind);
        poll_once(clock);
        poll_once(clock);
        CHECK(driver->get_link_fault().empty());
        CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
        poll_once(clock);
        CHECK(driver->get_connected());
        const std::string fault = driver->get_link_fault();
        INFO("fault=" << fault);
        CHECK(fault.find(texts[kind]) != std::string::npos);
        CHECK(fault.find("(3 consecutive failures)") != std::string::npos);
        heal();
    }

    // A mix of the three latches after three in a row.
    for (int kind = 0; kind < 3; ++kind) {
        fail_by(kind);
        poll_once(clock);
    }
    CHECK(driver->get_link_fault().find("lcd_datasheet") != std::string::npos);
    heal();

    // One good fetch between two pairs of failures resets the count: four failures, no fault.
    for (int pair = 0; pair < 2; ++pair) {
        fail_by(1);
        poll_once(clock);
        poll_once(clock);
        if (pair == 0) {
            heal();
        }
    }
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    feed.set_mode(Mode::Answer);
    driver->set_connected(false);
}

// Decision 0009 rule 1 (#1984): only the poll's fetches count towards the latch; a failed Refresh reports its own
// error to the caller, and a good one clears a standing fault like a good poll.
// Falsified by: weewx_observingconditions_driver.cpp refresh() not calling link_health_.on_reply() after a good fetch
// (the standing fault survives the good Refresh).
TEST_CASE("WeeWX ObservingConditions Driver - a failed Refresh does not count, a good one clears the fault",
          "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);

    fake.fail_next(3);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->refresh());
    }
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    // The count did not move either: two failed polls after them are still no fault.
    fake.fail_next(2);
    poll_once(clock);
    poll_once(clock);
    CHECK(driver->get_link_fault().empty());

    fake.fail_next(1);
    poll_once(clock);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    driver->refresh();
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Decision 0009 rule 1 (#1984): the third failed poll in a row latches; while it stands Connected stays true and
// the sensor reads and TimeSinceLastUpdate throw DriverException with the fault text, static metadata still answers,
// and the first good poll clears it with no reconnect. A Connect while connected (faulted) changes nothing.
// Falsified by: weewx_observingconditions_driver.cpp get_value_or_nan() without require_not_faulted_locked() (a
// latched fault still serves the last good temperature); also set_connected(true) without its connected_ early
// return (the Connect stops the poll, fetches the failing feed and throws).
TEST_CASE("WeeWX ObservingConditions Driver - three consecutive failed polls latch a fault that refuses reads",
          "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);
    const int driver_exception = alpacacore::AlpacaError::DriverException;

    fake.fail_next(1000);
    poll_once(clock);
    poll_once(clock);
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    CHECK(driver->get_time_since_last_update("Temperature") >= 0.0);

    poll_once(clock);
    CHECK(driver->get_connected());
    const std::string fault = driver->get_link_fault();
    CHECK(fault == "scripted HTTP request failure (3 consecutive failures)");
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == driver_exception);
    CHECK(error_code_of([&] { (void)driver->get_humidity(); }) == driver_exception);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("Temperature"); }) == driver_exception);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update(""); }) == driver_exception);
    CHECK(alpaca_message_of([&] { (void)driver->get_temperature(); }).find(fault) != std::string::npos);
    CHECK(alpaca_message_of([&] { (void)driver->get_time_since_last_update(""); }).find(fault) != std::string::npos);
    // The parameter checks and the sensors the station does not serve keep their own answers.
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("NoSuchSensor"); }) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { (void)driver->get_pressure(); }) == alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(driver->get_sensor_description("Temperature") == "Outdoor temperature (WeeWX outTemp)");
    CHECK(driver->get_device_state().empty());  // every operational read refuses (the ASCOM read-all FAQ)

    // Connect while connected is a no-op: it neither fetches nor stops the poll, and the fault stands.
    const int calls = fake.calls();
    CHECK_NOTHROW(driver->set_connected(true));
    CHECK(fake.calls() == calls);
    CHECK(driver->get_link_fault() == fault);
    REQUIRE(clock.waiter_count() == 1);  // the poll is still parked on its interval

    fake.fail_next(0);
    poll_once(clock);
    CHECK(fake.calls() == calls + 1);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    CHECK_FALSE(driver->get_device_state().empty());
    driver->set_connected(false);
}

// Decision 0009 rules 2 and 3 (#1984): with a 1 s poll the bound is util::kLinkStalenessBound, measured on the task
// clock from the latch. Failures alone never lose the feed: 29 s of failed polls after the latch leave it connected;
// the poll exactly 30 s after the latch loses it.
// Falsified by: weewx_observingconditions_driver.cpp note_poll_failure() losing the feed on a failure count
// (link_health_.consecutive_failures() >= 10) instead of link_health_.fault_stale().
TEST_CASE("WeeWX ObservingConditions Driver - the feed is lost only at the staleness bound", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);

    fake.fail_next(1000);
    latch_fault(clock);
    for (int i = 0; i < 29; ++i) {
        poll_once(clock);
    }
    CHECK(driver->get_connected());
    const int calls = fake.calls();
    clock.advance(std::chrono::milliseconds(999));  // 29.999 s after the latch: no poll is due
    CHECK(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(fake.calls() == calls);
    CHECK(driver->get_connected());
    poll_once(clock, std::chrono::milliseconds(1));  // the poll 30 s after the latch
    CHECK(fake.calls() == calls + 1);
    CHECK_FALSE(driver->get_connected());
}

// Decision 0009 point 2(b) (#1984): the bound is max(30 s, 2 x poll_interval), so a slowly polled feed is not lost at
// its first failed poll after the latch.
// Falsified by: weewx_observingconditions_driver.cpp loss_bound() returning util::kLinkStalenessBound alone (a 20 s
// poll loses the feed 39.999 s after the latch).
TEST_CASE("WeeWX ObservingConditions Driver - the staleness bound grows with the poll interval", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock, std::chrono::seconds(20));
    connect_parked(*driver, clock);

    fake.fail_next(1000);
    latch_fault(clock, std::chrono::seconds(20));
    poll_once(clock, std::chrono::milliseconds(39999));  // one late poll, 39.999 s after the latch
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    poll_once(clock, std::chrono::seconds(20));  // 59.999 s: past the 40 s bound
    CHECK_FALSE(driver->get_connected());
}

// Decision 0009 rules 3 and 4 (#1984): a lost feed reads Connected false, every member throws NotConnected (Refresh
// and TimeSinceLastUpdate included, with the kept fault in the message), DeviceState is empty, and the poll has ended:
// no fetch follows however far the clock moves.
// Falsified by: weewx_observingconditions_driver.cpp poll_loop() going on after note_poll_failure() returns true
// (the poll keeps fetching after the loss).
TEST_CASE("WeeWX ObservingConditions Driver - a lost feed drops Connected and its poll ends", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);
    const int not_connected = alpacacore::AlpacaError::NotConnected;

    fake.fail_next(1000);
    lose_feed(clock);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_connecting());
    const std::string fault = driver->get_link_fault();
    CHECK(fault.find("scripted HTTP request failure") != std::string::npos);
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_humidity(); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("Temperature"); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update(""); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("Temperature"); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_cloud_cover(); }) == not_connected);
    CHECK(alpaca_message_of([&] { (void)driver->get_temperature(); }).find(fault) != std::string::npos);
    const int calls = fake.calls();
    CHECK(error_code_of([&] { driver->refresh(); }) == not_connected);
    CHECK(driver->get_device_state().empty());

    CHECK(clock.waiter_count() == 0);  // the poll body has returned
    for (int i = 0; i < 5; ++i) {
        clock.advance(std::chrono::seconds(60));
    }
    CHECK(fake.calls() == calls);  // Refresh did not fetch, and no poll did
    CHECK_FALSE(driver->get_connected());
}

// Mull run 48009800159 (#3259): a Disconnect that lands while Refresh's fetch is in flight leaves nothing to serve, so
// Refresh answers NotConnected from the re-check under data_mutex_ instead of storing the reading it just fetched.
// Falsified by: weewx_observingconditions_driver.cpp require_connected_locked() never throwing (the Refresh that
// outlived a Disconnect returns normally).
TEST_CASE("WeeWX ObservingConditions Driver - a Refresh that outlives a Disconnect throws NotConnected", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);
    fake.set_body_source([&driver] {
        driver->set_connected(false);  // the Disconnect arrives while the fetch is in flight
        return canned_feed();
    });
    CHECK(error_code_of([&] { driver->refresh(); }) == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

// Decision 0009 rule 4 (#1984): nothing reopens a lost feed but the client's Connect, which re-runs the connect fetch:
// it fails with DriverException while the feed is down and reconnects with a fresh value once it answers. A
// Disconnect over a lost feed completes, through either entry point.
// Falsified by: weewx_observingconditions_driver.cpp set_connected(true) without link_health_.reset() (the failed
// Connect over the lost feed still reports the old fault text).
TEST_CASE("WeeWX ObservingConditions Driver - only the client's Connect relinks a lost feed", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);

    fake.fail_next(1000);
    lose_feed(clock);
    REQUIRE_FALSE(driver->get_connected());

    // The feed is still down: Connect re-runs the connect fetch, fails with its error (the scripted client throws
    // DriverException, as libcurl's fetch does, "connect refuses a feed that never answers") and leaves the driver
    // down.
    const int before_connect = fake.calls();
    CHECK_THROWS_WITH(driver->set_connected(true), "scripted HTTP request failure");
    CHECK(fake.calls() == before_connect + 1);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // rule 5: the Connect ended the kept text; its own error is the reason

    // The feed is back: Connect reconnects, serves a fresh value and polls again.
    fake.fail_next(0);
    connect_parked(*driver, clock);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    const int calls = fake.calls();
    poll_once(clock);
    CHECK(fake.calls() == calls + 1);

    // Disconnect over a lost feed completes (sync), and so does the async Disconnect.
    fake.fail_next(1000);
    lose_feed(clock);
    REQUIRE_FALSE(driver->get_connected());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());

    fake.fail_next(0);
    connect_parked(*driver, clock);
    fake.fail_next(1000);
    lose_feed(clock);
    REQUIRE_FALSE(driver->get_connected());
    driver->disconnect();
    // The async Disconnect runs on the connection thread, which waits on nothing of the fake clock (real time).
    for (int i = 0; i < 200 && driver->get_connecting(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK_FALSE(driver->get_connecting());
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
}

// Decision 0009 rule 5 (#1984): get_link_fault() is the one fault text: empty on a healthy feed, the PolledLinkHealth
// text while faulted, the same text after the loss, and empty again after a Disconnect and after a good Connect.
// Falsified by: weewx_observingconditions_driver.cpp lose_feed_locked() calling link_health_.reset() (the text is gone
// once the feed is lost).
TEST_CASE("WeeWX ObservingConditions Driver - the link fault text is kept until the next Connect or Disconnect",
          "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);
    CHECK(driver->get_link_fault().empty());

    fake.fail_next(1000);
    latch_fault(clock);
    const std::string fault = driver->get_link_fault();
    CHECK(fault == "scripted HTTP request failure (3 consecutive failures)");
    poll_once(clock, alpacacore::util::kLinkStalenessBound);
    REQUIRE_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == fault);
    clock.advance(std::chrono::minutes(10));
    CHECK(driver->get_link_fault() == fault);

    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());

    fake.fail_next(0);
    connect_parked(*driver, clock);
    fake.fail_next(1000);
    lose_feed(clock);
    REQUIRE(driver->get_link_fault() == fault);
    fake.fail_next(0);
    connect_parked(*driver, clock);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Decision 0009 rule 3 (#1984): there is no transport to close, so a loss drops the cached snapshot and the per-sensor
// update times; the next Connect starts clean. A sensor the reconnected feed no longer reports has no update time
// (TimeSinceLastUpdate -1), not the age of a reading taken before the loss.
// Falsified by: weewx_observingconditions_driver.cpp lose_feed_locked() not clearing property_last_update_ (Humidity
// keeps its pre-loss update time after the reconnect).
TEST_CASE("WeeWX ObservingConditions Driver - a lost feed drops its cached sensor times", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client state outlive the driver
    std::atomic<bool> failing{false};
    std::atomic<bool> humidity{true};
    alpacacore::test::FakeHttpClient fetcher{[&]() -> std::string {
        if (failing.load()) {
            throw std::runtime_error("scripted WeeWX fetch failure");
        }
        const std::string now = std::to_string(static_cast<long long>(std::time(nullptr)));
        const std::string rh = humidity.load() ? R"("outHumidity":{"value":40.0},)" : "";
        return R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},)" + rh + R"("dateTime":{"value":)" + now +
               "}}}}";
    }};
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://localhost:9999/dummy";
    config.poll_interval = std::chrono::seconds(1);
    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config, fetcher.client(), clock);
    connect_parked(*driver, clock);
    REQUIRE(driver->get_time_since_last_update("Humidity") >= 0.0);

    failing.store(true);
    lose_feed(clock);
    REQUIRE_FALSE(driver->get_connected());

    // The feed answers again, without its humidity sensor.
    humidity.store(false);
    failing.store(false);
    connect_parked(*driver, clock);
    CHECK(driver->get_time_since_last_update("Temperature") >= 0.0);
    CHECK(driver->get_time_since_last_update("Humidity") == -1.0);
    CHECK(error_code_of([&] { (void)driver->get_humidity(); }) == alpacacore::AlpacaError::ValueNotSet);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - malformed reply after connect keeps last good values", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(full_payload());
    auto driver = make_driver(feed);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    for (const char* bad : {"garbage", "{\"lcd_datasheet\":{\"current\":", "{}", ""}) {
        INFO("body=" << bad);
        feed.set_body(bad);
        CHECK(error_code_of([&] { driver->refresh(); }) == alpacacore::AlpacaError::DriverException);
        CHECK(driver->get_connected());
        CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    }
    CHECK(std::abs(driver->get_humidity() - 40.0) < 1e-6);
    feed.set_mode(FakeWeeWxFeed::Mode::ServerError);
    CHECK(error_code_of([&] { driver->refresh(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(std::abs(driver->get_humidity() - 40.0) < 1e-6);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - Value range validation", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(full_payload());
    auto driver = make_driver(feed);
    const int invalid = alpacacore::AlpacaError::InvalidValue;

    // InvalidValue precedes the connection check, so these hold while disconnected.
    CHECK(error_code_of([&] { driver->set_average_period(0.5); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(-0.001); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(std::nan("")); }) == invalid);
    CHECK(error_code_of([&] { driver->set_average_period(1e9); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("Rain"); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("temperature extra"); }) == invalid);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description(""); }) == invalid);
    CHECK(driver->get_average_period() == 0.0);

    // Name matching ignores case, spaces and punctuation, as the ASCOM names are spelled variously.
    driver->set_connected(true);
    CHECK(driver->get_time_since_last_update("WIND_SPEED") >= 0.0);
    CHECK(driver->get_time_since_last_update("Sky Quality") >= 0.0);
    CHECK(error_code_of([&] { (void)driver->get_time_since_last_update("wind speed!"); }) == 0);
    CHECK(error_code_of([&] { (void)driver->get_sensor_description("Rain"); }) == invalid);
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - State machine contracts", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_body(full_payload());
    auto driver = make_driver(feed);
    const int not_connected = alpacacore::AlpacaError::NotConnected;

    CHECK(driver->get_connected() == false);
    CHECK(driver->get_connecting() == false);
    CHECK(error_code_of([&] { driver->refresh(); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_sky_quality(); }) == not_connected);
    CHECK(error_code_of([&] { (void)driver->get_sky_temperature(); }) == not_connected);
    CHECK(driver->get_device_state().empty());
    driver->set_connected(false);  // idempotent while disconnected
    CHECK(driver->get_connected() == false);

    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_connecting() == false);
    driver->set_connected(true);  // idempotent while connected
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_device_state().empty());

    driver->set_connected(false);
    CHECK(driver->get_connected() == false);
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == not_connected);
    CHECK(error_code_of([&] { driver->refresh(); }) == not_connected);
    CHECK(driver->get_device_state().empty());

    // Reconnect works and serves data again.
    driver->set_connected(true);
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);

    // Async disconnect then async connect settle to the requested state.
    driver->disconnect();
    for (int i = 0; i < 100 && (driver->get_connecting() || driver->get_connected()); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    CHECK(driver->get_connected() == false);
    driver->connect();
    for (int i = 0; i < 100 && !driver->get_connected(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("WeeWX ObservingConditions Driver - async connect to a stalled feed reports the failure", "[weewx]") {
    FakeWeeWxFeed feed;
    feed.set_mode(FakeWeeWxFeed::Mode::Stall);
    auto driver = make_driver(feed, std::chrono::milliseconds(300));
    driver->connect();
    for (int i = 0; i < 200 && driver->get_connecting(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_connected() == false);
    CHECK_FALSE(driver->get_last_connect_error().empty());
}

TEST_CASE("WeeWX ObservingConditions Driver - a null HTTP client is refused at construction", "[weewx]") {
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://localhost:9999/dummy";

    CHECK(error_code_of([&] {
              (void)alpacacore::vendor::weewx::create_weewx_observingconditions(
                  0, config, std::shared_ptr<alpacacore::util::HttpClient>{});
          }) == alpacacore::AlpacaError::InvalidValue);
}

// Decision 0006 rule 1 (#2085): the poll runs in an operation slot on the driver's TaskClock, and a
// disconnect while it waits ends it at once.
// Falsified by: weewx_observingconditions_driver.cpp poll_loop() waiting on a wall-clock condition variable
// (advancing the fake clock makes no poll).
TEST_CASE("WeeWX ObservingConditions Driver - the poll waits on the task clock and a disconnect ends it", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://localhost:9999/dummy";
    config.poll_interval = std::chrono::seconds(60);
    auto driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config, fake.client(), clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is waiting out its interval
    const int before = fake.calls();
    clock.advance(config.poll_interval);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));  // the woken poll fetched and waits again
    CHECK(fake.calls() == before + 1);                               // one interval on the fake clock, one poll

    const auto t0 = std::chrono::steady_clock::now();
    driver->set_connected(false);
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(1));
    CHECK_FALSE(driver->get_connected());
}

namespace {

// A feed whose current block is `current` and, when `generation_s` is set, whose generation_time is that epoch.
std::string feed_with(const std::string& current, std::optional<long long> generation_s = std::nullopt) {
    const std::string generation =
        generation_s ? R"("generation_time":{"value":)" + std::to_string(*generation_s) + "}," : std::string{};
    return "{" + generation + R"("lcd_datasheet":{"current":{"outTemp":{"value":50.0},)" + current + "}}}";
}

long long now_s() { return static_cast<long long>(std::time(nullptr)); }

// The Temperature age a Connect over `body` reports.
double temperature_age_over(const std::string& body) {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[body] { return body; }};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);
    const double age = driver->get_time_since_last_update("Temperature");
    driver->set_connected(false);
    return age;
}

}  // namespace

// #2894: the observation time is read from a bare epoch as well as a {"value": n} one, and an epoch in milliseconds
// is converted to seconds.
TEST_CASE("WeeWX ObservingConditions Driver - the observation time is read from a bare or a millisecond epoch",
          "[weewx]") {
    const double bare = temperature_age_over(feed_with(R"("dateTime":)" + std::to_string(now_s() - 600)));
    INFO("bare=" << bare);
    CHECK(bare >= 599.0);
    CHECK(bare < 640.0);
    const double millis =
        temperature_age_over(feed_with(R"("dateTime":{"value":)" + std::to_string((now_s() - 600) * 1000) + "}"));
    INFO("millis=" << millis);
    CHECK(millis >= 599.0);
    CHECK(millis < 640.0);
}

// #2894: a current dateTime of 0, one with nothing after its colon and one with no colon fall through to the
// payload's generation_time.
TEST_CASE("WeeWX ObservingConditions Driver - an unusable observation time falls back to generation_time", "[weewx]") {
    const long long generated = now_s() - 600;
    for (const char* current : {R"("dateTime":{"value":0})", R"("dateTime":)", R"("dateTime")"}) {
        INFO("current=" << current);
        const double age = temperature_age_over(feed_with(current, generated));
        INFO("age=" << age);
        CHECK(age >= 599.0);
        CHECK(age < 640.0);
    }
}

namespace {

// A feed whose current block opens with a bare dateTime of `epoch`, before the sensors.
std::string feed_with_bare_epoch_first(long long epoch) {
    return R"({"lcd_datasheet":{"current":{"dateTime":)" + std::to_string(epoch) +
           R"(,"outTemp":{"value":43.7},"outHumidity":{"value":40.0}}}})";
}

}  // namespace

// #3483: a bare dateTime before the sensors is the observation time, never the next sensor's value (which made the
// reading 1970 and the age about 1.8e9 s).
TEST_CASE("WeeWX ObservingConditions Driver - a bare dateTime before the sensors is the observation time", "[weewx]") {
    const double age = temperature_age_over(feed_with_bare_epoch_first(now_s() - 600));
    INFO("age=" << age);
    CHECK(age >= 599.0);
    CHECK(age < 640.0);
}

// #3483: a bare future dateTime before the sensors still takes the #3025 fetch-time fallback, for a clock an hour
// ahead (enough that a slow runner's fetch is still behind it), one far ahead and an epoch past system_clock's range.
TEST_CASE("WeeWX ObservingConditions Driver - a bare future dateTime before the sensors falls back to the fetch time",
          "[weewx]") {
    for (const long long epoch : {now_s() + 3600, now_s() + 3'000'000'000LL, 500'000'000'000LL}) {
        const double age = temperature_age_over(feed_with_bare_epoch_first(epoch));
        INFO("epoch=" << epoch << " age=" << age);
        CHECK(age >= 0.0);
        CHECK(age < 60.0);
    }
}

// #3483: a sensor holding a bare null or a bare number is unset, and the sensor after it keeps its own value.
TEST_CASE("WeeWX current parsing - a bare sensor value never takes the next sensor's value", "[weewx]") {
    using alpacacore::vendor::weewx::parse_weewx_current;
    for (const char* out_temp : {"null", "50.0"}) {
        INFO("outTemp=" << out_temp);
        const auto values = parse_weewx_current(std::string(R"({"lcd_datasheet":{"current":{"outTemp":)") + out_temp +
                                                R"(,"outHumidity":{"value":40.0}}}})");
        REQUIRE(values.has_value());
        CHECK(std::isnan(values->temperature_c));
        CHECK(std::abs(values->humidity - 40.0) < 1e-6);
    }
}

// #3483: a sensor object with no "value" of its own (none at all, or one only inside a nested object) is unset, and
// the sensor after it keeps its own value.
TEST_CASE("WeeWX current parsing - a sensor object with no value never takes the next sensor's value", "[weewx]") {
    using alpacacore::vendor::weewx::parse_weewx_current;
    for (const char* out_temp : {R"({"units":"F"})", R"({"meta":{"value":1.0}})"}) {
        INFO("outTemp=" << out_temp);
        const auto values = parse_weewx_current(std::string(R"({"lcd_datasheet":{"current":{"outTemp":)") + out_temp +
                                                R"(,"outHumidity":{"value":40.0}}}})");
        REQUIRE(values.has_value());
        CHECK(std::isnan(values->temperature_c));
        CHECK(std::abs(values->humidity - 40.0) < 1e-6);
    }
}

// #3483: a current key that holds no object is no current block, never the object of the field after it.
TEST_CASE("WeeWX current parsing - a current key that holds no object is refused", "[weewx]") {
    using alpacacore::vendor::weewx::parse_weewx_current;
    CHECK_FALSE(
        parse_weewx_current(R"({"lcd_datasheet":{"current":null,"daily":{"outTemp":{"value":50.0}}}})").has_value());
}

// #3483: a string that spells a sensor key is not that key, and a brace or an escaped quote inside a string does not
// end the sensor's object.
TEST_CASE("WeeWX current parsing - a string value is never read as a key or a brace", "[weewx]") {
    const auto values = alpacacore::vendor::weewx::parse_weewx_current(
        R"({"lcd_datasheet":{"current":{"station":"outTemp","outHumidity":{"units":"} \"value\":1","value":40.0}}}})");
    REQUIRE(values.has_value());
    CHECK(std::isnan(values->temperature_c));
    CHECK(std::abs(values->humidity - 40.0) < 1e-6);

    // A brace inside a string that never closes (a cut-off reply) does not close the datasheet either.
    CHECK_FALSE(alpacacore::vendor::weewx::parse_weewx_current(
                    R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0}},"note":"}})")
                    .has_value());
}

// #3483: each key is a member of its own object. A sensor key inside a nested object, a lcd_datasheet key inside
// another top-level object and a key whose name only ends in the sensor's name (an escaped quote) are not the key.
TEST_CASE("WeeWX current parsing - a key is read only as a member of its own object", "[weewx]") {
    using alpacacore::vendor::weewx::parse_weewx_current;
    const char* const payloads[] = {
        R"({"lcd_datasheet":{"current":{"x":{"outTemp":5},"outTemp":{"value":50.0}}}})",
        R"({"skins":{"lcd_datasheet":"on"},"lcd_datasheet":{"current":{"outTemp":{"value":50.0}}}})",
        R"({"lcd_datasheet":{"current":{"a \"outTemp":{"value":99.0},"outTemp":{"value":50.0}}}})",
    };
    for (const char* payload : payloads) {
        INFO("payload=" << payload);
        const auto values = parse_weewx_current(payload);
        REQUIRE(values.has_value());
        CHECK(std::abs(values->temperature_c - 10.0) < 1e-6);
    }
}

// #3483: an unusable current dateTime falls back to the datasheet's own dateTime, never to current's again, and the
// generation_time fallback is the top-level one, never a generation_time nested in the datasheet.
TEST_CASE("WeeWX ObservingConditions Driver - each observation time fallback reads its own object's key", "[weewx]") {
    const std::string datasheet_time = R"("dateTime":{"value":)" + std::to_string(now_s() - 600) + "}";
    for (const char* current_time : {"null", R"("n/a")", R"({"value":0})"}) {
        const double age = temperature_age_over(R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},"dateTime":)" +
                                                std::string(current_time) + "}," + datasheet_time + "}}");
        INFO("current dateTime=" << current_time << " age=" << age);
        CHECK(age >= 599.0);
        CHECK(age < 640.0);
    }

    const double generation = temperature_age_over(
        R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0}},"generation_time":{"value":)" +
        std::to_string(now_s() - 3600) + R"(}},"generation_time":{"value":)" + std::to_string(now_s() - 600) + "}}");
    INFO("generation=" << generation);
    CHECK(generation >= 599.0);
    CHECK(generation < 640.0);
}

// #2894: the feed URL is required.
TEST_CASE("WeeWX ObservingConditions Driver - an empty URL is refused at construction", "[weewx]") {
    alpacacore::test::FakeHttpClient fake{canned_feed};
    alpacacore::vendor::weewx::WeeWxHttpConfig config;
    CHECK(error_code_of([&] {
              (void)alpacacore::vendor::weewx::create_weewx_observingconditions(0, config, fake.client());
          }) == alpacacore::AlpacaError::InvalidValue);
    CHECK(fake.calls() == 0);
}

// #2894: a Connect whose poll thread the OS refuses fails and leaves the driver disconnected (no poll, no Connected),
// and a later Connect works.
TEST_CASE("WeeWX ObservingConditions Driver - a refused poll thread fails the Connect", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    alpacacore::vendor::weewx::set_poll_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_code_of([&] { driver->set_connected(true); }) == alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == alpacacore::AlpacaError::NotConnected);
    CHECK(clock.waiter_count() == 0);

    alpacacore::vendor::weewx::set_poll_spawn_for_testing(
        *driver, [](std::function<void()> body) { return std::thread(std::move(body)); });
    connect_parked(*driver, clock);
    CHECK(std::abs(driver->get_temperature() - 10.0) < 1e-6);
    driver->set_connected(false);
}

// #2894: a fetch that throws something other than a std::exception is still one failed poll; three latch the fault.
TEST_CASE("WeeWX ObservingConditions Driver - a fetch that throws a non-std exception counts as a failed poll",
          "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client state outlive the driver
    std::atomic<bool> failing{false};
    alpacacore::test::FakeHttpClient fake{[&]() -> std::string {
        if (failing.load()) {
            throw 42;  // not a std::exception
        }
        return canned_feed();
    }};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);

    failing.store(true);
    latch_fault(clock);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault() == "WeeWX fetch failed (3 consecutive failures)");
    failing.store(false);
    driver->set_connected(false);
}

// #2959 (Mull trial): a sibling key after `current` stays outside the current block, and a dew point away from
// 32 F (where every scale factor gives 0 C) converts by 5/9. A feed with no sqmTemp leaves the sky temperature unset.
TEST_CASE("WeeWX current parsing - the current block ends at its own brace", "[weewx]") {
    const auto values = alpacacore::vendor::weewx::parse_weewx_current(
        R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},"dewpoint":{"value":50.0}},"sqm":{"value":9.0}}})");
    REQUIRE(values.has_value());
    CHECK(std::isnan(values->sky_quality));
    CHECK(std::abs(values->dewpoint_c - 10.0) < 1e-6);
    CHECK(std::isnan(values->sky_temperature_c));
}

// #2959 (Mull trial): a sensor the feed never served is NotImplemented on its value, description and age.
TEST_CASE("WeeWX ObservingConditions Driver - a sensor the feed never served is NotImplemented on every member",
          "[weewx]") {
    const int not_impl = alpacacore::AlpacaError::PropertyNotImplemented;
    const auto absent_over = [&](const std::string& current, const std::string& sensor,
                                 const std::function<double(alpacacore::ObservingConditionsDriver&)>& read) {
        INFO("sensor=" << sensor);
        alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
        const std::string body = R"({"lcd_datasheet":{"current":{)" + current + "}}}";
        alpacacore::test::FakeHttpClient fake{[body] { return body; }};
        auto driver = make_fake_driver(fake, clock);
        connect_parked(*driver, clock);
        CHECK(error_code_of([&] { (void)read(*driver); }) == not_impl);
        CHECK(error_code_of([&] { (void)driver->get_sensor_description(sensor); }) == not_impl);
        CHECK(error_code_of([&] { (void)driver->get_time_since_last_update(sensor); }) == not_impl);
        driver->set_connected(false);
    };
    absent_over(R"("outHumidity":{"value":40.0})", "Temperature", [](auto& d) { return d.get_temperature(); });
    absent_over(R"("outTemp":{"value":50.0})", "Humidity", [](auto& d) { return d.get_humidity(); });
    absent_over(R"("outTemp":{"value":50.0})", "SkyTemperature", [](auto& d) { return d.get_sky_temperature(); });
}

// #2959 (Mull trial): every served sensor has its own age, not only the ones the empty name reaches first.
TEST_CASE("WeeWX ObservingConditions Driver - TimeSinceLastUpdate answers for every served sensor", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{[] { return full_payload(); }};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);
    for (const char* name :
         {"Temperature", "Humidity", "DewPoint", "WindSpeed", "Pressure", "SkyQuality", "SkyTemperature"}) {
        INFO(name);
        const double age = driver->get_time_since_last_update(name);
        CHECK(age >= 0.0);
        CHECK(age < 30.0);
    }
    driver->set_connected(false);
}

// #2959 (Mull trial): with no dateTime and no generation_time the reading is stamped at the fetch, never with a
// number read from some other key.
TEST_CASE("WeeWX ObservingConditions Driver - a feed with no observation time is stamped at the fetch", "[weewx]") {
    const double age = temperature_age_over(
        R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0},"outHumidity":{"value":40.0},"sqm":{"value":21.3}}}})");
    INFO("age=" << age);
    CHECK(age >= 0.0);
    CHECK(age < 5.0);
}

// #2959 (Mull trial): a dateTime beside `current` is the fallback, and only when `current` has none.
TEST_CASE("WeeWX ObservingConditions Driver - the lcd_datasheet dateTime is read only when current has none",
          "[weewx]") {
    const double beside = temperature_age_over(R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0}},)"
                                               R"("dateTime":{"value":)" +
                                               std::to_string(now_s() - 600) + "}}}");
    INFO("beside=" << beside);
    CHECK(beside >= 599.0);
    CHECK(beside < 640.0);

    const double both = temperature_age_over(
        R"({"lcd_datasheet":{"dateTime":{"value":)" + std::to_string(now_s() - 3600) +
        R"(},"current":{"outTemp":{"value":50.0},"dateTime":{"value":)" + std::to_string(now_s() - 600) + "}}}}");
    INFO("both=" << both);
    CHECK(both >= 599.0);
    CHECK(both < 640.0);
}

// #2959 (Mull trial): with no fault standing, NotConnected says so plainly, before a Connect and after a Disconnect.
TEST_CASE("WeeWX ObservingConditions Driver - NotConnected without a fault says Device not connected", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    CHECK(alpaca_message_of([&] { (void)driver->get_temperature(); }) == "Device not connected");
    connect_parked(*driver, clock);
    driver->set_connected(false);
    CHECK(alpaca_message_of([&] { (void)driver->get_temperature(); }) == "Device not connected");
}

// #2959 (Mull trial): status 400 is the first failed status.
TEST_CASE("WeeWX ObservingConditions Driver - connect refuses an HTTP 400 reply", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    fake.set_status(400);
    auto driver = make_fake_driver(fake, clock);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == alpacacore::AlpacaError::DriverException);
    CHECK(message == "HTTP request returned status 400");
    CHECK_FALSE(driver->get_connected());
}

namespace {

// The WeeWX log lines one case sees, from the test thread and the poll thread.
struct WeeWxLogLines {
    std::mutex mutex;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> lines;

    void add(alpacacore::logging::LogLevel level, std::string_view message) {
        if (message.rfind("WeeWX feed", 0) == 0 || message.rfind("Polling failed", 0) == 0) {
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

// #2959 (Mull trial): "feed restored" is logged once when a good poll or Refresh clears a fault, never on a good
// fetch with no fault standing.
TEST_CASE("WeeWX ObservingConditions Driver - feed restored is logged only when a fault clears", "[weewx]") {
    using alpacacore::logging::LogLevel;
    alpacacore::test::FakeTaskClock clock;  // first: it, the fake client and the sink outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    WeeWxLogLines log;
    alpacacore::test::CaseLogSink sink(LogLevel::Info, [&](LogLevel l, std::string_view m) { log.add(l, m); });
    auto driver = make_fake_driver(fake, clock);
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
    std::vector<std::string> restored;
    for (const auto& [level, text] : log.snapshot()) {
        if (text.rfind("WeeWX feed restored", 0) == 0) {
            CHECK(level == LogLevel::Info);
            restored.push_back(text);
        }
    }
    CHECK(restored == std::vector<std::string>{"WeeWX feed restored: the poll answered again",
                                               "WeeWX feed restored: Refresh answered"});
    driver->set_connected(false);
}

// #2959 (Mull trial): each failed poll logs its count at Warn, the latching one logs the fault at Error instead, and
// the loss names the staleness bound.
TEST_CASE("WeeWX ObservingConditions Driver - the poll logs each failure, the latch and the loss", "[weewx]") {
    using alpacacore::logging::LogLevel;
    alpacacore::test::FakeTaskClock clock;  // first: it, the fake client and the sink outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    WeeWxLogLines log;
    alpacacore::test::CaseLogSink sink(LogLevel::Info, [&](LogLevel l, std::string_view m) { log.add(l, m); });
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);

    fake.fail_next(1000);
    lose_feed(clock);
    CHECK_FALSE(driver->get_connected());
    const auto lines = log.snapshot();
    REQUIRE(lines.size() == 4);
    CHECK(lines[0] ==
          std::pair{LogLevel::Warn, std::string("Polling failed (1 in a row): scripted HTTP request failure")});
    CHECK(lines[1] ==
          std::pair{LogLevel::Warn, std::string("Polling failed (2 in a row): scripted HTTP request failure")});
    CHECK(lines[2] == std::pair{LogLevel::Error, std::string("WeeWX feed faulted: scripted HTTP request failure "
                                                             "(3 consecutive failures)")});
    CHECK(lines[3].first == LogLevel::Error);
    CHECK(lines[3].second.rfind("WeeWX feed lost: no good fetch for 30 s after the fault latched (", 0) == 0);
    fake.fail_next(0);
}

// Decision 0009 rule 3: the poll that loses the feed stamps it once on the task clock, a later read of the lost feed
// does not move the stamp, and the next Connect consumes it.
// Falsified by: weewx_observingconditions_driver.cpp note_poll_failure() delete the link_lost_at_.note(now) call (no
// stamp at the loss), or set_connected() not consuming the stamp on Connect (the last case finds the second loss's).
TEST_CASE(
    "WeeWX ObservingConditions Driver - a lost feed is stamped once on the task clock and the next Connect clears it",
    "[weewx][link]") {
    using alpacacore::vendor::weewx::consume_link_lost_at_for_testing;
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    alpacacore::test::FakeHttpClient fake{canned_feed};
    auto driver = make_fake_driver(fake, clock);
    connect_parked(*driver, clock);
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());  // a Connect stamps nothing

    fake.fail_next(1000);
    lose_feed(clock);
    const auto lost_at = clock.now();
    REQUIRE_FALSE(driver->get_connected());
    clock.advance(std::chrono::seconds(60));
    CHECK(error_code_of([&] { (void)driver->get_temperature(); }) == alpacacore::AlpacaError::NotConnected);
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

namespace {

// A feed whose current block is `current`, with no observation time.
std::string feed_of(const std::string& current) { return R"({"lcd_datasheet":{"current":{)" + current + "}}}"; }

}  // namespace

// #3916: the same weather in WeeWX's three unit systems (US, METRIC and METRICWX, with WeeWX's own labels) reads the
// same: 10 C, dew point 5 C, 12 m/s, a barometer of 800 hPa, 5 C sky sensor.
// Falsified by: weewx_observingconditions_driver.cpp read_sensor() always converting with units.front() (the metric
// temperature reads -12.2 and the metric wind 19.3).
TEST_CASE("WeeWX current parsing - US, metric and metric-wx feeds give the same readings", "[weewx]") {
    const std::string us =
        feed_of(R"("outTemp":{"value":50.0,"units":"\u00b0F"},"outHumidity":{"value":40.0,"units":"%"},)"
                R"("dewpoint":{"value":41.0,"units":"\u00b0F"},"wind_speed":{"value":26.8432355,"units":" mph"},)"
                R"("barometer":{"value":23.6239987,"units":" inHg"},"sqmTemp":{"value":41.0,"units":"\u00b0F"})");
    const std::string metric =
        feed_of(R"("outTemp":{"value":10.0,"units":"\u00b0C"},"outHumidity":{"value":40.0,"units":"%"},)"
                R"("dewpoint":{"value":5.0,"units":"\u00b0C"},"wind_speed":{"value":43.2,"units":" km/h"},)"
                R"("barometer":{"value":800.0,"units":" mbar"},"sqmTemp":{"value":5.0,"units":"\u00b0C"})");
    const std::string metric_wx =
        feed_of(R"("outTemp":{"value":10.0,"units":"\u00b0C"},"outHumidity":{"value":40.0,"units":"%"},)"
                R"("dewpoint":{"value":5.0,"units":"\u00b0C"},"wind_speed":{"value":12.0,"units":" m/s"},)"
                R"("barometer":{"value":800.0,"units":" mbar"},"sqmTemp":{"value":5.0,"units":"\u00b0C"})");
    for (const std::string& payload : {us, metric, metric_wx}) {
        INFO(payload);
        const auto v = alpacacore::vendor::weewx::parse_weewx_current(payload);
        REQUIRE(v.has_value());
        CHECK(std::abs(v->temperature_c - 10.0) < 1e-6);
        CHECK(std::abs(v->humidity - 40.0) < 1e-6);
        CHECK(std::abs(v->dewpoint_c - 5.0) < 1e-6);
        CHECK(std::abs(v->wind_speed_ms - 12.0) < 1e-5);
        CHECK(std::abs(v->pressure_hpa - 800.0) < 1e-3);
        CHECK(std::abs(v->sky_temperature_c - 5.0) < 1e-6);
    }
}

// #3916: every label the driver knows, in each way a feed can write it: the degree sign as UTF-8, a JSON escape or an
// HTML entity or left out (WeeWX's strict_ascii encoding), an escaped '/', spaces and either case.
// Falsified by: weewx_observingconditions_driver.cpp normalize_unit() not removing "&deg;" (the "&deg;C" row reads
// 37.8, the US conversion).
TEST_CASE("WeeWX current parsing - each known unit label converts to the ASCOM unit", "[weewx]") {
    using alpacacore::vendor::weewx::WeeWxCurrentValues;
    struct Row {
        const char* key;
        double WeeWxCurrentValues::*member;
        const char* label;
        double expected;  // of a value of 100
    };
    constexpr double knot = 51.4444444;
    const Row rows[] = {
        {"outTemp", &WeeWxCurrentValues::temperature_c, "\xC2\xB0\x46", 37.7777778},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "\\u00b0F", 37.7777778},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "degree_F", 37.7777778},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "\xC2\xB0\x43", 100.0},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "\\u00b0C", 100.0},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "\\u00B0C", 100.0},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "&#176;C", 100.0},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "&deg;C", 100.0},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "C", 100.0},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "degree_C", 100.0},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "K", -173.15},
        {"outTemp", &WeeWxCurrentValues::temperature_c, "degree_K", -173.15},
        {"dewpoint", &WeeWxCurrentValues::dewpoint_c, "\\u00b0C", 100.0},
        {"sqmTemp", &WeeWxCurrentValues::sky_temperature_c, "\\u00b0C", 100.0},
        {"outHumidity", &WeeWxCurrentValues::humidity, "%", 100.0},
        {"outHumidity", &WeeWxCurrentValues::humidity, "percent", 100.0},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "MPH", 44.704},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "mile_per_hour", 44.704},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "km\\/h", 27.7777778},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "kmh", 27.7777778},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "kph", 27.7777778},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "km_per_hour", 27.7777778},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "m/s", 100.0},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "mps", 100.0},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "meter_per_second", 100.0},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, " knots", knot},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "knot", knot},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "kn", knot},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "kt", knot},
        {"wind_speed", &WeeWxCurrentValues::wind_speed_ms, "kts", knot},
        {"barometer", &WeeWxCurrentValues::pressure_hpa, "inHg", 3386.38866667},
        {"barometer", &WeeWxCurrentValues::pressure_hpa, "mbar", 100.0},
        {"barometer", &WeeWxCurrentValues::pressure_hpa, "hPa", 100.0},
        {"barometer", &WeeWxCurrentValues::pressure_hpa, "kPa", 1000.0},
        {"barometer", &WeeWxCurrentValues::pressure_hpa, "mmHg", 133.322387},
    };
    for (const Row& row : rows) {
        INFO(row.key << " in " << row.label);
        const auto v = alpacacore::vendor::weewx::parse_weewx_current(
            feed_of("\"" + std::string(row.key) + R"(":{"value":100.0,"units":")" + row.label + "\"}"));
        REQUIRE(v.has_value());
        CHECK(std::abs((*v).*(row.member) - row.expected) < 1e-5);
    }
    // The label counts wherever it stands in the sensor's object.
    const auto late = alpacacore::vendor::weewx::parse_weewx_current(
        feed_of(R"("wind_speed":{"value":100.0,"note":")" + std::string(60, 'x') + R"(","units":"km/h"})"));
    REQUIRE(late.has_value());
    CHECK(std::abs(late->wind_speed_ms - 27.7777778) < 1e-5);
}

// #3916, the 7.0.x rule: a value whose unit is missing, not a string or not one the driver knows is read as its US
// unit (degF, mph, inHg), as every value was before the driver read the label. No sensor is refused for its unit.
// Falsified by: weewx_observingconditions_driver.cpp read_sensor() returning NaN when no unit matches (a feed with no
// "units" loses every sensor but humidity and sky quality).
TEST_CASE("WeeWX current parsing - a missing or unknown unit is read as the US unit", "[weewx]") {
    for (const char* units : {"", R"(,"units":null)", R"(,"units":7)", R"(,"units":"")", R"(,"units":" Bft")"}) {
        INFO(units);
        const std::string u = units;
        const auto v = alpacacore::vendor::weewx::parse_weewx_current(feed_of(
            R"("outTemp":{"value":50.0)" + u + R"(},"dewpoint":{"value":41.0)" + u + R"(},"wind_speed":{"value":10.0)" +
            u + R"(},"barometer":{"value":30.0)" + u + R"(},"sqmTemp":{"value":41.0)" + u + "}"));
        REQUIRE(v.has_value());
        CHECK(std::abs(v->temperature_c - 10.0) < 1e-6);
        CHECK(std::abs(v->dewpoint_c - 5.0) < 1e-6);
        CHECK(std::abs(v->wind_speed_ms - 4.4704) < 1e-6);
        CHECK(std::abs(v->pressure_hpa - 1015.9166) < 1e-3);
        CHECK(std::abs(v->sky_temperature_c - 5.0) < 1e-6);
    }
}

// #3916, the 7.0.x rule: Pressure is WeeWX's `barometer`, converted from the unit its label names, also when the feed
// carries the station `pressure`. A feed can carry `pressure` in some records only, and a Pressure that follows it
// would step between the station value and the sea-level value.
// Falsified by: weewx_observingconditions_driver.cpp parse_snapshot() reading "pressure" before "barometer" (a feed
// with both reads 800, and 1015.9 in the next record without `pressure`).
TEST_CASE("WeeWX current parsing - Pressure is the barometer, also beside a station pressure", "[weewx]") {
    const auto pressure_of = [](const std::string& current) {
        const auto v = alpacacore::vendor::weewx::parse_weewx_current(feed_of(current));
        REQUIRE(v.has_value());
        return v->pressure_hpa;
    };
    const std::string barometer = R"("barometer":{"value":30.0,"units":" inHg"})";
    CHECK(std::abs(pressure_of(R"("pressure":{"value":23.6239987,"units":" inHg"},)" + barometer) - 1015.9166) < 1e-3);
    CHECK(std::abs(pressure_of(barometer + R"(,"pressure":{"value":800.0,"units":" mbar"})") - 1015.9166) < 1e-3);
    CHECK(std::abs(pressure_of(R"("pressure":null,)" + barometer) - 1015.9166) < 1e-3);
    CHECK(std::abs(pressure_of(barometer) - 1015.9166) < 1e-3);
    CHECK(std::abs(pressure_of(R"("barometer":{"value":1013.0,"units":" mbar"})") - 1013.0) < 1e-3);
    CHECK(std::isnan(pressure_of(R"("pressure":{"value":800.0,"units":" mbar"})")));
}

// #3916: the log names each feed key that was read as its US unit, once per Connect: at the Connect, then only for a
// key not named yet, and again after the next Connect. A feed that names every unit logs nothing.
// Falsified by: weewx_observingconditions_driver.cpp set_connected() without assumed_units_warned_.clear() (the
// second Connect logs nothing).
TEST_CASE("WeeWX ObservingConditions Driver - a value read as its US unit is logged once per Connect", "[weewx]") {
    using alpacacore::logging::LogLevel;
    alpacacore::test::FakeTaskClock clock;  // first: it, the fake client and the sink outlive the driver
    std::mutex mutex;
    std::string current = R"("outTemp":{"value":50.0},"outHumidity":{"value":40.0},"wind_speed":{"value":10.0})";
    alpacacore::test::FakeHttpClient fake{[&] {
        std::lock_guard<std::mutex> lock(mutex);
        return feed_of(current);
    }};
    std::vector<std::pair<LogLevel, std::string>> lines;
    alpacacore::test::CaseLogSink sink(LogLevel::Info, [&](LogLevel level, std::string_view message) {
        if (message.rfind("Read as US units", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            lines.emplace_back(level, std::string(message));
        }
    });
    const auto logged = [&] {
        std::lock_guard<std::mutex> lock(mutex);
        return std::exchange(lines, {});
    };
    const auto set_current = [&](const char* text) {
        std::lock_guard<std::mutex> lock(mutex);
        current = text;
    };
    const std::string prefix = "Read as US units (degF, mph, inHg), the feed names no known unit for: ";
    auto driver = make_fake_driver(fake, clock, std::chrono::seconds(900));
    connect_parked(*driver, clock);
    CHECK(logged() == std::vector{std::pair{LogLevel::Warn, prefix + "outTemp, wind_speed"}});
    driver->refresh();
    poll_once(clock, std::chrono::seconds(900));
    CHECK(logged().empty());

    set_current(R"("outTemp":{"value":50.0},"dewpoint":{"value":41.0,"units":"?"},"barometer":{"value":30.0})");
    driver->refresh();
    CHECK(logged() == std::vector{std::pair{LogLevel::Warn, prefix + "dewpoint, barometer"}});
    poll_once(clock, std::chrono::seconds(900));
    CHECK(logged().empty());

    driver->set_connected(false);
    connect_parked(*driver, clock);
    CHECK(logged() == std::vector{std::pair{LogLevel::Warn, prefix + "outTemp, dewpoint, barometer"}});

    set_current(R"("outTemp":{"value":10.0,"units":"\u00b0C"},"wind_speed":{"value":12.0,"units":" m/s"})");
    driver->set_connected(false);
    connect_parked(*driver, clock);
    CHECK(logged().empty());
    driver->set_connected(false);
}

// #3922: a Refresh whose fetch started before a poll's and ends after it serves nothing: the poll's newer reading
// stays, and so does a fault latched since. The poll runs inside the Refresh's fetch, so the order is fixed.
// Falsified by: weewx_observingconditions_driver.cpp commit_snapshot_locked() without its fetch_serial check (the
// Refresh puts 10 C back over 20 C and clears the fault).
TEST_CASE("WeeWX ObservingConditions Driver - a slow Refresh never overwrites a newer poll", "[weewx]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the fake client outlive the driver
    const auto at = [](int c) {
        return R"({"lcd_datasheet":{"current":{"outTemp":{"value":)" + std::to_string(c) + R"(,"units":"C"}}}})";
    };
    alpacacore::test::FakeHttpClient fake{[&] { return at(10); }};
    auto driver = make_fake_driver(fake, clock);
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
    CHECK(std::abs(driver->get_temperature() - 20.0) < 1e-6);

    with_fault = true;
    slow_refresh();
    CHECK_FALSE(driver->get_link_fault().empty());
    driver->refresh();  // one that starts now is newer than everything served
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}
