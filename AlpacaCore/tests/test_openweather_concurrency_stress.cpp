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

// Connect/disconnect/operate concurrency stress for the OpenWeather ObservingConditions driver (issue #3195), as for
// WeeWX: the fetch is FakeHttpClient behind LockedHttpClient (decision 0015 rule 2), so connects succeed and the poll
// that fills the snapshot runs during the storm. Unlike WeeWX the poll waits one interval before its first fetch.

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"
#include "locked_http_client.h"

using alpacacore::AlpacaDriver;

namespace {

namespace ow = alpacacore::vendor::openweather;

// A Current Weather reply: 10 C at 50 %, ground-level pressure, wind, observed now.
std::string canned_reply() {
    const long long now = static_cast<long long>(std::time(nullptr));
    return R"({"main":{"temp":10.0,"humidity":50,"grnd_level":962},"wind":{"speed":3.5,"deg":220},"clouds":{"all":40},)"
           R"("dt":)" +
           std::to_string(now) + "}";
}

std::shared_ptr<alpacacore::util::HttpClient> locked(alpacacore::test::FakeHttpClient& fake) {
    return std::make_shared<alpacacore::test::LockedHttpClient>(fake.client());
}

// The 1 s poll is the shortest the type allows; the schema's 120 s floor is the catalog's, not the driver's.
ow::OpenWeatherConfig fake_config() {
    ow::OpenWeatherConfig config;
    config.api_key = "0123456789abcdef0123456789abcdef";
    config.timeout = std::chrono::milliseconds(100);
    config.poll_interval = std::chrono::seconds(1);
    return config;
}

double temperature_of(AlpacaDriver& d) {
    return static_cast<alpacacore::ObservingConditionsDriver&>(d).get_temperature();
}

}  // namespace

TEST_CASE("OpenWeather observing conditions - concurrent connect/disconnect/operate stress",
          "[openweather][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake{canned_reply};
    auto driver = ow::create_openweather_observingconditions(0, fake_config(), locked(fake));
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);
    // The poll's first fetch comes one interval (1 s, real time on the default clock) after the Connect's.
    REQUIRE(alpacacore::test::wait_until([&] { return fake.calls() >= 2; }));
    CHECK(std::abs(temperature_of(*driver) - 10.0) < 1e-6);

    // NotImplemented: the four sensors OpenWeather never serves, and the gust this reply leaves out.
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected,
                                            alpacacore::AlpacaError::NotImplemented};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) {
        auto& oc = static_cast<alpacacore::ObservingConditionsDriver&>(d);
        guard([&] { static_cast<void>(oc.get_temperature()); });
        guard([&] { static_cast<void>(oc.get_humidity()); });
        guard([&] { static_cast<void>(oc.get_dew_point()); });
        guard([&] { static_cast<void>(oc.get_pressure()); });
        guard([&] { static_cast<void>(oc.get_wind_speed()); });
        guard([&] { static_cast<void>(oc.get_wind_direction()); });
        guard([&] { static_cast<void>(oc.get_wind_gust()); });
        guard([&] { static_cast<void>(oc.get_cloud_cover()); });
        guard([&] { static_cast<void>(oc.get_rain_rate()); });
        guard([&] { static_cast<void>(oc.get_sky_quality()); });
        guard([&] { static_cast<void>(oc.get_average_period()); });
        guard([&] { oc.set_average_period(0.0); });
        guard([&] { static_cast<void>(oc.get_time_since_last_update("temperature")); });
        guard([&] { static_cast<void>(oc.get_sensor_description("temperature")); });
        guard([&] { static_cast<void>(oc.get_device_state()); });
        guard([&] { oc.refresh(); });
    });

    driver->set_connected(false);
    CHECK(driver->get_connected() == false);
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("OpenWeather observing conditions - destruction races an in-flight connect",
          "[openweather][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake{canned_reply};
    fake.set_delay(std::chrono::milliseconds(2));
    alpacacore::test::run_destruction_during_connect_stress(
        [&fake]() { return ow::create_openweather_observingconditions(0, fake_config(), locked(fake)); });
}

TEST_CASE("OpenWeather observing conditions - disconnect races a slow in-flight poll fetch",
          "[openweather][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake{canned_reply};
    auto driver = ow::create_openweather_observingconditions(0, fake_config(), locked(fake));
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);
    fake.set_delay(std::chrono::milliseconds(50));
    for (int i = 0; i < 5; ++i) {
        // The poll fetches one interval after the Connect; wait until it is inside that slow fetch.
        REQUIRE(alpacacore::test::wait_until([&] { return fake.in_flight() > 0; }));
        driver->set_connected(false);
        CHECK(driver->get_connected() == false);
        CHECK(fake.in_flight() == 0);  // Disconnect joins the poll, so no fetch outlives it
        driver->set_connected(true);
        REQUIRE(driver->get_connected() == true);
    }
    driver->set_connected(false);
    CHECK(fake.in_flight() == 0);
}

TEST_CASE("OpenWeather observing conditions - racing disconnect is never dropped",
          "[openweather][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake{canned_reply};
    fake.set_delay(std::chrono::milliseconds(20));  // keeps each connect in flight while the disconnect lands
    auto driver = ow::create_openweather_observingconditions(0, fake_config(), locked(fake));

    CHECK(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver) == false);
    CHECK(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false) == false);
    CHECK(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true) == false);
    CHECK(fake.in_flight() == 0);
}

// Issue #1984's loss under contention, as for WeeWX: a clock thread pushes the fake task clock a whole bound per step,
// all but one fetch in 25 fail, and lifecycle threads connect, disconnect and read while the poll loses the feed.
// Falsified by: openweather_observingconditions_driver.cpp lose_feed_locked() not storing connected_ false (the
// undisturbed loss leaves the driver connected).
TEST_CASE("OpenWeather observing conditions - staleness losses race connects, disconnects and reads",
          "[openweather][observingconditions][stress]") {
    alpacacore::test::FakeTaskClock clock;  // first: it outlives the driver
    std::atomic<int> mode{0};               // 0 answers, 1 fails every fetch, 2 answers one in 25
    std::atomic<int> fetches{0};
    alpacacore::test::FakeHttpClient fetcher{[&]() -> std::string {
        const int n = fetches.fetch_add(1);
        const int m = mode.load();
        if (m == 1 || (m == 2 && n % 25 != 0)) {
            throw alpacacore::AlpacaException("scripted OpenWeather fetch failure",
                                              alpacacore::AlpacaError::DriverException);
        }
        return canned_reply();
    }};
    auto driver = ow::create_openweather_observingconditions(0, fake_config(), locked(fetcher), clock);

    std::atomic<int> losses{0};
    struct LossCounter {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        explicit LossCounter(std::atomic<int>& count) {
            alpacacore::logging::set_log_sink(
                [&count](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                    if (level == alpacacore::logging::LogLevel::Error &&
                        message.find("OpenWeather feed lost") != std::string_view::npos) {
                        count.fetch_add(1);
                    }
                });
        }
        ~LossCounter() { alpacacore::logging::set_log_sink(previous); }
        LossCounter(const LossCounter&) = delete;
        LossCounter& operator=(const LossCounter&) = delete;
    };
    std::optional<LossCounter> counter(std::in_place, losses);

    // One undisturbed loss first, so the coverage check does not depend on the storm's scheduling (#2099).
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, std::chrono::seconds(5)));
    mode.store(1);
    for (int i = 0; i < 4; ++i) {
        clock.advance(alpacacore::util::kLinkStalenessBound);
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    REQUIRE(losses.load() == 1);
    REQUIRE_FALSE(driver->get_connected());

    mode.store(2);
    std::atomic<bool> stop_clock{false};
    std::thread ager([&] {
        while (!stop_clock.load()) {
            clock.advance(alpacacore::util::kLinkStalenessBound);
            std::this_thread::yield();
        }
    });
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected,
                                            alpacacore::AlpacaError::NotImplemented,
                                            alpacacore::AlpacaError::DriverException};
    alpacacore::test::run_lifecycle_stress(
        *driver,
        [&guard](AlpacaDriver& d) {
            auto& oc = static_cast<alpacacore::ObservingConditionsDriver&>(d);
            guard([&] { static_cast<void>(oc.get_temperature()); });
            guard([&] { static_cast<void>(oc.get_humidity()); });
            guard([&] { static_cast<void>(oc.get_time_since_last_update("temperature")); });
            guard([&] { static_cast<void>(oc.get_time_since_last_update("")); });
            guard([&] { static_cast<void>(oc.get_sensor_description("temperature")); });
            guard([&] { static_cast<void>(oc.get_link_fault()); });
            guard([&] { static_cast<void>(oc.get_device_state()); });
            guard([&] { oc.refresh(); });
        },
        alpacacore::test::StressOptions{1, 4, std::chrono::milliseconds{750}});
    stop_clock.store(true);
    ager.join();
    counter.reset();

    CHECK(alpacacore::test::settle_connected(*driver, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    CHECK(losses.load() > 0);

    mode.store(0);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, std::chrono::seconds(5)));
    CHECK(driver->get_link_fault().empty());
    CHECK(std::abs(temperature_of(*driver) - 10.0) < 1e-6);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
}
