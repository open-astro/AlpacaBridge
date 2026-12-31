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

// Connect/disconnect/operate concurrency stress for the Open-Meteo ObservingConditions driver: the fetch is
// FakeHttpClient behind LockedHttpClient (decision 0015 rule 2), so connects succeed and the poll runs in the storm.
// The loss storm of the shared driver is in test_openweather_concurrency_stress.cpp.

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/vendor/openmeteo/openmeteo_observingconditions_driver.h>

#include <chrono>
#include <ctime>
#include <memory>
#include <string>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "locked_http_client.h"

using alpacacore::AlpacaDriver;

namespace {

namespace om = alpacacore::vendor::openmeteo;

std::string canned_reply() {
    return R"({"current":{"interval":900,"temperature_2m":10.0,"relative_humidity_2m":50,"dew_point_2m":0.1,)"
           R"("surface_pressure":962.0,"wind_speed_10m":3.5,"wind_direction_10m":220,"cloud_cover":40,"time":)" +
           std::to_string(static_cast<long long>(std::time(nullptr))) + "}}";
}

std::shared_ptr<alpacacore::util::HttpClient> locked(alpacacore::test::FakeHttpClient& fake) {
    return std::make_shared<alpacacore::test::LockedHttpClient>(fake.client());
}

om::OpenMeteoConfig fake_config() {
    om::OpenMeteoConfig config;
    config.timeout = std::chrono::milliseconds(100);
    config.poll_interval = std::chrono::seconds(1);
    return config;
}

}  // namespace

TEST_CASE("Open-Meteo observing conditions - concurrent connect/disconnect/operate stress",
          "[openmeteo][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake{canned_reply};
    auto driver = om::create_openmeteo_observingconditions(0, fake_config(), locked(fake));
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);
    // The poll's first fetch comes one interval (1 s, real time on the default clock) after the Connect's.
    REQUIRE(alpacacore::test::wait_until([&] { return fake.calls() >= 2; }));

    // NotImplemented: the four sensors Open-Meteo never serves, and the values this reply leaves out.
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected,
                                            alpacacore::AlpacaError::NotImplemented};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) {
        auto& oc = static_cast<alpacacore::ObservingConditionsDriver&>(d);
        guard([&] { static_cast<void>(oc.get_temperature()); });
        guard([&] { static_cast<void>(oc.get_dew_point()); });
        guard([&] { static_cast<void>(oc.get_pressure()); });
        guard([&] { static_cast<void>(oc.get_wind_direction()); });
        guard([&] { static_cast<void>(oc.get_cloud_cover()); });
        guard([&] { static_cast<void>(oc.get_rain_rate()); });
        guard([&] { static_cast<void>(oc.get_sky_quality()); });
        guard([&] { static_cast<void>(oc.get_time_since_last_update("")); });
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

TEST_CASE("Open-Meteo observing conditions - destruction races an in-flight connect",
          "[openmeteo][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake{canned_reply};
    fake.set_delay(std::chrono::milliseconds(2));
    alpacacore::test::run_destruction_during_connect_stress(
        [&fake]() { return om::create_openmeteo_observingconditions(0, fake_config(), locked(fake)); });
}

TEST_CASE("Open-Meteo observing conditions - racing disconnect is never dropped",
          "[openmeteo][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake{canned_reply};
    fake.set_delay(std::chrono::milliseconds(20));  // keeps each connect in flight while the disconnect lands
    auto driver = om::create_openmeteo_observingconditions(0, fake_config(), locked(fake));
    CHECK(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver) == false);
    CHECK(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false) == false);
    CHECK(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true) == false);
    CHECK(fake.in_flight() == 0);
}
