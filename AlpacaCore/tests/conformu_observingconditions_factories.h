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

#pragma once

// Test-only: each ObservingConditions driver over its roster fake, for the fake ConformU server
// (fake_conformu_server.cpp, #2078 slice 6), and the SafetyMonitors beside them (the remotealpaca and Jackery rows).
// One factory per kFakeConnectableRoster ObservingConditions or SafetyMonitor row, each
// guarded by the FAKE_CONFORMU_<VENDOR> macro the server's CMake sets when that vendor is built. Each fake is a
// function-local static, built when its row is served, so it outlives every driver the server builds. It lives here,
// not in AlpacaHTTP, so the vendor headers stay out of AlpacaHTTP (scripts/check_layering.py).

#include <alpacacore/observingconditions_driver.h>

#include <memory>

#ifdef FAKE_CONFORMU_REMOTEALPACA
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_camera_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_filterwheel_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_observingconditions_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_rotator_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_safetymonitor_driver.h>

#include "alpaca_upstream_script.h"
#include "fake_http_client.h"
#endif

#ifdef FAKE_CONFORMU_WEEWX
#include <alpacacore/vendor/weewx/weewx_observingconditions_driver.h>

#include <ctime>
#include <string>

#include "fake_http_client.h"
#endif

#ifdef FAKE_CONFORMU_PRIMALUCELAB
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_driver.h>

#include "fake_primalucelab_ecco.h"
#endif

#ifdef FAKE_CONFORMU_JACKERY
#include <alpacacore/safetymonitor_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/jackery/jackery_config.h>
#include <alpacacore/vendor/jackery/jackery_safetymonitor_driver.h>

#include <string>

#include "fake_jackery_ble.h"
#endif

#ifdef FAKE_CONFORMU_OPENMETEO
#include <alpacacore/vendor/openmeteo/openmeteo_observingconditions_driver.h>

#include <ctime>
#include <string>

#include "fake_http_client.h"
#endif

#ifdef FAKE_CONFORMU_OPENWEATHER
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>

#include <ctime>
#include <string>

#include "fake_http_client.h"
#endif

namespace alpacacore::test::conformu {

#ifdef FAKE_CONFORMU_REMOTEALPACA
// The scripted upstream of the remotealpaca tests (alpaca_upstream_script.h): the selected device is answered
// in process through FakeHttpClient, so no request leaves the process. The poll runs on the
// real task clock at the default period.
template <AlpacaUpstreamScript::Kind kind>
inline FakeHttpClient& remotealpaca_upstream() {
    static AlpacaUpstreamScript upstream(kind,
                                         kind == AlpacaUpstreamScript::Kind::FilterWheel
                                             ? &util::default_task_clock()
                                             : nullptr);  // first, so it outlives the client whose responder calls it
    static FakeHttpClient http;
    static const bool installed = [] {
        upstream.install(http);
        return true;
    }();
    (void)installed;
    return http;
}
inline std::unique_ptr<CameraDriver> make_remotealpaca_camera(int device_number) {
    static AlpacaUpstreamScript upstream(AlpacaUpstreamScript::Kind::Camera);
    static FakeHttpClient http;
    static const bool installed = [] {
        upstream.set_camera_clock(util::default_task_clock());
        upstream.install(http);
        return true;
    }();
    (void)installed;
    vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 32323;
    config.poll_period = std::chrono::seconds(1);
    return vendor::remotealpaca::create_remotealpaca_camera(device_number, config, http.client(), {},
                                                            util::default_task_clock());
}

inline std::unique_ptr<RotatorDriver> make_remotealpaca_rotator(int device_number) {
    static AlpacaUpstreamScript upstream(AlpacaUpstreamScript::Kind::Rotator);
    static FakeHttpClient http;
    static const bool installed = [] {
        upstream.set_rotator_motion_clock(util::default_task_clock());
        upstream.install(http);
        return true;
    }();
    (void)installed;
    vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 32323;
    return vendor::remotealpaca::create_remotealpaca_rotator(device_number, config, http.client(), {},
                                                             util::default_task_clock());
}

inline std::unique_ptr<ObservingConditionsDriver> make_remotealpaca_observingconditions(int device_number) {
    vendor::remotealpaca::RemoteObservingConditionsConfig config;
    config.host = "127.0.0.1";  // never resolved: every request goes to the fake
    config.port = 32323;
    return vendor::remotealpaca::create_remotealpaca_observingconditions(
        device_number, config, remotealpaca_upstream<AlpacaUpstreamScript::Kind::ObservingConditions>().client(), {},
        util::default_task_clock());
}
inline std::unique_ptr<SafetyMonitorDriver> make_remotealpaca_safetymonitor(int device_number) {
    vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 32323;
    return vendor::remotealpaca::create_remotealpaca_safetymonitor(
        device_number, config, remotealpaca_upstream<AlpacaUpstreamScript::Kind::SafetyMonitor>().client(), {},
        util::default_task_clock());
}
inline std::unique_ptr<FilterWheelDriver> make_remotealpaca_filterwheel(int device_number) {
    vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 32323;
    return vendor::remotealpaca::create_remotealpaca_filterwheel(
        device_number, config, remotealpaca_upstream<AlpacaUpstreamScript::Kind::FilterWheel>().client(), {},
        util::default_task_clock());
}
#endif

#ifdef FAKE_CONFORMU_WEEWX
// The scripted client of the WeeWX tests (fake_http_client.h), answering every fetch with a WeeWX JSON feed that
// carries all seven sensors the driver serves, observed at the time of the fetch. No request leaves the process.
// The poll runs on the real task clock at the default 900 s interval.
inline FakeHttpClient& weewx_feed() {
    static FakeHttpClient http([] {
        const long long now = static_cast<long long>(std::time(nullptr));
        return R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0,"units":"\u00b0F"},"outHumidity":{"value":40.0},)"
               R"("dewpoint":{"value":26.6,"units":"\u00b0F"},"wind_speed":{"value":10.0,"units":"mph"},"pressure":{"value":30.0,"units":"inHg"},)"
               R"("sqm":{"value":21.3},"sqmTemp":{"value":41.0,"units":"\u00b0F"},"dateTime":{"value":)" +
               std::to_string(now) + "}}}}";
    });
    return http;
}
inline std::unique_ptr<ObservingConditionsDriver> make_weewx_observingconditions(int device_number) {
    vendor::weewx::WeeWxHttpConfig config;
    config.url = "http://127.0.0.1:32324/weewx.json";  // never fetched: every request goes to the fake
    return vendor::weewx::create_weewx_observingconditions(device_number, config, weewx_feed().client());
}
#endif

#ifdef FAKE_CONFORMU_OPENMETEO
// The scripted client of the Open-Meteo tests, answering every fetch with all nine sensors for the time of the fetch.
// No request leaves the process.
inline FakeHttpClient& openmeteo_feed() {
    static FakeHttpClient http([] {
        return R"({"current":{"interval":900,"temperature_2m":10.0,"relative_humidity_2m":50,"dew_point_2m":0.1,)"
               R"("surface_pressure":962.0,"cloud_cover":40,"precipitation":0.20,"wind_speed_10m":3.5,)"
               R"("wind_direction_10m":220,"wind_gusts_10m":7.25,"time":)" +
               std::to_string(static_cast<long long>(std::time(nullptr))) + "}}";
    });
    return http;
}
inline std::unique_ptr<ObservingConditionsDriver> make_openmeteo_observingconditions(int device_number) {
    vendor::openmeteo::OpenMeteoConfig config;
    config.latitude = 52.52;
    config.longitude = 13.41;
    return vendor::openmeteo::create_openmeteo_observingconditions(device_number, config, openmeteo_feed().client());
}
#endif

#ifdef FAKE_CONFORMU_OPENWEATHER
// The scripted client of the OpenWeather tests (fake_http_client.h), answering every fetch with a Current Weather
// reply that carries all nine sensors the driver serves, observed at the time of the fetch. No request leaves the
// process, and the placeholder key reaches nothing. The poll runs on the real task clock at the default 600 s interval.
inline FakeHttpClient& openweather_feed() {
    static FakeHttpClient http([] {
        const long long now = static_cast<long long>(std::time(nullptr));
        return R"({"weather":[{"id":500,"main":"Rain"}],"main":{"temp":10.0,"humidity":50,"pressure":1021,)"
               R"("grnd_level":962},"wind":{"speed":3.5,"deg":220,"gust":7.25},"rain":{"1h":0.8},)"
               R"("clouds":{"all":40},"dt":)" +
               std::to_string(now) + "}";
    });
    return http;
}
inline std::unique_ptr<ObservingConditionsDriver> make_openweather_observingconditions(int device_number) {
    vendor::openweather::OpenWeatherConfig config;
    config.api_key = "0123456789abcdef0123456789abcdef";  // never sent: every request goes to the fake
    config.latitude = 52.52;
    config.longitude = 13.405;
    return vendor::openweather::create_openweather_observingconditions(device_number, config,
                                                                       openweather_feed().client());
}
#endif

#ifdef FAKE_CONFORMU_PRIMALUCELAB
// The ECCO2 fake (fake_primalucelab_ecco.h) over a pseudo-terminal, answering #GW! with the rig's packet. The poll
// runs on the real task clock every 2 s.
inline FakePrimaLuceLabEcco& primalucelab_ecco() {
    static FakePrimaLuceLabEcco fake;
    return fake;
}
inline std::unique_ptr<ObservingConditionsDriver> make_primalucelab_ecco_observingconditions(int device_number) {
    return vendor::primalucelab::create_primalucelab_ecco(device_number, primalucelab_ecco().slave_path());
}
#endif

#ifdef FAKE_CONFORMU_JACKERY
// The scripted Explorer 1000 v2 of the Jackery tests (fake_jackery_ble.h): the synthetic unit TESTJACKERY0001 at its
// default status (battery 75 %, so the SafetyMonitor reads safe), answered in process with real RC4, CRC and two-page
// replies. No Bluetooth call leaves the process. One unit for the SafetyMonitor and the Switch
// (conformu_switch_factories.h), as one power station serves both; the poll runs on the real task clock every 5 s.
inline const std::shared_ptr<FakeJackeryUnit>& jackery_unit() {
    static const auto unit = std::make_shared<FakeJackeryUnit>();
    return unit;
}
inline vendor::jackery::JackeryConfig jackery_config() {
    return vendor::jackery::JackeryConfig{std::string(FakeJackeryUnit::kSerial)};
}
inline std::unique_ptr<SafetyMonitorDriver> make_jackery_safetymonitor(int device_number) {
    return vendor::jackery::create_jackery_safetymonitor(
        device_number, jackery_config(), fake_jackery_ble_factory(jackery_unit()), util::default_task_clock());
}
#endif

}  // namespace alpacacore::test::conformu
