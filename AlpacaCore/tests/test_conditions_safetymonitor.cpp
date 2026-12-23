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

// The conditions safety monitor: rules over two scripted ObservingConditions sources (a weather
// station and an allsky camera), injected through ConditionsSource, on a fake task clock that drives
// the hold-off and the poll (decision 0005). Cases 3 and 4 (and the probe-less part of 6) come from
// its contract_sweep.h entry.

#include <alpacacore/device_registry.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/conditions/conditions_safetymonitor_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_safetymonitor_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_observingconditions_source.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace cs = alpacacore::vendor::conditions;
using alpacacore::test::FakeObservingConditionsSource;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;

// The real-time bound of a rendezvous with the poll on the fake clock.
constexpr auto kBound = std::chrono::seconds(5);

// Two sources and a clock: device 0 is the weather station, device 1 the allsky camera. A case declares its monitor
// after its Site, so the monitor (and its poll) is gone before the clock.
struct Site {
    std::shared_ptr<FakeObservingConditionsSource> weather = std::make_shared<FakeObservingConditionsSource>(0);
    std::shared_ptr<FakeObservingConditionsSource> camera = std::make_shared<FakeObservingConditionsSource>(1);
    std::mutex m;
    std::map<int, std::shared_ptr<alpacacore::ObservingConditionsDriver>> registered{{0, weather}, {1, camera}};
    FakeTaskClock clock;

    Site() {
        weather->set("rainrate", 0.0);
        weather->set("windspeed", 2.0);
        weather->set("windgust", 3.0);
        weather->set("humidity", 70.0);
        weather->set("cloudcover", 20.0);
        camera->set("cloudcover", 10.0);
    }
    cs::ConditionsSource source() {
        return [this](int n) -> std::shared_ptr<alpacacore::ObservingConditionsDriver> {
            std::lock_guard<std::mutex> lock(m);
            const auto it = registered.find(n);
            return it == registered.end() ? nullptr : it->second;
        };
    }
    void unregister(int n) {
        std::lock_guard<std::mutex> lock(m);
        registered.erase(n);
    }
    // Moves the hold-off; under the poll interval of config(), so the poll stays parked.
    void advance(std::chrono::seconds s) { clock.advance(s); }
};

cs::ConditionsSafetyConfig config(bool camera = true) {
    cs::ConditionsSafetyConfig c;
    c.weather_device = 0;
    c.cloud_device = camera ? 1 : -1;
    c.hold_off = std::chrono::minutes(10);
    c.poll_interval = std::chrono::seconds(3600);  // the cases read IsSafe; no case advances the clock this far
    return c;
}

cs::ConditionsSafetyConfig no_hold_off(bool camera = true) {
    auto c = config(camera);
    c.hold_off = std::chrono::seconds(0);
    return c;
}

std::string status(alpacacore::SafetyMonitorDriver& d) { return d.action("status", ""); }

}  // namespace

TEST_CASE("Conditions SafetyMonitor Driver - Defaults", "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, config(), site.source(), site.clock);
    REQUIRE(d->get_device_type() == alpacacore::DeviceType::SafetyMonitor);
    REQUIRE(d->get_device_number() == 0);
    REQUIRE_FALSE(d->get_connected());
    CHECK(d->get_name() == "AlpacaBridge Conditions Safety");
    require_alpaca_error([&] { (void)d->get_is_safe(); }, AlpacaError::NotConnected);
    CHECK(d->get_device_state().empty());
    CHECK_FALSE(site.weather->get_connected());  // building the monitor connects nothing
}

TEST_CASE("Conditions SafetyMonitor Driver - Device metadata", "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(3, config(), site.source(), site.clock);
    CHECK(d->get_device_number() == 3);
    CHECK(d->get_description() ==
          "Safety rules over ObservingConditions 0 (weather) and ObservingConditions 1 (clouds)");
    CHECK(d->get_driver_info() == "AlpacaCore Conditions SafetyMonitor Driver");
    CHECK(d->get_driver_version() == alpacacore::kVersion);
    CHECK(d->get_interface_version() == 3);
    CHECK(d->get_unique_id() == "CONDITIONS_SAFETY_3");
    auto weather_only = cs::create_conditions_safetymonitor(3, config(false), site.source(), site.clock);
    CHECK(weather_only->get_description() == "Safety rules over ObservingConditions 0 (weather)");
}

TEST_CASE("Conditions SafetyMonitor Driver - safe only after the hold-off, unsafe at once",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, config(), site.source(), site.clock);
    d->set_connected(true);
    CHECK(site.weather->get_connected());  // connect connected both sources
    CHECK(site.camera->get_connected());
    CHECK_FALSE(d->get_is_safe());  // good conditions, hold-off running
    CHECK(status(*d).find("hold-off") != std::string::npos);
    site.advance(std::chrono::minutes(9));
    CHECK_FALSE(d->get_is_safe());
    site.advance(std::chrono::minutes(2));
    CHECK(d->get_is_safe());
    CHECK(status(*d) == "safe: clouds 20 % (ObservingConditions 0); ObservingConditions 1: 10 %");

    site.weather->set("rainrate", 0.3);  // unsafe at once, and the hold-off starts over
    CHECK_FALSE(d->get_is_safe());
    site.weather->set("rainrate", 0.0);
    CHECK_FALSE(d->get_is_safe());
    site.advance(std::chrono::minutes(10));
    CHECK(d->get_is_safe());
}

TEST_CASE("Conditions SafetyMonitor Driver - each rule makes it unsafe", "[conditions][safetymonitor][unit]") {
    struct Case {
        const char* sensor;
        double value;
        const char* reason;
    };
    const Case cases[] = {
        {"rainrate", 0.25, "rain 0.25 mm/h (ObservingConditions 0)"},
        {"windspeed", 12.0, "wind 12.0 m/s (ObservingConditions 0)"},
        {"windgust", 16.0, "gusts 16.0 m/s (ObservingConditions 0)"},
        {"humidity", 98.0, "humidity 98 % (ObservingConditions 0)"},
    };
    for (const auto& c : cases) {
        INFO(c.sensor);
        Site site;
        site.weather->set(c.sensor, c.value);
        auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
        d->set_connected(true);
        CHECK_FALSE(d->get_is_safe());
        CHECK(status(*d) == std::string("unsafe: ") + c.reason);
    }
    // At the limit is still safe: only above it fails.
    Site edge;
    edge.weather->set("windspeed", 10.0);
    edge.weather->set("humidity", 95.0);
    edge.camera->set("cloudcover", 50.0);
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), edge.source(), edge.clock);
    d->set_connected(true);
    CHECK(d->get_is_safe());
}

TEST_CASE("Conditions SafetyMonitor Driver - the cloudier source decides", "[conditions][safetymonitor][unit]") {
    Site site;
    site.camera->set("cloudcover", 80.0);  // the camera sees clouds the weather model does not
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    d->set_connected(true);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: clouds 80 % (ObservingConditions 1)");

    // A camera that reads a clear sky cannot overrule a cloudy weather device: an overlay or hot pixels in its sky
    // circle count as stars, so its error is toward "clear", the unsafe side.
    site.camera->set("cloudcover", 10.0);
    site.weather->set("cloudcover", 88.0);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: clouds 88 % (ObservingConditions 0)");
    site.weather->set("cloudcover", 40.0);
    CHECK(d->get_is_safe());
    CHECK(status(*d) == "safe: clouds 40 % (ObservingConditions 0); ObservingConditions 1: 10 %");
    site.weather->set("cloudcover", 20.0);

    // By day the camera has no CloudCover: the weather device's cover decides.
    site.camera->set_daylight();
    CHECK(d->get_is_safe());
    CHECK(status(*d) == "safe: clouds 20 % (ObservingConditions 0)");
    site.weather->set("cloudcover", 70.0);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: clouds 70 % (ObservingConditions 0)");

    // Without a cloud device the weather device's cover is the only one.
    Site plain;
    plain.camera->set("cloudcover", 90.0);
    auto weather_only = cs::create_conditions_safetymonitor(0, no_hold_off(false), plain.source(), plain.clock);
    weather_only->set_connected(true);
    CHECK(weather_only->get_is_safe());
    CHECK_FALSE(plain.camera->get_connected());  // a source that is not configured is never touched
}

// #3917: a cloud device that says nothing of the sky is unsafe, whatever the weather device reads: a camera that froze
// or has no frame to compare yet, a device with no such sensor, a value that is no number. Daylight alone is none of
// these.
TEST_CASE("Conditions SafetyMonitor Driver - a missing cloud reading is unsafe, daylight is not",
          "[conditions][safetymonitor][unit]") {
    Site site;
    const bool weather_has_clouds = GENERATE(true, false);
    CAPTURE(weather_has_clouds);
    if (!weather_has_clouds) site.weather->fail("cloudcover", AlpacaError::PropertyNotImplemented);
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    d->set_connected(true);
    CHECK(d->get_is_safe());
    site.camera->fail("cloudcover", AlpacaError::ValueNotSet);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: no cloud reading from ObservingConditions 1: cloudcover scripted failure");
    site.camera->set_daylight();
    site.camera->set_age(12 * 3600.0);  // daytime capture is off: the last frame is from the night
    CHECK(d->get_is_safe());
    CHECK(status(*d) == (weather_has_clouds ? "safe: clouds 20 % (ObservingConditions 0)" : "safe: conditions fine"));
    site.camera->set_age(0.0);
    site.camera->fail("cloudcover", AlpacaError::PropertyNotImplemented);
    CHECK_FALSE(d->get_is_safe());
    site.camera->set("cloudcover", std::nan(""));
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: no cloud reading from ObservingConditions 1: not a number");
    site.camera->set("cloudcover", 10.0);
    CHECK(d->get_is_safe());
}

// The weather device's own CloudCover: a station without the sensor has no cloud rule; one that has it and gives no
// value is unsafe, unless the cloud device has just measured the sky.
TEST_CASE("Conditions SafetyMonitor Driver - a weather device that lost its CloudCover is unsafe on its own",
          "[conditions][safetymonitor][unit]") {
    Site site;
    site.weather->fail("cloudcover", AlpacaError::ValueNotSet);
    auto alone = cs::create_conditions_safetymonitor(0, no_hold_off(false), site.source(), site.clock);
    alone->set_connected(true);
    CHECK_FALSE(alone->get_is_safe());
    CHECK(status(*alone) == "unsafe: no cloud reading from ObservingConditions 0: cloudcover scripted failure");
    auto both = cs::create_conditions_safetymonitor(1, no_hold_off(), site.source(), site.clock);
    both->set_connected(true);
    CHECK(both->get_is_safe());
    site.camera->set_daylight();
    CHECK_FALSE(both->get_is_safe());
    site.weather->fail("cloudcover", AlpacaError::PropertyNotImplemented);
    CHECK(both->get_is_safe());
    CHECK(alone->get_is_safe());
}

// A frame that lands between the reads of the cover and its age (after a Refresh) does not make the old cover fresh.
TEST_CASE("Conditions SafetyMonitor Driver - a new frame does not lend its age to the older cover",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    d->set_connected(true);
    site.weather->fail("cloudcover", AlpacaError::PropertyNotImplemented);  // the camera's cover is the only one read
    site.camera->set_age(16 * 60.0);
    site.camera->set_read_hook([&](const std::string& sensor) {
        if (sensor == "cloudcover") site.camera->set_age(0.0);
    });
    CHECK_FALSE(d->get_is_safe());
    CHECK(d->get_is_safe());  // the next read takes the new frame's cover and age
}

TEST_CASE("Conditions SafetyMonitor Driver - old readings are unsafe", "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    d->set_connected(true);
    CHECK(d->get_is_safe());
    site.camera->set_age(16 * 60.0);  // the camera stopped publishing: its last frame ages out
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: no recent cloud reading from ObservingConditions 1");
    site.camera->set_age(60.0);
    site.weather->set_age(31 * 60.0);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: no recent reading from ObservingConditions 0");
    site.weather->set_age(-1.0);  // never updated
    CHECK_FALSE(d->get_is_safe());
}

TEST_CASE("Conditions SafetyMonitor Driver - sensors a source lacks have no rule, failures are unsafe",
          "[conditions][safetymonitor][unit]") {
    Site site;
    site.weather->fail("windgust", AlpacaError::PropertyNotImplemented);  // OpenWeather before its first gust
    site.weather->fail("rainrate", AlpacaError::ValueNotSet);
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    d->set_connected(true);
    CHECK(d->get_is_safe());

    site.weather->fail("humidity", AlpacaError::DriverException);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: humidity from ObservingConditions 0: humidity scripted failure");
    site.weather->set("humidity", 70.0);
    site.camera->fail("cloudcover", AlpacaError::DriverException);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: clouds from ObservingConditions 1: cloudcover scripted failure");

    // The weather device's own cloud reading failing is unsafe too, beside a camera that reads clear.
    site.camera->set("cloudcover", 10.0);
    site.weather->fail("cloudcover", AlpacaError::DriverException);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: clouds from ObservingConditions 0: cloudcover scripted failure");
    site.weather->set("cloudcover", 20.0);

    // A failure that is not an AlpacaException is a failed read as well, never a missing sensor.
    site.weather->fail_std("windspeed", "anemometer cable open");
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: wind from ObservingConditions 0: anemometer cable open");
}

TEST_CASE("Conditions SafetyMonitor Driver - connect needs every source", "[conditions][safetymonitor][unit]") {
    Site site;
    site.unregister(1);
    auto missing = cs::create_conditions_safetymonitor(0, config(), site.source(), site.clock);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { missing->set_connected(true); }, &message) ==
          AlpacaError::NotConnected);
    CHECK(message == "Conditions safety: no ObservingConditions 1 is registered");
    CHECK_FALSE(missing->get_connected());

    Site offline;
    offline.weather->set_connect_fails(true);
    auto failing = cs::create_conditions_safetymonitor(0, config(), offline.source(), offline.clock);
    CHECK(alpacacore::test::error_code_of([&] { failing->set_connected(true); }, &message) ==
          AlpacaError::NotConnected);
    CHECK(message == "Conditions safety: ObservingConditions 0 did not connect: fake source offline");
    CHECK_FALSE(failing->get_connected());

    auto cfg = config();
    cfg.weather_device = -1;
    auto unset = cs::create_conditions_safetymonitor(0, cfg, site.source(), site.clock);
    require_alpaca_error([&] { unset->set_connected(true); }, AlpacaError::NotConnected);

    // A source that is already connected is not connected again.
    Site ready;
    ready.weather->set_connected(true);
    auto d = cs::create_conditions_safetymonitor(0, config(), ready.source(), ready.clock);
    d->set_connected(true);
    CHECK(ready.weather->connects() == 1);
    CHECK(ready.camera->connects() == 1);
}

TEST_CASE("Conditions SafetyMonitor Driver - a source lost after connect is unsafe until it is back",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    d->set_connected(true);
    CHECK(d->get_is_safe());
    site.weather->drop();
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d).find("ObservingConditions 0 not connected") != std::string::npos);
    site.weather->set_connected(true);
    site.unregister(1);  // removed in the web UI
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: no ObservingConditions 1 registered");
    site.unregister(0);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: no ObservingConditions 0 registered, no ObservingConditions 1 registered");
}

namespace {

// Parks the next read of the camera's cloud cover (the last sensor a read takes, after the weather station's) until
// the latch opens; later reads pass.
void park_next_cloud_read(FakeObservingConditionsSource& camera, alpacacore::test::Latch& latch,
                          std::atomic<bool>& armed) {
    camera.set_read_hook([&latch, &armed](const std::string& sensor) {
        if (sensor == "cloudcover" && armed.exchange(false)) latch.block();
    });
}

}  // namespace

// IsSafe, the status action and the poll read the sources outside the monitor's lock and apply what they read after.
// An all-clear read that started before rain was reported must not land after the rain's reading and win: with no
// hold-off it would turn the monitor safe while it rains.
// Falsified by: conditions_safetymonitor_driver.cpp:374 delete the stale-read return in apply_locked() (the parked
// IsSafe then applies its older all-clear and answers true).
TEST_CASE("Conditions SafetyMonitor Driver - an older all-clear never replaces a newer unsafe reading",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    d->set_connected(true);
    REQUIRE(d->get_is_safe());
    alpacacore::test::Latch latch;
    std::atomic<bool> armed{true};
    park_next_cloud_read(*site.camera, latch, armed);
    auto older = std::async(std::launch::async, [&] { return d->get_is_safe(); });
    const bool parked = latch.wait_entered();  // its weather readings are in, and all clear
    site.weather->set("rainrate", 0.3);
    const bool newer = d->get_is_safe();  // reads the rain and applies it first
    latch.release();
    const bool older_answer = older.get();
    site.camera->set_read_hook(nullptr);
    REQUIRE(parked);
    CHECK_FALSE(newer);
    CHECK_FALSE(older_answer);  // the verdict of the newer read
    CHECK(status(*d).find("rain 0.30 mm/h") != std::string::npos);
    d->set_connected(false);
}

// An IsSafe that read the sources before a Disconnect and applies after it must not leave a verdict behind.
// Falsified by: conditions_safetymonitor_driver.cpp:149 delete the read-number bump in set_connected(false) (the
// parked IsSafe then applies its all-clear to the disconnected monitor and answers true).
TEST_CASE("Conditions SafetyMonitor Driver - a read in flight across a Disconnect is dropped",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    d->set_connected(true);
    REQUIRE(d->get_is_safe());
    alpacacore::test::Latch latch;
    std::atomic<bool> armed{true};
    park_next_cloud_read(*site.camera, latch, armed);
    auto in_flight = std::async(std::launch::async, [&] { return d->get_is_safe(); });
    const bool parked = latch.wait_entered();
    d->set_connected(false);
    latch.release();
    const bool answer = in_flight.get();
    site.camera->set_read_hook(nullptr);
    REQUIRE(parked);
    CHECK_FALSE(answer);
    CHECK_FALSE(d->get_connected());
}

TEST_CASE("Conditions SafetyMonitor Driver - the poll goes on past a source it cannot reach",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto cfg = no_hold_off();
    cfg.poll_interval = std::chrono::seconds(1);
    auto d = cs::create_conditions_safetymonitor(0, cfg, site.source(), site.clock);
    REQUIRE(alpacacore::test::connect_and_park(*d, site.clock, kBound));
    site.weather->drop();
    site.unregister(1);
    // The weather device is down and the camera is gone: the poll reads them, finds them unusable, and parks again
    // for the next interval (tick fails the case when it does not).
    const int reads = site.weather->connected_reads();
    alpacacore::test::tick(site.clock, cfg.poll_interval, kBound);
    alpacacore::test::tick(site.clock, cfg.poll_interval, kBound);
    CHECK(site.weather->connected_reads() == reads + 2);
    CHECK(d->get_connected());
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: ObservingConditions 0 not connected, no ObservingConditions 1 registered");
    d->set_connected(false);
}

TEST_CASE("Conditions SafetyMonitor Driver - the poll never connects a dropped source",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto cfg = no_hold_off();
    cfg.poll_interval = std::chrono::seconds(1);
    auto d = cs::create_conditions_safetymonitor(0, cfg, site.source(), site.clock);
    REQUIRE(alpacacore::test::connect_and_park(*d, site.clock, kBound));
    site.camera->drop();
    // Decision 0009 rule 4: only a client's Connect relinks. Two polls later the camera is still down.
    const int reads = site.camera->connected_reads();
    alpacacore::test::tick(site.clock, cfg.poll_interval, kBound);
    alpacacore::test::tick(site.clock, cfg.poll_interval, kBound);
    CHECK(site.camera->connected_reads() == reads + 2);
    CHECK(site.camera->connect_attempts() == 1);
    CHECK_FALSE(d->get_is_safe());
    CHECK(status(*d) == "unsafe: ObservingConditions 1 not connected");

    // A client connects the camera: safe again.
    site.camera->set_connected(true);
    CHECK(d->get_is_safe());

    // Or the client connects this monitor again, which connects its sources.
    site.camera->drop();
    d->set_connected(false);
    d->set_connected(true);
    CHECK(site.camera->connects() == 3);
    CHECK(d->get_is_safe());
    d->set_connected(false);
}

// Decision 0006 rule 2: a start the slot refuses (the OS refuses the thread) fails the Connect and changes nothing.
TEST_CASE("Conditions SafetyMonitor Driver - a refused poll thread fails the Connect",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    cs::seams_for_testing(*d).poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(alpacacore::test::error_code_of([&] { d->set_connected(true); }) == AlpacaError::DriverException);
    CHECK_FALSE(d->get_connected());
    require_alpaca_error([&] { (void)d->get_is_safe(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)status(*d); }, AlpacaError::NotConnected);
    CHECK(site.clock.waiter_count() == 0);  // no poll parked on the clock

    cs::seams_for_testing(*d).poll_spawn.set([](std::function<void()> body) { return std::thread(std::move(body)); });
    REQUIRE(alpacacore::test::connect_and_park(*d, site.clock, kBound));
    CHECK(d->get_is_safe());
    d->set_connected(false);
}

TEST_CASE("Conditions SafetyMonitor Driver - state machine and unsupported members",
          "[conditions][safetymonitor][unit]") {
    Site site;
    auto d = cs::create_conditions_safetymonitor(0, no_hold_off(), site.source(), site.clock);
    CHECK(d->get_supported_actions() == std::vector<std::string>{"status"});
    CHECK(d->can_action("Status"));
    CHECK_FALSE(d->can_action("reboot"));
    require_alpaca_error([&] { (void)d->action("status", ""); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d->action("reboot", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)d->command_blind("x", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)d->command_bool("x", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)d->command_string("x", false); }, AlpacaError::MethodNotImplemented);

    d->set_connected(true);
    CHECK(d->get_connected());
    const auto state = d->get_device_state();
    REQUIRE(state.size() == 2);
    CHECK(state[0].name == "IsSafe");
    CHECK(state[1].name == "TimeStamp");
    d->set_connected(true);  // a second connect is a no-op
    CHECK(site.weather->connects() == 1);

    d->set_connected(false);
    CHECK_FALSE(d->get_connected());
    CHECK(site.weather->get_connected());  // the sources stay up for their other clients
    require_alpaca_error([&] { (void)d->get_is_safe(); }, AlpacaError::NotConnected);
    CHECK(d->get_device_state().empty());
}

TEST_CASE("Conditions SafetyMonitor Driver - the default source is the device registry",
          "[conditions][safetymonitor][unit]") {
    auto& registry = alpacacore::management::DeviceRegistry::instance();
    const int n = 9871;  // a number no other case registers
    REQUIRE(cs::registered_observingconditions(n) == nullptr);
    auto fake = std::make_shared<FakeObservingConditionsSource>(n);
    REQUIRE(registry.register_device(fake));
    CHECK(cs::registered_observingconditions(n) == fake);
    registry.unregister_device(alpacacore::DeviceType::ObservingConditions, n);
    CHECK(cs::registered_observingconditions(n) == nullptr);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Conditions SafetyMonitor Driver - the test seams refuse another vendor's driver",
          "[conditions][safetymonitor][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_safetymonitor(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::conditions::seams_for_testing(*other), std::bad_cast);
}
#endif
