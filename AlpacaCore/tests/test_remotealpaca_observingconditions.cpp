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

// The remotealpaca ObservingConditions proxied device (decision 0023, issue #1753 slice 3) over the scripted
// FakeHttpClient and a scripted upstream (alpaca_upstream_script.h), with the poll on the fake task clock (decision
// 0005). Fake evidence only: no socket, no network. Cases 3 and 4 (and part of 6) of the required set come from the
// driver's contract_sweep.h entry.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_observingconditions_driver.h>
#include <alpacacore/vendor/remotealpaca/self_loop.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_driver.h>
#endif
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "alpaca_upstream_script.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace remote = alpacacore::vendor::remotealpaca;
using alpacacore::AlpacaException;
using alpacacore::ObservingConditionsDriver;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::require_alpaca_error;

constexpr std::chrono::milliseconds kRendezvous{5000};
constexpr int kUpstreamPort = 11111;
const std::string kPrefix = "127.0.0.1:11111: ";

// The fake clock, the scripted upstream behind the fake HTTP client, and the driver, destroyed in reverse.
struct Rig {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeHttpClient http;
    alpacacore::test::AlpacaUpstreamScript upstream;
    std::unique_ptr<ObservingConditionsDriver> driver;

    explicit Rig(std::chrono::seconds poll = std::chrono::seconds(1), remote::ServerAddressSource self = {},
                 int device_number = 0) {
        upstream.install(http);
        remote::RemoteObservingConditionsConfig config;
        config.host = "127.0.0.1";
        config.port = kUpstreamPort;
        config.upstream_device_number = 0;
        config.poll_period = poll;
        driver = remote::create_remotealpaca_observingconditions(device_number, config, http.client(), std::move(self),
                                                                 clock);
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
    ~Rig() { driver.reset(); }

    // Connect, then wait for the poll to park on the clock.
    void connect() {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kRendezvous));
        REQUIRE(driver->get_connected());
    }

    // One poll period on the clock; returns when the woken poll has parked again or ended.
    void poll(std::chrono::nanoseconds by = std::chrono::seconds(1)) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
};

}  // namespace

TEST_CASE("Remote Alpaca ObservingConditions Driver - Defaults", "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    REQUIRE(rig.driver->get_device_type() == alpacacore::DeviceType::ObservingConditions);
    REQUIRE(rig.driver->get_device_number() == 0);
    REQUIRE_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_connecting());
    CHECK(rig.driver->get_name() == "Remote Alpaca ObservingConditions");
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_device_state().empty());
    CHECK(rig.http.calls() == 0);  // building the driver touches no network
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - Device metadata", "[remotealpaca][observingconditions][unit]") {
    Rig rig(std::chrono::seconds(1), {}, 3);
    CHECK(rig.driver->get_device_number() == 3);
    CHECK(rig.driver->get_description() == "Remote ObservingConditions on 127.0.0.1:11111 device 0");
    CHECK(rig.driver->get_driver_info() == "AlpacaCore Remote Alpaca ObservingConditions Driver");
    CHECK(rig.driver->get_driver_version() == alpacacore::kVersion);
    CHECK(rig.driver->get_interface_version() == 2);
    CHECK(rig.driver->get_unique_id() == "REMOTEALPACA_OC_3");
    // Decision 0023 rule 5: the UniqueID is this server's own, never the upstream's, connected or not.
    rig.upstream.set("uniqueid", "\"upstream-unique-id-0000\"");
    rig.connect();
    CHECK(rig.driver->get_unique_id() == "REMOTEALPACA_OC_3");
    rig.driver->assign_unique_id("8c6d3a0e-4a54-4d7f-9d0c-2b7b0f1e5a11");
    CHECK(rig.driver->get_unique_id() == "8c6d3a0e-4a54-4d7f-9d0c-2b7b0f1e5a11");
    CHECK(rig.upstream.calls("uniqueid") == 0);
    // Once a Connect read them: the brand and the upstream's Name (decision 0024), and the upstream's Description.
    CHECK(rig.driver->get_name() == "Remote Alpaca Alpaca Simulator Weather");
    CHECK(rig.driver->get_description() == "ASCOM Alpaca Simulator ObservingConditions");
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - the connected Name is the brand and the upstream model",
          "[remotealpaca][observingconditions][unit]") {
    {
        Rig rig;
        rig.upstream.set("name", "\"Simulator (ObservingConditions, port 2)\"");
        rig.connect();
        // Decision 0024 rules 1 and 2: no '(' or ',' in Name; the left-out part goes in the Description (rule 4).
        CHECK(rig.driver->get_name() == "Remote Alpaca Simulator");
        CHECK(rig.driver->get_description() ==
              "ASCOM Alpaca Simulator ObservingConditions (upstream Name: Simulator (ObservingConditions, port 2))");
    }
    {
        Rig rig;
        rig.upstream.set("name", "\"Boltwood Cloud Sensor II, rev 3\"");
        rig.connect();
        CHECK(rig.driver->get_name() == "Remote Alpaca Boltwood Cloud Sensor II");
    }
    {
        Rig rig;
        rig.upstream.set("name", "\"Remote Alpaca Weather\"");  // already branded: not prefixed twice
        rig.connect();
        CHECK(rig.driver->get_name() == "Remote Alpaca Weather");
        CHECK(rig.driver->get_description() == "ASCOM Alpaca Simulator ObservingConditions");
    }
    {
        Rig rig;
        rig.upstream.set("name", "\"(unnamed)\"");  // nothing left: the default Name stays
        rig.connect();
        CHECK(rig.driver->get_name() == "Remote Alpaca ObservingConditions");
    }
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - getters serve the polled snapshot and never call the upstream",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    auto& oc = *rig.driver;
    const int calls_after_connect = rig.http.calls();
    CHECK(oc.get_cloud_cover() == 10.0);
    CHECK(oc.get_temperature() == 19.0);
    CHECK(oc.get_wind_speed() == 22.0);
    CHECK(oc.get_dew_point() == 11.0);
    CHECK(oc.get_rain_rate() == 14.0);
    CHECK(oc.get_sky_brightness() == 15.0);
    CHECK(oc.get_sky_quality() == 16.0);
    CHECK(oc.get_sky_temperature() == 17.0);
    CHECK(oc.get_wind_direction() == 20.0);
    CHECK(oc.get_wind_gust() == 21.0);
    CHECK(oc.get_average_period() == 0.0);
    CHECK(oc.get_time_since_last_update("Temperature") == Catch::Approx(1.5));
    CHECK(oc.get_time_since_last_update("") == Catch::Approx(1.5));
    CHECK(oc.get_sensor_description("temperature") == "Temperature sensor");
    const auto state = oc.get_device_state();
    CHECK(state.size() == 14);  // 13 sensors and TimeStamp
    CHECK(rig.http.calls() == calls_after_connect);

    // The next poll measures the upstream again; until then the frame holds.
    rig.upstream.set_sensor("Temperature", 3.25);
    CHECK(oc.get_temperature() == 19.0);
    rig.poll();
    CHECK(oc.get_temperature() == 3.25);
    // TimeSinceLastUpdate ages with the frame on the task clock.
    rig.clock.advance(std::chrono::milliseconds(500));
    CHECK(oc.get_time_since_last_update("Temperature") == Catch::Approx(2.0));
}

TEST_CASE(
    "Remote Alpaca ObservingConditions Driver - TimeSinceLastUpdate reads each sensor and not the any-sensor answer",
    "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.upstream.set_for("timesincelastupdate", "Temperature", "3.0");
    rig.connect();
    CHECK(rig.driver->get_time_since_last_update("Temperature") == Catch::Approx(3.0));
    CHECK(rig.driver->get_time_since_last_update("") == Catch::Approx(1.5));
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a TimeSinceLastUpdate of exactly zero still ages with the frame",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.upstream.set_for("timesincelastupdate", "", "0.0");
    rig.connect();
    rig.clock.advance(std::chrono::milliseconds(500));  // short of the 1 s poll
    CHECK(rig.driver->get_time_since_last_update("") == Catch::Approx(0.5));
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - Connect and Disconnect are forwarded to the upstream",
          "[remotealpaca][observingconditions][unit]") {
    SECTION("Platform 7 upstream: Connect and Disconnect") {
        Rig rig;
        rig.connect();
        CHECK(rig.upstream.calls("interfaceversion") == 1);
        CHECK(rig.upstream.calls("connect") == 1);
        CHECK(rig.upstream.upstream_connected());
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 1);
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
    SECTION("an older upstream: Connected") {
        Rig rig;
        rig.upstream.set("interfaceversion", "1");
        rig.connect();
        CHECK(rig.upstream.calls("connect") == 0);
        CHECK(rig.upstream.upstream_connected());
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 0);
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
    SECTION("a Connect the upstream refuses fails with its error and leaves it disconnected") {
        Rig rig;
        rig.upstream.set_error("name", 0x500, "upstream broke");
        const std::string text =
            alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
        CHECK(text == kPrefix + "upstream broke");
        CHECK_FALSE(rig.driver->get_connected());
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - Value range validation",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    auto& oc = *rig.driver;
    // InvalidValue precedes NotConnected.
    require_alpaca_error([&] { oc.set_average_period(-1.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { oc.set_average_period(std::numeric_limits<double>::quiet_NaN()); },
                         AlpacaError::InvalidValue);
    require_alpaca_error([&] { oc.set_average_period(0.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)oc.get_time_since_last_update("Moonlight"); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)oc.get_sensor_description("Moonlight"); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)oc.get_sensor_description(""); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)oc.get_time_since_last_update("temperature"); }, AlpacaError::NotConnected);
    rig.connect();
    require_alpaca_error([&] { oc.set_average_period(-0.5); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)oc.get_sensor_description("Moonlight"); }, AlpacaError::InvalidValue);
    CHECK(rig.upstream.calls("averageperiod") == 1);  // the Connect's sample, nothing for the refused writes

    // The factory refuses a poll period outside 1 to 60 s and a malformed upstream.
    remote::RemoteObservingConditionsConfig config;
    config.host = "127.0.0.1";
    config.port = kUpstreamPort;
    for (const auto bad : {std::chrono::seconds(0), std::chrono::seconds(61)}) {
        config.poll_period = bad;
        require_alpaca_error(
            [&] { (void)remote::create_remotealpaca_observingconditions(0, config, rig.http.client(), {}, rig.clock); },
            AlpacaError::InvalidValue);
    }
    config.poll_period = std::chrono::seconds(2);
    config.port = 0;
    require_alpaca_error(
        [&] { (void)remote::create_remotealpaca_observingconditions(0, config, rig.http.client(), {}, rig.clock); },
        AlpacaError::InvalidValue);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - State machine contracts",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    auto& oc = *rig.driver;
    CHECK_FALSE(oc.get_connected());
    CHECK_FALSE(oc.get_connecting());
    CHECK(oc.get_device_state().empty());
    require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { oc.refresh(); }, AlpacaError::NotConnected);

    rig.connect();
    CHECK_FALSE(oc.get_connecting());
    const auto state = oc.get_device_state();
    REQUIRE_FALSE(state.empty());
    CHECK(state.back().name == "TimeStamp");
    rig.driver->set_connected(true);  // idempotent: no second forward
    CHECK(rig.upstream.calls("connect") == 1);

    rig.driver->set_connected(false);
    CHECK_FALSE(oc.get_connected());
    CHECK(oc.get_device_state().empty());
    require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::NotConnected);
    // The poll ended with the Disconnect: the clock moving calls nothing.
    const int calls = rig.http.calls();
    rig.clock.advance(std::chrono::seconds(10));
    CHECK(rig.http.calls() == calls);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - sensors the upstream lacks are NotImplemented with its text",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.upstream.remove_sensor("CloudCover");
    rig.upstream.remove_sensor("StarFWHM");
    auto& oc = *rig.driver;
    // NotConnected before NotImplemented.
    require_alpaca_error([&] { (void)oc.get_cloud_cover(); }, AlpacaError::NotConnected);
    rig.connect();
    CHECK(alpaca_error_message([&] { (void)oc.get_cloud_cover(); }, AlpacaError::NotImplemented) ==
          kPrefix + "Property CloudCover is not implemented");
    require_alpaca_error([&] { (void)oc.get_star_fwhm(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)oc.get_time_since_last_update("cloudcover"); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)oc.get_sensor_description("StarFWHM"); }, AlpacaError::NotImplemented);
    CHECK(oc.get_temperature() == 19.0);
    // The poll does not ask for a sensor the upstream lacks, and DeviceState omits it.
    const int probes = rig.upstream.calls("cloudcover");
    rig.poll();
    CHECK(rig.upstream.calls("cloudcover") == probes);
    CHECK(oc.get_device_state().size() == 12);
    // Members this driver does not proxy.
    CHECK(oc.get_supported_actions().empty());
    CHECK(alpaca_error_message([&] { (void)oc.action("anything", ""); }, AlpacaError::ActionNotImplemented) ==
          "Action not supported: anything");
    require_alpaca_error([&] { (void)oc.command_blind("x", false); }, AlpacaError::NotImplemented);
}

// #3922: ASCOM wants SensorDescription answered while disconnected. Only the upstream knows its sensors, so before the
// first Connect the answer is NotConnected; after it, what the last Connect read stands through a Disconnect and a
// loss. No answer calls the upstream.
TEST_CASE("Remote Alpaca ObservingConditions Driver - SensorDescription answers while disconnected",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.upstream.remove_sensor("StarFWHM");
    auto& oc = *rig.driver;
    require_alpaca_error([&] { (void)oc.get_sensor_description("Temperature"); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)oc.get_sensor_description("StarFWHM"); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);

    rig.connect();
    const auto check_after = [&] {
        REQUIRE_FALSE(oc.get_connected());
        const int calls = rig.http.calls();
        CHECK(oc.get_sensor_description("Temperature") == "Temperature sensor");
        CHECK(alpaca_error_message([&] { (void)oc.get_sensor_description("StarFWHM"); }, AlpacaError::NotImplemented) ==
              kPrefix + "Property StarFWHM is not implemented");
        require_alpaca_error([&] { (void)oc.get_sensor_description("Moonlight"); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::NotConnected);
        CHECK(rig.http.calls() == calls);
    };
    SECTION("after a Disconnect") {
        rig.driver->set_connected(false);
        check_after();
        // The next Connect reads the sensors again.
        rig.upstream.remove_sensor("Temperature");
        rig.connect();
        rig.driver->set_connected(false);
        require_alpaca_error([&] { (void)oc.get_sensor_description("Temperature"); }, AlpacaError::NotImplemented);
    }
    SECTION("after a loss") {
        rig.http.fail_next(1000);
        for (int i = 0; i < 3; ++i) rig.poll();
        rig.poll(alpacacore::util::kLinkStalenessBound);
        check_after();
    }
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - an upstream error passes through unchanged with its host",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.upstream.set_error("humidity", 0x402, "hygrometer has no reading yet");
    rig.upstream.set_put_error("averageperiod", 0x401, "AveragePeriod 0.5 is not supported");
    rig.connect();
    auto& oc = *rig.driver;
    CHECK(alpaca_error_message([&] { (void)oc.get_humidity(); }, AlpacaError::ValueNotSet) ==
          kPrefix + "hygrometer has no reading yet");
    CHECK(alpaca_error_message([&] { oc.set_average_period(0.5); }, AlpacaError::InvalidValue) ==
          kPrefix + "AveragePeriod 0.5 is not supported");
    // An answered error is not a transport failure: the link stays healthy.
    rig.poll();
    rig.poll();
    rig.poll();
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(oc.get_temperature() == 19.0);
    // A write the upstream takes is read back before the next poll (write-through).
    rig.upstream.set_put_error("averageperiod", 0, "");
    oc.set_average_period(0.25);
    CHECK(oc.get_average_period() == 0.25);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a refused connection is a lost link at once",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    rig.http.refuse_next(1);
    rig.poll();
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_state().empty());
    const std::string text =
        alpaca_error_message([&] { (void)rig.driver->get_temperature(); }, AlpacaError::NotConnected);
    CHECK(text.find("connection refused") != std::string::npos);
    CHECK(rig.driver->get_link_fault().find("connection refused") != std::string::npos);
    // The poll ended: nothing reconnects by itself (decision 0009 rule 4).
    const int calls = rig.http.calls();
    rig.clock.advance(std::chrono::seconds(60));
    CHECK(rig.http.calls() == calls);
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a stalled upstream latches a fault, then is lost at the bound",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    auto& oc = *rig.driver;
    rig.http.fail_next(1000);  // a timeout, not a refusal
    rig.poll();
    rig.poll();
    CHECK(oc.get_temperature() == 19.0);  // two failed polls: the last frame is still served
    rig.poll();
    // The third latches: Connected stays true and the frame is refused.
    CHECK(oc.get_connected());
    CHECK_FALSE(oc.get_link_fault().empty());
    require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)oc.get_average_period(); }, AlpacaError::DriverException);
    CHECK(oc.get_sensor_description("Temperature") == "Temperature sensor");  // static metadata still answers
    // Lost when no poll has refreshed the frame for util::kLinkStalenessBound: 30 s after the Connect's frame.
    rig.poll(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(4));
    CHECK(oc.get_connected());
    rig.poll(std::chrono::seconds(1));
    CHECK_FALSE(oc.get_connected());
    require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::NotConnected);
    CHECK(oc.get_device_state().empty());
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - the staleness bound is three poll periods when that is longer",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig(std::chrono::seconds(20));
    rig.connect();
    rig.http.fail_next(1000);
    rig.poll(std::chrono::seconds(20));
    rig.poll(std::chrono::seconds(20));
    CHECK(rig.driver->get_connected());  // the frame is 40 s old, past 30 s but under 60 s
    rig.poll(std::chrono::seconds(20));
    CHECK_FALSE(rig.driver->get_connected());  // 60 s: three periods with no answer
    CHECK_FALSE(rig.driver->get_link_fault().empty());
}

// Issue #2496: the loss bound is max(util::kLinkStalenessBound, 3 x period) and runs from the last answer.
// Falsified by: remotealpaca_observingconditions_driver.cpp loss_bound() return util::kLinkStalenessBound only.
TEST_CASE(
    "Remote Alpaca ObservingConditions Driver - a 60 s poll serves and is lost three periods after its last answer",
    "[remotealpaca][observingconditions][unit]") {
    Rig rig(std::chrono::seconds(60));
    rig.connect();
    auto& oc = *rig.driver;
    CHECK(oc.get_temperature() == 19.0);
    rig.upstream.set_sensor("Temperature", 3.25);
    rig.poll(std::chrono::seconds(60));
    CHECK(oc.get_temperature() == 3.25);  // the last answer

    rig.http.fail_next(1000);  // the upstream stops answering
    rig.poll(std::chrono::seconds(31));
    CHECK(oc.get_connected());  // past util::kLinkStalenessBound: still served
    CHECK(oc.get_temperature() == 3.25);
    rig.poll(std::chrono::seconds(29));
    rig.poll(std::chrono::seconds(60));
    CHECK(oc.get_connected());  // 120 s, two failed polls
    CHECK(oc.get_temperature() == 3.25);
    rig.poll(std::chrono::seconds(60));
    CHECK_FALSE(oc.get_connected());  // 180 s: three periods with no answer
    require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::NotConnected);
    CHECK(oc.get_device_state().empty());
}

// Falsified by: remotealpaca_observingconditions_driver.cpp connect_upstream() delete the connected_.store(false) after
// the joins.
TEST_CASE(
    "Remote Alpaca ObservingConditions Driver - a loss a getter latched reads disconnected through the next Connect",
    "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    auto& oc = *rig.driver;
    // The frame ages to the bound with no poll in between; the getter's read sets the module's loss latch, and the
    // poll, parked on its tick, has not run on_lost().
    remote::set_poll_paused_for_testing(oc, true);
    rig.poll(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(oc.get_connected());

    // The Connect holds on the upstream's own connect, after it has joined the poll and reset the module.
    remote::set_poll_paused_for_testing(oc, false);
    rig.upstream.set("connecting", "true");
    const auto waits = rig.clock.wait_count();
    std::thread connect([&] { oc.set_connected(true); });
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, kRendezvous));
    CHECK_FALSE(oc.get_connected());  // no frame of this Connect yet
    require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::NotConnected);
    rig.upstream.set("connecting", "false");
    rig.clock.advance(std::chrono::milliseconds(100));
    connect.join();
    CHECK(oc.get_connected());
    CHECK(oc.get_temperature() == 19.0);
}

TEST_CASE(
    "Remote Alpaca ObservingConditions Driver - only the client's Connect relinks; the fault text is kept until then",
    "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    rig.http.refuse_next(1);
    rig.poll();
    REQUIRE_FALSE(rig.driver->get_connected());
    const std::string fault = rig.driver->get_link_fault();
    CHECK_FALSE(fault.empty());
    rig.clock.advance(std::chrono::seconds(30));
    CHECK(rig.driver->get_link_fault() == fault);

    SECTION("Connect relinks and clears it") {
        rig.connect();
        CHECK(rig.driver->get_link_fault().empty());
        CHECK(rig.driver->get_temperature() == 19.0);
    }
    SECTION("Disconnect clears it and does not call the lost upstream") {
        rig.driver->set_connected(false);
        CHECK(rig.driver->get_link_fault().empty());
        CHECK(rig.upstream.calls("disconnect") == 0);
    }
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - Refresh is forwarded and measures a new frame",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    rig.upstream.set_sensor("Pressure", 1013.25);
    rig.driver->refresh();
    CHECK(rig.upstream.calls("refresh") == 1);
    CHECK(rig.driver->get_pressure() == 1013.25);  // no poll tick in between

    // An upstream that has no Refresh answers its own NotImplemented.
    rig.upstream.set_put_error("refresh", 0x400, "Refresh is not implemented");
    require_alpaca_error([&] { rig.driver->refresh(); }, AlpacaError::NotImplemented);
    CHECK(rig.driver->get_connected());

    // A refused Refresh is a lost link at once, and the poll ends with it.
    rig.http.refuse_next(1);
    require_alpaca_error([&] { rig.driver->refresh(); }, AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    const int calls = rig.http.calls();
    rig.poll();
    rig.poll();
    CHECK(rig.http.calls() == calls);
}

// Commands reach the upstream in caller order (UpstreamProxy's command order mutex): a second command waits for the
// body of the first, so it never runs beside it. The waiting hook marks the moment the second caller waits.
namespace {
// PUTs of `member` the upstream has seen.
int puts_of(const alpacacore::test::FakeHttpClient& http, const std::string& member) {
    int n = 0;
    for (const auto& request : http.requests()) {
        if (request.method == "PUT" && request.url.size() >= member.size() &&
            request.url.compare(request.url.size() - member.size(), member.size(), member) == 0) {
            ++n;
        }
    }
    return n;
}
}  // namespace

TEST_CASE("Remote Alpaca ObservingConditions Driver - a second AveragePeriod write waits for the first, and is served",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    // The first write's body holds after its PUT, before its write-through.
    alpacacore::test::Latch first_body;
    std::atomic<bool> held{false};  // only the first body holds
    remote::seams_for_testing(*rig.driver).command.set([&] {
        if (!held.exchange(true)) first_body.block();
    });
    std::thread first([&] { rig.driver->set_average_period(5.0); });
    REQUIRE(first_body.wait_entered());
    alpacacore::test::Latch second_waits;
    remote::seams_for_testing(*rig.driver).command_waiting.set([&] { second_waits.block(); });
    std::thread second([&] { rig.driver->set_average_period(0.0); });
    CHECK(second_waits.wait_entered());  // CHECK, not REQUIRE: the threads are joined below either way
    CHECK(puts_of(rig.http, "/averageperiod") == 1);
    second_waits.release();
    first_body.release();
    first.join();
    second.join();
    CHECK(puts_of(rig.http, "/averageperiod") == 2);
    // The second write went out last and wrote last: the read matches the upstream before any poll.
    CHECK(rig.driver->get_average_period() == 0.0);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a second Refresh waits for the first body",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    // The first Refresh body holds after its PUT, before it measures.
    alpacacore::test::Latch first_body;
    std::atomic<bool> held{false};  // only the first body holds
    remote::seams_for_testing(*rig.driver).command.set([&] {
        if (!held.exchange(true)) first_body.block();
    });
    std::thread first([&] { rig.driver->refresh(); });
    REQUIRE(first_body.wait_entered());
    alpacacore::test::Latch second_waits;
    remote::seams_for_testing(*rig.driver).command_waiting.set([&] { second_waits.block(); });
    std::thread second([&] { rig.driver->refresh(); });
    CHECK(second_waits.wait_entered());  // CHECK, not REQUIRE: the threads are joined below either way
    CHECK(rig.upstream.calls("refresh") == 1);
    second_waits.release();
    first_body.release();
    first.join();
    second.join();
    CHECK(rig.upstream.calls("refresh") == 2);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a write sent during a Refresh's measurement waits for all of it",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    // The GETs of one undisturbed Refresh's measurement.
    const auto gets_after = [](const std::vector<alpacacore::test::FakeHttpClient::Request>& requests,
                               std::size_t from) {
        std::size_t gets = 0;
        for (std::size_t i = from; i < requests.size() && !(requests[i].method == "PUT" && i > from); ++i) {
            if (requests[i].method == "GET") ++gets;
        }
        return gets;
    };
    std::size_t from = rig.http.requests().size();
    rig.driver->refresh();
    const std::size_t measurement = gets_after(rig.http.requests(), from);
    REQUIRE(measurement > 1);
    // At the first measurement GET after the next Refresh PUT, an AveragePeriod write is sent from another thread; that
    // GET answers once the write's caller waits for the Refresh.
    std::atomic<bool> triggered{false};
    std::atomic<bool> write_waited{false};
    alpacacore::test::Latch second_waits;
    remote::seams_for_testing(*rig.driver).command_waiting.set([&] { second_waits.block(); });
    std::thread second;
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (request.method == "GET" && rig.upstream.calls("refresh") == 2 && !triggered.exchange(true)) {
            second = std::thread([&] { rig.driver->set_average_period(0.0); });
            write_waited.store(second_waits.wait_entered());
            second_waits.release();
        }
        return rig.upstream.answer(request);
    });
    from = rig.http.requests().size();
    rig.driver->refresh();
    REQUIRE(triggered.load());
    second.join();
    CHECK(write_waited.load());
    const auto requests = rig.http.requests();
    // The Refresh's PUT, its whole measurement, then the write's PUT: the write never cut the measurement short.
    REQUIRE(requests.size() == from + 1 + measurement + 1);
    CHECK(gets_after(requests, from) == measurement);
    CHECK(requests.back().method == "PUT");
    CHECK(requests.back().url.find("averageperiod") != std::string::npos);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a reconnect rebuilds the Description, not appends to it",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.upstream.set("description", "\"\"");  // the upstream has no Description: the default stays
    rig.upstream.set("name", "\"Simulator (ObservingConditions, port 2)\"");
    const std::string expected =
        "Remote ObservingConditions on 127.0.0.1:11111 device 0 "
        "(upstream Name: Simulator (ObservingConditions, port 2))";
    rig.connect();
    CHECK(rig.driver->get_description() == expected);
    rig.driver->set_connected(false);
    rig.connect();
    CHECK(rig.driver->get_description() == expected);

    // An upstream that drops its Description between two Connects leaves the default, not the old text.
    rig.driver->set_connected(false);
    rig.upstream.set("description", "\"Old station text\"");
    rig.connect();
    rig.driver->set_connected(false);
    rig.upstream.set("description", "\"\"");
    rig.connect();
    CHECK(rig.driver->get_description() == expected);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - Connect refuses an upstream that is this server",
          "[remotealpaca][observingconditions][unit]") {
    // This server listens on every address (a wildcard bind) on the upstream's port: 127.0.0.1 is one of its own.
    Rig rig(std::chrono::seconds(1), [] { return std::vector<remote::ServerAddress>{{"0.0.0.0", kUpstreamPort}}; });
    const std::string text =
        alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(text.find("is this server") != std::string::npos);
    CHECK(text.find("127.0.0.1:11111") != std::string::npos);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.http.calls() == 0);

    // Another port of this host is another server.
    Rig other(std::chrono::seconds(1), [] { return std::vector<remote::ServerAddress>{{"::", 6800}}; });
    other.connect();
}

TEST_CASE("Remote Alpaca self-loop check - loopback, local and wildcard addresses count as this server",
          "[remotealpaca][observingconditions][unit]") {
    const std::vector<remote::ServerAddress> wildcard{{"::", 6800}};
    CHECK(remote::self_loop_refusal("127.0.0.1", 6800, wildcard).has_value());
    CHECK(remote::self_loop_refusal("127.0.0.2", 6800, wildcard).has_value());
    CHECK(remote::self_loop_refusal("::1", 6800, wildcard).has_value());
    CHECK(remote::self_loop_refusal("localhost", 6800, wildcard).has_value());
    CHECK(remote::self_loop_refusal("0.0.0.0", 6800, wildcard).has_value());
    CHECK_FALSE(remote::self_loop_refusal("127.0.0.1", 6801, wildcard).has_value());
    CHECK_FALSE(remote::self_loop_refusal("127.0.0.1", 6800, {}).has_value());
    // A server bound to one address is only that address.
    const std::vector<remote::ServerAddress> bound{{"127.0.0.1", 6800}};
    CHECK(remote::self_loop_refusal("127.0.0.1", 6800, bound).has_value());
    CHECK_FALSE(remote::self_loop_refusal("127.0.0.2", 6800, bound).has_value());
    // An IPv4 address written as IPv6 (v4-mapped) is that IPv4 address.
    CHECK(remote::self_loop_refusal("::ffff:127.0.0.1", 6800, bound).has_value());
    CHECK_FALSE(remote::self_loop_refusal("::ffff:127.0.0.2", 6800, bound).has_value());
}

TEST_CASE("Remote Alpaca self-loop check - only the addresses of this host count as this server",
          "[remotealpaca][observingconditions][unit]") {
    const std::vector<remote::ServerAddress> wildcard{{"::", 6800}};
    // An IPv6 address is not loopback or unspecified because it is IPv6, nor when it starts with four zero bytes.
    CHECK_FALSE(remote::self_loop_refusal("2001:db8::1", 6800, wildcard).has_value());
    CHECK_FALSE(remote::self_loop_refusal("::5", 6800, {{"127.0.0.1", 6800}}).has_value());
    // A documentation address is not an address of this host.
    CHECK_FALSE(remote::self_loop_refusal("192.0.2.1", 6800, wildcard).has_value());
    // The text names the IPv6 address.
    const auto v6 = remote::self_loop_refusal("::1", 6800, wildcard);
    REQUIRE(v6.has_value());
    CHECK(v6->find(": ::1 is one of its own addresses") != std::string::npos);
    // A server host that is a name is not resolved: only an address literal binds.
    CHECK_FALSE(remote::self_loop_refusal("127.0.0.1", 6800, {{"localhost", 6800}}).has_value());
    // An empty server host is the wildcard.
    CHECK(remote::self_loop_refusal("127.0.0.1", 6800, {{"", 6800}}).has_value());
}

TEST_CASE("Remote Alpaca self-loop check - an interface address of this host is this server behind a wildcard",
          "[remotealpaca][observingconditions][unit]") {
    std::string address;
    ifaddrs* list = nullptr;
    if (::getifaddrs(&list) == 0) {
        for (const ifaddrs* it = list; it != nullptr && address.empty(); it = it->ifa_next) {
            if (it->ifa_addr == nullptr || it->ifa_addr->sa_family != AF_INET) continue;
            const auto* v4 = reinterpret_cast<const sockaddr_in*>(it->ifa_addr);
            char text[INET_ADDRSTRLEN] = {};
            // 127/8 is loopback and 0.0.0.0 unspecified: both are refused without the interface list.
            if (v4->sin_addr.s_addr == 0 || (ntohl(v4->sin_addr.s_addr) >> 24) == 127) continue;
            if (::inet_ntop(AF_INET, &v4->sin_addr, text, sizeof(text)) != nullptr) address = text;
        }
        ::freeifaddrs(list);
    }
    if (address.empty()) {
        WARN("no non-loopback IPv4 interface address on this host");
        return;
    }
    for (const char* bind : {"0.0.0.0", "::", ""}) {
        INFO("bind \"" << bind << "\" upstream " << address);
        CHECK(remote::self_loop_refusal(address, 6800, {{bind, 6800}}).has_value());
    }
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - the poll waits on the task clock and a disconnect ends it",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig(std::chrono::seconds(2));
    rig.connect();
    const int after_connect = rig.upstream.calls("temperature");
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(rig.clock.wait_for_woken_settled(kRendezvous));
    CHECK(rig.upstream.calls("temperature") == after_connect);  // half a period: no poll yet
    rig.poll(std::chrono::seconds(1));
    CHECK(rig.upstream.calls("temperature") == after_connect + 1);
    rig.driver->set_connected(false);
    CHECK(rig.clock.waiter_count() == 0);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a write racing a reconnect keeps the Connect's frame",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    // Issue #2446: the caller passes its NotConnected check, then holds while a Disconnect and a Connect run; its body
    // starts behind the Connect's join of the command slot, before the Connect has a frame.
    alpacacore::test::Latch caller;
    std::atomic<int> code{0};
    remote::seams_for_testing(*rig.driver).caller.set([&] { caller.block(); });
    std::thread writer([&] { code = alpacacore::test::worker_code_of([&] { rig.driver->set_average_period(0.0); }); });
    REQUIRE(caller.wait_entered());
    rig.driver->set_connected(false);

    // The Connect waits on the clock for the upstream's own connect, after it has joined the command slot.
    rig.upstream.set("connecting", "true");
    const auto waits = rig.clock.wait_count();
    const int temperature_calls = rig.upstream.calls("temperature");
    std::thread connect([&] { rig.driver->set_connected(true); });
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, kRendezvous));
    caller.release();
    writer.join();
    CHECK(code.load() == AlpacaError::NotConnected);  // refused in its body: nothing sent, nothing written
    rig.upstream.set("connecting", "false");
    rig.clock.advance(std::chrono::milliseconds(100));
    connect.join();
    REQUIRE(rig.driver->get_connected());
    // Decision 0010 rule 8: a connected driver holds the Connect's frame, sampled once (the probe and one sample only).
    CHECK(rig.driver->get_temperature() == 19.0);
    CHECK(rig.upstream.calls("temperature") == temperature_calls + 2);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a refused Refresh racing a reconnect keeps the new link",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    // Issue #2456: the Refresh body meets a refused connection and ends; a Disconnect and a Connect run before its
    // caller answers. The refusal belongs to the link it was sent on: it must not drop the new one, and the caller
    // answers NotConnected, never the bare DriverException.
    bool reconnected = false;
    remote::seams_for_testing(*rig.driver).command_done.set([&] {
        if (std::exchange(reconnected, true)) return;
        rig.driver->set_connected(false);
        rig.connect();
    });
    rig.http.refuse_next(1);
    require_alpaca_error([&] { rig.driver->refresh(); }, AlpacaError::NotConnected);
    REQUIRE(reconnected);
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_temperature() == 19.0);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - Connect fails when the upstream still reports Connected false",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (request.method == "GET" && request.url.find("/connected?") != std::string::npos) {
            return alpacacore::util::HttpResponse{
                200,
                R"({"Value":false,"ClientTransactionID":0,"ServerTransactionID":1,"ErrorNumber":0,"ErrorMessage":""})",
                {}};
        }
        return rig.upstream.answer(request);
    });
    const std::string text =
        alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(text == "Upstream 127.0.0.1:11111 device 0 still reports Connected false after Connect");
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.upstream.calls("disconnect") == 1);  // the forwarded Connect is taken back
}

// The upstream's own Platform 7 Connect is bounded at 30 s on the task clock, asked every 100 ms.
TEST_CASE("Remote Alpaca ObservingConditions Driver - Connect gives up on an upstream still connecting after 30 s",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.upstream.set("connecting", "true");
    rig.driver->connect();
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));
    rig.clock.advance(std::chrono::milliseconds(29900));
    REQUIRE(rig.clock.wait_for_woken_settled(kRendezvous));
    CHECK(rig.driver->get_connecting());
    rig.clock.advance(std::chrono::milliseconds(100));
    CHECK(alpacacore::test::wait_until([&] { return !rig.driver->get_connecting(); }));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_last_connect_error() == "Upstream 127.0.0.1:11111 device 0 was still connecting after 30 s");
    CHECK(rig.upstream.calls("disconnect") == 1);
}

TEST_CASE("Remote Alpaca ObservingConditions Driver - a state poll that cannot start fails the Connect",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    remote::seams_for_testing(*rig.driver).poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    const std::string text =
        alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(text == "Upstream 127.0.0.1:11111 device 0 state poll did not start");
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.upstream.calls("disconnect") == 1);
    CHECK_FALSE(rig.upstream.upstream_connected());
    // A poll thread again: the next Connect works.
    remote::seams_for_testing(*rig.driver).poll_spawn.set([](std::function<void()> body) {
        return std::thread(std::move(body));
    });
    rig.connect();
}

// Falsified by: remotealpaca_observingconditions_driver.cpp:165 the connected flag read as false (:66 zr: a Disconnect
// of a live link waits for the queued connect task) or as true (:66 nz: a Disconnect of a lost link tears the proxy
// down and clears the loss text).
TEST_CASE("Remote Alpaca ObservingConditions Driver - a Disconnect while a connect task is queued",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    auto& oc = *rig.driver;
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    SECTION("a live link is torn down at once") {
        oc.connect();
        REQUIRE(held.wait_entered());
        oc.set_connected(false);
        const bool connected_on_return = oc.get_connected();
        const int disconnects_on_return = rig.upstream.calls("disconnect");
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !oc.get_connecting(); }, kRendezvous));
        CHECK_FALSE(connected_on_return);
        CHECK(disconnects_on_return == 1);
        CHECK_FALSE(oc.get_connected());
        CHECK(rig.upstream.calls("connect") == 1);  // the queued connect consumed the Disconnect and stayed down
    }
    SECTION("a lost link keeps the reason it was lost") {
        rig.http.refuse_next(1);
        rig.poll();
        REQUIRE_FALSE(oc.get_link_fault().empty());
        oc.connect();
        REQUIRE(held.wait_entered());
        oc.set_connected(false);
        const std::string fault_on_return = oc.get_link_fault();
        const int disconnects_on_return = rig.upstream.calls("disconnect");
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !oc.get_connecting(); }, kRendezvous));
        CHECK(fault_on_return.find("connection refused") != std::string::npos);
        CHECK(disconnects_on_return == 0);
    }
}

// Falsified by: remotealpaca_observingconditions_driver.cpp:168 the connected flag read as true (a real Connect never
// consumes the Disconnect recorded against the queued connect task, and connects) or as false (a no-op Connect on a
// connected device eats the recorded Disconnect, which then never runs).
TEST_CASE(
    "Remote Alpaca ObservingConditions Driver - a Connect consumes the Disconnect recorded against a queued "
    "connect",
    "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    auto& oc = *rig.driver;
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    SECTION("a real Connect") {
        oc.connect();
        REQUIRE(held.wait_entered());
        oc.set_connected(false);  // nothing to tear down: recorded against the queued connect
        oc.set_connected(true);   // the newer Disconnect wins: this Connect is consumed
        const bool connected_on_return = oc.get_connected();
        const int connects_on_return = rig.upstream.calls("connect");
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !oc.get_connecting(); }, kRendezvous));
        CHECK_FALSE(connected_on_return);
        CHECK(connects_on_return == 0);
    }
    SECTION("a no-op Connect on a connected device leaves the Disconnect for the task tail") {
        rig.connect();
        oc.connect();
        REQUIRE(held.wait_entered());
        oc.disconnect();  // an async Disconnect against the in-flight connect: recorded, nothing torn down yet
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !oc.get_connecting(); }, kRendezvous));
        CHECK_FALSE(oc.get_connected());
        CHECK(rig.upstream.calls("disconnect") == 1);
    }
}

// Falsified by: upstream_proxy.h:107:89 and :110:87 (the whitespace trim predicate always true, so the spaces stay)
// and :304:22 (an empty upstream Name taken for a model, so the Description gets an empty Name appended).
TEST_CASE("Remote Alpaca ObservingConditions Driver - the upstream Name is trimmed and an empty one keeps the default",
          "[remotealpaca][observingconditions][unit]") {
    SECTION("spaces before the cut and at the end") {
        Rig rig;
        rig.upstream.set("name", "\"Boltwood , rev 3\"");
        rig.connect();
        CHECK(rig.driver->get_name() == "Remote Alpaca Boltwood");
    }
    SECTION("spaces at the start") {
        Rig rig;
        rig.upstream.set("name", "\"  Boltwood\"");
        rig.connect();
        CHECK(rig.driver->get_name() == "Remote Alpaca Boltwood");
    }
    SECTION("an empty Name") {
        Rig rig;
        rig.upstream.set("name", "\"\"");
        rig.connect();
        CHECK(rig.driver->get_name() == "Remote Alpaca ObservingConditions");
        CHECK(rig.driver->get_description() == "ASCOM Alpaca Simulator ObservingConditions");
    }
}

// Falsified by: upstream_proxy.h:346:36 (a Disconnect of a lost link leaves the forwarded Connect marked, so the next
// Disconnect tells the upstream) and :473:28 (forward_disconnect leaves it marked, so a second Disconnect does).
TEST_CASE("Remote Alpaca ObservingConditions Driver - a second Disconnect tells the upstream nothing",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    SECTION("a live link") {
        rig.driver->set_connected(false);
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 1);
    }
    SECTION("a lost link") {
        rig.http.refuse_next(1);
        rig.poll();
        REQUIRE_FALSE(rig.driver->get_connected());
        rig.driver->set_connected(false);
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 0);
    }
}

// Falsified by: upstream_proxy.h:269:9 (Connect no longer joins the previous poll). A loss a getter latched while the
// poll was paused leaves that poll parked on its tick; it must be gone before the Connect, or its next tick probes the
// upstream in the middle of it.
TEST_CASE("Remote Alpaca ObservingConditions Driver - a Connect after a getter-latched loss leaves no old poll running",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    auto& oc = *rig.driver;
    remote::set_poll_paused_for_testing(oc, true);
    rig.poll(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)oc.get_temperature(); }, AlpacaError::NotConnected);
    remote::set_poll_paused_for_testing(oc, false);
    rig.upstream.set("connecting", "true");
    const auto waits = rig.clock.wait_count();
    std::thread connect([&] { oc.set_connected(true); });
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, kRendezvous));
    const int probes = rig.upstream.calls("temperature");
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(rig.clock.wait_for_woken_settled(kRendezvous));
    CHECK(rig.upstream.calls("temperature") == probes);
    rig.upstream.set("connecting", "false");
    rig.clock.advance(std::chrono::milliseconds(100));
    connect.join();
    CHECK(oc.get_connected());
}

// Decision 0009 rule 3: the proxy (upstream_proxy.h, shared by every proxied device) stamps a loss once on its task
// clock, a second sight of the loss does not move the stamp, and the next Connect consumes it.
// Falsified by: upstream_proxy.h lose_link() delete the link_lost_at_.note(clock_.now()) call (no stamp at the loss),
// or connect() not consuming the stamp (the last case finds the second loss's stamp).
TEST_CASE(
    "Remote Alpaca ObservingConditions Driver - a lost link is stamped once on the task clock and the next Connect "
    "clears it",
    "[remotealpaca][observingconditions][unit][link]") {
    using remote::consume_link_lost_at_for_testing;
    Rig rig;
    rig.connect();
    CHECK_FALSE(consume_link_lost_at_for_testing(*rig.driver).has_value());  // a Connect stamps nothing

    rig.http.refuse_next(1);
    rig.poll();
    const auto lost_at = rig.clock.now();
    CHECK_FALSE(rig.driver->get_connected());
    rig.clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { (void)rig.driver->get_temperature(); }, AlpacaError::NotConnected);
    CHECK(consume_link_lost_at_for_testing(*rig.driver) == lost_at);  // the second sight did not move it

    rig.connect();
    rig.http.refuse_next(1);
    rig.poll();  // a second loss, stamped
    CHECK_FALSE(rig.driver->get_connected());
    rig.connect();
    CHECK_FALSE(consume_link_lost_at_for_testing(*rig.driver).has_value());  // the Connect consumed it
}

// Falsified by: remotealpaca_observingconditions_driver.cpp:330 the "any sensor" read's RemoteTransportError caught and
// dropped (Refresh answers success for a measurement the upstream never finished).
TEST_CASE("Remote Alpaca ObservingConditions Driver - a Refresh whose last-update read gets no reply keeps the frame",
          "[remotealpaca][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    std::atomic<bool> silent{true};
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (silent.load() && request.url.find("SensorName=&") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    const double before = rig.driver->get_temperature();
    rig.upstream.set_sensor("Temperature", before + 5.0);
    require_alpaca_error([&] { rig.driver->refresh(); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_temperature() == before);  // no part of the failed measurement is served
    CHECK(rig.driver->get_time_since_last_update("") == 1.5);
    CHECK(rig.driver->get_link_fault().empty());
    silent.store(false);
    rig.driver->refresh();
    CHECK(rig.driver->get_temperature() == before + 5.0);
}

#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
TEST_CASE("Remote Alpaca ObservingConditions Driver - the test seams refuse another vendor's driver",
          "[remotealpaca][observingconditions][unit][test-seams]") {
    auto other = alpacacore::vendor::primalucelab::create_primalucelab_ecco(0, "/dev/null");
    CHECK_THROWS_AS(alpacacore::vendor::remotealpaca::seams_for_testing(*other), std::bad_cast);
}
#endif
