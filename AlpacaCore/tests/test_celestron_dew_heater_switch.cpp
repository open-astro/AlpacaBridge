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

// Celestron Smart DewHeater Controller 2x Switch driver against a PTY fake of AUX devices 0xBB and 0x17. The
// driver runs on a FakeTaskClock, so a poll tick is an advance(), not a sleep.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_scan.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_switch_driver.h>
#include <alpacacore/version.h>
#include <termios.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_celestron_dew_heater.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakeCelestronDewHeater;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::vendor::celestron::consume_link_lost_at_for_testing;
using alpacacore::vendor::celestron::create_celestron_dew_heater_switch;
using namespace std::chrono_literals;

namespace {

constexpr auto kTick = 2100ms;  // longer than the 2 s poll period
constexpr auto kBound = 5000ms;

struct ExpectedSwitch {
    const char* name;
    bool writable;
    double min;
    double max;
    double step;
};

// The Global Constraints table.
constexpr std::array<ExpectedSwitch, 20> kTable{{
    {"Dew Heater 1 Power", true, 0, 100, 1},
    {"Dew Heater 1 Aggression", true, 0, 10, 1},
    {"Dew Heater 1 Mode", false, 0, 1, 1},
    {"Dew Heater 1 Output", false, 0, 120, 0.01},
    {"Dew Heater 1 Ring Temperature", false, -127, 150, 0.001},
    {"Dew Heater 2 Power", true, 0, 100, 1},
    {"Dew Heater 2 Aggression", true, 0, 10, 1},
    {"Dew Heater 2 Mode", false, 0, 1, 1},
    {"Dew Heater 2 Output", false, 0, 120, 0.01},
    {"Dew Heater 2 Ring Temperature", false, -127, 150, 0.001},
    {"12V Output", true, 0, 1, 1},
    {"Ambient Temperature", false, -127, 150, 0.001},
    {"Humidity", false, 0, 100, 1},
    {"Dew Point", false, -127, 150, 0.001},
    {"Input Voltage", false, 0, 20, 0.001},
    {"Input Current", false, 0, 10, 0.001},
    {"Dew Heater 1 Regulate", true, 0, 1, 1},
    {"Dew Heater 1 Dew Margin", true, 0, 10, 0.5},
    {"Dew Heater 2 Regulate", true, 0, 1, 1},
    {"Dew Heater 2 Dew Margin", true, 0, 10, 0.5},
}};

// The driver on a PTY fake and a fake clock, not yet connected.
struct DewRig : alpacacore::test::PolledRig<FakeCelestronDewHeater, alpacacore::SwitchDriver> {
    DewRig()
        : PolledRig({kTick, kBound}, [](FakeCelestronDewHeater& fake, FakeTaskClock& clock) {
              return create_celestron_dew_heater_switch(0, fake.slave_path(), clock);
          }) {}
};

// A controller behind a by-id style name, so a replugged controller (a new fake on a new pty) comes back under the
// name the driver was configured with.
struct DewLinkRig {
    FakeTaskClock clock;
    std::unique_ptr<FakeCelestronDewHeater> fake = std::make_unique<FakeCelestronDewHeater>();
    alpacacore::test::ReplugPort port{*fake};
    std::string node = fake->slave_path();
    std::unique_ptr<alpacacore::SwitchDriver> driver = create_celestron_dew_heater_switch(0, port.path.string(), clock);

    ~DewLinkRig() {
        try {
            if (driver) driver->set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }

    void replug() {
        fake = std::make_unique<FakeCelestronDewHeater>();
        REQUIRE(fake->ok());
        port.replug(*fake);
        node = fake->slave_path();
    }

    // Connected false, operations NotConnected, DeviceState empty, the port released.
    void check_lost() {
        CHECK_FALSE(driver->get_connected());
        CHECK(driver->get_device_state().empty());
        require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { driver->set_switch_value(0, 10); }, AlpacaError::NotConnected);
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
        CHECK_FALSE(driver->get_link_fault().empty());
    }
};

// The last request with this command, or an empty frame.
alpacacore::vendor::celestron::AuxFrame last_request(const FakeCelestronDewHeater& fake, std::uint8_t command) {
    const auto requests = fake.requests();
    for (auto it = requests.rbegin(); it != requests.rend(); ++it) {
        if (it->command == command) return *it;
    }
    return {};
}

}  // namespace

TEST_CASE("Celestron Dew Heater Switch Driver - Defaults", "[celestron][dewheater][switch][unit]") {
    auto driver = create_celestron_dew_heater_switch(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Switch);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);
    CHECK(driver->get_max_switch() == 20);
    CHECK(driver->get_device_state().empty());
}

TEST_CASE("Celestron Dew Heater Switch Driver - Device metadata", "[celestron][dewheater][switch][unit]") {
    auto driver = create_celestron_dew_heater_switch(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_name() == "Celestron Smart DewHeater Controller");
    CHECK(driver->get_description() == "Celestron Smart DewHeater Controller 2x (USB)");
    CHECK(driver->get_driver_info() == "AlpacaCore Celestron Smart DewHeater Controller Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "CELESTRON_DEWHEATER_3");
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("Celestron Dew Heater Switch Driver - Static table", "[celestron][dewheater][switch][unit]") {
    auto driver = create_celestron_dew_heater_switch(0, "/dev/ttyUSB0");

    for (int id = 0; id < 20; ++id) {
        INFO("switch " << id);
        const auto& expected = kTable[static_cast<std::size_t>(id)];
        CHECK(driver->get_switch_name(id) == expected.name);
        CHECK_FALSE(driver->get_switch_description(id).empty());
        CHECK(driver->get_can_write(id) == expected.writable);
        CHECK_FALSE(driver->get_can_async(id));
        CHECK(driver->get_min_switch_value(id) == expected.min);
        CHECK(driver->get_max_switch_value(id) == expected.max);
        CHECK(driver->get_switch_step(id) == expected.step);
    }
    for (int id : {-1, 20}) {
        INFO("switch " << id);
        require_alpaca_error([&] { (void)driver->get_switch_name(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_switch_description(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_can_write(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_can_async(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_min_switch_value(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_max_switch_value(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_switch_step(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_switch(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_switch_value(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_switch_value(id, 0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_switch_name(id, "x"); }, AlpacaError::InvalidValue);
    }
    // SetSwitchName follows util::PowerPortSwitchDriver: kept while disconnected.
    driver->set_switch_name(10, "Mount power");
    CHECK(driver->get_switch_name(10) == "Mount power");
}

TEST_CASE("Celestron Dew Heater Switch Driver - Validation order while disconnected",
          "[celestron][dewheater][switch][unit]") {
    auto driver = create_celestron_dew_heater_switch(0, "/dev/ttyUSB0");

    require_alpaca_error([&] { driver->set_switch_value(0, 101); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(0, std::numeric_limits<double>::quiet_NaN()); },
                         AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(0, std::numeric_limits<double>::infinity()); },
                         AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(0, 50); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_switch(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_state_change_complete(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_switch(0, true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_async(0, true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_async_value(0, 1); }, AlpacaError::NotConnected);
    // A read-only switch is refused for the connection first.
    require_alpaca_error([&] { driver->set_switch_value(3, 0); }, AlpacaError::NotConnected);
}

TEST_CASE("Celestron Dew Heater Switch Driver - Connect reads the live state", "[celestron][dewheater][switch][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    auto& d = rig.driver();
    CHECK(d.get_connected());
    CHECK(d.get_switch_value(0) == 100);
    CHECK(d.get_switch_value(1) == 3);
    CHECK(d.get_switch_value(2) == 1);
    CHECK(d.get_switch_value(3) == Catch::Approx(17.64));
    CHECK(d.get_switch_value(4) == Catch::Approx(47.73));
    CHECK(d.get_switch_value(5) == 0);
    CHECK(d.get_switch_value(6) == 1);
    CHECK(d.get_switch_value(7) == 1);
    CHECK(d.get_switch_value(8) == 0);
    require_alpaca_error([&] { (void)d.get_switch_value(9); }, AlpacaError::DriverException);  // no thermistor
    CHECK(d.get_switch_value(10) == 1);
    CHECK(d.get_switch_value(11) == Catch::Approx(23.123));
    CHECK(d.get_switch_value(12) == 75);
    CHECK(d.get_switch_value(13) == Catch::Approx(18.581));
    CHECK(d.get_switch_value(14) == Catch::Approx(11.669));
    CHECK(d.get_switch_value(15) == Catch::Approx(1.587));
    REQUIRE(d.get_device_firmware().has_value());
    CHECK(*d.get_device_firmware() == "1.1.1270");

    // Switch is "above Min".
    CHECK(d.get_switch(0));
    CHECK(d.get_switch(4));
    CHECK_FALSE(d.get_switch(5));
    require_alpaca_error([&] { (void)d.get_switch(9); }, AlpacaError::DriverException);
    for (int id = 0; id < 20; ++id) CHECK(d.get_state_change_complete(id));

    // DeviceState: three members per switch and the TimeStamp, values as doubles; switch 9 has no reading
    // and is left out.
    const auto state = d.get_device_state();
    CHECK(state.size() == 19 * 3 + 1);
    for (const auto& entry : state) {
        if (entry.name.starts_with("GetSwitchValue")) CHECK(std::holds_alternative<double>(entry.value));
    }
}

TEST_CASE("Celestron Dew Heater Switch Driver - No set commands during connect, poll or disconnect",
          "[celestron][dewheater][switch][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    rig.tick();
    rig.driver().set_connected(false);
    CHECK_FALSE(rig.driver().get_connected());

    CHECK(rig.fake().count(0x14) == 0);
    CHECK(rig.fake().count(0x16) == 0);
    CHECK(rig.fake().count(0x17) == 0);
    for (const auto& request : rig.fake().requests()) {
        INFO("command " << static_cast<int>(request.command));
        CHECK((request.command == 0xFE || request.command == 0x05 || request.command == 0x10 ||
               request.command == 0x11 || request.command == 0x12 || request.command == 0x18 ||
               request.command == 0x00));
        CHECK(request.source == 0x21);
    }
    // One poll: 0x12 [0], 0x12 [1], 0x11 [2], 0x18, 0x00.
    CHECK(rig.fake().count(0x18) >= 2);
}

TEST_CASE("Celestron Dew Heater Switch Driver - Identity refusals", "[celestron][dewheater][switch][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());

    SECTION("a CGX mount's USB port") {
        rig.fake().act_as_cgx(true);
        const auto message = alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
        CHECK(message.find("portPath") != std::string::npos);
        CHECK(message.find(rig.fake().slave_path()) != std::string::npos);
    }
    SECTION("the 4x model") {
        rig.fake().set_model(2);
        const auto message = alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
        CHECK(message.find("model 2") != std::string::npos);
        CHECK(message.find("portPath") != std::string::npos);
    }
    SECTION("four ports") {
        rig.fake().set_port_layout({0x01, 0x02, 0x11, 0x12});
        require_alpaca_error([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
    }
    SECTION("a power port where the second heater should be") {
        rig.fake().set_port_layout({0x01, 0x11, 0x02});
        require_alpaca_error([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
    }
    CHECK_FALSE(rig.driver().get_connected());
    CHECK_FALSE(rig.driver().get_device_firmware().has_value());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
    CHECK(rig.fake().count(0x14) + rig.fake().count(0x16) + rig.fake().count(0x17) == 0);
}

TEST_CASE("Celestron Dew Heater Switch Driver - Writes", "[celestron][dewheater][switch][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();

    SECTION("power sets manual at that level, published before any poll") {
        d.set_switch_value(0, 37);
        CHECK(last_request(fake, 0x17).destination == 0x17);
        CHECK(last_request(fake, 0x17).payload == Payload{0x00, 0x5e});
        CHECK(d.get_switch_value(0) == 37);
        CHECK(d.get_switch_value(2) == 0);
        rig.tick();
        CHECK(d.get_switch_value(0) == 37);
        CHECK(d.get_switch_value(2) == 0);
    }
    SECTION("power is quantized to its step") {
        d.set_switch_value(0, 50.4);
        CHECK(last_request(fake, 0x17).payload ==
              Payload{0x00, static_cast<std::uint8_t>(alpacacore::vendor::celestron::dew::level_from_percent(50))});
        CHECK(d.get_switch_value(0) == 50);
        rig.tick();
        CHECK(d.get_switch_value(0) == 50);
    }
    SECTION("aggression above 0 sets auto") {
        d.set_switch_value(0, 37);
        d.set_switch_value(1, 5);
        CHECK(last_request(fake, 0x16).payload == Payload{0x00, 0x05});
        CHECK(d.get_switch_value(1) == 5);
        CHECK(d.get_switch_value(2) == 1);
        rig.tick();
        CHECK(d.get_switch_value(1) == 5);
        CHECK(d.get_switch_value(2) == 1);
    }
    SECTION("aggression 0 sets auto 0 then manual 0") {
        const auto before = fake.requests().size();
        d.set_switch_value(1, 0);
        const auto requests = fake.requests();
        REQUIRE(requests.size() == before + 2);
        CHECK(requests[before].command == 0x16);
        CHECK(requests[before].payload == Payload{0x00, 0x00});
        CHECK(requests[before + 1].command == 0x17);
        CHECK(requests[before + 1].payload == Payload{0x00, 0x00});
        CHECK(d.get_switch_value(1) == 0);
        CHECK(d.get_switch_value(2) == 0);
        rig.tick();
        CHECK(d.get_switch_value(3) == 0);
        CHECK(d.get_switch_value(2) == 0);
        CHECK(d.get_switch_value(0) == 0);
    }
    SECTION("heater 2 writes address port index 1") {
        d.set_switch_value(5, 20);
        CHECK(last_request(fake, 0x17).payload ==
              Payload{0x01, static_cast<std::uint8_t>(alpacacore::vendor::celestron::dew::level_from_percent(20))});
        d.set_switch_value(6, 7);
        CHECK(last_request(fake, 0x16).payload == Payload{0x01, 0x07});
        CHECK(d.get_switch_value(0) == 100);  // heater 1 untouched
    }
    SECTION("12V off") {
        d.set_switch_value(10, 0);
        CHECK(last_request(fake, 0x14).payload == Payload{0x02, 0x00});
        CHECK(d.get_switch_value(10) == 0);
        CHECK_FALSE(d.get_switch(10));
        rig.tick();
        CHECK(d.get_switch_value(10) == 0);
        d.set_switch(10, true);
        CHECK(last_request(fake, 0x14).payload == Payload{0x02, 0x01});
        CHECK(d.get_switch_value(10) == 1);
    }
    SECTION("SetSwitch is Max or Min") {
        d.set_switch_value(0, 10);
        d.set_switch(0, true);
        CHECK(last_request(fake, 0x17).payload == Payload{0x00, 0xff});
        CHECK(d.get_switch_value(0) == 100);
        const auto before = fake.requests().size();
        d.set_switch(1, false);
        const auto requests = fake.requests();
        REQUIRE(requests.size() == before + 2);
        CHECK(requests[before].command == 0x16);
        CHECK(requests[before].payload == Payload{0x00, 0x00});
        CHECK(requests[before + 1].command == 0x17);
        CHECK(requests[before + 1].payload == Payload{0x00, 0x00});
    }
    SECTION("out-of-range and non-finite values are refused") {
        require_alpaca_error([&] { d.set_switch_value(1, 10.6); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { d.set_switch_value(0, -0.6); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { d.set_switch_value(10, 2); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { d.set_switch_value(0, std::numeric_limits<double>::quiet_NaN()); },
                             AlpacaError::InvalidValue);
        CHECK(fake.count(0x14) + fake.count(0x16) + fake.count(0x17) == 0);
    }
    SECTION("read-only switches refuse writes") {
        for (int id : {2, 3, 4, 7, 8, 9, 11, 12, 13, 14, 15}) {
            INFO("switch " << id);
            require_alpaca_error([&] { d.set_switch_value(id, 0); }, AlpacaError::NotImplemented);
            require_alpaca_error([&] { d.set_switch(id, false); }, AlpacaError::NotImplemented);
        }
        CHECK(fake.count(0x14) + fake.count(0x16) + fake.count(0x17) == 0);
    }
    SECTION("async writes are not implemented") {
        require_alpaca_error([&] { d.set_async(0, true); }, AlpacaError::NotImplemented);
        require_alpaca_error([&] { d.set_async_value(0, 10); }, AlpacaError::NotImplemented);
        require_alpaca_error([&] { d.set_async(3, true); }, AlpacaError::NotImplemented);
        CHECK(fake.count(0x14) + fake.count(0x16) + fake.count(0x17) == 0);
    }
}

TEST_CASE("Celestron Dew Heater Switch Driver - Power round-trip", "[celestron][dewheater][switch][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    for (int p = 0; p <= 100; ++p) {
        INFO("power " << p);
        rig.driver().set_switch_value(0, p);
        rig.tick();
        REQUIRE(rig.driver().get_switch_value(0) == p);
    }
}

TEST_CASE("Celestron Dew Heater Switch Driver - Shorted heater", "[celestron][dewheater][switch][fake]") {
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && message.find("shorted") != std::string_view::npos)
                warnings.fetch_add(1);
        });
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    CHECK(warnings.load() == 0);

    rig.fake().set_shorted(0, true);
    rig.tick();
    CHECK(rig.driver().get_switch_value(2) == 0);
    rig.tick(2);
    CHECK(warnings.load() == 1);

    rig.fake().set_shorted(0, false);
    rig.tick();
    CHECK(rig.driver().get_switch_value(2) == 1);
    rig.fake().set_shorted(0, true);
    rig.tick();
    CHECK(warnings.load() == 2);
}

// Falsified by: removing the std::lock_guard on command_mutex_ at the top of sample_frame() in
// celestron_dew_heater_switch_driver.cpp; the woken poll then sends its reads while the aggression-0 write is between
// its exchanges (here held at its "may still be heating" WARN, with command_mutex_ held and the wrapper's mutex free).
TEST_CASE("Celestron Dew Heater Switch Driver - the state poll waits while an aggression-0 write is between exchanges",
          "[celestron][dewheater][switch][fake]") {
    std::promise<void> reached_promise;
    auto reached = reached_promise.get_future();
    std::promise<void> release_promise;
    const auto release = release_promise.get_future().share();
    std::atomic<bool> held{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("may still be heating") != std::string_view::npos && !held.exchange(true)) {
                reached_promise.set_value();
                (void)release.wait_for(kBound);
            }
        });
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& fake = rig.fake();

    fake.drop_next_reply(0x17, 2);  // the manual-0 follow-up and its retry both go unanswered
    auto write = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { rig.driver().set_switch_value(1, 0); });
    });
    REQUIRE(reached.wait_for(kBound) == std::future_status::ready);
    const auto seen = fake.requests().size();
    const auto calls = rig.clock().now_calls();
    rig.clock().advance(kTick);
    REQUIRE(rig.clock().wait_for_now_calls(calls + 1, kBound));  // the poll has woken
    CHECK_FALSE(fake.wait_for_requests(seen + 1, 300ms));        // and waits on command_mutex_

    release_promise.set_value();
    REQUIRE(write.wait_for(kBound) == std::future_status::ready);
    CHECK(write.get() == AlpacaError::DriverException);
    REQUIRE(fake.wait_for_requests(seen + 1, kBound));  // then the poll runs
    CHECK(fake.requests()[seen].command == 0x12);
}

// Falsified by: the manual-0 follow-up of an aggression-0 write giving up on its first lost reply (the heater stays
// in auto 0, still heating), or retrying more than once.
TEST_CASE("Celestron Dew Heater Switch Driver - a lost manual-0 reply after auto 0 is retried once",
          "[celestron][dewheater][switch][fake]") {
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                           if (level == alpacacore::logging::LogLevel::Warn &&
                                               message.find("may still be heating") != std::string_view::npos)
                                               warnings.fetch_add(1);
                                       });
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& fake = rig.fake();

    SECTION("one lost reply: the retry turns the heater off") {
        fake.drop_next_reply(0x17, 1);
        rig.driver().set_switch_value(1, 0);
        CHECK(fake.count(0x16) == 1);
        CHECK(fake.count(0x17) == 2);
        CHECK(warnings.load() == 0);
        rig.tick();
        CHECK(rig.driver().get_switch_value(2) == 0);  // Manual
        CHECK(rig.driver().get_switch_value(0) == 0);
        CHECK(rig.driver().get_switch_value(3) == 0);  // 0 W
        CHECK(rig.driver().get_link_fault().empty());
    }
    SECTION("two lost replies: the write fails with a WARN and names the dew heater, not the CGX") {
        fake.drop_next_reply(0x17, 2);
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { rig.driver().set_switch_value(1, 0); }, &message) ==
              AlpacaError::DriverException);
        CHECK(fake.count(0x17) == 2);
        CHECK(warnings.load() == 1);
        CHECK(message.find("CGX") == std::string::npos);
        CHECK(message.find("Celestron dew heater") != std::string::npos);
    }
}

// Falsified by: connect_serial()'s transport error reaching the client unrewritten ("Celestron CGX USB: ...").
TEST_CASE("Celestron Dew Heater Switch Driver - a bad explicit port names the dew heater, not the CGX",
          "[celestron][dewheater][switch][unit]") {
    FakeTaskClock clock;
    auto driver = create_celestron_dew_heater_switch(0, "/dev/alpacacore-no-such-dew-heater", clock);
    std::string message;
    const int code = alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message);
    CHECK(code != 0);
    CHECK(message.find("CGX") == std::string::npos);
    CHECK(message.find("Celestron dew heater") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:208 deleting the text.replace() in dew_heater_message(), so a
// transport error that does not start with the prefix ("Celestron CGX USB is not connected") still names the mount.
// The racing-disconnect stress case reaches that line only by chance.
TEST_CASE("Celestron Dew Heater message - the transport name is replaced wherever it stands",
          "[celestron][dewheater][switch][unit]") {
    using alpacacore::vendor::celestron::detail::dew_heater_message;
    CHECK(dew_heater_message("Celestron CGX USB is not connected") == "Celestron dew heater is not connected");
    CHECK(dew_heater_message("Celestron CGX TCP is not connected") == "Celestron dew heater is not connected");
    CHECK(dew_heater_message("Celestron CGX AUX timeout must be between 1 and 5000 ms") ==
          "Celestron dew heater AUX timeout must be between 1 and 5000 ms");
    CHECK(dew_heater_message("lost Celestron CGX TCP mid-reply") == "lost Celestron dew heater mid-reply");
    CHECK(dew_heater_message("Celestron CGX USB and Celestron CGX TCP") ==
          "Celestron dew heater and Celestron dew heater");
    CHECK(dew_heater_message("no transport name here") == "no transport name here");
    // The prefix path, unchanged.
    CHECK(dew_heater_message("Celestron CGX USB: x") == "Celestron dew heater: x");
    CHECK(dew_heater_message("Celestron CGX TCP: x") == "Celestron dew heater: x");
}

// Falsified by: note_shorted() covering only the two heaters, or logging the 12 V short on every poll.
TEST_CASE("Celestron Dew Heater Switch Driver - a shorted 12V port is logged once per transition",
          "[celestron][dewheater][switch][fake]") {
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && message.find("12V output") != std::string_view::npos &&
                message.find("short") != std::string_view::npos)
                warnings.fetch_add(1);
        });
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    CHECK(warnings.load() == 0);

    rig.fake().set_shorted(2, true);
    rig.tick(3);
    CHECK(warnings.load() == 1);
    rig.fake().set_shorted(2, false);
    rig.tick();
    CHECK(warnings.load() == 1);
    rig.fake().set_shorted(2, true);
    rig.tick();
    CHECK(warnings.load() == 2);
}

TEST_CASE(
    "Celestron Dew Heater Switch Driver - a sensor that is not there raises and leaves DeviceState without its id",
    "[celestron][dewheater][switch][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_thermistor(1, true);
    std::set<int> missing;
    SECTION("no thermistor on heater 1") {
        rig.fake().set_thermistor(0, false);
        missing = {4};
    }
    SECTION("no ambient sensor: -50 C and 0 %") {
        rig.fake().set_ambient_absent(true);
        missing = {11, 12, 13};
    }
    SECTION("a real -50 C") { rig.fake().set_environment(-50.0, -60.0, 30); }
    SECTION("a real 0 % humidity") { rig.fake().set_environment(20.0, -45.0, 0); }
    SECTION("a dew point out of range") {
        rig.fake().set_environment(20.0, -200.0, 50);
        missing = {13};
    }
    REQUIRE(rig.connect());

    auto& d = rig.driver();
    const auto state = d.get_device_state();
    const auto listed = [&](const std::string& name) {
        return std::any_of(state.begin(), state.end(), [&](const auto& entry) { return entry.name == name; });
    };
    for (int id = 0; id < 20; ++id) {
        INFO("switch " << id);
        const bool absent = missing.count(id) != 0;
        if (absent) {
            require_alpaca_error([&] { (void)d.get_switch_value(id); }, AlpacaError::DriverException);
            require_alpaca_error([&] { (void)d.get_switch(id); }, AlpacaError::DriverException);
        } else {
            const double value = d.get_switch_value(id);
            CHECK(value >= d.get_min_switch_value(id));
            CHECK(value <= d.get_max_switch_value(id));
        }
        for (const char* member : {"GetSwitchValue", "GetSwitch", "StateChangeComplete"}) {
            CHECK(listed(member + std::to_string(id)) == !absent);
        }
    }
}

TEST_CASE("Celestron Dew Heater Switch Driver - a cable pulled during the state poll loses the link",
          "[celestron][dewheater][switch][fake][link-lost]") {
    DewLinkRig rig;
    REQUIRE(rig.fake->ok());
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));

    rig.fake->gate_next(0x18);
    rig.clock.advance(kTick);
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    rig.fake->sever_link();
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK(rig.clock.waiter_count() == 0);  // the poll ended in that tick
    rig.check_lost();
    CHECK(rig.driver->get_link_fault().find("Celestron dew heater serial link lost (") != std::string::npos);

    rig.driver->set_connected(false);
    CHECK(rig.driver->get_link_fault().empty());
}

TEST_CASE("Celestron Dew Heater Switch Driver - a cable pulled during a write fails it and nothing resends it",
          "[celestron][dewheater][switch][fake][link-lost]") {
    DewLinkRig rig;
    REQUIRE(rig.fake->ok());
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));

    rig.fake->gate_next(0x17);  // the write's reply never comes: the cable is pulled first
    auto write = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { rig.driver->set_switch_value(0, 37); });
    });
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    rig.fake->sever_link();
    REQUIRE(write.wait_for(kBound) == std::future_status::ready);
    CHECK(write.get() == AlpacaError::NotConnected);
    const int sent = rig.fake->count(0x17);
    rig.check_lost();

    rig.replug();
    rig.driver->set_connected(true);
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    alpacacore::test::tick(rig.clock, kTick, kBound);
    CHECK(rig.driver->get_connected());
    CHECK(sent == 1);                   // the write went out once, before the pull
    CHECK(rig.fake->count(0x17) == 0);  // and nothing sent it again after the reconnect
    CHECK(rig.driver->get_switch_value(0) == 100);
}

TEST_CASE("Celestron Dew Heater Switch Driver - a silent controller faults the link and a reply restores it",
          "[celestron][dewheater][switch][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    rig.fake().set_muted(true);
    rig.tick(3);
    CHECK(rig.driver().get_connected());
    CHECK_FALSE(rig.driver().get_link_fault().empty());
    const auto read =
        alpaca_error_message([&] { (void)rig.driver().get_switch_value(0); }, AlpacaError::DriverException);
    CHECK(read.find("Celestron dew heater communications compromised") != std::string::npos);
    CHECK(read.find("CGX") == std::string::npos);
    CHECK(rig.driver().get_link_fault().find("CGX") == std::string::npos);
    require_alpaca_error([&] { (void)rig.driver().get_switch(0); }, AlpacaError::DriverException);
    const int sets = rig.fake().count(0x17);
    const auto write =
        alpaca_error_message([&] { rig.driver().set_switch_value(0, 10); }, AlpacaError::DriverException);
    CHECK(write.find("communications compromised") != std::string::npos);
    CHECK(rig.fake().count(0x17) == sets);  // refused before the wire
    // Static metadata keeps answering.
    CHECK(rig.driver().get_switch_name(0) == "Dew Heater 1 Power");

    rig.fake().set_muted(false);
    rig.tick();
    CHECK(rig.driver().get_switch_value(0) == 100);
    CHECK(rig.driver().get_link_fault().empty());
}

TEST_CASE("Celestron Dew Heater Switch Driver - a fault past the link-loss bound drops Connected",
          "[celestron][dewheater][switch][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    rig.fake().set_muted(true);
    rig.tick(3);
    CHECK(rig.driver().get_connected());

    rig.clock().advance(31s);
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    CHECK_FALSE(rig.driver().get_connected());
    require_alpaca_error([&] { (void)rig.driver().get_switch_value(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver().set_switch_value(0, 10); }, AlpacaError::NotConnected);
    CHECK(rig.driver().get_device_state().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
    CHECK_FALSE(rig.driver().get_link_fault().empty());

    // No autonomous relink; the next Connect re-reads the controller.
    rig.fake().set_muted(false);
    rig.driver().set_connected(true);
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_switch_value(0) == 100);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp: delete the link_lost_at_.note(clock_.now()) call in
// release_lost_link() (no stamp at the loss), and the link_lost_at_.consume() call in set_connected()'s connect branch
// (the stamp outlives the relink).
TEST_CASE(
    "Celestron Dew Heater Switch Driver - a lost link is stamped once on the task clock and the next Connect clears it",
    "[celestron][dewheater][switch][fake][link-lost]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());  // a young link has no stamp

    const auto lose = [&] {
        rig.fake().set_muted(true);
        rig.tick(3);
        rig.clock().advance(31s);
        const auto lost_at = rig.clock().now();
        REQUIRE(rig.clock().wait_for_woken_settled(kBound));
        REQUIRE_FALSE(rig.driver().get_connected());
        return lost_at;
    };

    // The loss is stamped; the Connect that relinks consumes it.
    lose();
    rig.clock().advance(5s);
    rig.fake().set_muted(false);
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());

    // The first detection wins: time passing while lost does not move the stamp.
    const auto lost_at = lose();
    rig.clock().advance(5s);
    CHECK(consume_link_lost_at_for_testing(rig.driver()) == lost_at);
    CHECK_FALSE(consume_link_lost_at_for_testing(rig.driver()).has_value());
}

TEST_CASE("Celestron Dew Heater Switch Driver - a write acknowledged before disconnect reports NotConnected",
          "[celestron][dewheater][switch][fake]") {
    FakeCelestronDewHeater fake;
    FakeTaskClock clock;
    alpacacore::test::Latch acknowledged;
    auto driver = create_celestron_dew_heater_switch(0, fake.slave_path(), clock, [&] { acknowledged.block(); });
    REQUIRE(fake.ok());
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    auto write = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { driver->set_switch_value(0, 50); }); });
    REQUIRE(acknowledged.wait_entered());
    CHECK(fake.count(0x17) == 1);
    driver->set_connected(false);
    acknowledged.release();
    CHECK(write.get() == AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());
}

TEST_CASE("Celestron Dew Heater Switch Driver - EBADF on a write loses the link at once",
          "[celestron][dewheater][switch][fake][link-lost]") {
    DewLinkRig rig;
    REQUIRE(rig.fake->ok());
    const auto before = alpacacore::test::fds_open_on(rig.node);
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(rig.node));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&] { rig.driver->set_switch_value(10, 0); }, AlpacaError::NotConnected);
    rig.check_lost();
    CHECK(rig.driver->get_link_fault().find("(write: " + alpacacore::util::errno_string(EBADF) + ")") !=
          std::string::npos);
    rig.driver->set_connected(false);
    CHECK(rig.driver->get_link_fault().empty());
}

// Falsified by: celestron_dew_heater_switch_driver.cpp disconnect() joining the connect thread and tearing down
// before it returns (the held GET_VERSION read then delays it).
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect during a connect returns at once (#1757)",
          "[celestron][dewheater][switch][fake][issue1757]") {
    DewLinkRig rig;
    REQUIRE(rig.fake->ok());
    rig.fake->gate_next(0xFE);
    rig.driver->connect();
    REQUIRE(rig.driver->get_connecting());
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    std::promise<void> checked;
    std::thread opener([&rig, done = checked.get_future()] {
        (void)done.wait_for(alpacacore::test::ConnectHoldGate::kCap);
        rig.fake->release_gate();
    });
    const auto t0 = std::chrono::steady_clock::now();
    rig.driver->disconnect();
    const auto call = std::chrono::steady_clock::now() - t0;
    const bool connecting_on_return = rig.driver->get_connecting();
    checked.set_value();
    opener.join();
    CHECK(call < std::chrono::milliseconds(100));
    CHECK(connecting_on_return);
    CHECK(alpacacore::test::wait_until([&] { return !rig.driver->get_connecting(); }, kBound));
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("Celestron Dew Heater Switch Driver - Unsupported actions", "[celestron][dewheater][switch][unit]") {
    auto driver = create_celestron_dew_heater_switch(0, "/dev/ttyUSB0");

    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("x"));
    require_alpaca_error([&] { driver->action("x", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind("x", false); }, AlpacaError::MethodNotImplemented);
}

TEST_CASE("Celestron Dew Heater Switch Driver - destruction while connected releases the port",
          "[celestron][dewheater][switch][fake]") {
    FakeTaskClock clock;
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    auto driver = create_celestron_dew_heater_switch(0, fake.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    REQUIRE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));

    driver.reset();

    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    std::string error;
    auto link = alpacacore::util::SerialLink::open(
        fake.slave_path(), alpacacore::util::SerialClaimKind::Link, "another device", [](struct termios&) {}, &error);
    CHECK(link);
    CHECK(error.empty());
    CHECK(fake.count(0x14) + fake.count(0x16) + fake.count(0x17) == 0);
}

// --- Auto-detect ---

namespace {

namespace celestron = alpacacore::vendor::celestron;

// Clears the scan hooks when a case ends, pass or fail.
struct DewScanReset {
    ~DewScanReset() { celestron::set_celestron_dew_heater_scan_hooks_for_testing({}); }
};

// The paths the probe was called for, from every probe thread.
struct ProbeLog {
    mutable std::mutex mutex;
    std::vector<std::string> paths;

    void add(const std::string& path) {
        std::lock_guard<std::mutex> lock(mutex);
        paths.push_back(path);
    }
    bool saw(const std::string& path) const {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& p : paths) {
            if (p == path) return true;
        }
        return false;
    }
    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex);
        return paths.empty();
    }
};

std::string canonical(const std::string& path) { return std::filesystem::canonical(path).string(); }

// Three ports: a CGX mount's USB port and a controller, both named Celestron in by-id, and a real controller on a
// raw ttyACM3 whose sysfs vendor is a CH340's (1a86), so only the USB filter keeps it out of the scan.
struct DewScanTree {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeCelestronDewHeater cgx;
    FakeCelestronDewHeater real;
    FakeCelestronDewHeater unrelated;
    ProbeLog probes;
    DewScanReset reset;

    DewScanTree() {
        cgx.act_as_cgx(true);
        tree.add_by_id_link("usb-Celestron_USB__CGX_v1-if00", cgx.slave_path());
        tree.add_by_id_link("usb-Celestron_USB__CGX_v1-if00-port1", real.slave_path());
        // A serial number containing the controller's VID is not a Celestron by-id name.
        tree.add_by_id_link("usb-1a86_USB_Serial_15a2-if00-port0", unrelated.slave_path());
        tree.add_linked_port("ttyACM3", unrelated.slave_path(), "1a86", "", "USB Serial");
        celestron::CelestronDewHeaterScanHooks hooks;
        hooks.on_probe = [this](const std::string& path) { probes.add(path); };
        hooks.enumerate = [this] { return celestron::enumerate_celestron_dew_heater_ports(tree.roots()); };
        celestron::set_celestron_dew_heater_scan_hooks_for_testing(std::move(hooks));
    }
};

}  // namespace

// Falsified by: celestron_dew_heater_scan.cpp dropping the identity gate (the CGX port is listed), the USB filter on
// the raw pass (the 1a86 port is probed and listed) or the by-id pass (nothing is found).
TEST_CASE("Celestron Dew Heater scan - finds only the controller among Celestron ports and skips other vendors",
          "[celestron][dewheater][autodetect][fake]") {
    DewScanTree rig;
    REQUIRE(rig.cgx.ok());
    REQUIRE(rig.real.ok());
    REQUIRE(rig.unrelated.ok());

    std::atomic<int> found_lines{0};
    std::atomic<bool> wrong_tag{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info,
        [&](alpacacore::logging::LogLevel, std::string_view tag, std::string_view message) {
            if (message.starts_with("Found ")) {
                ++found_lines;
                if (tag != "Celestron dew heater") wrong_tag = true;
            }
        });
    const auto ports = celestron::enumerate_celestron_dew_heater_ports(rig.tree.roots());
    CHECK(found_lines.load() == 1);
    CHECK_FALSE(wrong_tag.load());
    REQUIRE(ports.size() == 1);
    CHECK(ports[0] == canonical(rig.real.slave_path()));
    CHECK(rig.probes.saw(canonical(rig.cgx.slave_path())));
    CHECK(rig.probes.saw(canonical(rig.real.slave_path())));
    CHECK_FALSE(rig.probes.saw(canonical(rig.unrelated.slave_path())));
    CHECK(rig.unrelated.requests().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.real.slave_path()));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.cgx.slave_path()));
}

// Falsified by: the probe sending anything but GET_VERSION and GET_MODEL to 0xBB (a CGX mount's port must see
// nothing else), or the fake recording only the frames it answers.
TEST_CASE("Celestron Dew Heater scan - the probe sends only GET_VERSION and GET_MODEL to 0xBB",
          "[celestron][dewheater][autodetect][fake]") {
    DewScanTree rig;
    REQUIRE(rig.cgx.ok());

    (void)celestron::enumerate_celestron_dew_heater_ports(rig.tree.roots());

    const auto cgx_requests = rig.cgx.requests();
    REQUIRE_FALSE(cgx_requests.empty());
    for (const auto& request : cgx_requests) {
        INFO("command " << static_cast<int>(request.command) << " to " << static_cast<int>(request.destination));
        CHECK(request.source == 0x21);
        CHECK(request.destination == 0xBB);
        CHECK((request.command == 0xFE || request.command == 0x05));
        CHECK(request.payload.empty());
    }
    for (const auto& request : rig.real.requests()) {
        CHECK(request.destination == 0xBB);
        CHECK((request.command == 0xFE || request.command == 0x05));
    }
    CHECK(rig.real.count(0xFE) == 1);
    CHECK(rig.real.count(0x05) == 1);
}

// Falsified by: the scan ignoring serial_candidate_use(), so it opens a port a connected CGX mount holds, or probes
// a port a connected dew heater holds instead of listing it.
TEST_CASE("Celestron Dew Heater scan - a port another device holds is skipped, a sibling's is listed unprobed",
          "[celestron][dewheater][autodetect][fake]") {
    DewScanTree rig;
    REQUIRE(rig.real.ok());

    SECTION("held by a CGX mount") {
        auto claim = alpacacore::util::SerialPortClaim::acquire(
            canonical(rig.cgx.slave_path()), alpacacore::util::SerialClaimKind::Link, "Celestron CGX mount");
        REQUIRE(claim.held());
        const auto ports = celestron::enumerate_celestron_dew_heater_ports(rig.tree.roots());
        REQUIRE(ports.size() == 1);
        CHECK(ports[0] == canonical(rig.real.slave_path()));
        CHECK_FALSE(rig.probes.saw(canonical(rig.cgx.slave_path())));
        CHECK(rig.cgx.requests().empty());
    }
    SECTION("held by a connected dew heater") {
        FakeTaskClock clock;
        auto holder = create_celestron_dew_heater_switch(1, rig.real.slave_path(), clock);
        REQUIRE(alpacacore::test::connect_and_park(*holder, clock, kBound));
        const int identity_requests = rig.real.count(0xFE);
        const auto ports = celestron::enumerate_celestron_dew_heater_ports(rig.tree.roots());
        REQUIRE(ports.size() == 1);
        CHECK(ports[0] == canonical(rig.real.slave_path()));
        CHECK_FALSE(rig.probes.saw(canonical(rig.real.slave_path())));
        CHECK(rig.real.count(0xFE) == identity_requests);
        holder->set_connected(false);
    }
}

// Falsified by: set_connected(true) keeping the Task 3 "set portPath" refusal for an empty or "auto" port.
TEST_CASE("Celestron Dew Heater Switch Driver - auto-detect connects to the controller the scan finds",
          "[celestron][dewheater][autodetect][fake]") {
    DewScanTree rig;
    REQUIRE(rig.real.ok());
    for (const char* path : {"", "auto"}) {
        INFO("port_path '" << path << "'");
        FakeTaskClock clock;
        auto driver = create_celestron_dew_heater_switch(0, path, clock);
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
        CHECK(driver->get_connected());
        CHECK(driver->get_switch_value(11) == Catch::Approx(23.123));
        CHECK(alpacacore::util::is_serial_port_in_use(canonical(rig.real.slave_path())));
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(canonical(rig.cgx.slave_path())));
        driver->set_connected(false);
    }
}

// Falsified by: a configured port running the scan before (or instead of) opening that port.
TEST_CASE("Celestron Dew Heater Switch Driver - an explicit portPath bypasses the scan",
          "[celestron][dewheater][autodetect][fake]") {
    DewScanTree rig;
    REQUIRE(rig.real.ok());
    FakeTaskClock clock;
    auto driver = create_celestron_dew_heater_switch(0, rig.real.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(driver->get_connected());
    CHECK(rig.probes.empty());
    CHECK(rig.cgx.requests().empty());
    driver->set_connected(false);
}

// Falsified by: an empty scan connecting anyway, or refusing with another error code or text.
TEST_CASE("Celestron Dew Heater Switch Driver - auto-detect with nothing found refuses NotConnected",
          "[celestron][dewheater][autodetect][unit]") {
    celestron::CelestronDewHeaterScanHooks hooks;
    hooks.enumerate = [] { return std::vector<std::string>{}; };
    celestron::set_celestron_dew_heater_scan_hooks_for_testing(std::move(hooks));
    DewScanReset reset;
    for (const char* path : {"", "auto"}) {
        INFO("port_path '" << path << "'");
        auto driver = create_celestron_dew_heater_switch(0, path);
        const auto message = alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
        CHECK(message == alpacacore::util::serial_auto_detect_failed_message("Celestron Smart DewHeater Controller"));
        CHECK(message.find("No Celestron Smart DewHeater Controller found") != std::string::npos);
        CHECK_FALSE(driver->get_connected());
    }
}

// Falsified by: the scan logging a 4x (model 2) below WARN, so its owner never sees why auto-detect found nothing.
TEST_CASE("Celestron Dew Heater scan - a 4x is passed over with a WARN", "[celestron][dewheater][autodetect][fake]") {
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("model 2 (4x); only the 2x is supported") != std::string_view::npos)
                warnings.fetch_add(1);
        });
    DewScanTree rig;
    REQUIRE(rig.real.ok());
    rig.real.set_model(2);

    const auto ports = celestron::enumerate_celestron_dew_heater_ports(rig.tree.roots());

    CHECK(ports.empty());
    CHECK(warnings.load() == 1);
}

TEST_CASE("Celestron Dew Heater scan - USB tokens", "[celestron][dewheater][autodetect][unit]") {
    CHECK(celestron::celestron_dew_heater_usb_tokens() == std::vector<std::string>{"15a2", "Celestron"});
}

TEST_CASE("Celestron catalog - a Manual dew heater with no port is refused from the API and warned about when saved",
          "[celestron][dewheater][catalog]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const DeviceKey key{"celestron", alpacacore::DeviceType::Switch};
    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", std::string{});
    const auto api = catalog.normalize(key, config, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "Serial port path is required when Connection is Manual");
    const auto saved = catalog.normalize(key, config, Source::Persisted);
    CHECK_FALSE(saved.rejection.has_value());
    REQUIRE(saved.warnings.size() == 1);
    CHECK(saved.warnings[0] ==
          "Connection is Manual but no serial port path is set; set portPath or choose Auto-detect");
}

// Falsified by: the factory building a saved Manual entry with no port as auto-detect (the scan runs), or its
// connect refusing with another code or without naming portPath.
TEST_CASE("Celestron catalog - a saved Manual dew heater with no port refuses Connect without scanning",
          "[celestron][dewheater][catalog]") {
    using namespace alpacacore::catalog;
    std::atomic<int> scans{0};
    ProbeLog probes;
    celestron::CelestronDewHeaterScanHooks hooks;
    hooks.on_probe = [&](const std::string& path) { probes.add(path); };
    hooks.enumerate = [&] {
        scans.fetch_add(1);
        return std::vector<std::string>{};
    };
    celestron::set_celestron_dew_heater_scan_hooks_for_testing(std::move(hooks));
    DewScanReset reset;

    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    const DeviceKey key{"celestron", alpacacore::DeviceType::Switch};
    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", std::string{});
    const auto saved = catalog.normalize(key, config, Source::Persisted);
    REQUIRE_FALSE(saved.rejection.has_value());
    auto driver = catalog.create(key, saved.config, 0);
    REQUIRE(driver);
    const auto message = alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(message == "Connection is Manual but no serial port path is set; set portPath or choose Auto-detect");
    CHECK(message.find("portPath") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(scans.load() == 0);
    CHECK(probes.empty());
}

// Falsified by: a Manual driver treating an "auto" (or empty) port as auto-detect, or trying to open it.
TEST_CASE("Celestron Dew Heater Switch Driver - Manual with an empty or auto port refuses Connect without scanning",
          "[celestron][dewheater][autodetect][unit]") {
    std::atomic<int> scans{0};
    ProbeLog probes;
    celestron::CelestronDewHeaterScanHooks hooks;
    hooks.on_probe = [&](const std::string& path) { probes.add(path); };
    hooks.enumerate = [&] {
        scans.fetch_add(1);
        return std::vector<std::string>{};
    };
    celestron::set_celestron_dew_heater_scan_hooks_for_testing(std::move(hooks));
    DewScanReset reset;
    for (const char* path : {"", "auto"}) {
        INFO("port_path '" << path << "'");
        auto driver = create_celestron_dew_heater_switch(0, path, celestron::CelestronDewHeaterConnection::Manual);
        const auto message = alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
        CHECK(message == "Connection is Manual but no serial port path is set; set portPath or choose Auto-detect");
        CHECK_FALSE(driver->get_connected());
    }
    CHECK(scans.load() == 0);
    CHECK(probes.empty());
}

TEST_CASE("Celestron Dew Heater scan - a corrupt bus frame cannot hide a valid identity",
          "[celestron][dewheater][autodetect][fake]") {
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    fake.gate_next(0xfe);
    celestron::CelestronDewHeaterInfo info;
    auto probe = std::async(std::launch::async,
                            [&] { return celestron::probe_celestron_dew_heater_port(fake.slave_path(), info); });
    REQUIRE(fake.wait_gate_reached(kBound));
    // A length below the shortest AUX frame, followed by a complete frame with a bad checksum.
    CHECK(fake.send_bus_bytes({0x3b, 0x00, 0x3b, 0x03, 0xbb, 0x21, 0xfe, 0xff}));
    fake.release_gate();
    REQUIRE(probe.get());
    CHECK(info.model == 1);
    CHECK(info.firmware == "1.1.1270");
}

// #3371: the 300 ms of one exchange is over before the first read (a busy host): the probe ends without a read.
// Falsified by: celestron_dew_heater_scan.cpp probe_exchange() dropping `if (remaining.count() <= 0)` (the probe reads
// the reply that waits on the port and lists the controller after its deadline).
TEST_CASE("Celestron Dew Heater scan - a probe past its reply deadline reads nothing and finds no controller",
          "[celestron][dewheater][autodetect][fake]") {
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    int clock_reads = 0;
    celestron::CelestronDewHeaterScanHooks hooks;
    // The first read of the clock sets the deadline. At the second one the request is answered and the deadline is now.
    hooks.now = [&] {
        if (++clock_reads == 2) REQUIRE(alpacacore::test::wait_until([&] { return !fake.requests().empty(); }, kBound));
        return std::chrono::steady_clock::time_point{} + std::chrono::milliseconds(300) * (clock_reads - 1);
    };
    celestron::set_celestron_dew_heater_scan_hooks_for_testing(std::move(hooks));
    DewScanReset reset;
    celestron::CelestronDewHeaterInfo info;
    CHECK_FALSE(celestron::probe_celestron_dew_heater_port(fake.slave_path(), info));
    CHECK(clock_reads == 2);
    CHECK(fake.requests().size() == 1);
}

TEST_CASE("Celestron Dew Heater scan - identity failures release the port",
          "[celestron][dewheater][autodetect][fake]") {
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    celestron::CelestronDewHeaterInfo info;
    SECTION("the serial path does not exist") {
        CHECK_FALSE(celestron::probe_celestron_dew_heater_port(fake.slave_path() + "-missing", info));
    }
    SECTION("GET_VERSION cannot be written") {
        auto& syscall = alpacacore::util::tty_write_syscall_for_testing();
        const auto saved = syscall.exchange([](int, const void*, std::size_t) -> ssize_t {
            errno = EIO;
            return -1;
        });
        struct Restore {
            alpacacore::util::TtyWriteFn saved;
            ~Restore() { alpacacore::util::tty_write_syscall_for_testing().store(saved); }
        } restore{saved};
        CHECK_FALSE(celestron::probe_celestron_dew_heater_port(fake.slave_path(), info));
        CHECK(fake.requests().empty());
    }
    SECTION("unknown model") {
        std::string diagnostic;
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Debug,
            [&](alpacacore::logging::LogLevel, std::string_view message) { diagnostic = message; });
        fake.set_model(13);
        CHECK_FALSE(celestron::probe_celestron_dew_heater_port(fake.slave_path(), info));
        CHECK(diagnostic.find("model 13") != std::string::npos);
    }
    SECTION("short firmware still identifies the 2x") {
        fake.truncate_next_reply(0xfe, 1);
        REQUIRE(celestron::probe_celestron_dew_heater_port(fake.slave_path(), info));
        CHECK(info.firmware.empty());
        CHECK(info.model == 1);
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("Celestron Dew Heater scan - an unaliased raw controller is listed once",
          "[celestron][dewheater][autodetect][fake]") {
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    alpacacore::test::FakeUsbSerialTree tree;
    SECTION("native CDC") { tree.add_linked_port("ttyACM2", fake.slave_path(), "15a2", "Celestron", "Dew heater"); }
    SECTION("usbserial without a by-id link") {
        tree.add_linked_port("ttyUSB12", fake.slave_path(), "15a2", "", "Dew heater");
    }
    const auto ports = celestron::scan_celestron_dew_heater_ports(tree.roots());
    REQUIRE(ports.size() == 1);
    CHECK(ports.front() == canonical(fake.slave_path()));
}

TEST_CASE("Celestron Dew Heater Switch Driver - connect distinguishes missing firmware and state or layout failures",
          "[celestron][dewheater][switch][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    SECTION("an asynchronous refusal exposes the opening error") {
        rig.fake().set_model(13);
        rig.driver().connect();
        REQUIRE(alpacacore::test::wait_connect_task_done(rig.driver(), kBound));
        CHECK(rig.driver().get_last_connect_error().find("model 13") != std::string::npos);
        CHECK(rig.driver().get_connecting_error().find("model 13") != std::string::npos);
    }
    SECTION("short firmware is unknown but the live frame is valid") {
        rig.fake().truncate_next_reply(0xfe, 1);
        REQUIRE(rig.connect());
        CHECK_FALSE(rig.driver().get_device_firmware().has_value());
        CHECK(rig.driver().get_switch_value(11) == Catch::Approx(23.123));
    }
    SECTION("one short state reply recovers on the second initial poll") {
        rig.fake().truncate_next_reply(0x12, 1);
        REQUIRE(rig.connect());
        CHECK(rig.fake().count(0x12) == 3);
        CHECK(rig.driver().get_switch_value(11) == Catch::Approx(23.123));
    }
    SECTION("both first state polls go unanswered") {
        rig.fake().drop_next_reply(0x12, 2);
        CHECK(alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::DriverException)
                  .find("first state poll") != std::string::npos);
        CHECK_FALSE(rig.driver().get_connected());
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
    }
    SECTION("the port layout query is silent") {
        rig.fake().drop_next_reply(0x11);
        CHECK(alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected)
                  .find("no answer") != std::string::npos);
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
    }
    SECTION("the cable is removed during layout or first sample") {
        const auto command = GENERATE(0x10, 0x12);
        rig.fake().gate_next(command);
        auto connect = std::async(std::launch::async, [&] {
            return alpacacore::test::worker_code_of([&] { rig.driver().set_connected(true); });
        });
        REQUIRE(rig.fake().wait_gate_reached(kBound));
        rig.fake().sever_link();
        CHECK(connect.get() == AlpacaError::NotConnected);
        CHECK_FALSE(rig.driver().get_connected());
    }
}

TEST_CASE("Celestron Dew Heater Switch Driver - auto detect reports a held controller when all are busy",
          "[celestron][dewheater][switch][fake]") {
    DewScanReset reset;
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    celestron::CelestronDewHeaterScanHooks hooks;
    hooks.enumerate = [&] { return std::vector<std::string>{fake.slave_path()}; };
    celestron::set_celestron_dew_heater_scan_hooks_for_testing(std::move(hooks));
    auto first = create_celestron_dew_heater_switch(0, fake.slave_path());
    first->set_connected(true);
    auto other = create_celestron_dew_heater_switch(1, "auto");
    const auto message = alpaca_error_message([&] { other->set_connected(true); }, AlpacaError::InvalidOperation);
    CHECK(message.find("Celestron dew heater") != std::string::npos);
    CHECK(first->get_connected());
}

TEST_CASE("Celestron Dew Heater Switch Driver - link loss during the manual power-off is never retried",
          "[celestron][dewheater][switch][fake]") {
    DewLinkRig rig;
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("may still be heating") != std::string_view::npos)
                                               ++warnings;
                                       });
    rig.fake->gate_next(0x17);
    auto off = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { rig.driver->set_switch_value(1, 0); });
    });
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    rig.fake->sever_link();
    CHECK(off.get() == AlpacaError::NotConnected);
    CHECK(rig.fake->count(0x16) == 1);
    CHECK(rig.fake->count(0x17) == 1);
    CHECK(warnings.load() == 1);
}

TEST_CASE("Celestron Dew Heater Switch Driver - a failing diagnostic sink cannot keep the port open",
          "[celestron][dewheater][switch][fake]") {
    DewLinkRig rig;
    SECTION("failure to report disconnect in the destructor is contained") {
        REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));
        alpacacore::test::ThrowingLogSink sink(alpacacore::test::ThrowingLogSink::Kind::StdException);
        rig.driver.reset();
        CHECK(sink.thrown() == 1);
        const auto messages = sink.messages();
        REQUIRE(messages.size() == 1);
        CHECK(messages.front().find("Error during dew heater destruction") != std::string::npos);
    }
    SECTION("a nonstandard exception during the first poll releases the link") {
        rig.fake->set_shorted(0, true);
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                           [](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.find("is shorted") != std::string_view::npos) throw 3135;
                                           });
        REQUIRE_THROWS_AS(rig.driver->set_connected(true), int);
        CHECK_FALSE(rig.driver->get_connected());
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.node));
}

// --- Regulate and Dew Margin ---

namespace {

constexpr const char* kRegulateDescription =
    "AlpacaBridge regulation: holds the ring Dew Margin above the dew point (needs the ring thermistor; without one it "
    "keeps its previous setting)";
constexpr const char* kMarginDescription = "Regulate target (°C above dew point, 0-10)";

// The set commands (0x14, 0x16, 0x17) the fake received, in order.
std::vector<alpacacore::vendor::celestron::AuxFrame> set_requests(const FakeCelestronDewHeater& fake) {
    std::vector<alpacacore::vendor::celestron::AuxFrame> sets;
    for (const auto& request : fake.requests()) {
        if (request.command == 0x14 || request.command == 0x16 || request.command == 0x17) sets.push_back(request);
    }
    return sets;
}

std::uint8_t level(int percent) {
    return static_cast<std::uint8_t>(alpacacore::vendor::celestron::dew::level_from_percent(percent));
}

}  // namespace

// Falsified by: celestron_dew_heater_switch_driver.cpp:146 kPowerDescription reverted to the merged "Dew heater 1
// power" text.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate and Dew Margin switches and the reworded descriptions",
          "[celestron][dewheater][regulate][unit]") {
    auto driver = create_celestron_dew_heater_switch(0, "/dev/ttyUSB0");

    for (int heater = 0; heater < 2; ++heater) {
        INFO("heater " << heater + 1);
        const int regulate = 16 + 2 * heater;
        const int margin = 17 + 2 * heater;
        CHECK(driver->get_switch_name(regulate) == "Dew Heater " + std::to_string(heater + 1) + " Regulate");
        CHECK(driver->get_switch_description(regulate) == kRegulateDescription);
        CHECK(driver->get_can_write(regulate));
        CHECK(driver->get_min_switch_value(regulate) == 0);
        CHECK(driver->get_max_switch_value(regulate) == 1);
        CHECK(driver->get_switch_step(regulate) == 1);
        CHECK(driver->get_switch_name(margin) == "Dew Heater " + std::to_string(heater + 1) + " Dew Margin");
        CHECK(driver->get_switch_description(margin) == kMarginDescription);
        CHECK(driver->get_can_write(margin));
        CHECK(driver->get_min_switch_value(margin) == 0);
        CHECK(driver->get_max_switch_value(margin) == 10);
        CHECK(driver->get_switch_step(margin) == 0.5);

        const int base = 5 * heater;
        CHECK(driver->get_switch_description(base) ==
              "Manual power (%); while regulating, sets the Manual level to return to");
        CHECK(driver->get_switch_description(base + 1) ==
              "Celestron Auto aggression (1-10, 0 = off); a write turns Regulate off");
        CHECK(driver->get_switch_description(base + 3) == "Power draw now (W, read-only)");
    }
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:460 the range check moved after the served_frame() connection
// check.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate and Dew Margin validate id, finite, range, then connection",
          "[celestron][dewheater][regulate][unit]") {
    auto driver = create_celestron_dew_heater_switch(0, "/dev/ttyUSB0");

    require_alpaca_error([&] { driver->set_switch_value(20, 1); }, AlpacaError::InvalidValue);
    for (int id : {16, 17, 18, 19}) {
        INFO("switch " << id);
        require_alpaca_error([&] { driver->set_switch_value(id, std::numeric_limits<double>::quiet_NaN()); },
                             AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_switch_value(id, -0.1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_switch_value(id, 1); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)driver->get_switch_value(id); }, AlpacaError::NotConnected);
    }
    require_alpaca_error([&] { driver->set_switch_value(17, 10.5); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(19, 10.5); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(16, 1.6); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(17, 10); }, AlpacaError::NotConnected);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:745 deleting the Auto branch, so an Auto restore goes back as
// Manual power.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate on captures the setting and off restores it",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    CHECK(d.get_switch_value(16) == 0);
    CHECK(d.get_switch_value(18) == 0);
    CHECK(d.get_switch_value(17) == 3.0);
    CHECK(d.get_switch_value(19) == 3.0);

    SECTION("on then off in Auto 3 sends the Auto 3 back") {
        d.set_switch_value(16, 1);
        CHECK(set_requests(fake).empty());
        CHECK(d.get_switch_value(16) == 1);
        CHECK(d.get_switch(16));
        CHECK(d.get_switch_value(18) == 0);
        d.set_switch_value(16, 0);
        const auto sets = set_requests(fake);
        REQUIRE(sets.size() == 1);
        CHECK(sets[0].command == 0x16);
        CHECK(sets[0].payload == Payload{0x00, 0x03});
        CHECK(d.get_switch_value(16) == 0);
        CHECK_FALSE(d.get_switch(16));
        CHECK(d.get_switch_value(1) == 3);
        CHECK(d.get_switch_value(2) == 1);
    }
    SECTION("off while already off sends nothing") {
        const auto before = fake.requests().size();
        d.set_switch_value(16, 0);
        d.set_switch(18, false);
        CHECK(fake.requests().size() == before);
        CHECK(d.get_switch_value(16) == 0);
    }
    SECTION("on while already on keeps the first capture") {
        d.set_switch_value(16, 1);
        d.set_switch_value(0, 40);  // the restore becomes Manual 40
        d.set_switch(16, true);     // already on: no new capture
        CHECK(set_requests(fake).empty());
        d.set_switch_value(16, 0);
        const auto sets = set_requests(fake);
        REQUIRE(sets.size() == 1);
        CHECK(sets[0].command == 0x17);
        CHECK(sets[0].payload == Payload{0x00, level(40)});
    }
    SECTION("a Manual setting is restored as that level") {
        d.set_switch_value(0, 30);
        rig.tick();
        const auto before = set_requests(fake).size();
        d.set_switch_value(16, 1);
        CHECK(d.get_switch_value(0) == 30);
        d.set_switch_value(16, 0);
        const auto sets = set_requests(fake);
        REQUIRE(sets.size() == before + 1);
        CHECK(sets.back().command == 0x17);
        CHECK(sets.back().payload == Payload{0x00, level(30)});
        CHECK(d.get_switch_value(0) == 30);
        CHECK(d.get_switch_value(2) == 0);
    }
    SECTION("heater 2 restores on port index 1") {
        d.set_switch_value(18, 1);
        d.set_switch_value(18, 0);
        const auto sets = set_requests(fake);
        REQUIRE(sets.size() == 1);
        CHECK(sets[0].command == 0x16);
        CHECK(sets[0].payload == Payload{0x01, 0x01});
        CHECK(d.get_switch_value(16) == 0);
    }
    SECTION("Regulate and Dew Margin reads send nothing") {
        d.set_switch_value(16, 1);
        const auto before = fake.requests().size();
        for (int id : {16, 17, 18, 19}) (void)d.get_switch_value(id);
        (void)d.get_device_state();
        CHECK(fake.requests().size() == before);
    }
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:473 passing std::lround(quantised) to set_margin(), dropping the
// half step.
TEST_CASE("Celestron Dew Heater Switch Driver - Dew Margin is quantized to 0.5 and sends nothing",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    d.set_switch_value(17, 2.7);
    CHECK(d.get_switch_value(17) == 2.5);
    d.set_switch_value(19, 7.8);
    CHECK(d.get_switch_value(19) == 8.0);
    CHECK(d.get_switch_value(17) == 2.5);
    d.set_switch(17, true);
    CHECK(d.get_switch_value(17) == 10);
    d.set_switch(19, false);
    CHECK(d.get_switch_value(19) == 0);
    CHECK_FALSE(d.get_switch(19));
    rig.tick();
    CHECK(d.get_switch_value(17) == 10);
    CHECK(set_requests(rig.fake()).empty());
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:811 deleting the Power override, so Power reads the live frame
// while regulating.
TEST_CASE("Celestron Dew Heater Switch Driver - Power while regulating sets the level to return to",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();

    d.set_switch_value(16, 1);
    d.set_switch_value(0, 40);
    CHECK(set_requests(fake).empty());
    CHECK(d.get_switch_value(0) == 40);
    rig.tick();  // the regulator sends level 0 (ring 47.7 C, target 21.6 C)
    rig.tick();
    CHECK(d.get_switch_value(0) == 40);  // the controller runs at 0 %
    CHECK(d.get_switch_value(16) == 1);

    d.set_switch_value(16, 0);
    const auto sets = set_requests(fake);
    REQUIRE(sets.size() == 2);
    CHECK(sets[0].payload == Payload{0x00, 0x00});
    CHECK(sets[1].command == 0x17);
    CHECK(sets[1].payload == Payload{0x00, level(40)});
    CHECK(d.get_switch_value(0) == 40);
    CHECK(d.get_switch_value(2) == 0);
    rig.tick();
    CHECK(d.get_switch_value(0) == 40);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:648 deleting the clear of regulate, so Regulate stays on after
// an answered Aggression write.
TEST_CASE("Celestron Dew Heater Switch Driver - Aggression while regulating turns Regulate off without a fallback",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();

    d.set_switch_value(16, 1);
    d.set_switch_value(0, 40);
    d.set_switch_value(1, 5);
    const auto sets = set_requests(fake);
    REQUIRE(sets.size() == 1);
    CHECK(sets[0].command == 0x16);
    CHECK(sets[0].payload == Payload{0x00, 0x05});
    CHECK(d.get_switch_value(16) == 0);
    CHECK(d.get_switch_value(1) == 5);
    CHECK(d.get_switch_value(2) == 1);
    CHECK(d.get_switch_value(0) == 100);  // the override ended with Regulate

    d.set_switch_value(16, 0);  // already off
    CHECK(set_requests(fake).size() == 1);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:698 returning early when the served ring_c is -127 (no
// thermistor).
TEST_CASE("Celestron Dew Heater Switch Driver - a heater without a thermistor accepts Regulate",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    require_alpaca_error([&] { (void)rig.driver().get_switch_value(9); }, AlpacaError::DriverException);

    rig.driver().set_switch_value(18, 1);
    CHECK(rig.driver().get_switch_value(18) == 1);
    rig.tick(3);
    CHECK(rig.driver().get_switch_value(18) == 1);
    // No ring reading: the poll falls back to the captured Auto 1 once and regulates nothing.
    const auto sets = set_requests(rig.fake());
    REQUIRE(sets.size() == 1);
    CHECK(sets[0].command == 0x16);
    CHECK(sets[0].payload == std::vector<std::uint8_t>{0x01, 0x01});
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:318 deleting reset_regulation() from the connect path.
TEST_CASE("Celestron Dew Heater Switch Driver - a connect resets Regulate and Dew Margin",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(16, 1);
    d.set_switch_value(0, 40);
    d.set_switch_value(19, 6);

    d.set_connected(false);
    require_alpaca_error([&] { (void)d.get_switch_value(16); }, AlpacaError::NotConnected);
    REQUIRE(rig.connect());
    CHECK(d.get_switch_value(16) == 0);
    CHECK(d.get_switch_value(19) == 3.0);
    CHECK(d.get_switch_value(0) == 40);  // the Disconnect fell back to the Manual 40 set while regulating
    const auto before = rig.fake().requests().size();
    d.set_switch_value(16, 0);  // off, so nothing to restore
    CHECK(rig.fake().requests().size() == before);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:636 treating regulation.regulate as always true, so Power is
// never sent and the sequence changes.
TEST_CASE("Celestron Dew Heater Switch Driver - a client that never writes Regulate sees the merged request sequence",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    rig.tick();
    rig.driver().set_switch_value(0, 37);
    rig.driver().set_switch_value(1, 5);
    rig.driver().set_switch_value(10, 0);
    rig.driver().set_connected(false);

    struct Expected {
        std::uint8_t destination;
        std::uint8_t command;
        Payload payload;
    };
    const std::vector<Expected> poll{
        {0x17, 0x12, {0x00}}, {0x17, 0x12, {0x01}}, {0x17, 0x11, {0x02}}, {0x17, 0x18, {}}, {0x17, 0x00, {}}};
    std::vector<Expected> expected{{0xBB, 0xFE, {}},     {0xBB, 0x05, {}},     {0x17, 0x10, {}},
                                   {0x17, 0x11, {0x00}}, {0x17, 0x11, {0x01}}, {0x17, 0x11, {0x02}}};
    expected.insert(expected.end(), poll.begin(), poll.end());
    expected.insert(expected.end(), poll.begin(), poll.end());
    expected.push_back({0x17, 0x17, {0x00, level(37)}});
    expected.push_back({0x17, 0x16, {0x00, 0x05}});
    expected.push_back({0x17, 0x14, {0x02, 0x00}});

    const auto requests = rig.fake().requests();
    REQUIRE(requests.size() == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        INFO("request " << i);
        CHECK(requests[i].source == 0x21);
        CHECK(requests[i].destination == expected[i].destination);
        CHECK(requests[i].command == expected[i].command);
        CHECK(requests[i].payload == expected[i].payload);
    }
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:728 moving regulation.regulate = false above the
// fall_back_locked() try, so a failed fallback leaves Regulate off.
TEST_CASE("Celestron Dew Heater Switch Driver - a Regulate off whose fallback fails keeps Regulate on",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();

    SECTION("an Auto restore") {
        d.set_switch_value(16, 1);
        fake.drop_next_reply(0x16);
        require_alpaca_error([&] { d.set_switch_value(16, 0); }, AlpacaError::DriverException);
        CHECK(d.get_switch_value(16) == 1);
        d.set_switch_value(16, 0);  // the restore is still captured
        const auto sets = set_requests(fake);
        REQUIRE(sets.size() == 2);
        CHECK(sets[1].command == 0x16);
        CHECK(sets[1].payload == Payload{0x00, 0x03});
        CHECK(d.get_switch_value(16) == 0);
    }
    SECTION("a Manual restore") {
        d.set_switch_value(16, 1);
        d.set_switch_value(0, 40);
        fake.drop_next_reply(0x17);
        require_alpaca_error([&] { d.set_switch_value(16, 0); }, AlpacaError::DriverException);
        CHECK(d.get_switch_value(16) == 1);
        CHECK(d.get_switch_value(0) == 40);
        d.set_switch_value(16, 0);
        const auto sets = set_requests(fake);
        REQUIRE(sets.size() == 2);
        CHECK(sets[1].command == 0x17);
        CHECK(sets[1].payload == Payload{0x00, level(40)});
        CHECK(d.get_switch_value(16) == 0);
    }
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:648 clearing regulate before send_locked() instead of after it,
// so a failed write turns Regulate off.
TEST_CASE("Celestron Dew Heater Switch Driver - an Aggression write that fails while regulating keeps Regulate on",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    d.set_switch_value(16, 1);
    d.set_switch_value(0, 40);
    rig.fake().drop_next_reply(0x16);
    require_alpaca_error([&] { d.set_switch_value(1, 5); }, AlpacaError::DriverException);
    CHECK(d.get_switch_value(16) == 1);
    CHECK(d.get_switch_value(0) == 40);

    d.set_switch_value(1, 5);  // answered: Regulate turns off
    CHECK(d.get_switch_value(16) == 0);
    CHECK(d.get_switch_value(1) == 5);
}

namespace {

// The manual levels (0x17) sent to heater port `index`, in order.
std::vector<int> manual_levels(const FakeCelestronDewHeater& fake, std::uint8_t index) {
    std::vector<int> levels;
    for (const auto& request : set_requests(fake)) {
        if (request.command == 0x17 && request.payload.size() == 2 && request.payload[0] == index) {
            levels.push_back(request.payload[1]);
        }
    }
    return levels;
}

// The driver regulating heater 1 on the measured thermal model: the environment and ring start set, Regulate on.
void start_regulating(DewRig& rig, double ambient_c, double dew_point_c, double margin_c, double ring_c) {
    auto& fake = rig.fake();
    fake.set_thermal_model();
    fake.set_environment(ambient_c, dew_point_c, 80);
    fake.set_ring_temperature(0, ring_c);
    REQUIRE(rig.connect());
    rig.driver().set_switch_value(17, margin_c);
    rig.driver().set_switch_value(16, 1);
}

// One 2 s poll, then the ring's 2 s of heating at the level that poll left.
void poll_and_heat(DewRig& rig) {
    rig.tick();
    rig.fake().step_thermal(std::chrono::seconds(2));
}

// The driver's freshness bound: two 2 s poll periods (device_state_age() is protected).
constexpr auto kStateMaxAge = 2 * std::chrono::milliseconds(2000);

// How far the served DeviceState TimeStamp is behind the wall clock.
std::chrono::milliseconds state_behind(const alpacacore::SwitchDriver& driver) {
    const auto stamped = alpacacore::test::parse_timestamp(alpacacore::test::time_stamp_of(driver));
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now() - stamped);
}

}  // namespace

// Falsified by: celestron_dew_heater_switch_driver.cpp:1036 regulated_level() returning 0 at its top, so the regulator
// never heats.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate settles the ring at the dew point plus the margin",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    double target = 0;
    SECTION("ambient 15, dew point 12, margin 3, the ring from 10") {
        start_regulating(rig, 15.0, 12.0, 3.0, 10.0);
        target = 15.0;
    }
    SECTION("a ring held 4 C above ambient: ambient 10, dew point 8, margin 6") {
        start_regulating(rig, 10.0, 8.0, 6.0, 10.0);
        target = 14.0;
    }
    auto& d = rig.driver();

    constexpr int kSettlePolls = 30 * 60 / 2;
    constexpr int kHoldPolls = 10 * 60 / 2;
    int settled_at = -1;
    double low = 1e9;
    double high = -1e9;
    for (int poll = 0; poll < kSettlePolls + kHoldPolls; ++poll) {
        poll_and_heat(rig);
        const double ring = d.get_switch_value(4);
        if (std::abs(ring - target) > 1.0)
            settled_at = -1;
        else if (settled_at < 0)
            settled_at = poll;
        if (poll >= kSettlePolls) {
            low = std::min(low, ring);
            high = std::max(high, ring);
        }
    }
    const auto levels = manual_levels(rig.fake(), 0);
    REQUIRE_FALSE(levels.empty());
    const int max_level = *std::max_element(levels.begin(), levels.end());
    INFO("settled at poll " << settled_at << "; hold band " << low - target << " .. " << high - target
                            << " C; max level " << max_level << "/255; " << levels.size() << " writes");
    CHECK(settled_at >= 0);
    CHECK(settled_at <= kSettlePolls);
    CHECK(low >= target - 1.0);
    CHECK(high <= target + 1.0);
    CHECK(max_level > 0);  // a ring below the target is heated, not left to drift up
    CHECK(d.get_switch_value(16) == 1);
    CHECK(d.get_switch_value(2) == 0);  // Manual
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:707 setting last_level_sent to 0 instead of resetting it when
// Regulate turns on, so the first level 0 is never sent and the heater stays in Auto.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate turns a ring warmer than the target off",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    start_regulating(rig, 25.0, 12.0, 3.0, 25.0);    // ring >= target + 5
    REQUIRE(rig.driver().get_switch_value(2) == 1);  // Auto 3, full power

    poll_and_heat(rig);
    poll_and_heat(rig);
    const auto sets = set_requests(rig.fake());
    REQUIRE_FALSE(sets.empty());
    CHECK(sets.back().command == 0x17);
    CHECK(sets.back().payload == Payload{0x00, 0x00});
    poll_and_heat(rig);
    CHECK(rig.driver().get_switch_value(3) == 0);  // no draw
    CHECK(rig.driver().get_switch_value(2) == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1050 returning the unclamped PI output, so every poll of a
// saturated regulator sends another write of the same full level.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate clamps a very cold ring at full power and does not wind up",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    start_regulating(rig, 0.0, -2.0, 10.0, -100.0);  // target 8 C, the ring 108 C below it
    constexpr double kTarget = 8.0;
    auto& d = rig.driver();

    int saturated_polls = 0;
    while (d.get_switch_value(4) < -20.0 && saturated_polls < 600) {  // 28 C or more below: any sane gain saturates
        poll_and_heat(rig);
        ++saturated_polls;
    }
    REQUIRE(saturated_polls > 10);
    CHECK(manual_levels(rig.fake(), 0) == std::vector<int>{level(100)});  // one write while saturated

    double high = -1e9;
    for (int poll = 0; poll < 30 * 60 / 2; ++poll) {
        poll_and_heat(rig);
        high = std::max(high, d.get_switch_value(4));
    }
    for (int sent : manual_levels(rig.fake(), 0)) CHECK(sent <= level(100));
    INFO("overshoot " << high - kTarget << " C after " << saturated_polls << " saturated polls");
    CHECK(high <= kTarget + 2.0);  // the integrator did not wind up while saturated
    CHECK(std::abs(d.get_switch_value(4) - kTarget) <= 1.0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1133 deleting the fall_back_locked() call when the inputs turn
// invalid, so the regulator's last level stays on.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate falls back while its inputs are invalid and resumes after",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && message.find("regulation") != std::string_view::npos)
                warnings.fetch_add(1);
        });
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(16, 1);  // restore: Auto 3
    rig.tick();                 // ring 47.7 C, target 21.6 C: level 0
    REQUIRE(set_requests(fake).size() == 1);
    REQUIRE(set_requests(fake).back().payload == Payload{0x00, 0x00});

    std::function<void(bool)> make_invalid;
    SECTION("no thermistor") {
        make_invalid = [&](bool invalid) { fake.set_thermistor(0, !invalid); };
    }
    SECTION("no ambient sensor") {
        make_invalid = [&](bool invalid) { fake.set_ambient_absent(invalid); };
    }
    SECTION("a shorted heater") {
        make_invalid = [&](bool invalid) { fake.set_shorted(0, invalid); };
    }

    make_invalid(true);
    rig.tick();
    auto sets = set_requests(fake);
    REQUIRE(sets.size() == 2);
    CHECK(sets[1].command == 0x16);
    CHECK(sets[1].payload == Payload{0x00, 0x03});
    CHECK(d.get_switch_value(16) == 1);
    rig.tick(3);
    CHECK(set_requests(fake).size() == 2);  // no regulator writes while invalid
    CHECK(warnings.load() == 1);
    CHECK(d.get_switch_value(16) == 1);

    make_invalid(false);
    rig.tick();
    sets = set_requests(fake);
    REQUIRE(sets.size() == 3);
    CHECK(sets[2].command == 0x17);
    CHECK(sets[2].payload == Payload{0x00, 0x00});
    CHECK(warnings.load() == 1);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:999 deleting the catch in sample_frame() that falls back before
// rethrowing, so a failed poll leaves the regulator's level on.
TEST_CASE("Celestron Dew Heater Switch Driver - a failed poll falls back once and regulation resumes after",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(16, 1);
    rig.tick();
    REQUIRE(set_requests(fake).size() == 1);

    fake.drop_next_reply(0x12);  // heater 1's status read times out
    rig.tick();
    auto sets = set_requests(fake);
    REQUIRE(sets.size() == 2);
    CHECK(sets[1].command == 0x16);
    CHECK(sets[1].payload == Payload{0x00, 0x03});
    CHECK(d.get_switch_value(16) == 1);

    rig.tick();
    sets = set_requests(fake);
    REQUIRE(sets.size() == 3);
    CHECK(sets[2].command == 0x17);
    CHECK(sets[2].payload == Payload{0x00, 0x00});
    CHECK(d.get_connected());
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1087 deleting the last_level_sent comparison, so every poll
// resends an unchanged level.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate writes at most once per heater per poll, none when unchanged",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_thermistor(1, true);
    start_regulating(rig, 10.0, 8.0, 6.0, 10.0);
    rig.driver().set_switch_value(19, 2.0);  // heater 2: no heater attached, its ring at ambient = its target
    rig.driver().set_switch_value(18, 1);

    for (int poll = 0; poll < 60; ++poll) {
        const auto before = std::array{manual_levels(rig.fake(), 0).size(), manual_levels(rig.fake(), 1).size()};
        poll_and_heat(rig);
        INFO("poll " << poll);
        CHECK(manual_levels(rig.fake(), 0).size() - before[0] <= 1);
        CHECK(manual_levels(rig.fake(), 1).size() - before[1] <= 1);
    }
    CHECK(manual_levels(rig.fake(), 0).size() > 1);
    CHECK(manual_levels(rig.fake(), 1) == std::vector<int>{0});  // heater 2's level never changed
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1089 sending the regulator's level through send_locked() and
// publish_write() (a state_.write()), so the publish guard drops each frame it lands in.
TEST_CASE("Celestron Dew Heater Switch Driver - regulator writes in the poll keep the frame fresh (decision 0010)",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    start_regulating(rig, 10.0, 8.0, 6.0, 10.0);
    auto& d = rig.driver();

    for (int poll = 0; poll < 10; ++poll) {
        poll_and_heat(rig);
        INFO("poll " << poll);
        REQUIRE(d.get_connected());
        CHECK(d.get_link_fault().empty());
        CHECK(state_behind(d) <= kStateMaxAge);
    }
    CHECK(manual_levels(rig.fake(), 0).size() >= 8);  // a regulator write in nearly every poll
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1095 deleting the link_alive() rethrow in the regulator write's
// catch, so the poll publishes its frame and keeps polling after the cable is pulled.
TEST_CASE("Celestron Dew Heater Switch Driver - a cable pulled during a regulator write loses the link in that tick",
          "[celestron][dewheater][regulate][fake][link-lost]") {
    DewLinkRig rig;
    REQUIRE(rig.fake->ok());
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));
    rig.driver->set_switch_value(16, 1);  // ring 47.7 C, target 21.6 C: the next poll sends level 0

    rig.fake->gate_next(0x17);
    rig.clock.advance(kTick);
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    rig.fake->sever_link();
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK(rig.clock.waiter_count() == 0);  // the poll ended in that tick
    rig.check_lost();
    CHECK(rig.driver->get_link_fault().find("Celestron dew heater serial link lost (") != std::string::npos);
    const auto sent = rig.fake->requests().size();
    rig.clock.advance(kTick);
    CHECK(rig.fake->requests().size() == sent);  // nothing further sent
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1101 dropping the write_failing test so every failed regulator
// write WARNs, which floods the log while a controller keeps refusing its level.
TEST_CASE("Celestron Dew Heater Switch Driver - a run of unacknowledged regulator writes WARNs once",
          "[celestron][dewheater][regulate][fake]") {
    std::atomic<int> warnings{0};
    std::atomic<int> debugs{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Debug,
                                       [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                           if (message.find("regulation level") == std::string_view::npos) return;
                                           if (level == alpacacore::logging::LogLevel::Warn) warnings.fetch_add(1);
                                           if (level == alpacacore::logging::LogLevel::Debug) debugs.fetch_add(1);
                                       });
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(16, 1);  // ring 47.7 C, target 21.6 C: the next poll sends level 0

    rig.fake().drop_next_reply(0x17, 2);  // two regulator writes in a row go unacknowledged
    rig.tick();
    CHECK(warnings.load() == 1);
    CHECK(debugs.load() == 0);
    rig.tick();
    CHECK(warnings.load() == 1);  // the second failure of the run is not WARNed again
    CHECK(debugs.load() == 1);

    rig.tick();  // acknowledged: the run ends
    CHECK(manual_levels(rig.fake(), 0).back() == 0);
    CHECK(d.get_connected());
    CHECK(warnings.load() == 1);
    CHECK(debugs.load() == 1);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1138 deleting the last_level_sent reset in the fallback's catch,
// so a fallback that landed unacknowledged leaves the regulator thinking its level is still on.
TEST_CASE("Celestron Dew Heater Switch Driver - after an unacknowledged fallback the regulator resends its level",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(16, 1);  // restore: Auto 3
    rig.tick();                 // level 0
    REQUIRE(set_requests(fake).size() == 1);

    fake.set_thermistor(0, false);
    fake.drop_next_reply(0x16);  // the fallback lands in the controller (back in Auto 3); its reply is lost
    rig.tick();
    auto sets = set_requests(fake);
    REQUIRE(sets.size() == 2);
    CHECK(sets[1].payload == Payload{0x00, 0x03});

    fake.set_thermistor(0, true);
    rig.tick();
    sets = set_requests(fake);
    REQUIRE(sets.size() == 3);  // the unchanged level 0 is sent again
    CHECK(sets[2].command == 0x17);
    CHECK(sets[2].payload == Payload{0x00, 0x00});
    rig.tick();
    CHECK(d.get_switch_value(2) == 0);  // Manual again
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:340 deleting the fall_back_on_disconnect() call from
// set_connected(false), so the regulator's last level stays on in the controller after Disconnect.
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect while regulating falls back before the port closes",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(5, 30);  // heater 2 Manual 30
    rig.tick();
    d.set_switch_value(16, 1);  // restore: Auto 3
    d.set_switch_value(18, 1);  // restore: Manual 30
    rig.tick();                 // the regulator's levels go out
    const auto before = set_requests(fake).size();

    d.set_connected(false);

    const auto sets = set_requests(fake);
    REQUIRE(sets.size() == before + 2);
    CHECK(sets[before].command == 0x16);
    CHECK(sets[before].payload == Payload{0x00, 0x03});
    CHECK(sets[before + 1].command == 0x17);
    CHECK(sets[before + 1].payload == Payload{0x01, level(30)});
    CHECK_FALSE(d.get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:375 and :382 deleting both the early return when no heater
// regulates and the `regulate` check in fall_back_on_disconnect()'s loop, so a heater whose Regulate was turned off is
// sent its captured restore again on Disconnect. (The early return alone is also pinned by "a write acknowledged
// before disconnect reports NotConnected".)
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect with no heater regulating sends nothing",
          "[celestron][dewheater][regulate][fake]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    SECTION("Regulate never on") {}
    SECTION("Regulate on, then off") {
        d.set_switch_value(16, 1);
        rig.tick();
        d.set_switch_value(16, 0);
    }
    const auto before = fake.requests().size();

    d.set_connected(false);

    CHECK(fake.requests().size() == before);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:382 deleting the per-heater `regulate` check in
// fall_back_on_disconnect()'s loop, so heater 2, which holds a captured restore but is not regulating, is sent it too.
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect sends only the regulating heater's fallback",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(5, 30);  // heater 2 Manual 30
    rig.tick();
    d.set_switch_value(18, 1);  // heater 2 captures Manual 30 ...
    rig.tick();
    d.set_switch_value(18, 0);  // ... then Regulate off: it keeps the capture but is not regulating
    d.set_switch_value(16, 1);  // heater 1 regulates; restore Auto 3
    rig.tick();
    const auto before = set_requests(fake).size();

    d.set_connected(false);

    const auto sets = set_requests(fake);
    REQUIRE(sets.size() == before + 1);
    CHECK(sets[before].command == 0x16);
    CHECK(sets[before].payload == Payload{0x00, 0x03});
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:247 the destructor tearing down with teardown_locked() (under
// transition_mutex_) instead of set_connected(false), so destruction skips the fallback.
TEST_CASE("Celestron Dew Heater Switch Driver - destruction while regulating falls back before the port closes",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    FakeTaskClock clock;
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    auto driver = create_celestron_dew_heater_switch(0, fake.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    driver->set_switch_value(16, 1);  // restore: Auto 3
    alpacacore::test::tick(clock, kTick, kBound);
    const auto before = set_requests(fake).size();

    driver.reset();

    const auto sets = set_requests(fake);
    REQUIRE(sets.size() == before + 1);
    CHECK(sets[before].command == 0x16);
    CHECK(sets[before].payload == Payload{0x00, 0x03});
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:385 deleting the live-link check in fall_back_on_disconnect(),
// so a Disconnect after the link is lost tries the fallback on a port that is gone (and WARNs that it failed).
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect after the link is lost never falls back",
          "[celestron][dewheater][regulate][fake][link-lost]") {
    std::atomic<bool> armed{false};
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel level, std::string_view) {
                                           if (armed.load() && level == alpacacore::logging::LogLevel::Warn)
                                               warnings.fetch_add(1);
                                       });
    SECTION("a pulled cable") {
        DewLinkRig rig;
        REQUIRE(rig.fake->ok());
        REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));
        rig.driver->set_switch_value(16, 1);
        rig.fake->sever_link();
        rig.clock.advance(kTick);
        REQUIRE(rig.clock.wait_for_woken_settled(kBound));
        rig.check_lost();

        armed.store(true);
        rig.driver->set_connected(false);
        armed.store(false);
        CHECK(warnings.load() == 0);  // no fallback was tried
    }
    SECTION("a poll unanswered past the link-loss bound") {
        DewRig rig;
        REQUIRE(rig.fake().ok());
        REQUIRE(rig.connect());
        rig.driver().set_switch_value(16, 1);
        rig.fake().set_muted(true);
        rig.tick(3);
        rig.clock().advance(31s);
        REQUIRE(rig.clock().wait_for_woken_settled(kBound));
        REQUIRE_FALSE(rig.driver().get_connected());
        rig.fake().set_muted(false);
        const auto before = rig.fake().requests().size();

        armed.store(true);
        rig.driver().set_connected(false);
        armed.store(false);
        CHECK(warnings.load() == 0);  // no fallback was tried
        CHECK(rig.fake().requests().size() == before);
    }
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:318 deleting reset_regulation() from the connect path, so the
// connect's first poll regulates the heater again on the replugged controller.
TEST_CASE("Celestron Dew Heater Switch Driver - a reconnect after a lost link resets Regulate and sends nothing",
          "[celestron][dewheater][regulate][fake][link-lost]") {
    DewLinkRig rig;
    REQUIRE(rig.fake->ok());
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));
    rig.driver->set_switch_value(16, 1);
    rig.driver->set_switch_value(17, 6);
    rig.fake->sever_link();
    rig.clock.advance(kTick);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    rig.check_lost();

    rig.replug();
    rig.driver->set_connected(true);  // the stale connection is torn down here, with no Disconnect first
    REQUIRE(rig.clock.wait_for_waiters(1, kBound));
    CHECK(set_requests(*rig.fake).empty());  // nothing set during the connect
    CHECK(rig.driver->get_switch_value(16) == 0);
    CHECK(rig.driver->get_switch_value(17) == 3.0);
    alpacacore::test::tick(rig.clock, kTick, kBound);
    CHECK(set_requests(*rig.fake).empty());  // nor by the poll after it
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:388 deleting the catch around the fallback in
// fall_back_on_disconnect(), so an unacknowledged fallback throws out of Disconnect before the teardown.
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect whose fallback fails still tears down",
          "[celestron][dewheater][regulate][fake]") {
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && message.find("fallback") != std::string_view::npos)
                warnings.fetch_add(1);
        });
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(16, 1);  // restore: Auto 3
    rig.tick();
    rig.fake().drop_next_reply(0x16);

    d.set_connected(false);

    CHECK(rig.fake().count(0x16) == 1);  // the fallback went out, unacknowledged
    CHECK(warnings.load() == 1);
    CHECK_FALSE(d.get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:663 treating every regulating heater as running (the
// inputs_valid early return taken while paused), so the new Manual level is never sent and the heater stays at the
// old restore while Power reads 40.
TEST_CASE("Celestron Dew Heater Switch Driver - a Power write while regulation is paused is sent at once",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(18, 1);  // heater 2 has no thermistor; restore Auto 1
    rig.tick();                 // paused: the fallback goes out
    auto sets = set_requests(fake);
    REQUIRE(sets.size() == 1);
    CHECK(sets[0].command == 0x16);
    CHECK(sets[0].payload == Payload{0x01, 0x01});

    d.set_switch_value(5, 40);

    sets = set_requests(fake);
    REQUIRE(sets.size() == 2);
    CHECK(sets[1].command == 0x17);
    CHECK(sets[1].payload == Payload{0x01, level(40)});
    CHECK(d.get_switch_value(7) == 0);  // Manual
    CHECK(d.get_switch_value(5) == 40);
    CHECK(d.get_switch_value(18) == 1);
    rig.tick(2);
    CHECK(set_requests(fake).size() == 2);  // nothing more while still paused
    CHECK(d.get_switch_value(5) == 40);
    CHECK(d.get_switch_value(7) == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:671 keeping the new restore after the send fails (the next
// paused poll sends Manual 40 instead of Auto 1), or :672 leaving the fallback done, so nothing is sent again and the
// heater may stay at the unacknowledged Manual 40 while Power and Mode read the old Auto 1.
TEST_CASE("Celestron Dew Heater Switch Driver - a paused Power write that fails keeps the old restore and resends it",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(18, 1);  // restore Auto 1
    rig.tick();
    REQUIRE(set_requests(fake).size() == 1);

    fake.drop_next_reply(0x17);  // the Manual 40 lands in the controller; its reply is lost
    require_alpaca_error([&] { d.set_switch_value(5, 40); }, AlpacaError::DriverException);
    CHECK(d.get_switch_value(7) == 1);  // still the old Auto restore
    CHECK(d.get_switch_value(18) == 1);

    rig.tick();
    const auto sets = set_requests(fake);
    REQUIRE(sets.size() == 3);
    CHECK(sets[2].command == 0x16);
    CHECK(sets[2].payload == Payload{0x01, 0x01});  // that poll read the Manual 40 that landed, then resent Auto 1
    rig.tick();
    CHECK(set_requests(fake).size() == 3);
    CHECK(d.get_switch_value(7) == 1);  // the controller is back in Auto, as Mode reads
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1064 deleting the dew-point-above-ambient check, so an
// implausible dew point is regulated against instead of falling back.
TEST_CASE("Celestron Dew Heater Switch Driver - a dew point above ambient pauses regulation",
          "[celestron][dewheater][regulate][fake]") {
    using Payload = std::vector<std::uint8_t>;
    DewRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_environment(20.0, 21.0, 80);  // exactly 1 degC above: still plausible
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(16, 1);  // restore Auto 3
    rig.tick();                 // ring 47.7 C, target 24 C: level 0
    auto sets = set_requests(fake);
    REQUIRE(sets.size() == 1);
    CHECK(sets[0].command == 0x17);

    fake.set_environment(20.0, 21.5, 80);
    rig.tick();
    sets = set_requests(fake);
    REQUIRE(sets.size() == 2);
    CHECK(sets[1].command == 0x16);
    CHECK(sets[1].payload == Payload{0x00, 0x03});
    CHECK(d.get_switch_value(16) == 1);

    fake.set_environment(20.0, 15.0, 80);
    rig.tick();
    sets = set_requests(fake);
    REQUIRE(sets.size() == 3);
    CHECK(sets[2].command == 0x17);
    CHECK(sets[2].payload == Payload{0x00, 0x00});
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1140 deleting the link_alive() rethrow in the pause fallback's
// catch, so the poll publishes its frame and keeps polling after the cable is pulled.
TEST_CASE("Celestron Dew Heater Switch Driver - a cable pulled during a pause fallback loses the link in that tick",
          "[celestron][dewheater][regulate][fake][link-lost]") {
    DewLinkRig rig;
    REQUIRE(rig.fake->ok());
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));
    rig.driver->set_switch_value(16, 1);  // restore Auto 3
    alpacacore::test::tick(rig.clock, kTick, kBound);
    rig.fake->set_thermistor(0, false);  // the next poll pauses and sends the fallback

    rig.fake->gate_next(0x16);
    rig.clock.advance(kTick);
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    rig.fake->sever_link();
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK(rig.clock.waiter_count() == 0);  // the poll ended in that tick
    rig.check_lost();
    const auto sent = rig.fake->requests().size();
    rig.clock.advance(kTick);
    CHECK(rig.fake->requests().size() == sent);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1127 deleting the write_failing clear when a heater pauses, so a
// regulator write that fails after the resume is logged at DEBUG only.
TEST_CASE("Celestron Dew Heater Switch Driver - a pause re-arms the WARN for a failing regulator write",
          "[celestron][dewheater][regulate][fake]") {
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                           if (level == alpacacore::logging::LogLevel::Warn &&
                                               message.find("was not acknowledged") != std::string_view::npos)
                                               warnings.fetch_add(1);
                                       });
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    auto& fake = rig.fake();
    d.set_switch_value(16, 1);
    fake.drop_next_reply(0x17);
    rig.tick();  // the regulator's level 0 goes unacknowledged
    REQUIRE(warnings.load() == 1);

    fake.set_thermistor(0, false);
    rig.tick();  // paused; the fallback is acknowledged
    fake.set_thermistor(0, true);
    fake.drop_next_reply(0x17);
    rig.tick();  // resumed; the regulator's level fails again
    CHECK(warnings.load() == 2);
}
