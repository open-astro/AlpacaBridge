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

// Celestron Focus Motor on its own USB port (issue #896), against a PTY fake of
// AUX device 0x12. The driver runs on a FakeTaskClock, so a poll tick is an
// advance(), not a sleep.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_focuser_driver.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_GEMINI
#include <alpacacore/vendor/gemini/gemini_focuser_driver.h>
#endif
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_celestron_focuser.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::vendor::celestron::consume_link_lost_at_for_testing;
using alpacacore::vendor::celestron::create_celestron_focuser;
using namespace std::chrono_literals;

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("Celestron Focuser Driver - Defaults", "[celestron][focuser][unit]") {
    auto driver = create_celestron_focuser(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);
    CHECK(driver->get_name() == "Celestron Focus Motor");
    CHECK(driver->get_absolute() == true);
}

TEST_CASE("Celestron Focuser Driver - Device metadata", "[celestron][focuser][unit]") {
    auto driver = create_celestron_focuser(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Celestron Focus Motor (USB)");
    CHECK(driver->get_driver_info() == "AlpacaCore Celestron Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "CELESTRON_FOCUSER_3");
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("Celestron Focuser Driver - Disconnected behavior", "[celestron][focuser][unit]") {
    auto driver = create_celestron_focuser(0, "/dev/ttyUSB0");

    require_alpaca_error([&] { (void)driver->get_is_moving(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_max_step(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_max_increment(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_step_size(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_temp_comp_available(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_temp_comp(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_temp_comp(false); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_temperature(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->move(100); }, AlpacaError::NotConnected);
    // Platform 7: a disconnected driver reports an empty DeviceState.
    CHECK(driver->get_device_state().empty());
}

TEST_CASE("Celestron Focuser Driver - Unsupported actions", "[celestron][focuser][unit]") {
    auto driver = create_celestron_focuser(0, "/dev/ttyUSB0");

    CHECK(driver->get_supported_actions() ==
          std::vector<std::string>{"Calibrate", "AbortCalibration", "CalibrationStatus"});
    CHECK(driver->can_action("calibrate"));  // ASCOM action names are case-insensitive
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { driver->action("noop", ""); }, AlpacaError::ActionNotImplemented);
    for (const char* name : {"Calibrate", "AbortCalibration", "CalibrationStatus"}) {
        INFO(name);
        require_alpaca_error([&] { driver->action(name, ""); }, AlpacaError::NotConnected);
    }
    require_alpaca_error([&] { driver->command_blind("noop", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->command_bool("noop", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->command_string("noop", false); }, AlpacaError::MethodNotImplemented);
}

TEST_CASE("Celestron Focuser Driver - Connect to a missing port fails", "[celestron][focuser][unit]") {
    auto driver = create_celestron_focuser(0, "/dev/alpacabridge-no-such-celestron-focuser");
    require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(driver->get_connected() == false);
}

using alpacacore::test::FakeCelestronFocuser;
using alpacacore::test::FakeTaskClock;

namespace {

struct RestoreLogSink {
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
    ~RestoreLogSink() {
        alpacacore::logging::set_log_sink(previous);
        alpacacore::logging::set_log_level(level);
    }
};

constexpr auto kTick = 300ms;  // longer than the 250 ms poll period
constexpr auto kBound = 5000ms;

// The driver on a PTY fake and a fake clock, not yet connected.
struct CelestronRig : alpacacore::test::PolledRig<FakeCelestronFocuser, alpacacore::FocuserDriver> {
    CelestronRig()
        : PolledRig({kTick, kBound}, [](FakeCelestronFocuser& fake, FakeTaskClock& clock) {
              return create_celestron_focuser(0, fake.slave_path(), clock);
          }) {}
};

}  // namespace

TEST_CASE("Celestron Focuser Driver - an asynchronous connect failure exposes the port error",
          "[celestron][focuser][unit][fake]") {
    FakeCelestronFocuser fake;
    REQUIRE(fake.ok());
    const std::string missing = fake.slave_path() + ".missing";
    auto driver = create_celestron_focuser(0, missing);

    driver->connect();
    REQUIRE(alpacacore::test::wait_connect_task_done(*driver, kBound));

    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_last_connect_error().find(missing) != std::string::npos);
}

TEST_CASE("Celestron Focuser Driver - a synchronous disconnect before the connect body leaves the USB port unopened",
          "[celestron][focuser][unit][fake]") {
    namespace logging = alpacacore::logging;
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    alpacacore::test::ConnectHoldGate gate;
    RestoreLogSink sink_guard;
    logging::set_log_level(logging::LogLevel::Trace);
    logging::set_log_sink([](logging::LogLevel, std::string_view component, std::string_view message) {
        if (component == "Celestron Focuser" && message == "run_connection_task: entry connect=true")
            alpacacore::test::connect_hold(1ms);
    });
    rig.driver().connect();
    REQUIRE(gate.wait_entered(kBound));
    rig.driver().set_connected(false);
    gate.release();
    REQUIRE(alpacacore::test::wait_connect_task_done(rig.driver(), kBound));
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.fake().count(0x2C) == 0);
    CHECK(rig.driver().get_last_connect_error().empty());

    REQUIRE(rig.connect());
    CHECK(rig.fake().count(0x2C) > 0);
}

TEST_CASE("Celestron Focuser Driver - destruction reports a disconnect logging error and releases the port",
          "[celestron][focuser][unit][fake]") {
    namespace logging = alpacacore::logging;
    FakeTaskClock clock;
    FakeCelestronFocuser fake;
    REQUIRE(fake.ok());
    auto driver = create_celestron_focuser(0, fake.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));

    RestoreLogSink sink_guard;
    const auto warning_seen = std::make_shared<std::atomic<bool>>(false);
    logging::set_log_level(logging::LogLevel::Info);
    logging::set_log_sink(
        [warning_seen](logging::LogLevel level, std::string_view component, std::string_view message) {
            if (component != "Celestron") return;
            if (message == "Focuser disconnected") throw std::runtime_error("simulated disconnect sink error");
            if (level == logging::LogLevel::Warn &&
                message.find("simulated disconnect sink error") != std::string_view::npos)
                warning_seen->store(true);
        });

    driver.reset();

    CHECK(warning_seen->load());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("Celestron catalog - the focuser factory connects to the configured USB port", "[celestron][catalog]") {
    using namespace alpacacore::catalog;
    FakeCelestronFocuser fake;
    REQUIRE(fake.ok());
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    const DeviceKey key{"celestron", alpacacore::DeviceType::Focuser};
    DeviceConfig config;
    config.set("portPath", fake.slave_path());
    const auto normalized = catalog.normalize(key, config, Source::Api);
    REQUIRE_FALSE(normalized.rejection.has_value());

    auto device = catalog.create(key, normalized.config, 3);
    auto* focuser = dynamic_cast<alpacacore::FocuserDriver*>(device.get());
    REQUIRE(focuser != nullptr);
    focuser->set_connected(true);

    CHECK(focuser->get_device_number() == 3);
    CHECK(focuser->get_position() == 31000);
    CHECK(fake.count(0x2c) == 1);
}

TEST_CASE("Celestron catalog - a focuser with no port is refused from the API and kept with a warning when saved",
          "[celestron][catalog]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const DeviceKey key{"celestron", alpacacore::DeviceType::Focuser};
    const DeviceConfig config;
    const auto api = catalog.normalize(key, config, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "Serial port path is required for the Celestron focus motor");
    const auto saved = catalog.normalize(key, config, Source::Persisted);
    CHECK_FALSE(saved.rejection.has_value());
    REQUIRE(saved.warnings.size() == 1);
    CHECK(saved.warnings[0] == "Serial port path is required for the Celestron focus motor");
}

TEST_CASE("Celestron catalog - a saved CGX entry without its site is kept with a warning", "[celestron][catalog]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const DeviceKey key{"celestron", alpacacore::DeviceType::Telescope};
    DeviceConfig config;
    config.set("protocol", std::string{"cgx-aux"});
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", std::string{"/dev/ttyUSB3"});
    const auto saved = catalog.normalize(key, config, Source::Persisted);
    CHECK_FALSE(saved.rejection.has_value());
    REQUIRE(saved.warnings.size() == 1);
    CHECK(saved.warnings[0] == "Direct Celestron CGX USB requires SiteLatitude and SiteLongitude");
}

TEST_CASE("FakeCelestronFocuser - a truncated reply matches one command once", "[celestron][focuser][fake]") {
    using namespace alpacacore::vendor::celestron;
    FakeCelestronFocuser fake;
    REQUIRE(fake.ok());
    CelestronCgxProtocol wire("Celestron focuser fake test");
    wire.connect_serial(fake.slave_path(), AuxLinkSpeed::Baud9600);
    const auto read = [&](std::uint8_t command) {
        return wire.exchange(AuxFrame{.source = 0x20, .destination = 0x12, .command = command, .payload = {}}).payload;
    };

    fake.truncate_next_reply(0x2c, 7);
    CHECK(read(0x01).size() == 3);
    CHECK(read(0x2c).size() == 7);
    CHECK(read(0x2c).size() == 8);
}

TEST_CASE("Celestron Focuser Driver - a short limit reply refuses Connect and releases the port",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().truncate_next_reply(0x2c, 7);
    const auto error =
        alpacacore::test::alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::DriverException);
    CHECK(error.find("limit query returned 7 bytes, expected 8") != std::string::npos);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_max_step() == 60000);
}

TEST_CASE("Celestron Focuser Driver - Connect recovers when the calibration status reply is lost",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().drop_next_reply(0x2b);

    REQUIRE(rig.connect());
    CHECK(rig.fake().count(0x2b) == 1);
    CHECK(rig.driver().get_position() == 31000);
    CHECK_FALSE(rig.driver().get_is_moving());
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrated");
}

TEST_CASE("Celestron Focuser Driver - bad poll reply sizes fault the snapshot until a good sample",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    const auto expect_poll_fault = [&](std::uint8_t command, std::size_t size) {
        for (int i = 0; i < 3; ++i) {
            rig.fake().truncate_next_reply(command, size);
            rig.tick();
        }
        CHECK(rig.driver().get_connected());
        CHECK_FALSE(rig.driver().get_link_fault().empty());
        require_alpaca_error([&] { (void)rig.driver().get_is_moving(); }, AlpacaError::DriverException);
        rig.tick();
        CHECK(rig.driver().get_link_fault().empty());
        CHECK_NOTHROW((void)rig.driver().get_is_moving());
    };

    SECTION("slew completion") { expect_poll_fault(0x13, 0); }
    SECTION("position") { expect_poll_fault(0x01, 2); }
    SECTION("calibration status") {
        rig.driver().action("Calibrate", "");
        rig.tick(4);  // move past the one-second start grace before corrupting the status replies
        expect_poll_fault(0x2b, 1);
        CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
    }
}

TEST_CASE("Celestron Focuser Driver - Position and MaxStep are referenced to the high limit",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    rig.fake().set_raw_position(30000);
    REQUIRE(rig.connect());

    CHECK(rig.driver().get_max_step() == 60000);
    CHECK(rig.driver().get_max_increment() == 60000);
    CHECK(rig.driver().get_position() == 31000);  // 61000 - 30000
    CHECK(rig.driver().get_is_moving() == false);

    rig.fake().set_raw_position(61000);
    rig.tick();
    CHECK(rig.driver().get_position() == 0);
    rig.fake().set_raw_position(1000);
    rig.tick();
    CHECK(rig.driver().get_position() == 60000);

    // Every request goes from the application address to the focus motor.
    for (const auto& frame : rig.fake().requests()) {
        CHECK(frame.source == 0x20);
        CHECK(frame.destination == 0x12);
    }
}

TEST_CASE("Celestron Focuser Driver - the motor's USB port runs at 9600 baud", "[celestron][focuser][unit][fake]") {
    // The PTY fake answers at any line rate, so only the termios the driver
    // set shows a connect that would never reach a real motor (115200, the
    // CGX mount's speed). An observer opened before the connect reads it back.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    const int observer = ::open(rig.fake().slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    REQUIRE(observer >= 0);
    REQUIRE(rig.connect());

    struct termios settings {};
    REQUIRE(::tcgetattr(observer, &settings) == 0);
    CHECK(::cfgetospeed(&settings) == B9600);
    CHECK(::cfgetispeed(&settings) == B9600);
    rig.driver().set_connected(false);
    ::close(observer);
}

TEST_CASE("Celestron Focuser Driver - holds its port under its own name", "[celestron][focuser][unit][fake]") {
    // The focuser shares the CGX AUX transport; the registry holder is what a
    // refused operator reads (#1202, decision 0017), so it must name the focuser.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    REQUIRE(rig.connect());

    const auto holder = alpacacore::util::serial_port_holder(rig.fake().slave_path());
    REQUIRE(holder.has_value());
    CHECK(holder->owner == "Celestron focuser");
    rig.driver().set_connected(false);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
}

TEST_CASE("Celestron Focuser Driver - Move sends the raw target and IsMoving follows the motor",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    REQUIRE(rig.connect());

    rig.driver().move(5000);
    REQUIRE(rig.fake().last_goto().has_value());
    CHECK(*rig.fake().last_goto() == 56000U);  // 61000 - 5000
    // Write-through: true before the next poll.
    CHECK(rig.driver().get_is_moving() == true);
    rig.tick();
    CHECK(rig.driver().get_is_moving() == true);

    rig.fake().complete_move();
    rig.tick();
    CHECK(rig.driver().get_is_moving() == false);
    CHECK(rig.driver().get_position() == 5000);
}

// Issue #2580: the motor arrives between the poll's position read and its slew-done read. A frame that says stopped
// must carry a position read after the arrival, so once IsMoving reads false Position is the target.
TEST_CASE("Celestron Focuser Driver - a motor arriving mid-poll never serves IsMoving false with a mid-travel Position",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    rig.fake().set_raw_position(30000);  // Position 31000
    REQUIRE(rig.connect());

    rig.driver().move(5000);  // raw 56000
    rig.tick();
    REQUIRE(rig.driver().get_is_moving());
    REQUIRE(rig.driver().get_position() == 31000);  // the explicit fake has not moved the encoder yet

    rig.fake().complete_move_after_position_reply();
    // A client polls IsMoving and reads Position once it is false, as the travel-mode case does.
    for (int i = 0; i < 3 && rig.driver().get_is_moving(); ++i) rig.tick();
    CHECK_FALSE(rig.fake().moving());
    CHECK_FALSE(rig.driver().get_is_moving());
    CHECK(rig.driver().get_position() == 5000);
}

TEST_CASE("Celestron Focuser Driver - Move clamps to the calibrated range", "[celestron][focuser][unit][fake]") {
    // ConformU expects graceful clamping for Move outside 0..MaxStep, as the
    // other focuser drivers do, rather than InvalidValue.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    REQUIRE(rig.connect());

    rig.driver().move(-50);
    CHECK(*rig.fake().last_goto() == 61000U);
    rig.driver().move(999999);
    CHECK(*rig.fake().last_goto() == 1000U);
}

TEST_CASE("Celestron Focuser Driver - Halt stops the motor", "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    rig.driver().move(100);
    REQUIRE(rig.fake().moving());
    rig.driver().halt();
    CHECK(rig.fake().count(0x24) == 1);
    const auto requests = rig.fake().requests();
    REQUIRE(requests.back().command == 0x24);
    CHECK(requests.back().payload == std::vector<std::uint8_t>{0x00});
    CHECK_FALSE(rig.fake().moving());
    CHECK(rig.driver().get_is_moving() == false);
}

TEST_CASE("Celestron Focuser Driver - an uncalibrated motor connects but refuses positions and moves",
          "[celestron][focuser][unit][fake]") {
    // Issue #896: the Celestron utilities can wipe the calibration, so the
    // connect stays open for the Calibrate action instead of refusing.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(5000, 5000);
    REQUIRE(rig.connect());

    CHECK(rig.driver().get_connected() == true);
    CHECK(rig.driver().action("CalibrationStatus", "") == "NotCalibrated");
    CHECK(rig.driver().get_is_moving() == false);
    for (const auto& [name, call] : std::vector<std::pair<const char*, std::function<void()>>>{
             {"Position", [&] { (void)rig.driver().get_position(); }},
             {"MaxStep", [&] { (void)rig.driver().get_max_step(); }},
             {"MaxIncrement", [&] { (void)rig.driver().get_max_increment(); }},
             {"Move", [&] { rig.driver().move(100); }}}) {
        INFO(name);
        try {
            call();
            FAIL("Expected AlpacaException");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == AlpacaError::InvalidOperation);
            CHECK(std::string(ex.what()).find("not calibrated") != std::string::npos);
        }
    }
    CHECK(rig.fake().count(0x02) == 0);
    bool has_position = false;
    for (const auto& entry : rig.driver().get_device_state()) {
        has_position = has_position || entry.name == "Position";
    }
    CHECK_FALSE(has_position);
}

TEST_CASE("Celestron Focuser Driver - Calibrate runs to completion and the new limits take effect",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(0, 0);
    rig.fake().set_raw_position(30000);
    REQUIRE(rig.connect());

    CHECK(rig.driver().action("Calibrate", "") == "");
    const auto requests = rig.fake().requests();
    REQUIRE(requests.back().command == 0x2a);
    CHECK(requests.back().payload == std::vector<std::uint8_t>{0x01});
    CHECK(rig.fake().calibrating());
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
    CHECK(rig.driver().get_is_moving() == true);
    require_alpaca_error([&] { rig.driver().move(100); }, AlpacaError::InvalidOperation);

    for (int i = 0; i < 5; ++i) rig.tick();  // past the start grace: the status is polled
    CHECK(rig.fake().count(0x2b) > 0);
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
    CHECK(rig.driver().get_is_moving() == true);

    rig.fake().complete_calibration(2000, 52000);
    rig.tick();
    rig.tick();
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrated");
    CHECK(rig.driver().get_max_step() == 50000);
    CHECK(rig.driver().get_position() == 22000);  // 52000 - 30000
    CHECK(rig.driver().get_is_moving() == false);
    rig.driver().move(1000);
    CHECK(*rig.fake().last_goto() == 51000U);
}

TEST_CASE("Celestron Focuser Driver - Halt and AbortCalibration abort a calibration and never wipe an idle motor",
          "[celestron][focuser][unit][fake]") {
    // The reporter saw 0x2A 00 wipe a good calibration (issue #896), so it is
    // sent only while a calibration the driver tracks is running.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    REQUIRE(rig.connect());

    CHECK(rig.driver().action("AbortCalibration", "") == "");
    rig.driver().halt();
    rig.tick();
    CHECK(rig.fake().count(0x2a) == 0);
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrated");
    CHECK(rig.driver().get_max_step() == 60000);

    SECTION("Halt") {
        rig.driver().action("Calibrate", "");
        rig.driver().halt();
    }
    SECTION("AbortCalibration") {
        rig.driver().action("Calibrate", "");
        rig.driver().action("AbortCalibration", "");
    }
    const auto requests = rig.fake().requests();
    REQUIRE(requests.back().command == 0x2a);
    CHECK(requests.back().payload == std::vector<std::uint8_t>{0x00});
    CHECK_FALSE(rig.fake().calibrating());
    CHECK(rig.driver().get_is_moving() == false);
    rig.tick();
    // The abort wiped the motor's limits; the driver reads them again.
    CHECK(rig.driver().action("CalibrationStatus", "") == "NotCalibrated");
    require_alpaca_error([&] { rig.driver().move(100); }, AlpacaError::InvalidOperation);
}

TEST_CASE("Celestron Focuser Driver - an aborted calibration serves no old limits before the poll reads them",
          "[celestron][focuser][unit][fake]") {
    // The abort wipes the motor's limits (issue #896) and the driver reads
    // them again only on its next poll, up to 250 ms later. Until then a Move
    // must not GOTO against the limits the motor had before.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_max_step() == 60000);

    rig.driver().action("Calibrate", "");
    rig.driver().action("AbortCalibration", "");
    // No tick: the poll has not read the wiped limits yet.
    require_alpaca_error([&] { rig.driver().move(100); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { static_cast<void>(rig.driver().get_max_step()); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { static_cast<void>(rig.driver().get_max_increment()); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { static_cast<void>(rig.driver().get_position()); }, AlpacaError::InvalidOperation);
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
    CHECK(rig.fake().count(0x02) == 0);

    rig.tick();
    CHECK(rig.driver().action("CalibrationStatus", "") == "NotCalibrated");
    require_alpaca_error([&] { rig.driver().move(100); }, AlpacaError::InvalidOperation);
    CHECK(rig.fake().count(0x02) == 0);
}

TEST_CASE("Celestron Focuser Driver - a Halt racing the poll that sees the calibration finish never wipes it",
          "[celestron][focuser][unit][fake]") {
    // The poll's 0x2B can report the calibration complete between Halt's
    // running check and its 0x2A 00, which then reaches an idle motor and
    // wipes the new calibration (issue #896).
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(0, 0);
    rig.fake().set_raw_position(30000);
    REQUIRE(rig.connect());
    rig.driver().action("Calibrate", "");
    for (int i = 0; i < 5; ++i) rig.tick();  // past the start grace
    REQUIRE(rig.fake().count(0x2b) > 0);

    // The next poll's 0x2B is held unanswered while the calibration still runs.
    rig.fake().gate_next(0x2b);
    rig.clock().advance(kTick);
    REQUIRE(rig.fake().wait_gate_reached(kBound));
    std::thread halter([&] { rig.driver().halt(); });
    // Halt reaches its lock before the reply; well inside the 500 ms reply timeout.
    std::this_thread::sleep_for(100ms);
    rig.fake().complete_calibration(2000, 52000);
    rig.fake().release_gate();
    halter.join();
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    REQUIRE(rig.clock().wait_for_waiters(1, kBound));
    rig.tick();

    const auto requests = rig.fake().requests();
    CHECK(std::none_of(requests.begin(), requests.end(), [](const auto& frame) {
        return frame.command == 0x2a && frame.payload == std::vector<std::uint8_t>{0x00};
    }));
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrated");
    CHECK(rig.driver().get_max_step() == 50000);
}

TEST_CASE("Celestron Focuser Driver - a reconnect during a calibration keeps tracking it",
          "[celestron][focuser][unit][fake]") {
    // Disconnect does not abort a calibration. The reconnect used to start
    // from "not running" and serve the mid-sweep limits as a calibrated motor.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    rig.driver().action("Calibrate", "");
    rig.driver().set_connected(false);
    REQUIRE(rig.fake().calibrating());

    REQUIRE(rig.connect());
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
    CHECK(rig.driver().get_is_moving() == true);
    require_alpaca_error([&] { rig.driver().move(100); }, AlpacaError::InvalidOperation);
    rig.driver().action("AbortCalibration", "");
    const auto requests = rig.fake().requests();
    REQUIRE(requests.back().command == 0x2a);
    CHECK(requests.back().payload == std::vector<std::uint8_t>{0x00});
}

TEST_CASE("Celestron Focuser Driver - an unconfirmed calibration start warns that the motor may be calibrating",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    std::vector<std::string> warnings;
    RestoreLogSink sink_guard;
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Warn);
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && component == "Celestron") {
                warnings.emplace_back(message);
            }
        });
    rig.fake().drop_next_reply(0x2a);  // the start reaches the motor; its reply is lost
    CHECK_THROWS(rig.driver().action("Calibrate", ""));
    CHECK(rig.fake().calibrating());
    CHECK(std::any_of(warnings.begin(), warnings.end(), [](const std::string& message) {
        return message.find("may be calibrating") != std::string::npos;
    }));
}

TEST_CASE("Celestron Focuser Driver - a calibration status still idle right after the start is not an abort",
          "[celestron][focuser][unit][fake]") {
    // INDI waits after the start before it reads 0x2B; a status read at once
    // could still say idle and end the calibration the motor is running.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    const int read_at_connect = rig.fake().count(0x2b);  // the connect's own status read
    rig.fake().hold_calibration_status_idle(true);
    rig.driver().action("Calibrate", "");
    rig.tick();
    CHECK(rig.fake().count(0x2b) == read_at_connect);
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");

    rig.fake().hold_calibration_status_idle(false);
    for (int i = 0; i < 4; ++i) rig.tick();
    CHECK(rig.fake().count(0x2b) > read_at_connect);
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
}

TEST_CASE("Celestron Focuser Driver - Calibrate is refused while the motor moves or a calibration runs",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    rig.driver().move(100);
    require_alpaca_error([&] { rig.driver().action("Calibrate", ""); }, AlpacaError::InvalidOperation);
    CHECK(rig.fake().count(0x2a) == 0);

    rig.fake().complete_move();
    rig.tick();
    rig.driver().action("Calibrate", "");
    require_alpaca_error([&] { rig.driver().action("Calibrate", ""); }, AlpacaError::InvalidOperation);
    CHECK(rig.fake().count(0x2a) == 1);
}

TEST_CASE("Celestron Focuser Driver - a calibration starting after the initial check is kept",
          "[celestron][focuser][unit][fake]") {
    using namespace alpacacore::vendor::celestron;

    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    bool started = false;
    seams_for_testing(rig.driver()).calibration_start.set([&](FocuserCalibrationStartStep step) {
        if (step == FocuserCalibrationStartStep::BeforeCommandLock && !std::exchange(started, true)) {
            rig.driver().action("Calibrate", "");
        }
    });

    require_alpaca_error([&] { rig.driver().action("Calibrate", ""); }, AlpacaError::InvalidOperation);
    CHECK(started);
    CHECK(rig.fake().count(0x2a) == 1);
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
}

TEST_CASE("Celestron Focuser Driver - an acknowledged calibration cannot publish after disconnect",
          "[celestron][focuser][unit][fake]") {
    using namespace alpacacore::vendor::celestron;

    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    seams_for_testing(rig.driver()).calibration_start.set([&](FocuserCalibrationStartStep step) {
        if (step == FocuserCalibrationStartStep::BeforePublication) rig.driver().set_connected(false);
    });

    require_alpaca_error([&] { rig.driver().action("Calibrate", ""); }, AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.fake().calibrating());
    REQUIRE(rig.connect());
    CHECK(rig.driver().action("CalibrationStatus", "") == "Calibrating");
    CHECK(rig.fake().count(0x2a) == 1);
}

TEST_CASE("Celestron Focuser Driver - capabilities, firmware and DeviceState when connected",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_version({7, 11, 0x0b, 0xb8});
    REQUIRE(rig.connect());

    CHECK(rig.driver().get_absolute() == true);
    CHECK(rig.driver().get_temp_comp_available() == false);
    CHECK(rig.driver().get_temp_comp() == false);
    CHECK(rig.driver().get_device_firmware() == std::optional<std::string>("7.11.3000"));

    bool has_position = false;
    bool has_moving = false;
    bool has_temperature = false;
    for (const auto& entry : rig.driver().get_device_state()) {
        has_position = has_position || entry.name == "Position";
        has_moving = has_moving || entry.name == "IsMoving";
        has_temperature = has_temperature || entry.name == "Temperature";
    }
    CHECK(has_position);
    CHECK(has_moving);
    CHECK_FALSE(has_temperature);  // no sensor: omitted, not invented

    rig.driver().set_connected(false);
    CHECK_FALSE(rig.driver().get_device_firmware().has_value());
}

TEST_CASE("Celestron Focuser Driver - unsupported members report not implemented", "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    require_alpaca_error([&] { (void)rig.driver().get_step_size(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)rig.driver().get_temperature(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { rig.driver().set_temp_comp(true); }, AlpacaError::NotImplemented);
}

TEST_CASE("Celestron Focuser Driver - a getter right after a connect whose first poll was lost has an answer",
          "[celestron][focuser][unit][fake]") {
    // The connect's first poll can publish nothing: its reply is lost. Connect
    // may do I/O, so it retries once before Connected reads true; the getters
    // then answer from that frame and run no exchange of their own (decisions
    // 0010 and 0016).
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().drop_next_reply(0x13);
    rig.driver().set_connected(true);
    REQUIRE(rig.driver().get_connected());
    const int before = rig.fake().count(0x01);

    CHECK(rig.driver().get_position() == 31000);
    CHECK(rig.driver().get_is_moving() == false);
    CHECK(rig.fake().count(0x01) == before);
}

TEST_CASE("Celestron Focuser Driver - getters on a stalled link add no AUX exchanges and never trip the latch",
          "[celestron][focuser][unit][fake]") {
    // Getters read the snapshot and never wait on the wire (decisions 0010 and
    // 0016). The first connect poll is lost and its retry publishes the frame;
    // with the motor then silent, getters serve that frame without an exchange
    // of their own, so the 250 ms poll cadence alone decides when the latch
    // (threshold 3) trips.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().drop_next_reply(0x13);  // the connect poll; its retry publishes
    REQUIRE(rig.connect());
    const int before = rig.fake().count(0x01);

    rig.fake().set_muted(true);
    for (int i = 0; i < 4; ++i) {
        CHECK(rig.driver().get_position() == 31000);
        CHECK_FALSE(rig.driver().get_is_moving());
    }
    CHECK(rig.fake().count(0x01) == before);
}

TEST_CASE("Celestron Focuser Driver - Halt and Move resynchronize a timed-out link first",
          "[celestron][focuser][unit][fake]") {
    // One lost poll reply leaves the AUX stream desynchronized until the next
    // poll. Halt is the safety stop and must still reach the motor; Move must
    // not fail on the stale state either. Neither resends a timed-out frame.
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    rig.fake().set_muted(true);
    rig.tick();  // this poll times out: the link is now desynchronized
    rig.fake().set_muted(false);

    rig.driver().halt();
    CHECK(rig.fake().count(0x24) == 1);

    rig.fake().set_muted(true);
    rig.tick();
    rig.fake().set_muted(false);

    rig.driver().move(5000);
    REQUIRE(rig.fake().last_goto().has_value());
    CHECK(*rig.fake().last_goto() == 56000U);
    CHECK(rig.fake().count(0x02) == 1);
}

// #3922: the GOTO went out and no usable reply came, so the motor may run. The next poll's 0x13 ends the state.
TEST_CASE("Celestron Focuser Driver - a Move whose reply is lost reads moving until the poll sees the end",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    SECTION("no reply") { rig.fake().drop_next_reply(0x02); }
    SECTION("a reply with a wrong checksum") { rig.fake().corrupt_next_reply(0x02); }
    require_alpaca_error([&] { rig.driver().move(5000); }, alpacacore::AlpacaError::DriverException);
    CHECK(rig.fake().count(0x02) == 1);
    CHECK(rig.driver().get_is_moving());  // before any poll ran
    rig.tick();
    CHECK(rig.driver().get_is_moving());
    rig.fake().complete_move();
    rig.tick();
    CHECK_FALSE(rig.driver().get_is_moving());
}

TEST_CASE("Celestron Focuser Driver - a Move that was never written does not read moving",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    const auto before = alpacacore::test::fds_open_on(rig.fake().slave_path());
    REQUIRE(rig.connect());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(rig.fake().slave_path()));
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // a short write is EINVAL, not a loss errno
    require_alpaca_error([&] { rig.driver().move(5000); }, alpacacore::AlpacaError::DriverException);
    CHECK(rig.fake().count(0x02) == 0);
    CHECK_FALSE(rig.driver().get_is_moving());
}

TEST_CASE("Celestron Focuser Driver - a Move that comes during a Halt reads moving",
          "[celestron][focuser][unit][fake][test-seams]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    alpacacore::test::move_during_halt(rig.driver(),
                                       alpacacore::vendor::celestron::seams_for_testing(rig.driver()).halt_sent, 5000);
    CHECK(rig.driver().get_is_moving());
}

// A poll exchange that times out while a command waits for the link leaves the stream desynchronized under it: the
// command resynchronizes in the same hold of the link and goes out (#3922).
TEST_CASE("Celestron Focuser Driver - a stop or a Move behind a poll that times out still reaches the motor",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    std::function<void()> command;
    std::uint8_t expected = 0;
    SECTION("Halt") {
        rig.driver().move(5000);
        command = [&] { rig.driver().halt(); };
        expected = 0x24;
    }
    SECTION("Halt during a calibration") {
        rig.driver().action("Calibrate", "");
        command = [&] { rig.driver().halt(); };
        expected = 0x2a;
    }
    SECTION("AbortCalibration") {
        rig.driver().action("Calibrate", "");
        command = [&] { rig.driver().action("AbortCalibration", ""); };
        expected = 0x2a;
    }
    SECTION("Move") {
        command = [&] { rig.driver().move(5000); };
        expected = 0x02;
    }
    const int sent_before = rig.fake().count(expected);

    // The poll logs its timeout with the link still held and still marked healthy: the command starts there.
    std::promise<int> outcome;
    std::thread caller;
    std::atomic<bool> started{false};
    {
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Error, [&](alpacacore::logging::LogLevel, std::string_view message) {
                if (message.find("AUX transaction failed") == std::string_view::npos || started.exchange(true)) return;
                rig.fake().release_gate();  // the motor answers again
                caller = std::thread([&] { outcome.set_value(alpacacore::test::worker_code_of(command)); });
                // Real time: lets the command reach the held link. A slower thread only makes the case easier to pass.
                std::this_thread::sleep_for(100ms);
            });
        rig.fake().gate_next(0x13);  // the next poll's first exchange gets no reply in time
        rig.clock().advance(kTick);
        REQUIRE(rig.fake().wait_gate_reached(kBound));
        REQUIRE(alpacacore::test::wait_until([&] { return started.load(); }));
        CHECK(outcome.get_future().get() == 0);
        caller.join();
    }
    CHECK(rig.fake().count(expected) == sent_before + 1);
    REQUIRE(rig.clock().wait_for_waiters(1, kBound));
}

TEST_CASE("Celestron Focuser Driver - a silent motor faults the link and a reply restores it",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());

    rig.fake().set_muted(true);
    for (int i = 0; i < 3; ++i) rig.tick();
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { rig.driver().move(10); }, AlpacaError::DriverException);
    CHECK(rig.driver().get_connected() == true);

    // The poll resynchronizes the timed-out stream before asking again.
    rig.fake().set_muted(false);
    rig.tick();
    CHECK(rig.driver().get_position() == 31000);
}

// Falsified by: celestron_focuser_driver.cpp: set_connected() drop the connect's first-frame check (a connect whose
// first state poll was lost succeeds with no frame).
TEST_CASE("Celestron Focuser Driver - a getter after a successful connect never throws DriverException",
          "[celestron][focuser][snapshot][unit]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().drop_next_reply(0x13, 2);  // the connect poll and its retry
    // Both first polls are lost: the connect is refused, so no getter can run on a
    // session without a frame, and the refused connect leaves nothing behind.
    require_alpaca_error([&] { rig.driver().set_connected(true); }, AlpacaError::DriverException);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK_FALSE(rig.driver().get_device_firmware().has_value());
    // The port was released: a connect with replies back succeeds and serves a frame.
    REQUIRE_NOTHROW(rig.driver().set_connected(true));
    CHECK_NOTHROW(rig.driver().get_position());
    CHECK_NOTHROW(rig.driver().get_is_moving());
}

// Falsified by: celestron_focuser_driver.cpp: Connected read connected_ alone (drop the !state_.link_lost() term), so a
// fault standing past util::kLinkStalenessBound left Connected true and the getters on a latched DriverException.
TEST_CASE("Celestron Focuser Driver - a fault that stands past the link-loss bound drops Connected",
          "[celestron][focuser][snapshot][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_position() == 31000);
    CHECK(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));

    // Three failed polls latch the fault; Connected is still true (decision 0009).
    rig.fake().set_muted(true);
    for (int i = 0; i < 3; ++i) rig.tick();
    CHECK(rig.driver().get_connected() == true);

    // The fault stands past util::kLinkStalenessBound (30 s): the link is lost.
    rig.clock().advance(31s);
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    CHECK(rig.driver().get_connected() == false);
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)rig.driver().get_is_moving(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver().move(10); }, AlpacaError::NotConnected);
    CHECK(rig.driver().get_device_state().empty());
    // on_lost() released the transport.
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));

    // No autonomous relink; the next Connect re-runs the probe and serves a fresh frame.
    rig.fake().set_muted(false);
    rig.driver().set_connected(true);
    CHECK(rig.driver().get_connected() == true);
    CHECK(rig.driver().get_position() == 31000);
}

// Falsified by: celestron_focuser_driver.cpp: delete the link_lost_at_.note(clock_.now()) call in release_lost_link()
// (no stamp at the loss), and the link_lost_at_.consume() call in set_connected()'s connect branch (the stamp outlives
// the relink).
TEST_CASE("Celestron Focuser Driver - a lost link is stamped once on the task clock and the next Connect clears it",
          "[celestron][focuser][snapshot][unit][fake][link-lost]") {
    CelestronRig rig;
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

// Falsified by: celestron_focuser_driver.cpp: get_link_fault() delete the override (the management listing never says
// why the link is down).
TEST_CASE(
    "Celestron Focuser Driver - the link fault text is reported while faulted and after the loss, and cleared by "
    "Disconnect",
    "[celestron][focuser][snapshot][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_link_fault().empty());

    rig.fake().set_muted(true);
    for (int i = 0; i < 3; ++i) rig.tick();
    CHECK_FALSE(rig.driver().get_link_fault().empty());  // latched, Connected still true

    rig.clock().advance(31s);
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    CHECK(rig.driver().get_connected() == false);
    CHECK_FALSE(rig.driver().get_link_fault().empty());  // kept after the loss

    rig.driver().set_connected(false);
    CHECK(rig.driver().get_link_fault().empty());
}

// Falsified by: celestron_focuser_driver.cpp: device_state_age() delete the override (the TimeStamp is the request
// time, not the frame's).
TEST_CASE("Celestron Focuser Driver - DeviceState TimeStamp is when the frame was measured",
          "[celestron][focuser][snapshot][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    rig.tick();                                          // one settled poll: the next is a full period away
    rig.clock().advance(std::chrono::milliseconds(90));  // under the poll period: no poll, the frame ages
    std::string stamp;
    for (const auto& entry : rig.driver().get_device_state()) {
        if (entry.name == "TimeStamp") stamp = std::get<std::string>(entry.value);
    }
    const auto taken = std::chrono::system_clock::now();
    REQUIRE_FALSE(stamp.empty());

    std::tm tm{};
    int ms = 0;
    REQUIRE(std::sscanf(stamp.c_str(), "%d-%d-%dT%d:%d:%d.%dZ", &tm.tm_year, &tm.tm_mon, &tm.tm_mday, &tm.tm_hour,
                        &tm.tm_min, &tm.tm_sec, &ms) == 7);
    tm.tm_year -= 1900;
    tm.tm_mon -= 1;
    const auto stamped = std::chrono::system_clock::from_time_t(timegm(&tm)) + std::chrono::milliseconds(ms);
    const auto behind = std::chrono::duration_cast<std::chrono::milliseconds>(taken - stamped);
    INFO("TimeStamp is " << behind.count() << " ms behind now");
    CHECK(behind >= std::chrono::milliseconds(60));  // the 90 ms frame age; a request-time stamp is ~0
    CHECK(behind < std::chrono::milliseconds(5000));
}

namespace {

// A focuser behind a by-id style name, so a replugged motor (a new fake on a new pty) comes back under the name the
// driver was configured with (decision 0009 rule 2a cases).
struct FocuserLinkRig {
    FakeTaskClock clock;
    std::unique_ptr<FakeCelestronFocuser> fake = std::make_unique<FakeCelestronFocuser>();
    alpacacore::test::ReplugPort port{*fake};
    std::string node = fake->slave_path();  // the pty behind the name, which the port claim is keyed on
    std::unique_ptr<alpacacore::FocuserDriver> driver = create_celestron_focuser(0, port.path.string(), clock);

    ~FocuserLinkRig() {
        try {
            if (driver) driver->set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }

    // A new motor on a new pty, under the configured name.
    void replug() {
        fake = std::make_unique<FakeCelestronFocuser>();
        REQUIRE(fake->ok());
        port.replug(*fake);
        node = fake->slave_path();
    }

    // Rule 3: Connected false, operations NotConnected, DeviceState empty, the port released.
    void check_lost() {
        CHECK_FALSE(driver->get_connected());
        CHECK(driver->get_device_state().empty());
        require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)driver->get_is_moving(); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { driver->move(10); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
        CHECK(driver->get_link_fault().find("Celestron focuser serial link lost (") != std::string::npos);
    }
};

}  // namespace

TEST_CASE("Celestron Focuser Driver - a cable pulled during a Move loses the link at once and Connect reopens it",
          "[celestron][focuser][unit][fake][link-lost]") {
    FocuserLinkRig rig;
    REQUIRE(rig.fake->ok());
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));
    REQUIRE(alpacacore::util::is_serial_port_in_use(rig.node));

    rig.fake->gate_next(0x02);  // the GOTO's reply never comes: the cable is pulled first
    auto move = std::async(std::launch::async,
                           [&] { return alpacacore::test::error_code_of([&] { rig.driver->move(5000); }); });
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    rig.fake->sever_link();
    REQUIRE(move.wait_for(1000ms) == std::future_status::ready);  // the exchange's own timeout is 1 s
    CHECK(move.get() == AlpacaError::NotConnected);
    rig.check_lost();
    const auto reason = rig.driver->get_link_fault();
    // A pty master closing during a read can report POLLHUP, EOF or EIO.
    CHECK((reason.ends_with("(hangup)") || reason.ends_with("(end of file)") ||
           reason.ends_with("(read: " + alpacacore::util::errno_string(EIO) + ")")));

    // No autonomous relink (rule 4): the poll ends at its next tick and time reopens nothing.
    rig.replug();
    rig.clock.advance(10s);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK(rig.clock.waiter_count() == 0);  // the poll body has ended
    CHECK(rig.fake->requests().empty());
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault() == reason);  // rule 5: kept until the next Connect or Disconnect

    // The client's Connect reopens the replugged port without a Disconnect first, and clears the reason.
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_position() == 31000);
}

// Issue #2262: EBADF on the focus motor's own fd is a lost link, as on every serial vendor (the AUX link feeds the
// errno to the shared util::SerialLink verdict). Before #2262 the wrapper's own list was EIO/ENXIO/ENODEV: the Move
// failed with DriverException and Connected kept reading true.
TEST_CASE("Celestron Focuser Driver - EBADF on a Move's write loses the link at once",
          "[celestron][focuser][unit][fake][link-lost][issue2262]") {
    FocuserLinkRig rig;
    REQUIRE(rig.fake->ok());
    const auto before = alpacacore::test::fds_open_on(rig.node);
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));  // the poll waits on the clock
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(rig.node));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&] { rig.driver->move(5000); }, AlpacaError::NotConnected);
    rig.check_lost();
    CHECK(rig.driver->get_link_fault().find("(write: " + alpacacore::util::errno_string(EBADF) + ")") !=
          std::string::npos);
    rig.driver->set_connected(false);
    CHECK(rig.driver->get_link_fault().empty());
}

TEST_CASE("Celestron Focuser Driver - a cable pulled during the state poll ends the poll in that tick",
          "[celestron][focuser][unit][fake][link-lost]") {
    FocuserLinkRig rig;
    REQUIRE(rig.fake->ok());
    REQUIRE(alpacacore::test::connect_and_park(*rig.driver, rig.clock, kBound));

    rig.fake->gate_next(0x01);  // the poll's position read
    rig.clock.advance(kTick);
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    rig.fake->sever_link();
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK(rig.clock.waiter_count() == 0);  // the poll ended in the tick that met the pull, not at the 30 s bound
    rig.check_lost();
    const auto fault = rig.driver->get_link_fault();
    // A pty master closing during a read can report POLLHUP, EOF or EIO.
    CHECK((fault.ends_with("(hangup)") || fault.ends_with("(end of file)") ||
           fault.ends_with("(read: " + alpacacore::util::errno_string(EIO) + ")")));

    // A Disconnect clears the reason (rule 5).
    rig.driver->set_connected(false);
    CHECK(rig.driver->get_link_fault().empty());
}

TEST_CASE("Celestron Focuser Driver - a cable pulled during the connect fails the Connect with NotConnected",
          "[celestron][focuser][unit][fake][link-lost]") {
    FocuserLinkRig rig;
    REQUIRE(rig.fake->ok());
    SECTION("the limits read") { rig.fake->gate_next(0x2C); }
    SECTION("the firmware read, whose failure the connect does without") { rig.fake->gate_next(0xFE); }
    auto connect = std::async(
        std::launch::async, [&] { return alpacacore::test::error_code_of([&] { rig.driver->set_connected(true); }); });
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    rig.fake->sever_link();
    REQUIRE(connect.wait_for(kBound) == std::future_status::ready);
    CHECK(connect.get() == AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.node));
    rig.replug();
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
}

// Issue #1757 slice 2a: the tier-2 contract sweep cannot hold this driver's connect open (the fake has no delay knob),
// so the sweep's "Disconnect during a connect returns at once" case runs here over the fake's gate: the connect's
// limits read (0x2C) is held. Before, disconnect() joined the connect thread and tore down before it returned (commit
// 3ded11bd), so it waited for the held read.
// Falsified by: celestron_focuser_driver.cpp disconnect() going back to stop_connection_thread() plus
// set_connected(false).
TEST_CASE("Celestron Focuser Driver - a Disconnect during a connect returns at once (#1757)",
          "[celestron][focuser][unit][fake][issue1757]") {
    FocuserLinkRig rig;
    REQUIRE(rig.fake->ok());
    rig.fake->gate_next(0x2C);
    rig.driver->connect();
    REQUIRE(rig.driver->get_connecting());  // read before the gate wait: the held read times out (500 ms) on its own
    REQUIRE(rig.fake->wait_gate_reached(kBound));
    // The test opens the gate once it has read Connecting, not after a fixed time: a timed opener could fire in a
    // scheduler pause before disconnect() ran, and Connecting then read false with a correct driver. A disconnect
    // that waits for the connect never lets the test get there, so the opener also fires on its own after
    // ConnectHoldGate::kCap (connect_hold_gate.h): that disconnect returns late and fails the timing check.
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
    CHECK(connecting_on_return);  // the disconnect is queued behind the held connect
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.driver->get_connecting() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK_FALSE(rig.driver->get_connecting());
    CHECK_FALSE(rig.driver->get_connected());
}

// Falsified by: fake_celestron_focuser.h:advance_locked() jumps raw_ to the target at once (the mid-travel position
// check fails) or never reaches it (the arrival checks fail).
TEST_CASE("Celestron Focuser Driver - FakeCelestronFocuser travel mode: a Move travels to its target over time",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    rig.fake().set_travel_rate(10000);
    REQUIRE(rig.connect());
    const std::uint32_t start = rig.fake().raw_position();

    rig.driver().move(5000);  // raw 56000, 26000 counts away: 2.6 s at this rate
    // real time the fake's motor travels before the mid-travel check
    std::this_thread::sleep_for(100ms);
    CHECK(rig.fake().moving());
    CHECK(rig.fake().raw_position() > start);
    CHECK(rig.fake().raw_position() < 56000U);

    rig.fake().set_travel_rate(1000000);  // the rest of the way in a few ms
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (rig.driver().get_is_moving() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(5ms);
        rig.tick();
    }
    CHECK_FALSE(rig.driver().get_is_moving());
    CHECK(rig.driver().get_position() == 5000);
}

// Falsified by: fake_celestron_focuser.h:respond() case 0x24 clears target_ without first calling advance_locked()
// (the halt leaves the encoder at its start) or leaves target_ set (the motor keeps travelling).
TEST_CASE("Celestron Focuser Driver - FakeCelestronFocuser travel mode: a Halt stops the travelling motor where it is",
          "[celestron][focuser][unit][fake]") {
    CelestronRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_limits(1000, 61000);
    rig.fake().set_travel_rate(10000);
    REQUIRE(rig.connect());
    const std::uint32_t start = rig.fake().raw_position();

    rig.driver().move(5000);
    // real time the motor travels before the halt
    std::this_thread::sleep_for(100ms);
    rig.driver().halt();
    CHECK_FALSE(rig.fake().moving());
    const std::uint32_t stopped = rig.fake().raw_position();
    CHECK(stopped > start);
    CHECK(stopped < 56000U);
    // real time a running motor would travel
    std::this_thread::sleep_for(50ms);
    CHECK(rig.fake().raw_position() == stopped);
}

#ifdef ALPACACORE_ENABLE_GEMINI
TEST_CASE("Celestron Focuser Driver - the test seams refuse another vendor's driver",
          "[celestron][focuser][unit][test-seams]") {
    auto other = alpacacore::vendor::gemini::create_gemini_focuser(0, "/dev/null");
    CHECK_THROWS_AS(alpacacore::vendor::celestron::seams_for_testing(*other), std::bad_cast);
}
#endif
