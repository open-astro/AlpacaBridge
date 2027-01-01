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

// The SVBONY SV242 focuser over FakeSvbonySv242: the frame helpers, the driver on a fake task clock, and the scan.
// The disconnected cases (NotConnected on every member, unsupported actions) are the contract sweep's.

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/svbony/svbony_sv242_focuser_driver.h>
#include <alpacacore/vendor/svbony/svbony_sv242_protocol_wrapper.h>
#include <alpacacore/version.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>

#include "../src/catalog/builtin_descriptors.h"
#include "catch2_compat.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_svbony_sv242.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace AlpacaError = alpacacore::AlpacaError;
namespace sv = alpacacore::vendor::svbony;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::write_einval;
using alpacacore::test::WriteSeam;
using Fake = alpacacore::test::FakeSvbonySv242;
using namespace std::chrono_literals;

namespace {

constexpr auto kTick = 300ms;  // over the 250 ms poll period: one advance is one poll
constexpr const char* kAbsentPort = "/dev/svbony-sv242-absent";

struct Rig : alpacacore::test::PolledRig<Fake, alpacacore::FocuserDriver> {
    Rig()
        : PolledRig({kTick, 15000ms}, [](Fake& fake, FakeTaskClock& clock) {
              return sv::create_svbony_sv242_focuser(0, fake.slave_path(), clock);
          }) {}
};

// Every command code the driver may send: reads, Stop and MoveTo. Anything else changes a stored setting.
bool only_reads_and_motion(const Fake& fake) {
    for (const auto& request : fake.requests()) {
        if (std::string("\x09\x0A\x0B\x0C\x0F\x14\x15").find(static_cast<char>(request.command)) == std::string::npos) {
            return false;
        }
    }
    return true;
}

std::string add_port(alpacacore::test::FakeUsbSerialTree& tree, const std::string& node, const Fake& fake,
                     const std::string& by_id = "") {
    return tree.add_linked_port(node, fake.slave_path(), "1a86", "", "USB Serial", by_id);
}

// The speed saved on a port, and a change of it.
speed_t port_speed(const std::string& path, bool park = false) {
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    REQUIRE(fd >= 0);
    struct termios tty = {};
    REQUIRE(tcgetattr(fd, &tty) == 0);
    if (park) {
        cfsetspeed(&tty, B0);
        REQUIRE(tcsetattr(fd, TCSANOW, &tty) == 0);
    }
    ::close(fd);
    return cfgetospeed(&tty);
}

}  // namespace

TEST_CASE("SVBONY SV242 protocol - requests match the documented bytes", "[svbony][focuser][unit]") {
    CHECK(sv::sv242_request(sv::Sv242Command::Version) == "\x21\xAB\x05\x0A\xDB");
    // 4660 = 0x1234; the sum 0x21+0xAB+0x09+0x0C+0x12+0x34 is 0x127.
    CHECK(sv::sv242_request(sv::Sv242Command::MoveTo, sv::sv242_int32(4660)) ==
          std::string("\x21\xAB\x09\x0C\x00\x00\x12\x34\x27", 9));
    CHECK(sv::sv242_int32(-2) == "\xFF\xFF\xFF\xFE");
}

TEST_CASE("SVBONY SV242 protocol - a frame is found behind noise and damage", "[svbony][focuser][unit]") {
    sv::Sv242Frame frame;
    const std::string good = Fake::frame(0x14, "\x01");

    std::string buffer = "boot!\n\x21\x21" + good + "rest";
    CHECK(sv::sv242_take_frame(buffer, frame) == 0);
    CHECK(frame.command == 0x14);
    CHECK(frame.data == "\x01");
    CHECK(buffer == "rest");

    std::string damaged = good;
    damaged.back() = static_cast<char>(damaged.back() + 1);
    buffer = damaged + good;
    CHECK(sv::sv242_take_frame(buffer, frame) == 0);
    CHECK(buffer.empty());

    buffer = "\x21\xAB\x04" + good;  // a length below the shortest frame
    CHECK(sv::sv242_take_frame(buffer, frame) == 0);
    buffer = "\x21\xAB\x41" + good;  // and one above the longest
    CHECK(sv::sv242_take_frame(buffer, frame) == 0);

    buffer.clear();
    CHECK(sv::sv242_take_frame(buffer, frame) == 5);
    buffer = good.substr(0, 1);
    CHECK(sv::sv242_take_frame(buffer, frame) == 4);
    buffer = good.substr(0, 3);
    CHECK(sv::sv242_take_frame(buffer, frame) == 3);
    CHECK(buffer.size() == 3);  // kept for the rest of the frame
}

TEST_CASE("SVBONY SV242 protocol - replies are decoded and short ones refused", "[svbony][focuser][unit]") {
    const std::string config = Fake::int32(0xFFFFFFFE) + Fake::int32(60000) + Fake::int32(100) + Fake::int32(2000) +
                               std::string("\x02\x00\x01", 3);
    const auto parsed = sv::sv242_parse_config(config).value_or(sv::Sv242Config{});
    CHECK(parsed.position == -2);
    CHECK(parsed.max_position == 60000);
    CHECK(parsed.state == sv::kSv242StateFault);
    CHECK_FALSE(sv::sv242_parse_config(config.substr(0, 18)).has_value());

    CHECK(sv::sv242_parse_version(std::string("\x02\x03\x0C", 3)) == "2.3.12");
    CHECK_FALSE(sv::sv242_parse_version("\x02\x03").has_value());

    CHECK(sv::sv242_temperature_c(27850).value_or(-999.0) == Catch::Approx(23.5));
    CHECK(sv::sv242_temperature_c(24000).value_or(-999.0) == Catch::Approx(-15.0));
    CHECK_FALSE(sv::sv242_temperature_c(0xFFFFFFFF).has_value());
    CHECK_FALSE(sv::sv242_temperature_c(0).has_value());

    CHECK(sv::sv242_fault_text(std::string("\x00\x00\x07", 3)) == "stall, over-current, over-temperature");
    CHECK(sv::sv242_fault_text(std::string("\x00\x00\x18", 3)).empty());  // the chip and stall-detection bits
    CHECK(sv::sv242_fault_text("").empty());
}

TEST_CASE("SVBONY SV242 Driver - Defaults and metadata", "[svbony][focuser][unit]") {
    auto driver = sv::create_svbony_sv242_focuser(3, kAbsentPort);
    CHECK(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    CHECK(driver->get_device_number() == 3);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_connecting());
    CHECK(driver->get_name() == "SVBONY SV242");
    CHECK(driver->get_description() == "SVBONY SV242 electronic focuser");
    CHECK(driver->get_driver_info() == "AlpacaCore SVBONY SV242 Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_absolute());
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("SVBONY SV242 Driver - Connect reads the focuser and writes no setting", "[svbony][focuser][unit][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_connected());
    CHECK(rig.driver().get_device_firmware() == "2.3.0");
    CHECK(rig.driver().get_position() == 1000);
    CHECK(rig.driver().get_max_step() == 60000);
    CHECK(rig.driver().get_max_increment() == 60000);
    CHECK(rig.driver().get_temperature() == Catch::Approx(23.5));
    CHECK_FALSE(rig.driver().get_is_moving());
    CHECK_FALSE(rig.driver().get_temp_comp_available());
    CHECK_FALSE(rig.driver().get_temp_comp());
    require_alpaca_error([&] { rig.driver().set_temp_comp(true); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)rig.driver().get_step_size(); }, AlpacaError::PropertyNotImplemented);

    // Served from the poll's frame: no getter talks to the focuser.
    const auto before = rig.fake().requests().size();
    rig.fake().set_position(2500);
    CHECK(rig.driver().get_position() == 1000);
    CHECK(rig.fake().requests().size() == before);
    rig.tick();
    CHECK(rig.driver().get_position() == 2500);

    rig.driver().move(3000);
    rig.driver().halt();
    CHECK(only_reads_and_motion(rig.fake()));
    CHECK(rig.fake().bad_frames() == 0);

    rig.driver().set_connected(false);
    CHECK_FALSE(rig.driver().get_connected());
    CHECK_FALSE(rig.driver().get_device_firmware().has_value());
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, AlpacaError::NotConnected);
}

TEST_CASE("SVBONY SV242 Driver - a move reads moving until the focuser is there", "[svbony][focuser][unit][fake]") {
    Rig rig;
    rig.fake().set_steps_per_poll(500);
    REQUIRE(rig.connect());
    rig.driver().move(2000);
    CHECK(rig.driver().get_is_moving());  // before any poll
    rig.tick();
    CHECK(rig.driver().get_position() == 1500);
    CHECK(rig.driver().get_is_moving());
    rig.tick();
    CHECK(rig.driver().get_position() == 2000);
    CHECK_FALSE(rig.driver().get_is_moving());
}

TEST_CASE("SVBONY SV242 Driver - a move outside the travel goes to its limit", "[svbony][focuser][unit][fake]") {
    Rig rig;
    rig.fake().set_steps_per_poll(100000);
    REQUIRE(rig.connect());
    rig.driver().move(60001);
    rig.tick();
    CHECK(rig.driver().get_position() == 60000);
    rig.driver().move(-5);
    rig.tick();
    CHECK(rig.driver().get_position() == 0);

    rig.fake().set_max_position(0);
    rig.tick();
    const int moves = rig.fake().count(0x0C);
    require_alpaca_error([&] { rig.driver().move(500); }, AlpacaError::InvalidOperation);
    CHECK(rig.fake().count(0x0C) == moves);
}

TEST_CASE("SVBONY SV242 Driver - Halt stops the motor and ends the move", "[svbony][focuser][unit][fake]") {
    Rig rig;
    rig.fake().set_steps_per_poll(100);
    REQUIRE(rig.connect());
    rig.driver().move(50000);
    rig.tick();
    REQUIRE(rig.driver().get_is_moving());
    rig.driver().halt();
    CHECK(rig.fake().count(0x0B) == 1);
    CHECK_FALSE(rig.driver().get_is_moving());
    rig.tick(5);
    CHECK_FALSE(rig.driver().get_is_moving());  // stopped short on request: no failure
    CHECK(rig.driver().get_position() == 1100);

    // The motion read after the Stop gets no answer: the state is the next poll's to find.
    rig.driver().move(50000);
    rig.fake().mute(0x14);
    rig.driver().halt();
    CHECK(rig.driver().get_is_moving());
    rig.fake().unmute(0x14);
    rig.tick();
    CHECK_FALSE(rig.driver().get_is_moving());
}

TEST_CASE("SVBONY SV242 Driver - a Halt with a lost reply is no failed move", "[svbony][focuser][unit][fake]") {
    Rig rig;
    rig.fake().set_steps_per_poll(100);
    REQUIRE(rig.connect());
    rig.driver().move(50000);
    rig.tick();
    rig.fake().mute(0x0B);
    require_alpaca_error([&] { rig.driver().halt(); }, AlpacaError::DriverException);
    rig.tick(6);
    CHECK_FALSE(rig.driver().get_is_moving());
    CHECK(rig.driver().get_position() == 1100);
}

TEST_CASE("SVBONY SV242 Driver - lost polls do not make a pause a failed move", "[svbony][focuser][unit][fake]") {
    Rig rig;
    rig.fake().set_steps_per_poll(100);
    REQUIRE(rig.connect());
    rig.driver().move(50000);
    rig.tick();
    rig.fake().stop_motor();
    rig.fake().mute(0x14);
    rig.tick(4);  // over the bound with no motion reply
    rig.fake().unmute(0x14);
    rig.tick();
    CHECK(rig.driver().get_is_moving());  // the first still reading
    rig.tick(4);
    require_alpaca_error([&] { (void)rig.driver().get_is_moving(); }, AlpacaError::DriverException);
}

TEST_CASE("SVBONY SV242 Driver - a move that stops short is a failed move", "[svbony][focuser][unit][fake]") {
    Rig rig;
    rig.fake().set_steps_per_poll(100);
    REQUIRE(rig.connect());
    rig.driver().move(50000);
    rig.tick();
    std::string expected = "The SV242 stopped at 1100 on the way to 50000";
    const std::string reason = GENERATE("", ": motor fault (stall)", ": motor fault");
    CAPTURE(reason);
    if (reason.empty()) {
        rig.fake().stop_motor();
    } else if (reason == ": motor fault") {  // the diagnostics do not answer
        rig.fake().fault_motor(0x01);
        rig.fake().fail(0x15);
    } else {
        rig.fake().fault_motor(0x01);
    }
    expected += reason;
    rig.tick();
    CHECK(rig.driver().get_is_moving());  // still for less than the bound: it may be a pause
    rig.tick(4);
    CHECK(alpaca_error_message([&] { (void)rig.driver().get_is_moving(); }, AlpacaError::DriverException) == expected);
    CHECK(rig.driver().get_position() == 1100);
    CHECK(rig.driver().get_connected());
    rig.tick(3);
    require_alpaca_error([&] { (void)rig.driver().get_is_moving(); }, AlpacaError::DriverException);

    SECTION("the next Move clears it") {
        rig.fake().set_steps_per_poll(100000);
        rig.driver().move(2000);
        CHECK(rig.driver().get_is_moving());
        rig.tick();
        CHECK_FALSE(rig.driver().get_is_moving());
    }
    SECTION("a reconnect clears it") {
        rig.driver().set_connected(false);
        REQUIRE(rig.connect());
        CHECK_FALSE(rig.driver().get_is_moving());
    }
}

TEST_CASE("SVBONY SV242 Driver - a lost reply may be a running motor, a refusal is not",
          "[svbony][focuser][unit][fake]") {
    Rig rig;
    rig.fake().set_steps_per_poll(100000);
    REQUIRE(rig.connect());
    SECTION("no reply") {
        rig.fake().mute(0x0C);
        require_alpaca_error([&] { rig.driver().move(2000); }, AlpacaError::DriverException);
        CHECK(rig.driver().get_is_moving());
        rig.tick();
        CHECK(rig.driver().get_position() == 2000);
    }
    SECTION("refused") {
        rig.fake().set_refuse_moves(true);
        require_alpaca_error([&] { rig.driver().move(2000); }, AlpacaError::DriverException);
    }
    SECTION("not sent") {
        const WriteSeam seam(write_einval);
        CHECK(alpaca_error_message([&] { rig.driver().move(2000); }, AlpacaError::DriverException) ==
              "Could not send command 12 to the SV242");
        CHECK(rig.driver().get_connected());
    }
    SECTION("answered with an error frame") {
        rig.fake().set_refuse_moves(true);
        rig.fake().fail(0x0C);
        require_alpaca_error([&] { rig.driver().move(2000); }, AlpacaError::DriverException);
    }
    CHECK_FALSE(rig.driver().get_is_moving());
}

TEST_CASE("SVBONY SV242 Driver - Temperature follows the sensor", "[svbony][focuser][unit][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    SECTION("no sensor") {
        rig.fake().set_temperature_raw(0xFFFFFFFF);
        rig.tick(8);
        require_alpaca_error([&] { (void)rig.driver().get_temperature(); }, AlpacaError::PropertyNotImplemented);
    }
    SECTION("a sensor that stops answering") {
        rig.fake().fail(0x09);
        rig.tick(8);
        CHECK(rig.driver().get_temperature() == Catch::Approx(23.5));  // one missed read
        rig.tick(static_cast<int>(alpacacore::util::kLinkStalenessBound / kTick) + 1);
        require_alpaca_error([&] { (void)rig.driver().get_temperature(); }, AlpacaError::DriverException);
    }
    SECTION("a reading that is cut short") {
        rig.fake().shorten(0x09);
        rig.tick(8);
        CHECK(rig.driver().get_temperature() == Catch::Approx(23.5));  // the last whole reading
    }
    CHECK(rig.driver().get_position() == 1000);
}

TEST_CASE("SVBONY SV242 Driver - noise ahead of the replies does no harm", "[svbony][focuser][unit][fake]") {
    Rig rig;
    rig.fake().set_noise("ets Jul 29 2019\r\n" + Fake::frame(0x01, Fake::int32(77)));
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_position() == 1000);
}

TEST_CASE("SVBONY SV242 Driver - a focuser that stops answering faults, then loses the link",
          "[svbony][focuser][unit][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.fake().set_muted(true);
    rig.tick(3);
    CHECK(rig.driver().get_connected());
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, AlpacaError::DriverException);
    // A stop still goes out.
    rig.fake().set_muted(false);
    CHECK_NOTHROW(rig.driver().halt());
    CHECK(rig.fake().count(0x0B) == 1);
    rig.fake().set_muted(true);
    rig.settle_tick(alpacacore::util::kLinkStalenessBound);
    rig.settle_tick(kTick);
    CHECK_FALSE(rig.driver().get_connected());
    require_alpaca_error([&] { rig.driver().halt(); }, AlpacaError::NotConnected);

    rig.fake().set_muted(false);
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_position() == 1000);
}

TEST_CASE("SVBONY SV242 Driver - an unplug drops Connected at the next poll", "[svbony][focuser][unit][fake]") {
    FakeTaskClock clock;
    auto fake = std::make_unique<Fake>();
    alpacacore::test::ReplugPort port(*fake);
    auto driver = sv::create_svbony_sv242_focuser(0, port.path.string(), clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, 15000ms));
    fake->sever_link();
    clock.advance(kTick);
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connected(); }));
    // The poll ends with the link instead of failing on until the staleness bound.
    CHECK(alpacacore::test::wait_until([&] { return clock.waiter_count() == 0; }, 2000ms));
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->move(2000); }, AlpacaError::NotConnected);

    Fake back;
    back.set_position(4321);
    port.replug(back);
    driver->set_connected(true);
    CHECK(driver->get_position() == 4321);
    driver->set_connected(false);
}

// A command meets the pull before the next poll does: the port's own verdict drops Connected, with no wait for the
// poll. Falsified by: svbony_sv242_focuser_driver.cpp link_up() without its protocol_.link_alive() check (Connected
// stays true until the next poll).
TEST_CASE("SVBONY SV242 Driver - a command that meets an unplug drops Connected before the next poll",
          "[svbony][focuser][unit][fake][issue3371]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.fake().sever_link();
    // The clock stands still, so no poll runs.
    CHECK_THROWS_AS(rig.driver().halt(), alpacacore::AlpacaException);
    CHECK_FALSE(rig.driver().get_connected());
    require_alpaca_error([&] { (void)rig.driver().get_position(); }, AlpacaError::NotConnected);
    REQUIRE_NOTHROW(rig.driver().set_connected(false));
}

TEST_CASE("SVBONY SV242 Driver - a Connect with no usable focuser fails and frees the port",
          "[svbony][focuser][unit][fake]") {
    SECTION("no such port") {
        auto driver = sv::create_svbony_sv242_focuser(0, kAbsentPort);
        require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
        CHECK_FALSE(driver->get_connected());
    }
    SECTION("nothing answers") {
        Fake fake;
        fake.set_muted(true);
        auto driver = sv::create_svbony_sv242_focuser(0, fake.slave_path());
        const auto took = alpacacore::test::timed(
            [&] { require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected); });
        CHECK(took >= 4s);  // time for a focuser that restarts when the port opens
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
        fake.set_muted(false);
        CHECK_NOTHROW(driver->set_connected(true));
    }
    SECTION("it names its firmware and then reports no state") {
        Fake fake;
        fake.fail(0x0F);
        auto driver = sv::create_svbony_sv242_focuser(0, fake.slave_path());
        require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::DriverException);
        CHECK_FALSE(driver->get_connected());
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    }
}

TEST_CASE("SVBONY SV242 auto-detect - finds the focusers and leaves other ports alone",
          "[svbony][focuser][unit][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake by_id;
    Fake raw;
    Fake silent;  // another CH340 device: it does not answer
    Fake other;   // another bridge chip: never opened
    silent.set_muted(true);
    raw.set_position(4321);
    add_port(tree, "ttyUSB0", by_id, "usb-1a86_USB_Serial-if00-port0");
    add_port(tree, "ttyUSB1", silent);
    add_port(tree, "ttyUSB2", raw);
    tree.add_linked_port("ttyUSB3", other.slave_path(), "0403", "FTDI", "FT232R USB UART");

    const auto ports = sv::enumerate_sv242_ports(tree.roots());
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].by_id_name == "usb-1a86_USB_Serial-if00-port0");
    CHECK(ports[0].firmware == "2.3.0");
    CHECK(ports[1].port_path == std::filesystem::canonical(raw.slave_path()).string());
    CHECK(other.requests().empty());
    CHECK(by_id.count(0x0A) == 1);
    CHECK(by_id.requests().size() == 1);  // the probe asks for the version and nothing else

    auto driver = sv::create_svbony_sv242_focuser_by_index(0, 1, tree.roots());
    driver->set_connected(true);
    CHECK(driver->get_position() == 4321);
    driver->set_connected(false);
}

// The SV241 power box has the same bridge chip, and a change from B0 restarts it with its outputs on.
TEST_CASE("SVBONY SV242 auto-detect - the scan leaves a parked port parked", "[svbony][focuser][unit][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake focuser;
    Fake box;
    box.set_muted(true);
    add_port(tree, "ttyUSB0", focuser);
    add_port(tree, "ttyUSB1", box);
    REQUIRE(port_speed(focuser.slave_path(), true) == B0);
    REQUIRE(port_speed(box.slave_path(), true) == B0);

    CHECK(sv::enumerate_sv242_ports(tree.roots()).size() == 1);  // a focuser there is still found
    CHECK(box.count(0x0A) > 0);
    CHECK(port_speed(box.slave_path()) == B0);

    // A Connect to the focuser itself sets the real speed.
    auto driver = sv::create_svbony_sv242_focuser(0, focuser.slave_path());
    driver->set_connected(true);
    driver->set_connected(false);  // a connected port is held exclusively
    CHECK(port_speed(focuser.slave_path()) == B115200);
}

TEST_CASE("SVBONY SV242 auto-detect - refusals", "[svbony][focuser][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    CHECK(alpaca_error_message([&] { (void)sv::resolve_svbony_sv242_port(0, tree.roots()); },
                               AlpacaError::NotConnected) ==
          alpacacore::util::serial_auto_detect_failed_message("SVBONY SV242"));
    Fake fake;
    add_port(tree, "ttyUSB0", fake);
    for (const int index : {-1, 1}) {
        require_alpaca_error([&] { (void)sv::resolve_svbony_sv242_port(index, tree.roots()); },
                             AlpacaError::InvalidValue);
    }
    require_alpaca_error([] { (void)sv::create_svbony_sv242_focuser_deferred(0, {}); }, AlpacaError::InvalidValue);
    CHECK_FALSE(sv::probe_sv242_port(kAbsentPort));  // a port that does not open
}

namespace {
alpacacore::test::DeferredFactory<std::string> deferred() {
    return [](alpacacore::util::ConnectionResolver<std::string> resolver) -> std::unique_ptr<alpacacore::AlpacaDriver> {
        return sv::create_svbony_sv242_focuser_deferred(0, std::move(resolver));
    };
}
std::string spawn(std::unique_ptr<Fake>& fake) {
    auto next = std::make_unique<Fake>();
    fake = std::move(next);
    return fake->slave_path();
}
}  // namespace

TEST_CASE("SVBONY SV242 auto-detect - the scan runs at Connect", "[svbony][focuser][unit][fake]") {
    std::unique_ptr<Fake> fake;
    SECTION("an index entry is created with no focuser plugged in") {
        const alpacacore::test::FakeUsbSerialTree empty;
        auto driver = sv::create_svbony_sv242_focuser_by_index(0, 0, empty.roots());
        require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    }
    SECTION("a failed scan refuses the Connect") {
        alpacacore::test::check_deferred_connect_refused<std::string>(deferred(), "nothing answered the probe");
    }
    SECTION("the port found is used again") {
        alpacacore::test::check_deferred_connect_reuses_endpoint<std::string>(deferred(), [&] { return spawn(fake); });
    }
    SECTION("a port that died is looked for again") {
        alpacacore::test::check_deferred_connect_re_resolves<std::string>(deferred(), [&] { return spawn(fake); });
    }
}

TEST_CASE("SVBONY SV242 catalog - the connection type picks the port", "[svbony][focuser][catalog][fake]") {
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_svbony_schema(catalog);
    alpacacore::catalog::register_svbony_focuser_factory(catalog);
    Fake fake;
    alpacacore::catalog::DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", fake.slave_path());
    auto driver = catalog.create({"svbony", alpacacore::DeviceType::Focuser}, config, 2);
    REQUIRE(driver);
    CHECK(driver->get_device_number() == 2);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}
