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

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/gemini/gemini_focuser_driver.h>
#include <alpacacore/vendor/gemini/gemini_protocol_wrapper.h>
#include <alpacacore/version.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_gemini_focuser.h"
#include "fake_pty_write.h"
#include "fake_usb_serial_tree.h"

namespace {

using alpacacore::test::require_alpaca_error;
namespace gemini = alpacacore::vendor::gemini;

// More than the wrapper's 32-byte reply cap, and more than the probe's 5-byte read, with no '#'.
const std::string kOverflowReply(40, 'x');

// The message and code @p fn throws (code 0 when it returns).
std::pair<int, std::string> error_of(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        return {e.error_code(), e.what()};
    }
    return {0, ""};
}

} // namespace

TEST_CASE("Gemini Focuser Driver - Defaults", "[gemini][focuser][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "Gemini Automatic Astro Focuser Pro");
}

TEST_CASE("Gemini Focuser Driver - Metadata", "[gemini][focuser][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, "/dev/ttyUSB0");

    CHECK(driver->get_description() == "Gemini Automatic Astro Focuser Pro Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Gemini Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "GEMINI_FOCUSER_0");
}

TEST_CASE("Gemini Focuser Driver - Disconnected Behavior", "[gemini][focuser][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(1, "/dev/ttyUSB0");

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_absolute() == true);
    // open-astro#309: TempCompAvailable and TempComp are properties, so a
    // disconnected read refuses rather than answering. These used to assert
    // the value, which is what let the missing connection check survive.
    // This focuser DOES support temperature compensation, so the connected
    // answer is true -- all the more reason the disconnected read must refuse
    // instead of reporting a capability nobody has asked the hardware about.
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_supported_actions().empty());

    // Platform 7 DeviceState: while disconnected the operational getters throw
    // and are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list; the old non-compliant "Connected"
    // entry is gone.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);

    require_alpaca_error([&]() { driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_step(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_increment(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(0); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&]() { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Gemini Focuser Driver - Connecting State", "[gemini][focuser][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_connecting() == false);
    REQUIRE(driver->get_connected() == false);
}

TEST_CASE("Gemini Focuser Driver - Device Number Assignment", "[gemini][focuser][unit]") {
    auto driver0 = alpacacore::vendor::gemini::create_gemini_focuser(0, "/dev/ttyUSB0");
    auto driver1 = alpacacore::vendor::gemini::create_gemini_focuser(1, "/dev/ttyUSB1");
    auto driver5 = alpacacore::vendor::gemini::create_gemini_focuser(5, "/dev/ttyUSB2");

    REQUIRE(driver0->get_device_number() == 0);
    REQUIRE(driver1->get_device_number() == 1);
    REQUIRE(driver5->get_device_number() == 5);
}

TEST_CASE("Gemini Focuser Driver - Unique IDs", "[gemini][focuser][unit]") {
    auto driver0 = alpacacore::vendor::gemini::create_gemini_focuser(0, "/dev/ttyUSB0");
    auto driver1 = alpacacore::vendor::gemini::create_gemini_focuser(1, "/dev/ttyUSB1");

    REQUIRE(driver0->get_unique_id() != driver1->get_unique_id());
    CHECK(driver0->get_unique_id() == "GEMINI_FOCUSER_0");
    CHECK(driver1->get_unique_id() == "GEMINI_FOCUSER_1");
}

TEST_CASE("Gemini Focuser Driver - concurrent set_connected(true) is one transition (#333)",
          "[gemini][focuser][concurrency]") {
    // The focuser was the only Gemini driver without a transition mutex, so
    // set_connected() was a check-then-act on a plain atomic. Two HTTP workers
    // could both observe connected_ == false and both reach
    // protocol_.connect(), which assigns serial_fd_ with no prior close, so
    // the first descriptor leaks for the life of the process. (Not an MCU
    // reset: the first fd is still open and connect_serial() clears HUPCL,
    // so a second open() on a live tty raises no DTR edge.)
    //
    // The window is the handshake ladder, up to ~9.1 s on hardware. The fake
    // holds its handshake reply so the race is reproducible rather than
    // timing-dependent.
    alpacacore::test::FakeGeminiFocuser fake;
    fake.set_handshake_delay(std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake.slave_path());

    std::atomic<int> failures{0};
    std::vector<std::thread> workers;
    for (int i = 0; i < 2; ++i) {
        workers.emplace_back([&] {
            try {
                driver->set_connected(true);
            } catch (const std::exception&) {
                ++failures;
            }
        });
    }
    for (auto& w : workers) {
        w.join();
    }

    // Neither caller may fail: both asked for a state the driver is already
    // reaching. Without the transition mutex the loser reaches the wrapper,
    // whose already-connected guard throws.
    CHECK(failures.load() == 0);
    CHECK(driver->get_connected());
    // Exactly one connect reached the wire. Without either fix this is 2, and
    // the first descriptor is the one that leaks.
    CHECK(fake.connects() == 1);

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Gemini protocol wrapper - a second connect on a live wrapper throws (#333)",
          "[gemini][focuser][concurrency]") {
    // The driver's transition mutex keeps this unreachable through the
    // driver, so the guard is pinned directly: a live wrapper refuses a
    // second connect with InvalidOperation instead of leaking the first
    // descriptor.
    alpacacore::test::FakeGeminiFocuser fake;
    alpacacore::vendor::gemini::GeminiProtocolWrapper wrapper;
    alpacacore::vendor::gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    CHECK(wrapper.connect(config) > 0);
    CHECK(wrapper.is_connected());
    require_alpaca_error([&]() { wrapper.connect(config); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.is_connected());
    CHECK(fake.connects() == 1);  // the refused connect never reached the wire
    wrapper.disconnect();
    CHECK_FALSE(wrapper.is_connected());
}

TEST_CASE("Gemini Focuser Driver - a connect racing a disconnect settles once (#333)",
          "[gemini][focuser][concurrency]") {
    // The same unguarded serial_fd_ a second connect overwrites is the one a
    // concurrent disconnect closes, so the two must not interleave either.
    alpacacore::test::FakeGeminiFocuser fake;
    fake.set_handshake_delay(std::chrono::milliseconds(200));
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake.slave_path());

    std::atomic<int> failures{0};
    auto flip = [&](bool target) {
        try {
            driver->set_connected(target);
        } catch (const std::exception&) {
            ++failures;
        }
    };

    for (int round = 0; round < 5; ++round) {
        std::thread up(flip, true);
        std::thread down(flip, false);
        up.join();
        down.join();
        CHECK(failures.load() == 0);
        // Whichever won, the driver is in a definite state and the link
        // agrees with it: a getter must not throw NotConnected while
        // get_connected() reports true.
        if (driver->get_connected()) {
            CHECK_NOTHROW(driver->get_position());
        }
        driver->set_connected(false);
    }
    CHECK_FALSE(driver->get_connected());

    // Fixed order: the disconnect is asked for while the connect is mid-handshake. Serialized by the
    // transition lock it runs after the connect and wins, so the driver ends disconnected with one
    // handshake on the wire. Unserialized, the disconnect returns early and the connect wins.
    const int connects_before = fake.connects();
    std::thread up(flip, true);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (fake.connects() == connects_before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    REQUIRE(fake.connects() == connects_before + 1);
    std::thread down(flip, false);
    up.join();
    down.join();
    CHECK(failures.load() == 0);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.connects() == connects_before + 1);
}

TEST_CASE("Gemini Focuser Driver - connect/disconnect cycles reuse the port cleanly (#333)",
          "[gemini][focuser][concurrency]") {
    // The already-connected guard must not break the ordinary sequential
    // reconnect the web UI does every time a device is re-enabled.
    alpacacore::test::FakeGeminiFocuser fake;
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake.slave_path());

    for (int i = 0; i < 3; ++i) {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK_NOTHROW(driver->get_position());
        driver->set_connected(false);
        REQUIRE_FALSE(driver->get_connected());
    }
    // One handshake per connect, no more.
    CHECK(fake.connects() == 3);
}

// open-astro#309 follow-up: with the connection check answering first, nothing
// else asserts this focuser's CONNECTED capability answers. Gemini is the one
// of the five that really supports temperature compensation, so
// TempCompAvailable == true is a claim worth pinning rather than losing.
TEST_CASE("Gemini Focuser Driver - connected, TempCompAvailable is true", "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_temp_comp_available() == true);

    // BOTH branches: an assertion that only ever sees "off" says nothing about
    // the ":24#" round trip. The fake defaults to "10#" (off); "11#" is the
    // reading that can only come back from a round trip that actually happened.
    // TempComp is served from the polled frame (#2695): a new reading arrives with the connect's first poll.
    CHECK(driver->get_temp_comp() == false);
    driver->set_connected(false);
    fake.set_temp_comp_reply(true);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_temp_comp() == true);

    driver->set_connected(false);
}

TEST_CASE("Gemini Focuser Driver - a failed TempComp read raises DriverException, not false",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake.slave_path());
    fake.set_garbage_temp_comp(true);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // ASCOM: a property that cannot read its value raises, it does not report "off" (issue #1478).
    int code = -1;
    try {
        (void)driver->get_temp_comp();
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::DriverException);

    driver->set_connected(false);
}

// Decision 0016 rule 3 (#1840): MaxStep is a limit, read once at the end of connect and published; MaxStep and
// MaxIncrement never wait on the wire.
// Falsified by: gemini_focuser_driver.cpp get_max_step() returns protocol_.get_max_position() again (every MaxStep
//   and MaxIncrement read sends :08#).
TEST_CASE("Gemini Focuser Driver - MaxStep is read once at connect and served without the wire (#1840)",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.count(":08#") == 1);

    for (int i = 0; i < 3; ++i) {
        CHECK(driver->get_max_step() == 50000);
        CHECK(driver->get_max_increment() == 50000);
    }
    CHECK(fake.count(":08#") == 1);

    // A reconnect reads it again, once.
    driver->set_connected(false);
    require_alpaca_error([&]() { (void)driver->get_max_step(); }, alpacacore::AlpacaError::NotConnected);
    fake.set_max_position(42000);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_max_step() == 42000);
    CHECK(fake.count(":08#") == 2);
    driver->set_connected(false);
}

// Falsified by: gemini_focuser_driver.cpp move() reads protocol_.get_max_position() again for its clamp (the move
//   then stops at the focuser's new 30000 and sends a second :08#).
TEST_CASE("Gemini Focuser Driver - Move clamps to the MaxStep published at connect (#1840)",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    fake.set_max_position(30000);  // behind the driver's back: the published limit stays 50000

    driver->move(60000);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (fake.position() != 50000 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));  // real time: the fake's reader applies the :05
    }
    CHECK(fake.position() == 50000);
    CHECK(fake.count(":0550000#") == 1);
    CHECK(fake.count(":08#") == 1);
    driver->set_connected(false);
}

// A connect that cannot read the limit cannot publish it, so it fails and releases the port.
// Falsified by: gemini_focuser_driver.cpp set_connected() catch around get_max_position() sets max_step = 0 (the
//   connect then succeeds and serves a MaxStep the focuser never reported).
TEST_CASE("Gemini Focuser Driver - A connect whose MaxStep read fails is refused (#1840)",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    fake.set_garbage_max_position(true);
    auto driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake.slave_path());
    std::string what;
    int code = 0;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        what = e.what();
        code = e.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(what == "Gemini focuser did not report its maximum position");
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    CHECK(fake.count(":00#") == 0);  // no state poll was started

    fake.set_garbage_max_position(false);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("Gemini protocol wrapper - a late reply to the previous command is discarded",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    alpacacore::vendor::gemini::GeminiProtocolWrapper wrapper;
    alpacacore::vendor::gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(wrapper.connect(config) > 0);

    // A reply that missed its command's read window is still in the tty buffer.
    fake.push_unsolicited("P999#");
    CHECK(wrapper.get_position() == fake.position());

    // A stale byte queued before a blind write must not shift the next read.
    fake.push_unsolicited("P888#");
    wrapper.move_to(2000);
    CHECK(wrapper.get_position() == 2000);
    wrapper.disconnect();
}

// A device that drops off the bus between the command and its reply: the wrapper reports the hangup and the
// errno at once, not a read timeout after serial_timeout_s.
// Falsified by: gemini_protocol_wrapper.cpp:788 read_response() sending ReadOutcome::LinkDead to the timeout branch
// (the message reads "Read timeout" and the call takes the full serial_timeout_s).
TEST_CASE("Gemini protocol wrapper - a hangup before the reply throws serial link lost with the errno",
          "[gemini][focuser][unit][link-dead]") {
    alpacacore::test::FakeGeminiFocuser fake;
    alpacacore::vendor::gemini::GeminiProtocolWrapper wrapper;
    alpacacore::vendor::gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    wrapper.connect(config);
    fake.hold_next_reply(std::chrono::milliseconds(300));  // the fake sits on the :00# reply while the cable is pulled
    const int asked = fake.count(":00#");
    std::thread pull([&] {
        static_cast<void>(alpacacore::test::wait_until([&] { return fake.count(":00#") > asked; }));
        fake.unplug();
    });
    const auto start = std::chrono::steady_clock::now();
    std::string what;
    try {
        wrapper.get_position();
        FAIL("a hung-up port must not return a value");
    } catch (const alpacacore::AlpacaException& ex) {
        what = ex.what();
    }
    pull.join();
    CHECK(what == "Serial link lost (errno 5)");
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
    try {
        wrapper.disconnect();
    } catch (...) {
    }
}

// Issue #2262: EBADF on the focuser's own fd is a lost link, as on every serial vendor (the shared
// util::SerialLink verdict). Before #2262 this wrapper's comment said "EBADF is not one": the write failed with
// DriverException "Write failed", link_alive() stayed true and Connected kept reading true over a dead fd.
// Falsified by: gemini_protocol_wrapper.cpp write_data() calling util::tty_write_all(link_.fd(), ...) instead of
// link_.write_all() (no verdict), or serial_link.h is_serial_loss_errno() leaving EBADF out.
TEST_CASE("Gemini protocol wrapper - EBADF on a command write is a lost link with the errno",
          "[gemini][focuser][unit][link-lost][issue2262]") {
    alpacacore::test::FakeGeminiFocuser fake;
    alpacacore::vendor::gemini::GeminiProtocolWrapper wrapper;
    alpacacore::vendor::gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    wrapper.connect(config);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    std::string what;
    require_alpaca_error(
        [&]() {
            try {
                wrapper.get_position();
            } catch (const alpacacore::AlpacaException& ex) {
                what = ex.what();
                throw;
            }
        },
        alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Serial link lost (errno 9)");
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
    // The port was released at the loss (the fd number now names nothing of ours); the reason stays.
    CHECK(alpacacore::test::fds_open_on(fake.slave_path()) == before);

    wrapper.disconnect();
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());  // decision 0009 rule 5: a Disconnect clears the reason
}

TEST_CASE("Gemini FakeGeminiFocuser - a reply override and a before-reply hook answer one command",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(wrapper.connect(config) == 311);

    std::atomic<int> hooked{0};
    fake.before_reply_to(":13#", [&] { ++hooked; });
    fake.set_reply_override(":11#", "O0#");
    CHECK(wrapper.get_coil_power() == false);  // the fake's own answer is O1#
    CHECK(hooked.load() == 0);
    CHECK(wrapper.get_reverse_direction() == false);
    CHECK(hooked.load() == 1);
    CHECK(wrapper.get_reverse_direction() == false);
    CHECK(hooked.load() == 1);  // one shot
    fake.set_reply_override(":11#", "");
    CHECK(wrapper.get_coil_power() == true);
    wrapper.disconnect();
}

TEST_CASE("Gemini protocol wrapper - every query and setting goes out as its own command",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(wrapper.connect(config) == 311);

    CHECK(wrapper.get_coil_power() == true);
    CHECK(wrapper.get_reverse_direction() == false);
    CHECK(wrapper.get_temp_coefficient() == 0);
    CHECK(wrapper.get_step_mode() == 1);
    CHECK(wrapper.get_speed() == 2);

    wrapper.set_max_position(40000);
    wrapper.set_coil_power(true);
    wrapper.set_reverse_direction(true);
    wrapper.set_temperature_celsius();
    wrapper.set_temp_coefficient(5);
    wrapper.goto_home();
    wrapper.set_step_mode(4);
    wrapper.sync_position(1234);
    wrapper.set_speed(1);
    CHECK(wrapper.get_max_position() == 40000);  // the fake applied the :07, and the read waits behind every write

    for (const char* cmd : {":07040000#", ":121#", ":141#", ":225#", ":28#", ":304#", ":311234#", ":1501#"}) {
        INFO(cmd);
        CHECK(fake.count(cmd) == 1);
    }
    CHECK(fake.count(":16#") == 2);  // one from the connect, one asked for
    wrapper.disconnect();
}

TEST_CASE("Gemini protocol wrapper - a reply its parser rejects throws DriverException for every query",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(wrapper.connect(config) == 311);

    const std::vector<std::pair<const char*, std::function<void()>>> queries = {
        {":00#", [&] { (void)wrapper.get_position(); }},
        {":01#", [&] { (void)wrapper.is_moving(); }},
        {":03#", [&] { (void)wrapper.get_firmware_version(); }},
        {":06#", [&] { (void)wrapper.get_temperature(); }},
        {":08#", [&] { (void)wrapper.get_max_position(); }},
        {":11#", [&] { (void)wrapper.get_coil_power(); }},
        {":13#", [&] { (void)wrapper.get_reverse_direction(); }},
        {":24#", [&] { (void)wrapper.get_temp_comp_enabled(); }},
        {":26#", [&] { (void)wrapper.get_temp_coefficient(); }},
        {":29#", [&] { (void)wrapper.get_step_mode(); }},
        {":43#", [&] { (void)wrapper.get_speed(); }},
    };
    for (const auto& [cmd, query] : queries) {
        INFO(cmd);
        fake.set_reply_override(cmd, "?x#");
        const auto [code, what] = error_of(query);
        CHECK(code == alpacacore::AlpacaError::DriverException);
        CHECK(what.rfind("Failed to parse", 0) == 0);
        CHECK(what.find("?x#") != std::string::npos);
    }
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
}

TEST_CASE("Gemini protocol wrapper - a reply past the read cap throws Response too long",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(wrapper.connect(config) == 311);
    // A valid numeric response whose terminator is the 33rd byte must still be rejected.
    fake.set_reply_override(":00#", "P" + std::string(30, '0') + "7#");
    const auto [code, what] = error_of([&] { (void)wrapper.get_position(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(what == "Response too long");
    CHECK(wrapper.link_alive());
    wrapper.disconnect();
}

TEST_CASE("Gemini protocol wrapper - each listed baud rate sets the line, any other falls back to 9600",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    const std::vector<std::pair<int, speed_t>> rates = {
        {19200, B19200}, {38400, B38400}, {57600, B57600}, {115200, B115200}, {4800, B9600}};
    for (const auto& [rate, speed] : rates) {
        INFO(rate);
        gemini::GeminiProtocolWrapper wrapper;
        gemini::ConnectionConfig config;
        config.serial_port = fake.slave_path();
        config.baud_rate = rate;
        REQUIRE(wrapper.connect(config) == 311);
        struct termios tty {};
        REQUIRE(tcgetattr(fake.keepalive_fd(), &tty) == 0);  // the keep-alive fd shares the driver's termios
        CHECK(cfgetospeed(&tty) == speed);
        wrapper.disconnect();
    }
}

// Falsified by: passing a different tty descriptor to any connect-time input/output flush.
TEST_CASE("Gemini protocol wrapper - connect leaves input queued on another tty", "[gemini][focuser][unit][fake]") {
    const int fd = GENERATE(0, 42);
    alpacacore::test::PtyPair unrelated("Gemini unrelated tty");
    termios mode{};
    REQUIRE(tcgetattr(unrelated.keepalive_fd(), &mode) == 0);
    cfmakeraw(&mode);
    REQUIRE(tcsetattr(unrelated.keepalive_fd(), TCSANOW, &mode) == 0);

    // Give the unrelated tty the exact descriptor used by the source mutations.
    const alpacacore::test::ScopedTestFdAlias alias(fd, unrelated.keepalive_fd());

    const std::string queued = "unrelated reply";
    const std::atomic<bool> stop{false};
    REQUIRE(alpacacore::test::pty_write_bounded(unrelated.master_fd(), queued, stop) == queued.size());
    int ready = 0;
    REQUIRE(alpacacore::test::wait_until(
        [&] { return ioctl(fd, FIONREAD, &ready) == 0 && ready == static_cast<int>(queued.size()); },
        std::chrono::seconds(5)));

    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(wrapper.connect(config) == 311);
    REQUIRE(ioctl(fd, FIONREAD, &ready) == 0);
    CHECK(ready == static_cast<int>(queued.size()));
}

TEST_CASE("Gemini protocol wrapper - connect discards Celsius chatter before the speed command",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    static alpacacore::test::FakeGeminiFocuser* focuser;
    static bool queued_chatter;
    focuser = &fake;
    queued_chatter = false;
    struct RestoreWrite {
        alpacacore::util::TtyWriteFn previous;
        ~RestoreWrite() { alpacacore::util::tty_write_syscall_for_testing().store(previous); }
    } restore{alpacacore::util::tty_write_syscall_for_testing().exchange(
        [](int fd, const void* bytes, std::size_t size) -> ssize_t {
            const auto written = ::write(fd, bytes, size);
            if (written == 4 && std::string_view(static_cast<const char*>(bytes), size) == ":16#") {
                const std::string chatter = "Celsius ack";
                focuser->push_unsolicited(chatter);
                queued_chatter = alpacacore::test::wait_until([&] {
                    int waiting = 0;
                    return ioctl(fd, FIONREAD, &waiting) == 0 && waiting == static_cast<int>(chatter.size());
                });
            }
            return written;
        })};

    int pending_before_speed = -1;
    using Level = alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(Level::Trace, [&](Level level, std::string_view message) {
        if (level == Level::Trace && message == "Command (blind): :1502#") {
            (void)ioctl(fake.keepalive_fd(), FIONREAD, &pending_before_speed);
        }
    });
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(wrapper.connect(config) == 311);
    REQUIRE(queued_chatter);
    CHECK(pending_before_speed == 0);
}

TEST_CASE("Gemini protocol wrapper - a write that fails without losing the port throws DriverException",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    REQUIRE(wrapper.connect(config) == 311);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // a 4-byte write is EINVAL, not a loss errno

    const auto [code, what] = error_of([&] { (void)wrapper.get_position(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(what == "Write failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK(wrapper.link_alive());
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
}

TEST_CASE("Gemini protocol wrapper - a port that stops taking writes after the handshake still connects",
          "[gemini][focuser][unit][fake][link-lost]") {
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    std::atomic<bool> swapped{false};
    // Read-only from the handshake on: the :03# reply still reads, the :16# and :1502# writes meet EBADF.
    fake.before_reply_to(":03#", [&] {
        const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
        swapped.store(fd >= 0 && alpacacore::test::replace_fd_on_tty(fd, fake.slave_path(), O_RDONLY));
    });

    CHECK(wrapper.connect(config) == 311);
    REQUIRE(swapped.load());
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
    CHECK(fake.count(":16#") == 0);    // the Celsius write failed and was skipped
    CHECK(fake.count(":1502#") == 0);  // so was the speed write
    // The next exchange meets the same fd and reports the loss.
    const auto [code, what] = error_of([&] { (void)wrapper.get_position(); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Serial link lost (errno 9)");
    wrapper.disconnect();
}

TEST_CASE("Gemini Focuser Driver - a handshake that never parses fails the connect without a rescan",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    fake.set_reply_override(":03#", kOverflowReply);  // each attempt throws Response too long at once
    std::atomic<int> resolves{0};
    auto driver = gemini::create_gemini_focuser_deferred(0, [&] {
        ++resolves;
        gemini::ConnectionConfig config;
        config.serial_port = fake.slave_path();
        return config;
    });

    const auto [code, what] = error_of([&] { driver->set_connected(true); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini focuser handshake failed after 3 attempts");
    CHECK(fake.count(":03#") == 3);
    CHECK(resolves.load() == 1);
    // The second connect retries the port the first one resolved: a present port that answers wrong is not
    // stale, so no scan runs.
    CHECK(error_of([&] { driver->set_connected(true); }).first == alpacacore::AlpacaError::NotConnected);
    CHECK(fake.count(":03#") == 6);
    CHECK(resolves.load() == 1);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("Gemini Focuser Driver - DeviceFirmware is the connect's firmware read, empty when that read fails",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    auto driver = gemini::create_gemini_focuser(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::optional<std::string>("311"));
    driver->set_connected(false);
    CHECK_FALSE(driver->get_device_firmware().has_value());

    const std::string invalid_firmware = GENERATE(std::string("F0#"), std::string("?x#"));
    // The handshake has already chosen its reply before the hook changes the next query's reply.
    fake.before_reply_to(":03#", [&] { fake.set_reply_override(":03#", invalid_firmware); });
    driver->set_connected(true);
    CHECK(driver->get_connected());  // a failed firmware query does not fail the connect
    CHECK_FALSE(driver->get_device_firmware().has_value());
    driver->set_connected(false);
}

TEST_CASE("Gemini Focuser Driver - connected, StepSize is PropertyNotImplemented and a Move below 0 goes to 0",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    auto driver = gemini::create_gemini_focuser(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_step_size(); }, alpacacore::AlpacaError::PropertyNotImplemented);

    driver->move(-25);
    CHECK(alpacacore::test::wait_until([&] { return fake.count(":05") == 1; }));
    CHECK(fake.count(":050#") == 1);
    CHECK(fake.position() == 0);
    driver->set_connected(false);
}

TEST_CASE("Gemini Focuser Driver - a vanished configured port reports NotConnected", "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    auto driver = gemini::create_gemini_focuser(0, (tree.dev() / "missing").string());
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Gemini Focuser Driver - both serial factories honor the requested baud rate",
          "[gemini][focuser][unit][fake]") {
    const bool fake_clock = GENERATE(false, true);
    alpacacore::test::FakeGeminiFocuser fake;
    alpacacore::test::FakeTaskClock clock;
    auto driver = fake_clock ? gemini::create_gemini_focuser(0, fake.slave_path(), 115200, clock)
                             : gemini::create_gemini_focuser(0, fake.slave_path(), 115200);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    struct termios tty {};
    REQUIRE(tcgetattr(fake.keepalive_fd(), &tty) == 0);
    CHECK(cfgetospeed(&tty) == B115200);
    driver->set_connected(false);
}

TEST_CASE("Gemini Focuser Driver - commands refuse a transport that is still connecting",
          "[gemini][focuser][unit][fake]") {
    using namespace std::chrono_literals;
    const bool halt = GENERATE(false, true);
    alpacacore::test::FakeGeminiFocuser fake;
    alpacacore::test::ConnectHoldGate gate;
    auto driver = gemini::create_gemini_focuser(0, fake.slave_path());
    fake.before_reply_to(":08#", [] { alpacacore::test::connect_hold(1ms); });
    int connect_error = -1;
    std::jthread connect(
        [&] { connect_error = alpacacore::test::worker_code_of([&] { driver->set_connected(true); }); });
    const bool held = gate.wait_entered(5s);
    int command_error = -1;
    std::atomic<bool> done{false};
    std::jthread command([&] {
        command_error = alpacacore::test::worker_code_of([&] {
            if (halt) {
                driver->halt();
            } else {
                driver->set_temp_comp(true);
            }
        });
        done.store(true);
    });
    const bool returned_while_held = alpacacore::test::wait_until([&] { return done.load(); }, 500ms);
    gate.release();
    command.join();
    connect.join();

    REQUIRE(held);
    CHECK(returned_while_held);
    CHECK(command_error == alpacacore::AlpacaError::NotConnected);
    CHECK(connect_error == 0);
    CHECK(fake.count(halt ? ":27#" : ":231#") == 0);
    driver->set_connected(false);
}

TEST_CASE("Gemini protocol wrapper - connected queries honor the configured serial timeout",
          "[gemini][focuser][unit][fake]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    config.serial_timeout_s = 1;
    REQUIRE(wrapper.connect(config) == 311);
    // The serial wrapper uses a steady-clock reply deadline, so delay the wire response itself.
    fake.hold_reply_to(":00#", 2s);
    const auto started = std::chrono::steady_clock::now();
    const auto [code, what] = error_of([&] { (void)wrapper.get_position(); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(what == "Read timeout");
    // The command gives the MCU 50 ms to settle before starting its full reply budget.
    CHECK(std::chrono::steady_clock::now() - started >= 1040ms);
    CHECK(wrapper.link_alive());
}

TEST_CASE("Gemini protocol wrapper - a malformed handshake is retried and refuses the connection",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    fake.set_reply_override(":03#", "?x#");
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    const auto [code, what] = error_of([&] { (void)wrapper.connect(config); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini focuser handshake failed after 3 attempts");
    CHECK(fake.count(":03#") == 3);
    CHECK_FALSE(wrapper.is_connected());
}

TEST_CASE("Gemini protocol wrapper - a connection lost during the handshake keeps no session fault",
          "[gemini][focuser][unit][fake][link-lost]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    fake.set_handshake_delay(100ms);
    std::jthread pull([&] {
        if (alpacacore::test::wait_until([&] { return fake.count(":03#") != 0; }, 5s)) {
            fake.unplug();
        }
    });
    const auto [code, what] = error_of([&] { (void)wrapper.connect(config); });
    pull.join();

    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(what == "Gemini focuser handshake failed after 3 attempts");
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
}

TEST_CASE("Gemini protocol wrapper - the handshake times out before a normal serial reply deadline",
          "[gemini][focuser][unit][fake]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    // The first reply would arrive within the normal timeout. A short handshake deadline requires a retry.
    fake.hold_reply_to(":03#", 2400ms);
    REQUIRE(wrapper.connect(config) == 311);
    CHECK(fake.count(":03#") == 2);
}

TEST_CASE("Gemini protocol wrapper - the first handshake is prompt and the retry waits for boot",
          "[gemini][focuser][unit][fake]") {
    using namespace std::chrono_literals;
    using Clock = std::chrono::steady_clock;
    alpacacore::test::FakeGeminiFocuser fake;
    gemini::GeminiProtocolWrapper wrapper;
    gemini::ConnectionConfig config;
    config.serial_port = fake.slave_path();
    std::atomic<Clock::time_point> first{};
    std::atomic<Clock::time_point> second{};
    fake.set_reply_override(":03#", "?x#");
    fake.before_reply_to(":03#", [&] {
        first.store(Clock::now());
        fake.set_reply_override(":03#", "");
        fake.before_reply_to(":03#", [&] { second.store(Clock::now()); });
    });
    const auto start = Clock::now();
    REQUIRE(wrapper.connect(config) == 311);
    REQUIRE(fake.count(":03#") == 2);
    CHECK(first.load() - start < 800ms);
    CHECK(second.load() - first.load() >= 1800ms);
}

TEST_CASE("Gemini focuser deferred factory - an empty resolver is refused", "[gemini][focuser][unit]") {
    require_alpaca_error([] { (void)gemini::create_gemini_focuser_deferred(0, {}); },
                         alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Gemini focuser scan - by-id and raw nodes in order, a held port counted or skipped, the rest refused",
          "[gemini][focuser][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeGeminiFocuser found_by_id;    // by-id, and again as a raw node (probed once)
    alpacacore::test::FakeGeminiFocuser found_raw;      // a raw node whose sysfs descriptor is a CH340
    alpacacore::test::FakeGeminiFocuser garbage;        // answers the probe with no firmware
    alpacacore::test::FakeGeminiFocuser sibling;        // a connected Gemini focuser holds it
    alpacacore::test::FakeGeminiFocuser other;          // another kind of device holds it
    alpacacore::test::FakeGeminiFocuser pulled;         // unplugged while the probe waits for the boot
    alpacacore::test::FakeGeminiFocuser not_candidate;  // a raw node with no USB descriptor
    alpacacore::test::FakeGeminiFocuser other_vendor;
    garbage.set_reply_override(":03#", "F0#");
    found_raw.set_reply_override(":03#", "F12345#");  // The probe parses only its first five bytes.
    struct termios before_probe {};
    REQUIRE(tcgetattr(found_raw.keepalive_fd(), &before_probe) == 0);
    before_probe.c_cflag |= HUPCL;
    REQUIRE(tcsetattr(found_raw.keepalive_fd(), TCSANOW, &before_probe) == 0);

    tree.add_by_id_link("usb-1a86_USB_Serial_A-if00-port0", found_by_id.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_B-if00-port0", (tree.dev() / "gone").string());
    tree.add_by_id_link("usb-1a86_USB_Serial_C-if00-port0", tree.add_port("notatty", "1a86", "", "USB Serial"));
    tree.add_by_id_link("usb-1a86_USB_Serial_D-if00-port0", garbage.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_E-if00-port0", sibling.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_F-if00-port0", other.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_G-if00-port0", pulled.slave_path());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00-port0", found_raw.slave_path());  // not a candidate name
    tree.add_linked_port("ttyUSB0", found_raw.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB1", found_by_id.slave_path(), "1a86", "", "USB Serial");
    std::filesystem::create_symlink(not_candidate.slave_path(), tree.dev() / "ttyUSB2");
    tree.add_linked_port("ttyACM1", other_vendor.slave_path(), "2341", "Arduino", "Mega 2560");
    alpacacore::test::FakeGeminiFocuser raw_nine;
    alpacacore::test::FakeGeminiFocuser raw_ten;
    tree.add_linked_port("ttyUSB9", raw_nine.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB10", raw_ten.slave_path(), "1a86", "", "USB Serial");

    gemini::GeminiProtocolWrapper holder;
    gemini::ConnectionConfig config;
    config.serial_port = sibling.slave_path();
    REQUIRE(holder.connect(config) == 311);
    auto claim = alpacacore::util::SerialPortClaim::acquire(other.slave_path(), alpacacore::util::SerialClaimKind::Link,
                                                            "Other device");
    REQUIRE(claim.held());

    const auto pulled_before = alpacacore::test::fds_open_on(pulled.slave_path());
    std::thread pull([&] {
        // The probe has the port open and sleeps out the boot; its handshake write then meets the hangup.
        if (alpacacore::test::wait_until(
                [&] { return alpacacore::test::fds_open_on(pulled.slave_path()).size() > pulled_before.size(); },
                std::chrono::seconds(10))) {
            pulled.unplug();
        }
    });
    const auto found_before = alpacacore::test::fds_open_on(found_by_id.slave_path());
    std::atomic<bool> old_firmware_queued{false};
    std::jthread send_old_firmware([&] {
        if (alpacacore::test::wait_until(
                [&] { return alpacacore::test::fds_open_on(found_by_id.slave_path()).size() > found_before.size(); },
                std::chrono::seconds(5))) {
            // The first flush immediately follows the real tty open; queue the frame during the two-second MCU wait.
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            found_by_id.push_unsolicited("F77#");
            old_firmware_queued.store(true);
        }
    });
    using Clock = std::chrono::steady_clock;
    std::atomic<Clock::time_point> first_probe{};
    found_by_id.before_reply_to(":03#", [&] { first_probe.store(Clock::now()); });
    std::atomic<bool> wrong_tag{false};
    std::atomic<int> logged_devices{0};
    std::atomic<int> logged_firmware{0};
    std::atomic<bool> probed_dangling{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Debug,
        [&](alpacacore::logging::LogLevel, std::string_view tag, std::string_view message) {
            if (message.starts_with("Found ")) {
                if (tag != "Gemini") wrong_tag = true;
                ++(message.starts_with("Found focuser on ") ? logged_firmware : logged_devices);
            }
            if (message.starts_with("Probing ") && message.find("USB_Serial_B") != std::string_view::npos) {
                probed_dangling.store(true);
            }
        });
    const auto scan_started = Clock::now();
    const auto ports = gemini::enumerate_gemini_ports(tree.roots());
    send_old_firmware.join();
    pull.join();

    CHECK_FALSE(wrong_tag.load());
    CHECK(logged_devices.load() == 4);
    CHECK(logged_firmware.load() == 4);  // the held sibling was not asked, so it has no firmware to report
    CHECK_FALSE(probed_dangling.load());
    REQUIRE(old_firmware_queued.load());
    REQUIRE(ports.size() == 5);
    CHECK(ports[0].port_path == found_by_id.slave_path());
    CHECK(ports[0].device_id == "usb-1a86_USB_Serial_A-if00-port0");
    CHECK(ports[0].firmware_version == 311);
    CHECK(ports[1].port_path == sibling.slave_path());
    CHECK(ports[1].firmware_version == 0);  // counted, never probed
    CHECK(ports[2].port_path == found_raw.slave_path());
    CHECK(ports[2].device_id.empty());
    CHECK(ports[2].firmware_version == 1234);
    CHECK(ports[3].port_path == raw_nine.slave_path());
    CHECK(ports[4].port_path == raw_ten.slave_path());
    CHECK(raw_ten.count(":03#") == 1);
    struct termios after_probe {};
    REQUIRE(tcgetattr(found_raw.keepalive_fd(), &after_probe) == 0);
    CHECK((after_probe.c_cflag & HUPCL) == 0);
    CHECK(cfgetospeed(&after_probe) == B9600);
    CHECK(found_by_id.count(":03#") == 1);  // the raw node of the same port was not probed again
    CHECK(first_probe.load() - scan_started >= std::chrono::milliseconds(1800));
    CHECK(garbage.count(":03#") == 2);      // two attempts, neither a firmware reply
    CHECK(sibling.count(":03#") == 1);      // the holder's own handshake only
    CHECK(other.count(":03#") == 0);
    CHECK(not_candidate.count(":03#") == 0);
    CHECK(other_vendor.count(":03#") == 0);
    CHECK(found_raw.count(":03#") == 1);  // not through its FTDI-named by-id link
    holder.disconnect();
}

TEST_CASE("Gemini focuser scan - retains a live probe after 42 held ports", "[gemini][focuser][unit][fake][scan]") {
    constexpr int held_count = 42;
    alpacacore::test::FakeUsbSerialTree tree;
    std::vector<std::unique_ptr<alpacacore::test::PtyPair>> held_ports;
    std::vector<alpacacore::util::SerialPortClaim> claims;
    for (int i = 0; i < held_count; ++i) {
        auto port = std::make_unique<alpacacore::test::PtyPair>("Gemini focuser scan");
        tree.add_by_id_link("usb-1a86_USB_Serial_" + std::to_string(100 + i), port->slave_path());
        auto claim = alpacacore::util::SerialPortClaim::acquire(
            port->slave_path(), alpacacore::util::SerialClaimKind::Link, "Gemini focuser");
        REQUIRE(claim.held());
        held_ports.push_back(std::move(port));
        claims.push_back(std::move(claim));
    }

    alpacacore::test::FakeGeminiFocuser probe;
    tree.add_by_id_link("usb-1a86_USB_Serial_probe", probe.slave_path());
    const auto ports = gemini::enumerate_gemini_ports(tree.roots());

    REQUIRE(ports.size() == held_ports.size() + 1);
    for (std::size_t i = 0; i < held_ports.size(); ++i) {
        CHECK(ports[i].port_path == held_ports[i]->slave_path());
        CHECK(ports[i].firmware_version == 0);
    }
    CHECK(ports.back().port_path == probe.slave_path());
    CHECK(ports.back().firmware_version == 311);
    CHECK(probe.count(":03#") == 1);
}

TEST_CASE("Gemini focuser auto-detect - resolves the focuser at its index, refuses none and an index past the scan",
          "[gemini][focuser][unit][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const auto none = error_of([&] { (void)gemini::resolve_gemini_focuser_by_index(0, tree.roots()); });
    CHECK(none.first == alpacacore::AlpacaError::NotConnected);
    CHECK(none.second == alpacacore::util::serial_auto_detect_failed_message("Gemini/MyFocuserPro2 focuser"));

    alpacacore::test::FakeGeminiFocuser fake;
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", fake.slave_path());
    const auto past = error_of([&] { (void)gemini::resolve_gemini_focuser_by_index(1, tree.roots()); });
    CHECK(past.first == alpacacore::AlpacaError::InvalidValue);
    CHECK(past.second == "Focuser index 1 out of range (detected 1)");

    const auto config = gemini::resolve_gemini_focuser_by_index(0, tree.roots());
    CHECK(config.serial_port == fake.slave_path());
    CHECK(config.type == gemini::ConnectionType::Serial);
}

TEST_CASE("Gemini Focuser Driver - destroying a connected focuser whose disconnect throws logs it and does not throw",
          "[gemini][focuser][unit][fake]") {
    alpacacore::test::FakeGeminiFocuser fake;
    auto driver = gemini::create_gemini_focuser(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    std::vector<std::string> warnings;
    bool thrown = false;
    {
        // The teardown has run when it logs; a throw there leaves the destructor's catch to report it.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (message == "Focuser disconnected" && !thrown) {
                                                   thrown = true;
                                                   throw std::runtime_error("boom");
                                               }
                                               if (level == alpacacore::logging::LogLevel::Warn) {
                                                   warnings.emplace_back(message);
                                               }
                                           });
        CHECK_NOTHROW(driver.reset());
    }
    CHECK(thrown);
    CHECK(std::find(warnings.begin(), warnings.end(), "Error during focuser destruction: boom") != warnings.end());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("Gemini Focuser Driver - a Disconnect recorded before the connect task runs keeps the focuser down",
          "[gemini][focuser][unit][fake]") {
    const bool initially_connected = GENERATE(false, true);
    alpacacore::test::FakeGeminiFocuser fake;
    alpacacore::test::Latch held;
    auto driver = gemini::create_gemini_focuser(0, fake.slave_path());
    if (initially_connected) {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }
    const int handshakes = fake.count(":03#");
    // Hold the new task at its entry, so the synchronous disconnect runs while it is in flight. It must tear
    // down an already connected device immediately, or record the disconnect without opening an idle one.
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    driver->connect();
    const bool entered = held.wait_entered();
    driver->set_connected(false);
    const bool still_connected = driver->get_connected();
    const bool port_held = alpacacore::util::is_serial_port_in_use(fake.slave_path());
    held.release();
    REQUIRE(entered);
    CHECK_FALSE(still_connected);
    CHECK_FALSE(port_held);
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.count(":03#") == handshakes);
}
