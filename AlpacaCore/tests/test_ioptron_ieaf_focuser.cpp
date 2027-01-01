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
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/ioptron/ioptron_ieaf_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ieaf_protocol_wrapper.h>
#include <alpacacore/version.h>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <future>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_ioptron_ieaf.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "foreign_driver_stubs.h"
#include "ioptron_refill_clock.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("iOptron iEAF Focuser Driver - Defaults", "[ioptron][focuser][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "iOptron iEAF");
    // open-astro#309: TempCompAvailable and TempComp are properties, so a
    // disconnected read refuses rather than answering. These used to assert
    // the value, which is what let the missing connection check survive.
    CHECK(driver->get_absolute() == true);
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("iOptron iEAF Focuser Driver - Metadata", "[ioptron][focuser][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "iOptron iEAF Electronic Focuser Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore iOptron iEAF Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "IOPTRON_IEAF_3");
}

TEST_CASE("iOptron iEAF Focuser Driver - Not connected throws", "[ioptron][focuser][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(1, "/dev/ttyUSB0");

    REQUIRE(driver->get_connected() == false);

    require_alpaca_error([&]() { driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(1000); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("iOptron iEAF Focuser Driver - Unsupported actions", "[ioptron][focuser][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, "/dev/ttyUSB0");

    CHECK(driver->get_supported_actions() == std::vector<std::string>{"SetZero"});
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("iOptron iEAF Focuser Driver - Static capabilities", "[ioptron][focuser][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, "/dev/ttyUSB0");

    // Range limits are fixed by the protocol (7-digit move field, hardware range 0..99999), but MaxStep and
    // MaxIncrement are properties: a disconnected read refuses (issue #1478), the value is read connected below.
    require_alpaca_error([&]() { driver->get_max_step(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_increment(); }, alpacacore::AlpacaError::NotConnected);

    // Step size in microns is not exposed by the iEAF protocol -- but
    // disconnected, the connection check answers first (open-astro#309).
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("iOptron iEAF Focuser Driver - unsupported methods refuse while disconnected", "[ioptron][focuser][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, "/dev/ttyUSB0");

    // No temperature compensation in hardware. Disconnected, all three are
    // NotConnected (open-astro#309): the connection check precedes the
    // not-implemented answer, so the driver never reports a capability -- or
    // refuses a write on capability grounds -- for hardware it has not opened.
    //
    // The NotImplemented answer a CONNECTED iEAF gives is unchanged but is NOT
    // asserted anywhere: there is no fake for this focuser (fake_ioptron_mount.h
    // fakes the mount, and every create_ieaf_focuser() in the suite points at a
    // /dev path that never opens), so deleting either throw would leave the
    // suite green. The ToupTek and Gemini focusers, which do have fakes, carry
    // connected cases for exactly this; the iEAF needs a serial fake of its own
    // before it can have one.
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_temp_comp(false); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("iOptron iEAF Focuser Driver - State machine", "[ioptron][focuser][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_connecting() == false);
    REQUIRE(driver->get_connected() == false);

    // Platform 7 DeviceState while disconnected: operational getters throw and
    // are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list; no non-compliant "Connected".
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);
}

TEST_CASE("iOptron iEAF Focuser Driver - Unique IDs", "[ioptron][focuser][unit]") {
    auto driver0 = alpacacore::vendor::ioptron::create_ieaf_focuser(0, "/dev/ttyUSB0");
    auto driver1 = alpacacore::vendor::ioptron::create_ieaf_focuser(1, "/dev/ttyUSB1");

    REQUIRE(driver0->get_unique_id() != driver1->get_unique_id());
    CHECK(driver0->get_unique_id() == "IOPTRON_IEAF_0");
    CHECK(driver1->get_unique_id() == "IOPTRON_IEAF_1");
}

TEST_CASE("iOptron iEAF Focuser Driver - Model names", "[ioptron][focuser][unit]") {
    using alpacacore::vendor::ioptron::is_ieaf_model;
    // :DeviceInfo# model codes: 2 = iEAF, 3 = iAFS2/3, anything else is not ours.
    CHECK(is_ieaf_model(2));
    CHECK(is_ieaf_model(3));
    CHECK_FALSE(is_ieaf_model(0));
    CHECK_FALSE(is_ieaf_model(1));
    CHECK_FALSE(is_ieaf_model(4));

    // Default model is the iEAF.
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, "/dev/null");
    CHECK(driver->get_name() == "iOptron iEAF");
    CHECK(driver->get_description() == "iOptron iEAF Electronic Focuser Driver");

    // The config model selects the name; no handshake involved.
    auto iafs2 = alpacacore::vendor::ioptron::create_ieaf_focuser(1, "/dev/null", "iafs2");
    CHECK(iafs2->get_name() == "iOptron iAFS2/3");
    CHECK(iafs2->get_description() == "iOptron iAFS2/3 Electronic Focuser Driver");
    auto ieaf = alpacacore::vendor::ioptron::create_ieaf_focuser(2, "/dev/null", "ieaf");
    CHECK(ieaf->get_name() == "iOptron iEAF");
    // Unique IDs stay model-independent so a persisted device keeps its identity.
    CHECK(iafs2->get_unique_id() == "IOPTRON_IEAF_1");
}

// Hardware-free connect over the pty fake: the handshake, status read and
// move round-trip, so the lifecycle tests below exercise a real connect.
TEST_CASE("iOptron iEAF Focuser Driver - connects and moves over the fake", "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(fake.connects() == 1);
    CHECK(driver->get_device_firmware() == std::optional<std::string>{"100"});
    CHECK(driver->get_position() == 1000);
    CHECK(driver->get_max_step() == 99999);
    CHECK(driver->get_max_increment() == 99999);
    driver->move(1500);
    CHECK(fake.count(":FM") == 1);
    driver->set_connected(false);
    CHECK(driver->get_connected() == false);
}

TEST_CASE("iOptron iEAF Focuser Driver - The SetZero action makes the current position 0 without moving",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    CHECK(driver->can_action("setZero"));
    require_alpaca_error([&]() { driver->action("SetZero", ""); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->get_position() == 1000);  // cached frame: SetZero must drop it

    SECTION("an idle focuser is zeroed in place") {
        CHECK(driver->action("SETZERO", "") == "");
        CHECK(fake.count(":FZ#") == 1);
        CHECK(fake.count(":FM") == 0);
        CHECK(driver->get_position() == 0);
    }
    SECTION("a moving focuser is refused and keeps its position") {
        fake.set_focuser_moving(true);
        require_alpaca_error([&]() { driver->action("SetZero", ""); }, alpacacore::AlpacaError::InvalidOperation);
        CHECK(fake.count(":FZ#") == 0);
        CHECK(fake.position() == 1000);
    }
    driver->set_connected(false);
}

// #1590: the 100 ms status cache ages by the driver's TaskClock.
TEST_CASE("iOptron iEAF Focuser Driver - the status cache ages by the TaskClock",
          "[ioptron][focuser][unit][taskclock]") {
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path(), "ieaf", clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    clock.advance(std::chrono::seconds(1));  // outdate whatever the connect cached
    (void)driver->get_position();
    const int polls = fake.count(":FI#");
    (void)driver->get_position();
    (void)driver->get_is_moving();
    CHECK(fake.count(":FI#") == polls);  // within 100 ms: served from the cache
    clock.advance(std::chrono::milliseconds(150));
    (void)driver->get_position();
    CHECK(fake.count(":FI#") == polls + 1);  // past STATUS_CACHE_TTL: polled again
    driver->set_connected(false);
}

// Falsified by: ioptron_ieaf_focuser_driver.cpp retaining cached status after Move or Halt.
TEST_CASE("iOptron iEAF Focuser Driver - Move and Halt invalidate cached status", "[ioptron][focuser][unit]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_position(1000);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 1000);

    driver->move(1500);
    CHECK(driver->get_position() == 1500);

    clock.advance(std::chrono::milliseconds(150));
    fake.set_focuser_moving(true);
    REQUIRE(driver->get_is_moving());
    driver->halt();
    fake.set_focuser_moving(false);
    CHECK_FALSE(driver->get_is_moving());
}

// Falsified by: ioptron_ieaf_focuser_driver.cpp publishing a zero build or retaining firmware on disconnect.
TEST_CASE("iOptron iEAF Focuser Driver - only a live nonzero firmware build is published", "[ioptron][focuser][unit]") {
    const int build = GENERATE(0, 4321);
    CAPTURE(build);
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_firmware_build(build);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    CHECK_FALSE(driver->get_device_firmware().has_value());

    driver->set_connected(true);
    if (build == 0) {
        CHECK_FALSE(driver->get_device_firmware().has_value());
    } else {
        CHECK(driver->get_device_firmware().value_or("") == std::to_string(build));
    }

    driver->set_connected(false);
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

// A position is never refused: the connection check is the first thing a Move does (issue #2028).
TEST_CASE("iOptron iEAF Focuser Driver - move is NotConnected while disconnected, whatever the position",
          "[ioptron][focuser][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, "/dev/ttyUSB0");
    require_alpaca_error([&]() { driver->move(-1); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(99999 + 1); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(1000); }, alpacacore::AlpacaError::NotConnected);
}

// ConformU moves below 0 and above MaxStep and expects the focuser at that limit (issue #2028).
TEST_CASE("iOptron iEAF Focuser Driver - A move outside 0..MaxStep goes to that limit", "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->move(-1);
    CHECK(fake.position() == 0);  // the limit, not the request
    driver->move(99999 + 1);
    CHECK(fake.position() == 99999);
    CHECK(fake.count(":FM") == 2);
    driver->set_connected(false);
}

// Issue #528: a synchronous disconnect that lands while a synchronous connect
// is inside the wrapper's handshake (the gate holds its first reply) must not
// be dropped. Without transition_mutex_ thread B saw "not connected" twice
// (nothing async in flight, idempotent) and returned as a no-op while A went
// on to store true.
// Falsified by: ioptron_ieaf_focuser_driver.cpp set_connected() not taking transition_mutex_.
TEST_CASE("iOptron iEAF Focuser Driver - sync disconnect during sync connect is not dropped",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());

    alpacacore::test::ConnectHoldGate gate;
    fake.hold_next_reply(std::chrono::milliseconds(1));  // held until the gate opens, not for this time
    std::thread a([&] {
        try {
            driver->set_connected(true);
        } catch (const std::exception&) {
        }
    });
    const bool held = gate.wait_entered(std::chrono::seconds(4));
    std::atomic<bool> b_returned{false};
    int disconnect_code = 0;
    std::thread b([&] {
        disconnect_code = alpacacore::test::worker_code_of([&] { driver->set_connected(false); });
        b_returned.store(true);
    });
    // Only a dropped disconnect returns while the connect is held: give it the time to do so.
    const bool dropped =
        alpacacore::test::wait_until([&] { return b_returned.load(); }, std::chrono::milliseconds(200));
    gate.release();
    a.join();
    b.join();

    CHECK(held);
    CHECK_FALSE(dropped);
    CHECK(disconnect_code == 0);
    CHECK(driver->get_connected() == false);
    CHECK(fake.connects() == 1);
    driver->set_connected(false);
}

// Issue #995: a connected iOptron link is held exclusively (TIOCEXCL), so a
// second open of the same tty, which is what every iOptron auto-detect probe
// does to each candidate, fails with EBUSY and the probe skips the port
// instead of flushing the connected driver's replies and writing its own query.
TEST_CASE("iOptron iEAF Focuser Driver - a connected port refuses a second open", "[ioptron][focuser][unit]") {
    if (geteuid() == 0) {
        SUCCEED("root bypasses TIOCEXCL");
        return;
    }
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    errno = 0;
    const int fd = open(fake.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    const int err = errno;
    if (fd >= 0) close(fd);
    CHECK(fd < 0);
    CHECK(err == EBUSY);

    // A second driver on the same node stands in for a probe's open().
    auto intruder = alpacacore::vendor::ioptron::create_ieaf_focuser(1, fake.slave_path());
    require_alpaca_error([&] { intruder->set_connected(true); },
                         static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(intruder->get_connected() == false);

    CHECK(fake.connects() == 1);
    CHECK(driver->get_position() == 1000);
    driver->set_connected(false);
}

// A device that drops off the bus between the command and its reply: the wrapper reports the hangup and the
// errno at once, not a read timeout after serial_timeout_s.
// Falsified by: ioptron_ieaf_protocol_wrapper.cpp:462 read_response() sending ReadOutcome::LinkDead to the timeout
// branch (the message reads "iEAF read timeout" and the call takes the full serial_timeout_s).
TEST_CASE("iOptron iEAF protocol wrapper - a hangup before the reply throws serial link lost with the errno",
          "[ioptron][focuser][unit][link-dead]") {
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::vendor::ioptron::IeafProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    wrapper.connect(config);
    fake.hold_next_reply(std::chrono::milliseconds(300));  // the fake sits on the :FI# reply while the cable is pulled
    std::thread pull([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        fake.unplug();
    });
    const auto start = std::chrono::steady_clock::now();
    std::string what;
    try {
        wrapper.get_status();
        FAIL("a hung-up port must not return a value");
    } catch (const alpacacore::AlpacaException& ex) {
        what = ex.what();
    }
    pull.join();
    CHECK(what == "iEAF serial link lost (errno 5)");
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
    try {
        wrapper.disconnect();
    } catch (...) {
    }
}

// ---------------------------------------------------------------------------
// Decision 0009 rule 2 (issue #1723): a pulled cable loses the link at once.
// Connected reads false, every member throws NotConnected, DeviceState is
// empty, the port is released, get_link_fault() keeps the reason until the
// next Connect or Disconnect, and only a client Connect reopens it.
// ---------------------------------------------------------------------------

namespace {

using alpacacore::test::ReplugPort;
using std::chrono::milliseconds;

using alpacacore::test::wait_until;

constexpr int kNotConnected = static_cast<int>(alpacacore::AlpacaError::NotConnected);

// What a lost link refuses; old_pts is the node the driver had open.
void require_lost(alpacacore::FocuserDriver& driver, const std::string& old_pts) {
    CHECK_FALSE(driver.get_connected());
    CHECK(driver.get_device_state().empty());
    require_alpaca_error([&] { (void)driver.get_position(); }, kNotConnected);
    require_alpaca_error([&] { (void)driver.get_is_moving(); }, kNotConnected);
    require_alpaca_error([&] { (void)driver.get_temperature(); }, kNotConnected);
    require_alpaca_error([&] { (void)driver.get_max_step(); }, kNotConnected);
    constexpr std::string_view reconnect = "Focuser link lost; Connect again once the focuser is back";
    const auto lost_message = [](const auto& call) {
        return alpacacore::test::alpaca_error_message(call, alpacacore::AlpacaError::NotConnected);
    };
    CHECK(lost_message([&] { driver.move(1200); }) == reconnect);
    CHECK(lost_message([&] { driver.halt(); }) == reconnect);
    CHECK(lost_message([&] { (void)driver.action("SetZero", ""); }) == reconnect);
    // The wrapper released the port: no claim is left on the dead node. Connected reads the wrapper's lock-free
    // lost latch, which the read sets before the thread that met the hangup closes the port, so wait for the
    // release (#2466, as the Gemini flat panel's #2402).
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(old_pts); }, milliseconds(1000)));
}

}  // namespace

TEST_CASE("iEAF Link - a cable pulled during a status read loses the link at once and Connect reopens",
          "[ioptron][focuser][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::test::FakeIoptronIeaf replugged;
    replugged.set_position(2000);
    ReplugPort port(fake);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_device_firmware().has_value());
    const std::string old_pts = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(old_pts));

    clock.advance(std::chrono::seconds(1));  // no cached frame: the read goes to the wire
    const int polls = fake.count(":FI#");
    fake.hold_next_reply(milliseconds(300));  // the focuser sits on the :FI# reply while the cable is pulled
    std::atomic<int> code{0};
    std::thread caller([&] { code.store(alpacacore::test::worker_code_of([&] { (void)driver->get_position(); })); });
    REQUIRE(wait_until([&] { return fake.count(":FI#") == polls + 1; }, milliseconds(2000)));
    const auto pulled = std::chrono::steady_clock::now();
    fake.unplug();
    caller.join();
    CHECK(std::chrono::steady_clock::now() - pulled < std::chrono::seconds(2));  // not the 4 s read timeout
    CHECK(code.load() == kNotConnected);
    require_lost(*driver, old_pts);
    CHECK_FALSE(driver->get_device_firmware().has_value());
    // Decision 0009 rule 5: the loss reason is kept while the link stays lost.
    CHECK(driver->get_link_fault() == "iEAF serial link lost (errno 5)");

    // Nothing reopens it on its own; a client Connect over the lost link does.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_position() == 2000);
    CHECK(replugged.connects() == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("iEAF Link - a cable pulled before a move's ack loses the link at once",
          "[ioptron][focuser][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    ReplugPort port(fake);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = fake.slave_path();

    // The ack is optional (a silent firmware only costs the ack wait), but a hangup there is not silence.
    fake.hold_next_reply(milliseconds(300));
    std::atomic<int> code{0};
    std::thread caller([&] { code.store(alpacacore::test::worker_code_of([&] { driver->move(1500); })); });
    REQUIRE(wait_until([&] { return fake.count(":FM") == 1; }, milliseconds(2000)));
    fake.unplug();
    caller.join();
    CHECK(code.load() == kNotConnected);
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault() == "iEAF serial link lost (errno 5)");
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: ioptron_ieaf_protocol_wrapper.cpp link_alive() not calling link_.note_unplugged() (the idle pull is
// never found, so Connected stays true for the whole wait, issue #3481)
TEST_CASE("iEAF Link - an idle pulled focuser refuses a command and Disconnect clears the reason",
          "[ioptron][focuser][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    ReplugPort port(fake);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = fake.slave_path();

    // Idle: the node check finds the pull with no write (#3481). The kernel removes the node only once the last hold
    // on the pty master is gone, so wait for the latch rather than race a command's write against the removal.
    fake.unplug();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    require_alpaca_error([&] { driver->halt(); }, kNotConnected);
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a Disconnect clears the reason
}

// Falsified by: ioptron_ieaf_protocol_wrapper.cpp link_alive() not calling link_.note_unplugged() (an idle focuser
// keeps Connected true until the next command, issue #3481); the stamp check by ioptron_ieaf_focuser_driver.cpp
// link_up() not calling link_lost_at_.note()
TEST_CASE("iEAF Link - an idle pull reads Connected false before any command",
          "[ioptron][focuser][unit][fake][link-lost][issue3481]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::test::FakeIoptronIeaf replugged;
    replugged.set_position(2000);
    ReplugPort port(fake);
    auto driver = ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_device_firmware().has_value());
    const std::string old_pts = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(old_pts));

    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();
    fake.unplug();  // nothing is on the wire: only the node goes
    // The kernel removes the node once the last hold on the pty master is gone: wait for that, not for I/O.
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    CHECK(ioptron::consume_ieaf_link_lost_at_for_testing(*driver) == lost_at);  // the Connected read stamped it
    require_lost(*driver, old_pts);
    CHECK_FALSE(driver->get_device_firmware().has_value());
    // No exchange met the dead fd: only the node check sets this text (an exchange's EIO sets the errno text).
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());

    // Only a client Connect reopens it, with no Disconnect first.
    port.replug(replugged);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_position() == 2000);
    CHECK(replugged.connects() == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());
}

// Issue #3808: a Connected read that found the pull is held between the wrapper's verdict and the stamp, while the
// client disconnects and connects the replugged focuser. Its re-check under firmware_mutex_ finds the new link up and
// stamps nothing: the Connect consumed the old loss, and the new session has none.
// Falsified by: ioptron_ieaf_focuser_driver.cpp:312 link_up() re-checking `protocol_.link_loss_latched()` as true (the
// old loss is stamped on the relinked focuser)
TEST_CASE("iEAF Link - a pull found before a reconnect is not stamped on the relinked focuser",
          "[ioptron][focuser][unit][fake][link-lost][issue3808]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::test::FakeIoptronIeaf replugged;
    ReplugPort port(fake);
    auto driver = ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.unplug();
    REQUIRE(alpacacore::test::hold_in_link_loss_gap([&] { (void)driver->get_connected(); },
                                                    [&] {
                                                        driver->set_connected(false);
                                                        port.replug(replugged);
                                                        driver->set_connected(true);
                                                    }));
    CHECK_FALSE(ioptron::consume_ieaf_link_lost_at_for_testing(*driver).has_value());
    CHECK(driver->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(replugged.slave_path()));
    CHECK(replugged.connects() == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: ioptron_ieaf_focuser_driver.cpp get_device_firmware() not calling link_up() (the web UI's firmware
// read keeps showing firmware over a pulled focuser and stamps nothing, issue #3481)
TEST_CASE("iEAF Link - an idle pull found by the firmware read hides the firmware and is stamped",
          "[ioptron][focuser][unit][fake][link-lost][issue3481]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    ReplugPort port(fake);
    auto driver = ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_device_firmware().has_value());
    const std::string old_pts = fake.slave_path();

    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();
    fake.unplug();
    // Only the firmware getter runs: no Connected read and no member call finds the pull for it.
    REQUIRE(wait_until([&] { return !driver->get_device_firmware().has_value(); }, milliseconds(2000)));
    clock.advance(std::chrono::seconds(10));  // a later stamp would show
    CHECK(ioptron::consume_ieaf_link_lost_at_for_testing(*driver) == lost_at);
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Issue #2262: EBADF on the focuser's own fd is a lost link, as on every serial vendor (the shared util::SerialLink
// verdict). Before #2262 the wrapper said "EBADF is not one": the write failed with DriverException "Write failed"
// and Connected kept reading true over a dead fd.
TEST_CASE("iEAF Link - EBADF on a command write loses the link at once",
          "[ioptron][focuser][unit][fake][link-lost][issue2262]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path(), "ieaf", clock);
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&] { driver->halt(); }, kNotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == "iEAF serial link lost (errno 9)");
    CHECK(alpacacore::test::fds_open_on(fake.slave_path()) == before);  // the port was released
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());  // a Disconnect clears the reason
}

TEST_CASE("iEAF Link - a status frame cached before the loss is not served",
          "[ioptron][focuser][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced: the cached frame stays inside its 100 ms
    alpacacore::test::FakeIoptronIeaf fake;
    ReplugPort port(fake);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_position() == 1000);  // fills the status cache

    fake.unplug();
    require_alpaca_error([&] { driver->halt(); }, kNotConnected);  // its node check or its write finds the port gone
    require_alpaca_error([&] { (void)driver->get_position(); }, kNotConnected);
    require_alpaca_error([&] { (void)driver->get_is_moving(); }, kNotConnected);
    require_alpaca_error([&] { (void)driver->get_temperature(); }, kNotConnected);
    CHECK(driver->get_device_state().empty());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

TEST_CASE("iEAF Link - a Connect over a lost link reopens without a Disconnect and drops the old frame",
          "[ioptron][focuser][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced: a frame from before the loss would still be fresh
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::test::FakeIoptronIeaf replugged;
    replugged.set_position(2000);
    ReplugPort port(fake);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 1000);  // fills the status cache

    fake.unplug();
    require_alpaca_error([&] { driver->halt(); }, kNotConnected);
    REQUIRE_FALSE(driver->get_connected());

    // No Disconnect: a Connect while the raw flag is still set must not be taken as already connected.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 2000);  // the replugged focuser's frame, not the cached one
    CHECK(replugged.count(":FI#") == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

TEST_CASE("iEAF Link - a cable pulled during the connect handshake fails the Connect and latches nothing",
          "[ioptron][focuser][unit][fake][link-lost]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::test::FakeIoptronIeaf replugged;
    ReplugPort port(fake);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    const std::string old_pts = fake.slave_path();

    fake.hold_next_reply(milliseconds(300));  // the first :DeviceInfo# reply is held while the cable goes
    std::atomic<int> code{0};
    std::thread connecting([&] { code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(true); })); });
    REQUIRE(wait_until([&] { return fake.connects() == 1; }, milliseconds(2000)));
    fake.unplug();
    connecting.join();  // the handshake's own retries (about 2 s), then the failure
    CHECK(code.load() == kNotConnected);
    CHECK_FALSE(driver->get_connected());
    // A connect that never completed is not a lost session: no reason is kept, and the port is closed.
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(old_pts));

    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 1000);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

TEST_CASE("iEAF Link - the wrapper keeps the loss reason until the next connect or disconnect",
          "[ioptron][focuser][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::test::FakeIoptronIeaf replugged;
    alpacacore::vendor::ioptron::IeafProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    wrapper.connect(config);
    REQUIRE(wrapper.link_alive());
    REQUIRE(wrapper.link_fault().empty());

    fake.unplug();
    require_alpaca_error([&] { wrapper.halt(); }, kNotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_fault() == "iEAF serial link lost (errno 5)");

    config.serial_port = replugged.slave_path();
    wrapper.connect(config);  // a successful connect clears both
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());

    replugged.unplug();
    require_alpaca_error([&] { (void)wrapper.get_status(); }, kNotConnected);
    REQUIRE(wrapper.link_fault() == "iEAF serial link lost (errno 5)");
    wrapper.disconnect();  // so does a disconnect
    CHECK(wrapper.link_fault().empty());
}

// Issue #3481: a getter's node check (the wrapper's link_alive(), which the driver's firmware read runs even during a
// Connect) can find the node gone while the handshake holds the wrapper's I/O lock. Its release cannot take that
// lock, so it logs the loss once and leaves the port to the connect, which then fails once its reply has parsed.
// Falsified by: ioptron_ieaf_protocol_wrapper.cpp:289 connect() without its `if (link_.lost())` check (the Connect
// returns, is_connected() reads true and the dead port stays claimed).
TEST_CASE("iEAF Link - a node gone during the connect handshake fails the Connect and releases the port",
          "[ioptron][focuser][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeIoptronIeaf fake;
    const std::string pts = fake.slave_path();
    alpacacore::test::Latch handshake;
    std::atomic<bool> held{false};
    std::atomic<int> deferred_logs{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view text) {
        // The :DeviceInfo# reply has been read: hold the connect there, inside the wrapper's I/O lock.
        if (text.starts_with("iEAF response: ") && !held.exchange(true)) handshake.block();
        if (text.ends_with("(port released when the I/O lock is free)")) deferred_logs.fetch_add(1);
    });
    alpacacore::vendor::ioptron::IeafProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = pts;
    std::string message;
    auto connecting = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { (void)wrapper.connect(config); }, &message);
    });
    REQUIRE(handshake.wait_entered());

    fake.unplug();
    // The kernel removes the pty node once the last reference to its master is gone: the node check that finds it
    // gone latches the loss, and the held handshake keeps the port.
    REQUIRE(wait_until([&] { return !wrapper.link_alive(); }, milliseconds(2000)));
    CHECK_FALSE(wrapper.link_alive());  // a later check finds the I/O lock still held and logs nothing more
    CHECK(deferred_logs.load() == 1);
    CHECK(alpacacore::util::is_serial_port_in_use(pts));
    handshake.release();

    CHECK(connecting.get() == kNotConnected);
    CHECK(message == "iEAF handshake lost the port: " + alpacacore::util::serial_link_unplugged_text());
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
}

// Issue #3481, decision 0009 rule 5: the node check finds the pull while a command holds the wrapper's I/O lock, before
// its write, and latches it with the unplugged text. The write then meets the dead fd: the reason kept is the node
// check's, not the errno of the fd that latch already reported.
// Falsified by: ioptron_ieaf_protocol_wrapper.cpp:349 fail_link_locked() keeping `reason` whatever the link latched
// (the fault reads "iEAF serial link lost (errno 5)").
TEST_CASE("iEAF Link - a command that meets a pull the node check latched keeps the unplugged text",
          "[ioptron][focuser][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeIoptronIeaf fake;
    const std::string pts = fake.slave_path();
    alpacacore::vendor::ioptron::IeafProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = pts;
    wrapper.connect(config);
    REQUIRE(wrapper.link_alive());
    alpacacore::test::Latch command;
    std::atomic<bool> held{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view text) {
        // Before the write: hold the command inside the wrapper's I/O lock.
        if (text.starts_with("iEAF command: ") && !held.exchange(true)) command.block();
    });
    std::string message;
    auto status = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { (void)wrapper.get_status(); }, &message);
    });
    REQUIRE(command.wait_entered());

    fake.unplug();
    REQUIRE(wait_until([&] { return !wrapper.link_alive(); }, milliseconds(2000)));
    CHECK(alpacacore::util::is_serial_port_in_use(pts));  // the command holds the I/O lock: the release is owed
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    command.release();

    CHECK(status.get() == kNotConnected);
    CHECK(message == "iEAF serial link lost (errno 5)");  // the exchange's own failure
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
}

// Issue #3481: the node check's release is noexcept and runs from a Connected getter. A throw inside it (here the
// log sink, on the "link lost" line, before the port is released) is swallowed: the loss is already latched in the
// link, so Connected reads false, and the next check that finds the I/O lock free releases the port.
// Falsified by: ioptron_ieaf_protocol_wrapper.cpp:333 link_alive() releasing only on the call that latched
// (`if (first)`: the second check leaves the dead port claimed).
TEST_CASE("iEAF Link - a release that throws keeps the loss latched and the next check releases the port",
          "[ioptron][focuser][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeIoptronIeaf fake;
    const std::string pts = fake.slave_path();
    alpacacore::vendor::ioptron::IeafProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = pts;
    wrapper.connect(config);
    REQUIRE(wrapper.link_alive());
    std::atomic<int> thrown{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view text) {
        if (text.starts_with("iEAF link lost on ") && thrown.fetch_add(1) == 0) {
            throw std::runtime_error("log sink failure");
        }
    });

    fake.unplug();
    // The check that finds the node gone latches the loss; its release throws before it closes the port.
    REQUIRE(wait_until([&] { return !wrapper.link_alive(); }, milliseconds(2000)));
    CHECK(thrown.load() == 1);
    CHECK(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());

    CHECK_FALSE(wrapper.link_alive());  // this check releases it
    CHECK(thrown.load() == 2);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
}

// #2204: a focuser speaking :DeviceInfo# connects whatever its code; only a code naming another product is refused.
// Falsified by: ioptron_ieaf_protocol_wrapper.cpp connect() refusing a code is_ieaf_model() omits.
TEST_CASE("iOptron iEAF - an unknown model code connects under a generic name (#2204)", "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(7);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "iOptron Focuser");
    driver->set_connected(false);
}

// Falsified by: ioptron_ieaf_protocol_wrapper.cpp ieaf_refuses_model() returning false for iFR and iEFW codes.
TEST_CASE("iOptron iEAF - a code naming another iOptron product is refused (#2204)", "[ioptron][focuser][unit]") {
    const int code = GENERATE(5, 98, 99);
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(code);
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: inventing the reported model or warning for every model or none.
TEST_CASE("iOptron iEAF identity preserves reported fields and warns only for an unlisted model",
          "[ioptron][focuser][unit][fake]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_position(4321);
    fake.set_firmware_build(1077);
    fake.override_reply(":DeviceInfo#", "+1234502#");  // position and model, no build field

    alpacacore::vendor::ioptron::IeafDeviceInfo probe;
    REQUIRE(alpacacore::vendor::ioptron::probe_ieaf_port(fake.slave_path(), probe));
    CHECK(fake.connects() == 2);
    CHECK(probe.position == 4321);
    CHECK(probe.model == 2);
    CHECK(probe.firmware == 1077);

    std::vector<std::string> model_warnings;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("Focuser reports an unlisted model code")) {
            model_warnings.emplace_back(message);
        }
    });
    alpacacore::vendor::ioptron::IeafProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    CHECK(wrapper.connect(config).model == 2);
    CHECK(model_warnings.empty());
    wrapper.disconnect();

    fake.set_model(7);
    const auto unlisted = wrapper.connect(config);
    CHECK(unlisted.position == 4321);
    CHECK(unlisted.model == 7);
    CHECK(unlisted.firmware == 1077);
    CHECK(model_warnings ==
          std::vector<std::string>{
              "Focuser reports an unlisted model code 7; connecting as iOptron Focuser, unvalidated"});
    wrapper.disconnect();
}

// --- Auto-detect scan over a fake /dev tree (enumerate_ieaf_ports(roots)) ---

TEST_CASE("iOptron iEAF scan - finds focusers by by-id name and raw node and counts a sibling without a probe",
          "[ioptron][focuser][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeIoptronIeaf by_id_focuser;  // model 2, the iEAF
    alpacacore::test::FakeIoptronIeaf raw_focuser;
    raw_focuser.set_model(3);                 // the iAFS2/3
    alpacacore::test::FakeIoptronIeaf wheel;  // model 99: the same handshake, refused
    wheel.set_model(99);
    alpacacore::test::FakeIoptronIeaf sibling;  // a connected focuser: counted, never probed
    alpacacore::test::FakeIoptronIeaf held;     // another device's link: never opened
    alpacacore::test::FakeIoptronIeaf other;    // an FTDI adapter: never opened
    const char* by_id = "usb-Prolific_Technology_Inc._USB-Serial_Controller-if00-port0";
    tree.add_linked_port("ttyUSB4", by_id_focuser.slave_path(), "067b", "Prolific Technology Inc.",
                         "USB-Serial Controller", by_id);
    tree.add_linked_port("ttyUSB1", raw_focuser.slave_path(), "067b", "Prolific Technology Inc.", "ATEN Serial Bridge");
    tree.add_linked_port("ttyUSB2", wheel.slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller");
    tree.add_linked_port("ttyUSB3", sibling.slave_path(), "067b", "Prolific Technology Inc.", "ATEN Serial Bridge");
    tree.add_linked_port("ttyUSB5", held.slave_path(), "067b", "Prolific Technology Inc.", "ATEN Serial Bridge");
    tree.add_linked_port("ttyUSB0", other.slave_path(), "0403", "FTDI", "FT232R USB UART",
                         "usb-FTDI_FT232R_UART_A1-if00-port0");  // a by-id name no Prolific token matches
    tree.add_port("ttyUSB7", "067b", "Prolific Technology Inc.", "USB-Serial Controller",
                  "usb-Prolific_Technology_Inc._USB-Serial_Controller_F-if00-port0");  // a plain file: open fails
    tree.add_by_id_link("usb-Prolific_Technology_Inc._USB-Serial_Controller_gone-if00-port0",
                        (tree.dev() / "ttyUSB9").string());  // unplugged mid-scan

    alpacacore::vendor::ioptron::IeafProtocolWrapper connected;
    alpacacore::vendor::ioptron::IeafConnectionConfig cfg;
    cfg.serial_port = sibling.slave_path();
    connected.connect(cfg);
    REQUIRE(sibling.connects() == 1);
    auto other_claim = alpacacore::util::SerialPortClaim::acquire(
        held.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other device");
    REQUIRE(other_claim.held());

    const auto ports = alpacacore::vendor::ioptron::enumerate_ieaf_ports(tree.roots());

    const auto canonical = [](const std::string& path) { return std::filesystem::canonical(path).string(); };
    REQUIRE(ports.size() == 3);
    CHECK(ports[0].port_path == canonical(by_id_focuser.slave_path()));
    CHECK(ports[0].device_id == by_id);
    CHECK(ports[0].info.model == 2);
    CHECK(ports[1].port_path == canonical(raw_focuser.slave_path()));
    CHECK(ports[1].device_id.empty());
    CHECK(ports[1].info.model == 3);
    CHECK(ports[2].port_path == canonical(sibling.slave_path()));
    CHECK(ports[2].info.model == 0);  // counted without a probe
    CHECK(by_id_focuser.connects() == 1);
    CHECK(sibling.connects() == 1);
    CHECK(wheel.connects() >= 1);
    CHECK(held.commands().empty());
    CHECK(other.commands().empty());
    connected.disconnect();
}

// Falsified by: dropping high raw ports or probing a node without a USB descriptor.
TEST_CASE("iOptron iEAF scan requires raw descriptors on ttyUSB10 and ttyACM0", "[ioptron][focuser][unit][fake]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeIoptronIeaf acm;
    alpacacore::test::FakeIoptronIeaf usb;
    alpacacore::test::FakeIoptronIeaf missing_descriptor;
    tree.add_linked_port("ttyACM0", acm.slave_path(), "067b", "Prolific", "USB-Serial");
    tree.add_linked_port("ttyUSB10", usb.slave_path(), "067b", "Prolific", "USB-Serial");
    std::filesystem::create_symlink(missing_descriptor.slave_path(), tree.dev() / "ttyUSB0");

    const auto ports = alpacacore::vendor::ioptron::enumerate_ieaf_ports(tree.roots());
    REQUIRE(ports.size() == 2);
    CHECK(ports.front().port_path == std::filesystem::canonical(usb.slave_path()).string());
    CHECK(ports.back().port_path == std::filesystem::canonical(acm.slave_path()).string());
    CHECK(acm.connects() == 1);
    CHECK(usb.connects() == 1);
    CHECK(missing_descriptor.commands().empty());
}

// Falsified by: queuing a probe after canonicalizing a by-id link or raw node fails.
TEST_CASE("iOptron iEAF scan skips nodes that disappear before canonicalization", "[ioptron][focuser][unit][fake]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const bool by_id = GENERATE(false, true);
    CAPTURE(by_id);
    alpacacore::test::FakeUsbSerialTree tree;
    const auto target = tree.dev() / "removed";
    struct OpenFile {
        int fd;
        ~OpenFile() {
            if (fd >= 0) close(fd);
        }
    } held{open(target.c_str(), O_WRONLY | O_CREAT | O_CLOEXEC, 0600)};
    REQUIRE(held.fd >= 0);
    REQUIRE(std::filesystem::remove(target));

    const auto node = tree.dev() / (by_id ? "unlinked" : "ttyUSB0");
    std::filesystem::create_symlink("/proc/self/fd/" + std::to_string(held.fd), node);
    REQUIRE(std::filesystem::exists(node));
    std::error_code error;
    CHECK(std::filesystem::canonical(node, error).empty());
    REQUIRE(error);
    if (by_id) tree.add_by_id_link("usb-Prolific_unlinked-if00", node.string());
    // An empty basename would match this descriptor if it reached the raw lookup.
    tree.add_linked_port("unused", "/", "067b", "Prolific", "USB-Serial");

    bool probed = false;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.starts_with("Probing ")) probed = true;
    });
    CHECK(alpacacore::vendor::ioptron::enumerate_ieaf_ports(tree.roots()).empty());
    CHECK_FALSE(probed);
}

// Falsified by: sizing the per-candidate identity or result vector to 42 instead of the candidate count.
TEST_CASE("iOptron iEAF scan retains the result after 42 connected siblings", "[ioptron][focuser][unit][fake]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    std::vector<alpacacore::util::SerialPortClaim> claims;
    for (int i = 0; i < 42; ++i) {
        const auto suffix = std::to_string(i);
        const auto path = tree.add_port("held" + suffix, "067b", "Prolific", "USB-Serial", "usb-Prolific-" + suffix);
        claims.push_back(alpacacore::util::SerialPortClaim::acquire(path, alpacacore::util::SerialClaimKind::Link,
                                                                    "iOptron focuser"));
        REQUIRE(claims.back().held());
    }
    alpacacore::test::FakeIoptronIeaf last;
    last.set_model(3);
    last.set_position(3201);
    tree.add_linked_port("ttyUSB0", last.slave_path(), "067b", "Prolific", "USB-Serial");

    const auto ports = alpacacore::vendor::ioptron::enumerate_ieaf_ports(tree.roots());
    REQUIRE(ports.size() == 43);
    CHECK(ports.back().port_path == std::filesystem::canonical(last.slave_path()).string());
    CHECK(ports.back().info.model == 3);
    CHECK(ports.back().info.position == 3201);
    CHECK(last.connects() == 1);
}

TEST_CASE("iOptron iEAF scan - resolve by index picks the port and refuses an index or a tree with none",
          "[ioptron][focuser][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeIoptronIeaf focuser;
    tree.add_linked_port("ttyUSB0", focuser.slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller");
    using alpacacore::vendor::ioptron::resolve_ieaf_focuser_by_index;

    const auto config = resolve_ieaf_focuser_by_index(0, "iafs2", tree.roots());
    CHECK(config.serial_port == std::filesystem::canonical(focuser.slave_path()).string());
    CHECK(config.model == "iafs2");

    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)resolve_ieaf_focuser_by_index(1, "ieaf", tree.roots()); },
                                          &message) == static_cast<int>(alpacacore::AlpacaError::InvalidValue));
    CHECK(message == "Focuser index 1 out of range (detected 1)");
    CHECK(alpacacore::test::error_code_of([&] { (void)resolve_ieaf_focuser_by_index(-1, "ieaf", tree.roots()); }) ==
          static_cast<int>(alpacacore::AlpacaError::InvalidValue));
    alpacacore::test::FakeUsbSerialTree empty;
    CHECK(alpacacore::test::error_code_of([&] { (void)resolve_ieaf_focuser_by_index(0, "ieaf", empty.roots()); },
                                          &message) == static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(message == alpacacore::util::serial_auto_detect_failed_message("iOptron iEAF focuser"));
}

TEST_CASE(
    "iOptron iEAF protocol wrapper - a refused ack is logged and an overlong or garbled reply is a DriverException",
    "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::vendor::ioptron::IeafProtocolWrapper focuser;
    alpacacore::vendor::ioptron::IeafConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();
    focuser.connect(cfg);

    fake.override_reply(":FQ#", "0");
    REQUIRE_NOTHROW(focuser.halt());
    CHECK(fake.count(":FQ#") == 1);

    std::string message;
    fake.override_reply(":FI#", std::string(40, '1'));
    CHECK(alpacacore::test::error_code_of([&] { (void)focuser.get_status(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message == "iEAF response too long");
    fake.override_reply(":FI#", "ERR#");
    CHECK(alpacacore::test::error_code_of([&] { (void)focuser.get_status(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message == "Failed to parse iEAF status: ERR#");
    CHECK(alpacacore::test::error_code_of([&] { focuser.move_to(100000); }) ==
          static_cast<int>(alpacacore::AlpacaError::InvalidValue));
    CHECK(fake.count(":FM") == 0);
    CHECK(focuser.link_alive());
    focuser.disconnect();
}

TEST_CASE("iOptron iEAF Focuser Driver - connected StepSize and temperature compensation members and Halt",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_connected(true));  // already connected: no second handshake
    CHECK(fake.connects() == 1);
    require_alpaca_error([&] { (void)driver->get_step_size(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK_FALSE(driver->get_temp_comp_available());
    CHECK_FALSE(driver->get_temp_comp());
    require_alpaca_error([&] { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotImplemented);
    CHECK(std::abs(driver->get_temperature() - 20.0) < 0.01);  // 29315 K x 100
    REQUIRE_NOTHROW(driver->halt());
    CHECK(fake.count(":FQ#") == 1);

    int disconnects = 0;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "iEAF focuser disconnected") {
                                                     ++disconnects;
                                                 }
                                             });
    driver->set_connected(false);
    CHECK(disconnects == 1);
    driver->set_connected(false);
    CHECK(disconnects == 1);
}

TEST_CASE("iOptron iEAF Focuser Driver - a throw from the destructor's disconnect is logged and the port released",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    std::vector<std::string> warnings;
    bool thrown = false;
    {
        // The teardown has run when it logs; a throw there leaves the destructor's catch to report it.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (message == "iEAF focuser disconnected" && !thrown) {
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
    CHECK(std::find(warnings.begin(), warnings.end(), "Error during iEAF destruction: boom") != warnings.end());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("iOptron iEAF protocol wrapper - a garbled handshake is retried and a missing ack or connection is reported",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.override_reply(":DeviceInfo#", "garbage#");
    alpacacore::vendor::ioptron::IeafDeviceInfo info;
    REQUIRE(alpacacore::vendor::ioptron::probe_ieaf_port(fake.slave_path(), info));  // the second attempt answers
    CHECK(fake.connects() == 2);
    CHECK(info.model == 2);

    alpacacore::vendor::ioptron::IeafProtocolWrapper focuser;
    require_alpaca_error([&] { (void)focuser.get_status(); }, alpacacore::AlpacaError::NotConnected);
    alpacacore::vendor::ioptron::IeafConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();
    focuser.connect(cfg);
    fake.set_silent(true);
    REQUIRE_NOTHROW(focuser.halt());  // the ack is optional: silence only costs the ack wait
    CHECK(focuser.link_alive());
    fake.set_silent(false);
    focuser.disconnect();
    CHECK(alpacacore::test::error_code_of([] {
              (void)alpacacore::vendor::ioptron::create_ieaf_focuser_deferred(0, {});
          }) == static_cast<int>(alpacacore::AlpacaError::InvalidValue));
}

// Falsified by: letting serial discovery make a third attempt after two incomplete replies.
TEST_CASE("iOptron iEAF discovery stops after two incomplete identities", "[ioptron][focuser][unit][fake]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.override_reply(":DeviceInfo#", "+1234502#", 2);  // a third request would get a valid reply

    alpacacore::vendor::ioptron::IeafDeviceInfo info;
    info.position = 42;
    CHECK_FALSE(alpacacore::vendor::ioptron::probe_ieaf_port(fake.slave_path(), info));
    CHECK(fake.connects() == 2);
    CHECK(info.position == 42);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: letting the discovery probe read byte 33 of a device identity.
TEST_CASE("iOptron iEAF discovery keeps the 32-byte identity limit", "[ioptron][focuser][unit][fake]") {
    const bool past_limit = GENERATE(false, true);
    CAPTURE(past_limit);
    alpacacore::test::FakeIoptronIeaf fake;
    // Put the first firmware digit at byte 32 or 33. The preceding position and model fit in either case.
    fake.override_reply(":DeviceInfo#", std::string(past_limit ? 24 : 23, ' ') + "+00123029#", 2);

    alpacacore::vendor::ioptron::IeafDeviceInfo info;
    const bool found = alpacacore::vendor::ioptron::probe_ieaf_port(fake.slave_path(), info);
    CHECK(found == !past_limit);
    CHECK(fake.connects() == (past_limit ? 2 : 1));
    if (found) {
        CHECK(info.position == 123);
        CHECK(info.model == 2);
        CHECK(info.firmware == 9);
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("iOptron iEAF protocol wrapper - malformed identity replies exhaust the handshake retries",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.override_reply(":DeviceInfo#", "garbage#", 4);

    alpacacore::vendor::ioptron::IeafProtocolWrapper focuser;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    CHECK_THROWS_WITH(focuser.connect(config), "iEAF handshake failed after 3 attempts");
    CHECK(fake.connects() == 3);
    CHECK_FALSE(focuser.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: ioptron_ieaf_protocol_wrapper.cpp allowing a three-second handshake read or reversing the retry delay.
TEST_CASE("iOptron iEAF protocol wrapper - a delayed identity reply triggers a retry", "[ioptron][focuser][unit]") {
    const bool delayed = GENERATE(false, true);
    CAPTURE(delayed);
    alpacacore::test::FakeIoptronIeaf fake;
    if (delayed) {
        fake.hold_reply_to(":DeviceInfo#", std::chrono::milliseconds(2500));
    } else {
        fake.override_reply(":DeviceInfo#", "garbage#");
    }
    alpacacore::vendor::ioptron::IeafProtocolWrapper focuser;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    std::vector<std::chrono::steady_clock::time_point> requests;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "iEAF command: :DeviceInfo#") {
                                                     requests.push_back(std::chrono::steady_clock::now());
                                                 }
                                             });

    CHECK(focuser.connect(config).model == 2);
    CHECK(fake.connects() == 2);
    REQUIRE(requests.size() == 2);
    if (!delayed) {
        CHECK(requests[1] - requests[0] >= std::chrono::milliseconds(750));
    }
}

// Falsified by: dropping the five-millisecond settling delay before reading iEAF replies.
TEST_CASE("iOptron iEAF protocol wrapper preserves the command settling delay", "[ioptron][focuser][unit][fake]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_position(4321);
    alpacacore::vendor::ioptron::IeafProtocolWrapper focuser;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(focuser.connect(config).model == 2);

    for (int attempt = 0; attempt < 5; ++attempt) {
        const auto start = std::chrono::steady_clock::now();
        const auto status = focuser.get_status();
        const auto elapsed = std::chrono::steady_clock::now() - start;
        CHECK(status.position == 4321);
        CHECK(elapsed >= std::chrono::milliseconds(5));
    }
}

// Falsified by: ioptron_ieaf_protocol_wrapper.cpp allowing byte 33 of a live response.
TEST_CASE("iOptron iEAF protocol wrapper - a status terminator must fit inside the reply limit",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::vendor::ioptron::IeafProtocolWrapper focuser;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    focuser.connect(config);
    fake.override_reply(":FI#", std::string(32, '0') + '#');

    CHECK(alpacacore::test::alpaca_error_message([&] { (void)focuser.get_status(); },
                                                 alpacacore::AlpacaError::DriverException) == "iEAF response too long");
    CHECK(focuser.get_status().position == 1000);
}

TEST_CASE("iOptron iEAF protocol wrapper - status reports a reversed focuser and subzero Celsius temperature",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::vendor::ioptron::IeafProtocolWrapper focuser;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    focuser.connect(config);
    REQUIRE(focuser.is_connected());

    // Position 1234, moving, 268.90 K, direction zero.
    fake.override_reply(":FI#", "+0012341268900#");
    const auto status = focuser.get_status();
    CHECK(status.position == 1234);
    CHECK(status.moving);
    CHECK(status.temperature_c == Catch::Approx(-4.25));
    CHECK(status.reversed);
    CHECK_FALSE(focuser.get_status().reversed);
}

TEST_CASE("iOptron iEAF Focuser Driver - a Disconnect before the connect task runs takes effect immediately",
          "[ioptron][focuser][unit]") {
    const bool initially_connected = GENERATE(false, true);
    CAPTURE(initially_connected);
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    if (initially_connected) {
        driver->set_connected(true);
    }
    // Hold the task before it reaches set_connected(true) so the test observes what Disconnect does itself.
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    driver->connect();
    REQUIRE(held.wait_entered());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    held.release();
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.connects() == (initially_connected ? 1 : 0));
}

// Falsified by: ioptron_ieaf_focuser_driver.cpp consuming a pending Disconnect while already connected.
TEST_CASE("iOptron iEAF Focuser Driver - a no-op Connect still honors a queued asynchronous Disconnect",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    driver->set_connected(true);
    alpacacore::test::Latch held;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "run_connection_task: entry connect=true") {
                                                     held.block();
                                                 }
                                             });
    driver->connect();
    REQUIRE(held.wait_entered());
    driver->disconnect();
    CHECK(driver->get_connected());
    held.release();

    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    CHECK(fake.connects() == 1);
}

// Falsified by: ioptron_ieaf_protocol_wrapper.cpp dropping the receive flush before a query or a blind command.
TEST_CASE("iOptron iEAF protocol wrapper - discards stale input before the next command", "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_position(1234);
    alpacacore::vendor::ioptron::IeafProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IeafConnectionConfig config;
    config.serial_port = fake.slave_path();
    wrapper.connect(config);

    fake.override_reply(":FQ#", "19#");  // one ack byte followed by a stale frame
    wrapper.halt();
    SECTION("Status query") { CHECK(wrapper.get_status().position == 1234); }
    SECTION("Blind command") {
        std::vector<std::string> warnings;
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn,
            [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
        wrapper.halt();
        CHECK(fake.count(":FQ#") == 2);
        CHECK(warnings.empty());
    }
    SECTION("Refused blind command") {
        fake.override_reply(":FQ#", "0");
        std::vector<std::string> warnings;
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn,
            [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
        wrapper.halt();
        REQUIRE(warnings.size() == 1);
        CHECK(warnings.front() == "iEAF unexpected ack byte: 0");
    }
}

TEST_CASE("iOptron iEAF protocol wrapper - a write that fails without losing the port throws DriverException",
          "[ioptron][focuser][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    alpacacore::vendor::ioptron::IeafProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IeafConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    wrapper.connect(cfg);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // a short write is EINVAL, not a loss errno
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.get_status(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message == "Write failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK(wrapper.link_alive());
    wrapper.disconnect();
}

// Decision 0009 rule 3 (#3251): the stamp is set at the loss, a second failure while lost does not move it, and
// the next Connect clears it. Each Connect here gets a fresh fake behind the same path.
// Falsified by: ioptron_ieaf_focuser_driver.cpp:LossStamp::~LossStamp delete the
// link_lost_at_.note(driver.clock_.now()) call (no stamp at the loss); the (void)link_lost_at_.consume() call in
// set_connected() (the stamp survives the Connect).
TEST_CASE("iOptron iEAF - a lost link is stamped once on the task clock and the next Connect clears it",
          "[ioptron][focuser][unit][fake][link-lost]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    const auto one = std::chrono::seconds(1);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf first;
    alpacacore::test::FakeIoptronIeaf second;
    alpacacore::test::FakeIoptronIeaf third;
    alpacacore::test::ReplugPort port(first);
    auto driver = ioptron::create_ieaf_focuser(0, port.path.string(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_NOTHROW(driver->get_position());
    CHECK_FALSE(ioptron::consume_ieaf_link_lost_at_for_testing(*driver).has_value());  // a live link has no stamp

    clock.advance(one);  // no cached frame: the read goes to the wire
    const auto lost_at = clock.now();
    const int polls = first.count(":FI#");
    first.hold_next_reply(std::chrono::milliseconds(300));  // the :FI# reply is held while the cable goes
    std::atomic<int> code{0};
    std::thread caller([&] { code.store(alpacacore::test::worker_code_of([&] { (void)driver->get_position(); })); });
    REQUIRE(wait_until([&] { return first.count(":FI#") == polls + 1; }, std::chrono::milliseconds(2000)));
    first.unplug();
    caller.join();  // the exchange met the dead port: its LossStamp is the only stamp so far (no getter ran)
    CHECK(code.load() == kNotConnected);
    clock.advance(10 * one);
    require_alpaca_error([&] { driver->move(1200); }, kNotConnected);  // fails again, lost
    CHECK(ioptron::consume_ieaf_link_lost_at_for_testing(*driver) == lost_at);

    port.replug(second);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    clock.advance(one);
    second.unplug();
    require_alpaca_error([&] { driver->halt(); }, kNotConnected);
    port.replug(third);
    driver->set_connected(true);  // the stamp of the second loss is still held: this Connect consumes it
    REQUIRE(driver->get_connected());
    CHECK_FALSE(ioptron::consume_ieaf_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_position(); }, kNotConnected);
    CHECK_FALSE(ioptron::consume_ieaf_link_lost_at_for_testing(*driver).has_value());
}

// Falsified by: stamping a lost focuser after Disconnect has cleared its connection flag.
TEST_CASE("iOptron iEAF - Halt during teardown cannot stamp the old loss",
          "[ioptron][focuser][unit][fake][link-lost]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    alpacacore::test::RefillClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = ioptron::create_ieaf_focuser(0, fake.slave_path(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    clock.inner.advance(std::chrono::seconds(1));
    clock.hold = true;
    auto read = std::async(std::launch::async,
                           [&] { return alpacacore::test::worker_code_of([&] { (void)driver->get_position(); }); });
    REQUIRE(clock.refill.wait_entered());

    fake.unplug();
    require_alpaca_error([&] { driver->halt(); }, kNotConnected);
    REQUIRE(ioptron::consume_ieaf_link_lost_at_for_testing(*driver).has_value());
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    CHECK(alpacacore::test::wait_until(
        [&] {
            std::string message;
            const auto code = alpacacore::test::error_code_of([&] { (void)driver->get_step_size(); }, &message);
            return code == kNotConnected && message == "Focuser not connected";
        },
        std::chrono::seconds(1)));
    // A read that found the lost link while the flag was still up stamps it again (issue #3481: every read that finds
    // the loss stamps, first wins): drop that, so the check below sees only what runs after the flag is down.
    (void)ioptron::consume_ieaf_link_lost_at_for_testing(*driver);
    CHECK(disconnect.wait_for(std::chrono::seconds(0)) == std::future_status::timeout);
    CHECK_FALSE(driver->get_link_fault().empty());
    require_alpaca_error([&] { driver->halt(); }, kNotConnected);
    CHECK_FALSE(ioptron::consume_ieaf_link_lost_at_for_testing(*driver).has_value());
    clock.refill.release();
    CHECK(read.get() == kNotConnected);
    disconnect.get();
    // The wrapper keeps its loss verdict after the Disconnect; a firmware read then must not stamp it as a new loss.
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK_FALSE(ioptron::consume_ieaf_link_lost_at_for_testing(*driver).has_value());
}

// Decision 0009 rule 3: a getter that finds an idle pull while a Disconnect clears Connected stamps nothing: the client
// ended that connection itself. The getter is held at the loss log line, before it would stamp.
// Falsified by: ioptron_ieaf_focuser_driver.cpp link_up() drop the connected_.load() half (the closed focuser is
// stamped, and the next Connect reads a loss that was the client's own Disconnect).
TEST_CASE("iOptron iEAF - a getter that finds a pull during a Disconnect stamps no loss",
          "[ioptron][focuser][unit][fake][link-lost]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    alpacacore::test::Latch held;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = ioptron::create_ieaf_focuser(0, fake.slave_path(), "ieaf", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.starts_with("iEAF link lost on ")) held.block();
                                             });
    std::future<int> read;
    std::future<void> disconnect;
    const alpacacore::test::ReleaseLatchOnExit release{held};

    fake.unplug();
    read = std::async(std::launch::async,
                      [&] { return alpacacore::test::worker_code_of([&] { (void)driver->get_step_size(); }); });
    REQUIRE(held.wait_entered());
    disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    REQUIRE(wait_until([&] {
        std::string message;
        (void)alpacacore::test::error_code_of([&] { (void)driver->get_step_size(); }, &message);
        return message == "Focuser not connected";
    }));
    // Those reads found the loss too, while Connected was still true: only the held one may stamp from here on.
    (void)ioptron::consume_ieaf_link_lost_at_for_testing(*driver);
    held.release();
    CHECK(read.get() == kNotConnected);
    disconnect.get();
    CHECK_FALSE(ioptron::consume_ieaf_link_lost_at_for_testing(*driver).has_value());
}

// Issue #3922: a Halt could stop the focuser ahead of a move that was still waiting for the wire, and it then moved.
// Falsified by: ioptron_ieaf_focuser_driver.cpp move() passing no check to move_to() or reading the generation after
// the hook, or halt() or teardown_locked() not counting it up (:FM goes out).
TEST_CASE("iOptron iEAF Focuser Driver - a Halt or a Disconnect cancels a move that was not sent yet",
          "[ioptron][focuser][unit][halt-race]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, fake.slave_path());
    driver->set_connected(true);
    auto& move_before_send = alpacacore::vendor::ioptron::ieaf_seams_for_testing(*driver).move_before_send;
    SECTION("Halt") {
        move_before_send.set([&] { driver->halt(); });
        require_alpaca_error([&] { driver->move(5000); }, alpacacore::AlpacaError::InvalidOperation);
        CHECK(fake.count(":FQ#") == 1);
    }
    SECTION("Disconnect") {
        move_before_send.set([&] { driver->set_connected(false); });
        require_alpaca_error([&] { driver->move(5000); }, alpacacore::AlpacaError::NotConnected);
    }
    SECTION("Disconnect and Connect") {
        move_before_send.set([&] {
            driver->set_connected(false);
            driver->set_connected(true);
        });
        require_alpaca_error([&] { driver->move(5000); }, alpacacore::AlpacaError::InvalidOperation);
    }
    CHECK(fake.count(":FM") == 0);

    move_before_send.set({});
    if (!driver->get_connected()) driver->set_connected(true);
    driver->move(5000);  // the next move is not affected
    CHECK(fake.count(":FM") == 1);
}

// Falsified by: ioptron_ieaf_focuser_driver.cpp ieaf_seams_for_testing() casting without a check.
TEST_CASE("iOptron iEAF Focuser Driver - the test seams refuse another vendor's focuser", "[ioptron][focuser][unit]") {
    alpacacore::test::ForeignFocuser other;
    CHECK_THROWS_AS(alpacacore::vendor::ioptron::ieaf_seams_for_testing(other), std::bad_cast);
}
