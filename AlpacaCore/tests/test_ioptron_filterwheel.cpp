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

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/vendor/ioptron/ioptron_filterwheel_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_iefw_protocol_wrapper.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_ZWO
#include <alpacacore/vendor/zwo/zwo_filterwheel_driver.h>
#endif
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <filesystem>
#include <functional>
#include <future>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_ieaf.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "ioptron_refill_clock.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("iOptron iEFW Filter Wheel Driver - Defaults", "[ioptron][filterwheel][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::FilterWheel);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    // Default model is the iEFW-15; "iefw18" selects the other name.
    CHECK(driver->get_name() == "iOptron iEFW-15");
    CHECK(alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0, 0, "iefw18")->get_name() ==
          "iOptron iEFW-18");
    CHECK(alpacacore::vendor::ioptron::create_iefw_filterwheel(0, "/dev/null", "iefw18")->get_name() ==
          "iOptron iEFW-18");
    CHECK(driver->get_connecting() == false);
    // Firmware is only known while connected; the web UI hides the row otherwise.
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - Device metadata", "[ioptron][filterwheel][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "iOptron iEFW Filter Wheel Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore iOptron iEFW Filter Wheel Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "IOPTRON_IEFW_3");
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - Not connected throws", "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(1, "/dev/ttyUSB0", "iefw15", clock);

    const auto cache_reads = clock.now_calls();
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(clock.now_calls() == cache_reads);  // refuse before entering the status cache
    require_alpaca_error([&]() { driver->set_position(0); }, alpacacore::AlpacaError::NotConnected);
    // Never opened the port, so the sync disconnect path is a no-op.
    REQUIRE_NOTHROW(driver->set_connected(false));
    REQUIRE(driver->get_connected() == false);
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - Unsupported actions", "[ioptron][filterwheel][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - Names and offsets before connect", "[ioptron][filterwheel][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0, 0);

    // Slot count is unknown until the handshake, so config-time values are
    // accepted at any length and resized at connect (ZWO EFW semantics).
    REQUIRE(driver->get_focus_offsets().empty());
    REQUIRE(driver->get_names().empty());
    REQUIRE_NOTHROW(driver->set_focus_offsets({0, 10, -5}));
    REQUIRE_NOTHROW(driver->set_names({"L", "", "B"}));
    REQUIRE(driver->get_focus_offsets() == std::vector<int>{0, 10, -5});
    // Empty entries get the "Filter N" default immediately.
    REQUIRE(driver->get_names() == std::vector<std::string>{"L", "Filter 2", "B"});
    // A lone shorthand token is left alone until the slot count is known.
    REQUIRE_NOTHROW(driver->set_names({"LRGBSHOC"}));
    REQUIRE(driver->get_names() == std::vector<std::string>{"LRGBSHOC"});
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - Value range validation", "[ioptron][filterwheel][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(2, "/dev/ttyUSB0");

    // Range validation precedes the connection check (ASCOM precedence): a
    // negative position is InvalidValue even while disconnected.
    require_alpaca_error([&]() { driver->set_position(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_position(-100); }, alpacacore::AlpacaError::InvalidValue);
    // The upper bound depends on the slot count, which needs the handshake,
    // so a large value while disconnected is NotConnected, not InvalidValue.
    require_alpaca_error([&]() { driver->set_position(8); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - State machine", "[ioptron][filterwheel][unit]") {
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(4, 1);

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);

    // Platform 7 DeviceState: Position throws while disconnected and is
    // omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        REQUIRE(entry.name != "Position");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - Model codes", "[ioptron][filterwheel][unit]") {
    using alpacacore::vendor::ioptron::iefw_model_name;
    using alpacacore::vendor::ioptron::iefw_slot_count;
    using alpacacore::vendor::ioptron::is_iefw_model;

    // :DeviceInfo# model codes (INDI ioptron_wheel.cpp): 99 = iEFW-15,
    // 98 = iEFW-18. Confirmed on an iEFW-15 (code 99, 5 slots).
    CHECK(is_iefw_model(99));
    CHECK(is_iefw_model(98));
    // The focusers (2 = iEAF, 3 = iAFS2/3) share the handshake but must be rejected here.
    CHECK_FALSE(is_iefw_model(2));
    CHECK_FALSE(is_iefw_model(3));
    CHECK_FALSE(is_iefw_model(0));
    CHECK_FALSE(is_iefw_model(97));

    CHECK(iefw_slot_count(99) == 5);
    CHECK(iefw_slot_count(98) == 8);
    CHECK(iefw_slot_count(2) == 0);

    CHECK(iefw_model_name(99) == "iEFW-15");
    CHECK(iefw_model_name(98) == "iEFW-18");
    CHECK(iefw_model_name(0) == "iEFW");
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - Unique IDs", "[ioptron][filterwheel][unit]") {
    auto d0 = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0, 0);
    auto d1 = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(1, 0);
    auto d5 = alpacacore::vendor::ioptron::create_iefw_filterwheel(5, "/dev/ttyUSB1");

    CHECK(d0->get_unique_id() != d1->get_unique_id());
    CHECK(d5->get_unique_id() == "IOPTRON_IEFW_5");
    CHECK(d5->get_device_number() == 5);
}

// Issue #995: a connected iEFW link is held exclusively, is released on
// disconnect, and a connect aimed at a port another driver holds is refused
// (what an auto-detect probe does: skip the candidate).
TEST_CASE("iOptron iEFW Filter Wheel Driver - a connected port refuses a second open", "[ioptron][filterwheel][unit]") {
    if (geteuid() == 0) {
        SUCCEED("root bypasses TIOCEXCL");
        return;
    }
    // The iEAF fake answers the same :DeviceInfo# handshake; model 99 = iEFW-15.
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();
    cfg.serial_timeout_s = 2;
    wheel.connect(cfg);
    REQUIRE(wheel.is_connected());

    errno = 0;
    int fd = open(fake.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    const int err = errno;
    if (fd >= 0) close(fd);
    CHECK(fd < 0);
    CHECK(err == EBUSY);

    alpacacore::vendor::ioptron::IefwProtocolWrapper intruder;
    require_alpaca_error([&] { intruder.connect(cfg); }, static_cast<int>(alpacacore::AlpacaError::NotConnected));

    wheel.disconnect();
    fd = open(fake.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    CHECK(fd >= 0);
    if (fd >= 0) close(fd);
}

// --- Position served through util::TtlStatusCache (issue #1072) ---
//
// The fake answers the iEFW handshake (model 99 = iEFW-15, 5 slots) and :WP#, so every Position read
// that reaches the wire is counted in fake.count(":WP#"). The cache TTL is 100 ms; wheel.clock.advance(kPastTtl) clears
// it on the fake clock (decision 0005 rule 2).

namespace {

using namespace std::chrono_literals;
constexpr auto kPastTtl = 150ms;

struct ConnectedIefw {
    alpacacore::test::FakeTaskClock clock;  // first: it outlives the driver
    alpacacore::test::FakeIoptronIeaf fake;
    std::unique_ptr<alpacacore::FilterWheelDriver> driver;

    ConnectedIefw() {
        fake.set_model(99);
        driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path(), "iefw15", clock);
        driver->set_connected(true);
    }
    ~ConnectedIefw() {
        try {
            driver->set_connected(false);
        } catch (...) {
        }
    }
};

}  // namespace

// Falsified by: ioptron_filterwheel_driver.cpp get_position() calling protocol_.get_position() on every
// read (two :WP# on the wire inside the TTL, not one), or a cache that never expires (no third :WP#).
TEST_CASE("iOptron iEFW Filter Wheel Driver - two Position reads inside the TTL cost one :WP#",
          "[ioptron][filterwheel][unit][position-cache]") {
    ConnectedIefw wheel;
    wheel.fake.set_wheel_slot(3);
    const int before = wheel.fake.count(":WP#");

    CHECK(wheel.driver->get_position() == 3);
    CHECK(wheel.driver->get_position() == 3);
    CHECK(wheel.fake.count(":WP#") == before + 1);

    wheel.fake.set_wheel_slot(1);  // changes behind the driver's back: the frame still stands
    CHECK(wheel.driver->get_position() == 3);
    wheel.clock.advance(kPastTtl);
    CHECK(wheel.driver->get_position() == 1);
    CHECK(wheel.fake.count(":WP#") == before + 2);
}

TEST_CASE("iOptron wheel Position refuses a disconnect between entering the cache and reading the port",
          "[ioptron][filterwheel][unit][position-cache]") {
    alpacacore::test::RefillClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path(), "iefw15", clock);
    driver->set_connected(true);
    clock.inner.advance(kPastTtl);
    const int reads = fake.count(":WP#");
    clock.hold = true;
    auto position = std::async(std::launch::async, [&] { return driver->get_position(); });
    const bool in_cache = clock.refill.wait_entered();
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const bool closed = alpacacore::test::wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(1));
    clock.refill.release();
    disconnect.get();
    REQUIRE(in_cache);
    REQUIRE(closed);
    require_alpaca_error([&] { (void)position.get(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(fake.count(":WP#") == reads);
    CHECK(driver->get_link_fault().empty());
}

// Issue #3469 (the SFW's rig finding, same shape here): a wheel that acks :WM and then answers :WP# with its old slot
// (no motor power), or with -1 forever, kept Position at -1 for ever. A move that has not reported its slot within
// 30 s now fails, and Position raises that until the next move or a reconnect.
// Falsified by: ioptron_filterwheel_driver.cpp get_position() without the kMoveArrivalTimeout check (Position reads
// -1 past the deadline); set_position() not clearing move_fault_ (the next move still throws); the connect's
// move_fault_.clear() beside moving_ = false (the reconnected wheel still throws).
TEST_CASE("iOptron iEFW Filter Wheel Driver - a move that never arrives fails after 30 s and the next move clears it",
          "[ioptron][filterwheel][unit][issue3469]") {
    const bool reports_moving = GENERATE(false, true);
    CAPTURE(reports_moving);
    ConnectedIefw wheel;
    REQUIRE(wheel.driver->get_connected());
    wheel.fake.set_wheel_slot(3);
    REQUIRE(wheel.driver->get_position() == 3);
    if (reports_moving) {
        wheel.fake.set_wheel_moving_polls(1000000);  // :WP# answers -1 for the rest of the test
    } else {
        wheel.fake.set_wheel_ignores_moves(true);  // :WP# keeps answering slot 3
    }

    wheel.driver->set_position(1);
    CHECK(wheel.driver->get_position() == -1);
    wheel.clock.advance(30s);
    CHECK(wheel.driver->get_position() == -1);  // 30 s is still a move in progress
    wheel.clock.advance(1ms);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wheel.driver->get_position(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message ==
          std::string("Filter wheel move to position 1 did not arrive within 30 s: the wheel still reports ") +
              (reports_moving ? "moving" : "position 3") + " (check the wheel's power and that nothing blocks it)");
    wheel.clock.advance(kPastTtl);
    require_alpaca_error([&]() { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    CHECK(wheel.driver->get_connected());           // every :WP# was answered: the link is fine
    CHECK(wheel.driver->get_link_fault().empty());  // a failed move is not a link fault
    CHECK(wheel.driver->get_device_state().empty());

    // The next move clears the failure. With the moving fake it is still moving; the other one is already there.
    wheel.fake.set_wheel_moving_polls(0);
    wheel.fake.set_wheel_ignores_moves(false);
    wheel.fake.set_wheel_slot(3);
    wheel.driver->set_position(3);
    CHECK(wheel.driver->get_position() == 3);

    // A reconnect clears it too.
    wheel.fake.set_wheel_ignores_moves(true);
    wheel.driver->set_position(1);
    wheel.clock.advance(30s + 1ms);
    require_alpaca_error([&]() { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    wheel.driver->set_connected(false);
    wheel.driver->set_connected(true);
    REQUIRE(wheel.driver->get_connected());
    CHECK(wheel.driver->get_position() == 3);
}

// A client that polls rarely can read Position for the first time after the 30 s bound. The wheel has arrived by then,
// so that read is the slot, not a failed move. Slot 0 is the target: it is the one a "> 0" test would miss.
// Falsified by: ioptron_filterwheel_driver.cpp:254 get_position() with arrived false for the target slot (the read
// throws "did not arrive within 30 s")
TEST_CASE("iOptron iEFW Filter Wheel Driver - an arrived move first read after 30 s is not a failed move",
          "[ioptron][filterwheel][unit][issue3469]") {
    ConnectedIefw wheel;
    REQUIRE(wheel.driver->get_connected());
    wheel.fake.set_wheel_slot(3);
    REQUIRE(wheel.driver->get_position() == 3);

    wheel.driver->set_position(0);
    wheel.clock.advance(31s);
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.driver->get_link_fault().empty());
}

// Falsified by: ioptron_filterwheel_driver.cpp:600 fail_move_locked() with wire > 0 (the text says "still reports
// moving" for a wheel that stands at its first slot)
TEST_CASE("iOptron iEFW Filter Wheel Driver - a failed move names the first slot the wheel is stuck at",
          "[ioptron][filterwheel][unit][issue3469]") {
    ConnectedIefw wheel;
    REQUIRE(wheel.driver->get_connected());
    wheel.fake.set_wheel_slot(0);
    wheel.fake.set_wheel_ignores_moves(true);

    wheel.driver->set_position(1);
    wheel.clock.advance(31s);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wheel.driver->get_position(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message.find("the wheel still reports position 0") != std::string::npos);
}

// Falsified by: ioptron_filterwheel_driver.cpp set_position() without status_cache_.invalidate() after
// :WM (the read after the move is served from the pre-move frame: one :WP#, and the latch reads -1 over the cached
// old slot instead of the target 4).
TEST_CASE("iOptron iEFW Filter Wheel Driver - a Position read after set_position goes to the wire",
          "[ioptron][filterwheel][unit][position-cache]") {
    const int initial_slot = GENERATE(0, 3);
    CAPTURE(initial_slot);
    ConnectedIefw wheel;
    wheel.fake.set_wheel_slot(initial_slot);
    const int before = wheel.fake.count(":WP#");
    CHECK(wheel.driver->get_position() == initial_slot);
    CHECK(wheel.driver->get_position() == initial_slot);
    CHECK(wheel.fake.count(":WP#") == before + 1);

    wheel.driver->set_position(4);
    CHECK(wheel.driver->get_position() == 4);
    CHECK(wheel.fake.count(":WP#") == before + 2);
    CHECK(wheel.fake.count(":WM04#") == 1);
}

// The iEFW connect sleeps 100 ms before its handshake, so a stale frame cannot outlive a reconnect here; the
// link-health record can. Two failures before the reconnect and two after must not add up to the three that
// latch the fault.
// Falsified by: ioptron_filterwheel_driver.cpp connect and disconnect both without status_cache_.reset() (the
// second failed read after the reconnect throws "communications compromised"). Either call alone is not
// caught: the other one clears the count too (the connect reset covers a refill that races a disconnect).
TEST_CASE("iOptron iEFW Filter Wheel Driver - a reconnect clears the Position link-health count",
          "[ioptron][filterwheel][unit][position-cache]") {
    ConnectedIefw wheel;
    wheel.fake.set_wheel_slot(3);
    wheel.fake.fail_wheel_position(true);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    wheel.fake.fail_wheel_position(false);

    wheel.driver->set_connected(false);
    wheel.driver->set_connected(true);
    wheel.fake.fail_wheel_position(true);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    try {
        wheel.driver->get_position();
        FAIL("a failed read must throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("communications compromised") == std::string::npos);
    }
    wheel.fake.fail_wheel_position(false);
}

// Falsified by: ioptron_filterwheel_driver.cpp reading Position without the cache's fault threshold (the
// third failed read throws the raw parse error, not "iOptron iEFW communications compromised"), or serving
// the last good frame after a failed refill (the first failed read returns 3).
TEST_CASE("iOptron iEFW Filter Wheel Driver - failed Position reads are not served and latch a link fault",
          "[ioptron][filterwheel][unit][position-cache]") {
    ConnectedIefw wheel;
    wheel.fake.set_wheel_slot(3);
    CHECK(wheel.driver->get_position() == 3);
    wheel.clock.advance(kPastTtl);

    wheel.fake.fail_wheel_position(true);
    for (int i = 0; i < 2; ++i) {  // below the threshold the raw failure comes through, not the latch
        try {
            wheel.driver->get_position();
            FAIL("a failed read must throw");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(std::string(ex.what()).find("communications compromised") == std::string::npos);
        }
    }
    try {
        wheel.driver->get_position();
        FAIL("third consecutive failure must throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
    }

    // A good refill clears the latch with no reconnect, and its frame is served again.
    wheel.fake.fail_wheel_position(false);
    const int before = wheel.fake.count(":WP#");
    CHECK(wheel.driver->get_position() == 3);
    CHECK(wheel.driver->get_position() == 3);
    CHECK(wheel.fake.count(":WP#") == before + 1);
}

// Falsified by: ioptron_filterwheel_driver.cpp caching a -1 frame (the second poll is served -1 from the
// cache: one :WP# for two polls), or mapping -1 to a slot (Position reads 0, not the ASCOM moving sentinel).
TEST_CASE("iOptron iEFW Filter Wheel Driver - Position reads -1 while moving and the move end is seen at once",
          "[ioptron][filterwheel][unit][position-cache]") {
    ConnectedIefw wheel;
    wheel.fake.set_wheel_moving_polls(2);
    wheel.driver->set_position(4);
    const int before = wheel.fake.count(":WP#");

    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.driver->get_position() == 4);  // no sleep: a moving frame is never held
    CHECK(wheel.fake.count(":WP#") == before + 3);

    // Once slot 4 is reached, a different slot reported by the wheel must be
    // visible without another SetPosition call.
    wheel.fake.set_wheel_slot(1);
    wheel.clock.advance(kPastTtl);
    CHECK(wheel.driver->get_position() == 1);
}

// Decision 0016: a member that needs no device access never waits behind a Position refill.
// Falsified by: ioptron_filterwheel_driver.cpp get_position() holding mutex_ across the :WP# exchange
// (get_names() waits the whole 400 ms hold).
TEST_CASE("iOptron iEFW Filter Wheel Driver - get_names does not wait behind a slow Position refill",
          "[ioptron][filterwheel][unit][position-cache][timing]") {
    ConnectedIefw wheel;
    wheel.fake.hold_next_reply(400ms);
    const int before = wheel.fake.count(":WP#");
    auto refill = std::async(std::launch::async, [&] { return wheel.driver->get_position(); });
    for (int i = 0; i < 500 && wheel.fake.count(":WP#") == before; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(wheel.fake.count(":WP#") == before + 1);

    const auto start = std::chrono::steady_clock::now();
    CHECK(wheel.driver->get_names().size() == 5);
    CHECK(wheel.driver->get_name() == "iOptron iEFW-15");
    CHECK(std::chrono::steady_clock::now() - start < 150ms);
    refill.get();
}

// Decision 0016 rules 1 and 4: the connect handshake runs off the state lock.
// Falsified by: ioptron_filterwheel_driver.cpp set_connected(true) holding mutex_ across the handshake
// (get_names() and get_name() wait the whole 400 ms hold).
TEST_CASE("iOptron iEFW Filter Wheel Driver - get_names does not wait behind a held connect",
          "[ioptron][filterwheel][unit][position-cache][timing]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path());
    fake.hold_next_reply(400ms);
    auto connect = std::async(std::launch::async, [&] { driver->set_connected(true); });
    for (int i = 0; i < 500 && fake.connects() == 0; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(fake.connects() == 1);  // :DeviceInfo# is on the wire and its reply is held

    const auto start = std::chrono::steady_clock::now();
    CHECK_NOTHROW(driver->get_names());
    CHECK_NOTHROW(driver->get_name());
    CHECK(std::chrono::steady_clock::now() - start < 150ms);
    connect.get();
    driver->set_connected(false);
}

// Two writers race: the latch (target_/moving_), :WM and the restore on a throw are one step under
// io_mutex_. Without it a PUT can leave target_ on a slot the wheel did not reach, and Position reads -1 until
// the next move. Probabilistic: it guards the conversion, and a lock split is not caught reliably.
// Falsified by: ioptron_filterwheel_driver.cpp set_position() setting target_ and calling :WM without one lock
// held across both (after the writers finish, Position stays -1 although the wheel settled on a slot).
TEST_CASE("iOptron iEFW Filter Wheel Driver - concurrent set_position calls leave Position on the wheel slot",
          "[ioptron][filterwheel][unit][position-cache]") {
    ConnectedIefw wheel;
    wheel.fake.set_wheel_moving_polls(1);
    auto writer = [&](int first) {
        for (int i = 0; i < 20; ++i) {
            try {
                wheel.driver->set_position((first + i) % 5);
            } catch (const alpacacore::AlpacaException&) {
            }
        }
    };
    auto a = std::async(std::launch::async, writer, 1);
    auto b = std::async(std::launch::async, writer, 3);
    a.get();
    b.get();

    int position = -1;
    for (int i = 0; i < 20 && position < 0; ++i) {
        position = wheel.driver->get_position();
        wheel.clock.advance(kPastTtl);
    }
    CHECK(position == wheel.fake.wheel_slot());
}

// Falsified by: ioptron_filterwheel_driver.cpp publish_connect_state() treating configured offsets as absent.
TEST_CASE("iOptron iEFW Filter Wheel Driver - configured offsets skip hardware offset reads",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path());
    const std::vector<int> configured{11, 22, 33, 44, 55};
    driver->set_focus_offsets(configured);

    driver->set_connected(true);

    CHECK(driver->get_focus_offsets() == configured);
    CHECK(fake.count(":WF") == 0);
}

// A FocusOffsets write that lands while the connect reads the wheel's stored offsets is kept, not replaced by them.
// Falsified by: ioptron_filterwheel_driver.cpp publish_connect_state() overwriting the offsets with the stored
// offsets without re-checking under mutex_ that they are still empty (Offsets read back as zeros).
TEST_CASE("iOptron iEFW Filter Wheel Driver - a FocusOffsets write during connect is kept",
          "[ioptron][filterwheel][unit][position-cache][timing]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path());
    auto connect = std::async(std::launch::async, [&] { driver->set_connected(true); });
    for (int i = 0; i < 500 && fake.count(":FW1#") == 0; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(fake.count(":FW1#") == 1);
    fake.hold_next_reply(400ms);  // holds the first :WF reply
    for (int i = 0; i < 500 && fake.count(":WF00#") == 0; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(fake.count(":WF00#") == 1);
    const std::vector<int> written{11, 22, 33, 44, 55};
    driver->set_focus_offsets(written);
    connect.get();
    CHECK(driver->get_focus_offsets() == written);
    driver->set_connected(false);
}

// Issue #2553: a move that passed the connection check, then waited for mutex_ while a Disconnect cleared the slot
// count, threw DriverException "slot count unavailable" instead of NotConnected (seen 1 in ~300 loaded storms). A
// FocusOffsets write of a huge list holds mutex_ while it copies the list (then it is refused: wrong length), so the
// Disconnect queues on mutex_ first and the move second, behind the passed check; the futex wakes them in that
// order. The sleeps only order the queue: a late one makes the move win the lock and the round pass, never fail.
// Falsified by: ioptron_filterwheel_driver.cpp set_position() reading the slot count under mutex_ without
// re-checking the connection there (the move throws DriverException, not NotConnected).
TEST_CASE("iOptron iEFW Filter Wheel Driver - a move racing a Disconnect is NotConnected and not a missing slot count",
          "[ioptron][filterwheel][unit]") {
    ConnectedIefw wheel;
    const std::vector<int> huge(std::size_t{16} << 20, 0);  // 64 MB: the copy holds mutex_ for tens of ms
    for (int round = 0; round < 5; ++round) {
        INFO("round " << round);
        REQUIRE_NOTHROW(wheel.driver->set_connected(true));
        auto holder = std::async(std::launch::async, [&] {
            return alpacacore::test::worker_code_of([&] { wheel.driver->set_focus_offsets(huge); });
        });
        std::this_thread::sleep_for(5ms);
        auto disconnect = std::async(std::launch::async, [&] {
            return alpacacore::test::worker_code_of([&] { wheel.driver->set_connected(false); });
        });
        std::this_thread::sleep_for(5ms);
        std::string message;
        const int move = alpacacore::test::error_code_of([&] { wheel.driver->set_position(1); }, &message);
        holder.get();  // InvalidValue (wrong length), or 0 if a late start let the Disconnect lock first
        CHECK(disconnect.get() == 0);
        INFO("move threw " << move << ": " << message);
        CHECK((move == 0 || move == static_cast<int>(alpacacore::AlpacaError::NotConnected)));
    }
}

// Issue #2553, without the timing: the move-check seam runs the Disconnect in the window between the move's
// unlocked connection check and its re-check under mutex_, so the re-check always meets the cleared flag and slot
// count (the storm above reaches that window only when its sleeps order the lock queue that way).
// Falsified by: ioptron_filterwheel_driver.cpp:382 ensure_connected_locked() without its connected_ check (the move
// reads the cleared slot count and throws InvalidValue "Filter position out of range").
TEST_CASE("iOptron iEFW Filter Wheel Driver - a Disconnect between a move's two connection checks is NotConnected",
          "[ioptron][filterwheel][unit]") {
    ConnectedIefw wheel;
    REQUIRE(wheel.driver->get_connected());
    int hooks = 0;
    alpacacore::vendor::ioptron::seams_for_testing(*wheel.driver).move_check.set([&] {
        ++hooks;
        wheel.driver->set_connected(false);  // no driver lock is held at the seam
    });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { wheel.driver->set_position(1); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(message == "Filter wheel not connected");
    CHECK(hooks == 1);
    alpacacore::vendor::ioptron::seams_for_testing(*wheel.driver).move_check.set(nullptr);
    CHECK_FALSE(wheel.driver->get_connected());
    CHECK(wheel.fake.count(":WM") == 0);
}

// Since #1723 the unplugged :WM write also loses the link, so the read after it is refused twice over: by the
// connection check before the cache, and by the invalidate in set_position()'s outer catch. The invalidate alone
// now guards a write that fails with the link up, exercised with a substituted descriptor in the failed-move test.
// Falsified by: ioptron_filterwheel_driver.cpp set_position() without status_cache_.invalidate() in the outer catch
// together with ensure_connected() without its link_alive() check (the read after the refused move is served from
// the frame cached before it and returns 3); either one alone is not caught.
TEST_CASE("iOptron iEFW Filter Wheel Driver - a refused move invalidates the cached Position",
          "[ioptron][filterwheel][unit][position-cache]") {
    ConnectedIefw wheel;
    wheel.fake.set_wheel_slot(3);
    REQUIRE(wheel.driver->get_position() == 3);

    wheel.fake.unplug();  // the node check refuses the move (issue #3481); without it the :WM write fails
    require_alpaca_error([&] { wheel.driver->set_position(4); }, alpacacore::AlpacaError::NotConnected);
    const auto clock_reads = wheel.clock.now_calls();
    require_alpaca_error([&] { (void)wheel.driver->get_position(); },
                         static_cast<int>(alpacacore::AlpacaError::NotConnected));  // not the cached frame
    // The loss guard reads the clock as the error unwinds. The position cache would read it again.
    CHECK(wheel.clock.now_calls() == clock_reads + 1);
}

// A wheel that drops off the bus between the command and its reply: the wrapper reports the hangup and the
// errno at once, not a read timeout after serial_timeout_s.
// Falsified by: ioptron_iefw_protocol_wrapper.cpp read_response() sending ReadOutcome::LinkDead to the timeout
// branch (the message reads "iEFW read timeout" and the call takes the full 4 s).
TEST_CASE("iOptron iEFW protocol wrapper - a hangup before the reply throws serial link lost with the errno",
          "[ioptron][filterwheel][unit][link-dead]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();
    wrapper.connect(config);

    fake.hold_next_reply(300ms);  // the fake sits on the :WP# reply while the cable is pulled
    std::thread pull([&] {
        std::this_thread::sleep_for(60ms);
        fake.unplug();
    });
    const auto start = std::chrono::steady_clock::now();
    std::string what;
    try {
        wrapper.get_position();
        FAIL("a hung-up port must not return a slot");
    } catch (const alpacacore::AlpacaException& ex) {
        what = ex.what();
    }
    pull.join();
    CHECK(what == "iEFW serial link lost (errno 5)");
    CHECK(std::chrono::steady_clock::now() - start < 2s);
    try {
        wrapper.disconnect();
    } catch (...) {
    }
}

// ---------------------------------------------------------------------------
// Decision 0009 rule 2 (issue #1723): a pulled cable loses the link at once.
// Connected reads false, every device operation throws NotConnected,
// DeviceState is empty, the port is released, get_link_fault() keeps the
// reason until the next Connect or Disconnect, and only a client Connect
// reopens it. A wheel that stops answering with the cable in faults (rule 1)
// until the fault has stood for kLinkStalenessBound, then loses the link.
// ---------------------------------------------------------------------------

namespace {

using alpacacore::test::ReplugPort;
using std::chrono::milliseconds;

using alpacacore::test::wait_until;

// The AlpacaException text fn threw, or empty.
std::string alpaca_what_of(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& ex) {
        return ex.what();
    }
    return {};
}

constexpr int kNotConnected = static_cast<int>(alpacacore::AlpacaError::NotConnected);
const std::string kLostReason = "iEFW serial link lost (errno 5)";
const std::string kLostCall = "Filter wheel link lost; Connect again once the wheel is back";

std::unique_ptr<alpacacore::FilterWheelDriver> make_replug_wheel(const ReplugPort& port) {
    return alpacacore::vendor::ioptron::create_iefw_filterwheel(0, port.path.string());
}

// What a lost link refuses; old_pts is the node the driver had open.
void require_lost(alpacacore::FilterWheelDriver& driver, const std::string& old_pts) {
    CHECK_FALSE(driver.get_connected());
    CHECK(driver.get_device_state().empty());
    CHECK_FALSE(driver.get_device_firmware().has_value());
    require_alpaca_error([&] { (void)driver.get_position(); }, kNotConnected);
    require_alpaca_error([&] { driver.set_position(1); }, kNotConnected);
    // The wrapper released the port: no claim is left on the dead node. Connected reads the wrapper's lock-free
    // lost latch, which the read sets before the thread that met the hangup closes the port, so wait for the
    // release (#2466, as the Gemini flat panel's #2402).
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(old_pts); }, milliseconds(1000)));
}

constexpr int kDriverException = static_cast<int>(alpacacore::AlpacaError::DriverException);

// A wheel on a fake task clock (decision 0005) whose :WP# replies do not parse with the cable in: three failed
// Position reads latch the status cache's fault at the clock's current time. No real waits.
struct FaultedIefw {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    std::unique_ptr<alpacacore::FilterWheelDriver> driver;
    std::string pts;

    FaultedIefw() {
        fake.set_model(99);
        fake.set_wheel_slot(3);
        pts = fake.slave_path();
        driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, pts, "iefw15", clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        fake.fail_wheel_position(true);
        for (int i = 0; i < 3; ++i) {
            REQUIRE(alpacacore::test::error_code_of([&] { (void)driver->get_position(); }) == kDriverException);
        }
        REQUIRE(driver->get_link_fault().find("consecutive failures") != std::string::npos);
    }
    ~FaultedIefw() {
        try {
            driver->set_connected(false);
        } catch (...) {
        }
    }
};

const std::string kStaleReasonStart = "iOptron iEFW gave no good status reply for 30 s (";

}  // namespace

// Falsified by: ioptron_iefw_protocol_wrapper.cpp:520 read_response() throwing on ReadOutcome::LinkDead without
// fail_link_locked() (the call throws DriverException, Connected stays true, the port stays claimed);
// ioptron_filterwheel_driver.cpp:120 get_connected() without link_alive() (Connected reads true, DeviceState
// is not empty); :102 get_device_firmware() without its link check (the firmware is still shown); :152 the connect
// check reading the raw flag (the Connect over the lost link returns at once and Connected stays false).
TEST_CASE("iEFW Link - a cable pulled during a Position read loses the link at once and Connect reopens",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::test::FakeIoptronIeaf replugged;
    replugged.set_model(99);
    replugged.set_wheel_slot(2);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_device_firmware().value_or("") == "FAKEFW000001");
    const std::string old_pts = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(old_pts));

    const int polls = fake.count(":WP#");
    fake.hold_next_reply(milliseconds(300));  // the wheel sits on the :WP# reply while the cable is pulled
    std::atomic<int> code{0};
    std::thread caller([&] { code.store(alpacacore::test::worker_code_of([&] { (void)driver->get_position(); })); });
    REQUIRE(wait_until([&] { return fake.count(":WP#") == polls + 1; }, milliseconds(2000)));
    const auto pulled = std::chrono::steady_clock::now();
    fake.unplug();
    caller.join();
    CHECK(std::chrono::steady_clock::now() - pulled < std::chrono::seconds(2));  // not the 4 s read timeout
    CHECK(code.load() == kNotConnected);
    require_lost(*driver, old_pts);
    // Decision 0009 rule 5: the loss reason is kept while the link stays lost.
    CHECK(driver->get_link_fault() == kLostReason);

    // Nothing reopens it on its own; a client Connect over the lost link does.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_device_firmware().has_value());
    CHECK(driver->get_position() == 2);
    CHECK(replugged.connects() == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp:559 send_command_ack_locked() without the LinkDead branch (the
// hangup is taken for a silent firmware: set_position() returns and Connected stays true).
TEST_CASE("iEFW Link - a cable pulled before a move's ack loses the link at once",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = fake.slave_path();

    // The ack is optional (a silent firmware only costs the ack wait), but a hangup there is not silence.
    fake.hold_reply_to(":WM", milliseconds(300));
    std::atomic<int> code{0};
    std::thread caller([&] { code.store(alpacacore::test::worker_code_of([&] { driver->set_position(3); })); });
    REQUIRE(wait_until([&] { return fake.count(":WM03#") == 1; }, milliseconds(2000)));
    fake.unplug();
    caller.join();
    CHECK(code.load() == kNotConnected);
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault() == kLostReason);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Since issue #3481 the move's connection check finds the idle pull (the node check), before any write; the write
// path is covered by the wrapper's "keeps the loss reason" case.
// Falsified by: ioptron_filterwheel_driver.cpp:370 ensure_connected() without its link_alive() check (the move
// reaches the write, which keeps "iEFW serial link lost (errno 5)" as the reason); :152 the disconnect check reading
// the link-aware value (the Disconnect returns at once and the reason is kept); ioptron_iefw_protocol_wrapper.cpp:320
// disconnect() without set_fault("") (the reason outlives the Disconnect).
TEST_CASE("iEFW Link - a move on a pulled wheel loses the link at once and Disconnect clears the reason",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = fake.slave_path();

    fake.unplug();  // idle: the move's connection check finds the node gone
    // The kernel removes the pty node once the last reference to its master is gone: the move must find it gone.
    REQUIRE(wait_until([&] { return !std::filesystem::exists(old_pts); }, milliseconds(2000)));
    require_alpaca_error([&] { driver->set_position(2); }, kNotConnected);
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a Disconnect clears the reason
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp:334 link_alive() without link_.note_unplugged() (an idle wheel
// keeps Connected true for the whole wait, issue #3481); ioptron_filterwheel_driver.cpp:121 get_connected() without
// stamp_lost_link() (the getter that found the pull leaves no loss stamp).
TEST_CASE("iEFW Link - an idle pull reads Connected false before any command",
          "[ioptron][filterwheel][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which reads it
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::test::FakeIoptronIeaf replugged;
    replugged.set_model(99);
    replugged.set_wheel_slot(2);
    ReplugPort port(fake);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, port.path.string(), "iefw15", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = fake.slave_path();
    clock.advance(std::chrono::seconds(1));
    const auto pulled_at = clock.now();

    fake.unplug();  // nothing is on the wire: only the node is gone
    // The kernel removes the pty node once the last reference to its master is gone, so wait for it.
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    // Decision 0009 rule 3: the getter that found the pull stamps it.
    CHECK(alpacacore::vendor::ioptron::consume_iefw_link_lost_at_for_testing(*driver) == pulled_at);
    require_lost(*driver, old_pts);
    // Only the node check sets this text: an exchange's EIO would have set "iEFW serial link lost (errno 5)".
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());

    // Only a client Connect reopens it, with no Disconnect first.
    port.replug(replugged);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_position() == 2);
    CHECK(replugged.connects() == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// The web UI's firmware read is a getter too: when it is the first call to find an idle pull, it stamps the loss.
// Falsified by: ioptron_filterwheel_driver.cpp:103 get_device_firmware() without stamp_lost_link_locked() (the
// firmware read that found the pull leaves no loss stamp).
TEST_CASE("iEFW Link - an idle pull found by the firmware read is stamped",
          "[ioptron][filterwheel][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which reads it
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path(), "iefw15", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_device_firmware().has_value());
    const std::string old_pts = fake.slave_path();
    clock.advance(std::chrono::seconds(1));
    const auto pulled_at = clock.now();

    fake.unplug();
    REQUIRE(wait_until([&] { return !driver->get_device_firmware().has_value(); }, milliseconds(2000)));
    // No other call ran since the pull: the firmware read found it and stamped it.
    CHECK(alpacacore::vendor::ioptron::consume_iefw_link_lost_at_for_testing(*driver) == pulled_at);
    require_lost(*driver, old_pts);
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// The status cache counts the read that lost the link as a failed read; after two earlier failures that one latches
// its "communications compromised" DriverException. A lost link is NotConnected all the same, and later calls are
// refused before the cache is read.
// Falsified by: ioptron_filterwheel_driver.cpp:219 get_position() without the ensure_connected() in its catch
// (the losing read throws DriverException "communications compromised"); :370 ensure_connected() without the
// link_alive() check (the losing read throws DriverException, the later calls "iEFW not connected" from the wrapper).
TEST_CASE("iEFW Link - a loss after failed reads is NotConnected and later calls are refused before the cache",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.fail_wheel_position(true);  // the cable is in, the replies do not parse: two failed reads, below the latch
    for (int i = 0; i < 2; ++i) {
        CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_position(); }) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
    }
    REQUIRE(driver->get_connected());

    // The third read meets the pull in the middle of its exchange: an idle pull would be refused by the node check
    // (issue #3481) before the cache is read.
    const int polls = fake.count(":WP#");
    fake.hold_next_reply(milliseconds(300));
    std::atomic<int> code{0};
    std::thread caller([&] { code.store(alpacacore::test::worker_code_of([&] { (void)driver->get_position(); })); });
    REQUIRE(wait_until([&] { return fake.count(":WP#") == polls + 1; }, milliseconds(2000)));
    fake.unplug();
    caller.join();
    CHECK(code.load() == kNotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == kLostReason);  // the loss reason, not the cache's fault text
    for (int i = 0; i < 3; ++i) {
        CHECK(alpaca_what_of([&] { (void)driver->get_position(); }) == kLostCall);
    }
    CHECK(alpaca_what_of([&] { driver->set_position(1); }) == kLostCall);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// A loss mid-move: the move latch (Position -1) from before the loss is not carried into the reconnected session.
// Falsified by: ioptron_filterwheel_driver.cpp:143 the connect without teardown_locked() (Connected reads true
// while the reconnect is still reading the wheel's firmware: the raw flag from before the loss and the fresh link).
// Falsified by: ioptron_filterwheel_driver.cpp:473 publish_connect_state() without `moving_ = false;` (the reconnected
// wheel's Position reads -1, the stale move latch, instead of its slot 2).
TEST_CASE("iEFW Link - a Connect over a lost link mid-move reopens without a Disconnect and drops the move latch",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.set_wheel_moving_polls(100);  // the wheel stays in motion until the cable goes
    alpacacore::test::FakeIoptronIeaf replugged;
    replugged.set_model(99);
    replugged.set_wheel_slot(2);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
    driver->set_connected(true);
    driver->set_position(4);
    REQUIRE(driver->get_position() == -1);

    fake.unplug();
    require_alpaca_error([&] { (void)driver->get_position(); }, kNotConnected);
    REQUIRE_FALSE(driver->get_connected());

    // No Disconnect: a Connect while the raw flag is still set must not be taken as already connected.
    port.replug(replugged);
    replugged.hold_reply_to(":FW1#", milliseconds(300));
    std::atomic<int> code{-2};
    std::thread connecting([&] { code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(true); })); });
    REQUIRE(wait_until([&] { return replugged.count(":FW1#") == 1; }, milliseconds(3000)));
    CHECK_FALSE(driver->get_connected());  // the handshake passed, the reconnect has not finished
    connecting.join();
    CHECK(code.load() == 0);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 2);  // the replugged wheel's slot, not the -1 of the move before the loss
    CHECK(replugged.count(":WP#") == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp:459 lose_link_locked() without its `if (connected_)` guard (the
// handshake's hangup keeps a loss reason after the failed Connect).
TEST_CASE("iEFW Link - a cable pulled during the connect handshake fails the Connect and latches nothing",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::test::FakeIoptronIeaf replugged;
    replugged.set_model(99);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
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
    CHECK(driver->get_position() == 0);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// The firmware and stored-offset reads after the handshake log a failure and carry on; a hangup there is a loss.
// Falsified by: ioptron_filterwheel_driver.cpp:458 publish_connect_state() without the link_alive() check (the
// Connect succeeds onto a released port: no error, Connected false, the loss reason kept).
TEST_CASE("iEFW Link - a cable pulled while the connect reads the firmware fails the Connect and latches nothing",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
    const std::string old_pts = fake.slave_path();

    fake.hold_reply_to(":FW1#", milliseconds(300));
    std::atomic<int> code{-2};
    std::thread connecting([&] { code.store(alpacacore::test::worker_code_of([&] { driver->set_connected(true); })); });
    REQUIRE(wait_until([&] { return fake.count(":FW1#") == 1; }, milliseconds(3000)));
    fake.unplug();
    connecting.join();
    CHECK(code.load() == kNotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(old_pts));
}

// Decision 0009 rule 1: a wheel that stops answering with the cable in is not a lost link. Three failed Position
// reads latch the status cache's fault: DriverException, Connected stays true, get_link_fault() gives the fault
// text, and a good reply clears it. The third read is a real 4 s read timeout (the wrapper's serial timeout).
// Falsified by: ioptron_filterwheel_driver.cpp:112 get_link_fault() without the status cache's fault() (it
// reads empty while the fault is latched).
TEST_CASE("iEFW Link - a silent wheel with the cable in latches a fault and stays Connected",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.set_wheel_slot(3);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.fail_wheel_position(true);
    for (int i = 0; i < 2; ++i) {
        (void)alpacacore::test::error_code_of([&] { (void)driver->get_position(); });
    }
    fake.fail_wheel_position(false);
    fake.set_silent(true);
    try {
        (void)driver->get_position();
        FAIL("a silent wheel must not return a slot");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
    }
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().find("iEFW read timeout") != std::string::npos);
    CHECK(driver->get_device_firmware().has_value());

    fake.set_silent(false);
    CHECK(driver->get_position() == 3);  // the next good reply clears the fault, no reconnect
    CHECK(driver->get_link_fault().empty());
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp:300 connect() without link_lost_.store(false) (link_alive()
// stays false after the reconnect); :301 connect() without set_fault("") (the old reason outlives it); :500
// write_data() without the EIO/ENXIO/ENODEV branch (move_to() on the pulled port throws DriverException "Write
// failed").
TEST_CASE("iEFW Link - the wrapper keeps the loss reason until the next connect or disconnect",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::test::FakeIoptronIeaf replugged;
    replugged.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();
    wrapper.connect(config);
    REQUIRE(wrapper.link_alive());
    REQUIRE(wrapper.link_fault().empty());

    fake.unplug();
    require_alpaca_error([&] { wrapper.move_to(1); }, kNotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_fault() == kLostReason);

    config.serial_port = replugged.slave_path();
    wrapper.connect(config);  // a successful connect clears both
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());

    replugged.unplug();
    require_alpaca_error([&] { (void)wrapper.get_position(); }, kNotConnected);
    REQUIRE(wrapper.link_fault() == kLostReason);
    wrapper.disconnect();  // so does a disconnect
    CHECK(wrapper.link_fault().empty());
}

// Issue #3481: a getter's node check (the wrapper's link_alive(), which the driver's firmware read runs even during a
// Connect) can find the node gone while the handshake holds the wrapper's I/O lock. Its release cannot take that
// lock, so the connect itself must fail once its reply has parsed, rather than publish a wheel that is gone.
// Falsified by: ioptron_iefw_protocol_wrapper.cpp:304 connect() without its `if (link_.lost())` check (the Connect
// returns, is_connected() reads true and the dead port stays claimed).
TEST_CASE("iEFW Link - a node gone during the connect handshake fails the Connect and releases the port",
          "[ioptron][filterwheel][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    const std::string pts = fake.slave_path();
    alpacacore::test::Latch handshake;
    std::atomic<bool> held{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view text) {
        // The :DeviceInfo# reply has been read: hold the connect there, inside the wrapper's I/O lock.
        if (text.starts_with("iEFW response: ") && !held.exchange(true)) handshake.block();
    });
    alpacacore::vendor::ioptron::IefwProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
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
    CHECK(alpacacore::util::is_serial_port_in_use(pts));
    handshake.release();

    CHECK(connecting.get() == kNotConnected);
    CHECK(message == alpacacore::util::serial_link_unplugged_text());
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
}

// Issue #4177: a getter's node check latches the pull while an exchange holds the wrapper's I/O lock, and that exchange
// then meets the dead port. The outage keeps the reason latched first (decision 0009 rule 5); the call that failed
// throws its own errno text.
// Falsified by: ioptron_iefw_protocol_wrapper.cpp lose_link_locked() storing its own reason (`set_fault(reason)`: the
// fault text changes to "iEFW serial link lost (errno 5)" inside the outage).
TEST_CASE("iEFW Link - a command that meets a pull the node check latched keeps the unplugged text",
          "[ioptron][filterwheel][unit][fake][link-lost][issue4177]") {
    const bool move = GENERATE(false, true);
    CAPTURE(move);
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    const std::string pts = fake.slave_path();
    alpacacore::vendor::ioptron::IefwProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = pts;
    wrapper.connect(config);
    REQUIRE(wrapper.link_alive());

    // The exchange logs its command with the wrapper's I/O lock held and before any byte goes out: hold it there.
    alpacacore::test::Latch exchange;
    std::atomic<bool> armed{true};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view text) {
        if (text.starts_with("iEFW command") && armed.exchange(false)) exchange.block();
    });
    std::string message;
    auto call = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of(
            [&] {
                if (move) {
                    wrapper.move_to(1);
                } else {
                    (void)wrapper.get_position();
                }
            },
            &message);
    });
    REQUIRE(exchange.wait_entered());

    fake.unplug();
    REQUIRE(wait_until([&] { return !wrapper.link_alive(); }, milliseconds(2000)));
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK(alpacacore::util::is_serial_port_in_use(pts));  // the exchange still holds the port
    exchange.release();

    CHECK(call.get() == kNotConnected);
    CHECK(message == kLostReason);
    CHECK_FALSE(wrapper.is_connected());  // the exchange released the port
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    wrapper.disconnect();
    CHECK(wrapper.link_fault().empty());
}

// Issue #3481: a node check that finds the pull while an exchange holds the port must leave the port to it: closing
// the fd under another thread's read could hand that fd number to another open. The next check releases it.
// Falsified by: ioptron_iefw_protocol_wrapper.cpp:386 lose_unplugged_link() without its owns_lock() return (the check
// releases the port while the exchange still holds it)
TEST_CASE("iEFW Link - a pull found during an exchange leaves the port to that exchange",
          "[ioptron][filterwheel][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.set_wheel_slot(2);
    const std::string pts = fake.slave_path();
    alpacacore::vendor::ioptron::IefwProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = pts;
    wrapper.connect(config);
    alpacacore::test::Latch exchange;
    std::atomic<bool> held{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view text) {
        // The :WP# reply has been read: hold the exchange there, inside the wrapper's I/O lock.
        if (text.starts_with("iEFW response: ") && !held.exchange(true)) exchange.block();
    });
    auto reading = std::async(std::launch::async, [&] { return wrapper.get_position(); });
    REQUIRE(exchange.wait_entered());

    fake.unplug();
    REQUIRE(wait_until([&] { return !wrapper.link_alive(); }, milliseconds(2000)));
    CHECK(alpacacore::util::is_serial_port_in_use(pts));
    exchange.release();
    CHECK(reading.get() == 2);  // its reply was already in: it ends without touching the dead fd

    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK_FALSE(wrapper.is_connected());
}

// Issue #3808: the check that latches a pull is held before it tries the I/O lock, while a Disconnect and a Connect to
// another wheel run. Its re-check under the lock finds the new link up and leaves it alone.
// Falsified by: ioptron_iefw_protocol_wrapper.cpp:389 lose_unplugged_link() re-checking `link_.lost()` as true (the
// old pull loses the new wheel's link and closes its port)
TEST_CASE("iEFW Link - a pull latched before a reconnect never closes the new wheel's port",
          "[ioptron][filterwheel][unit][fake][link-lost][issue3808]") {
    alpacacore::test::FakeIoptronIeaf pulled;
    alpacacore::test::FakeIoptronIeaf next;
    pulled.set_model(99);
    next.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = pulled.slave_path();
    wrapper.connect(config);

    pulled.unplug();
    config.serial_port = next.slave_path();
    REQUIRE(alpacacore::test::hold_in_link_loss_gap([&] { (void)wrapper.link_alive(); },
                                                    [&] {
                                                        wrapper.disconnect();
                                                        wrapper.connect(config);
                                                    }));
    CHECK(alpacacore::util::is_serial_port_in_use(next.slave_path()));
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
}

// Issue #3481: the node check's release is noexcept and runs from a Connected getter. A throw inside it (here the
// log sink, on the "link lost" line, before the port is released) is swallowed: the loss is already latched in the
// link, so Connected reads false, and the next check that finds the I/O lock free releases the port.
// Falsified by: ioptron_iefw_protocol_wrapper.cpp:335 link_alive() releasing only on the call whose
// link_.note_unplugged() latched (`if (first) lose_unplugged_link();`: the second check leaves the dead port claimed).
TEST_CASE("iEFW Link - a release that throws keeps the loss latched and the next check releases the port",
          "[ioptron][filterwheel][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    const std::string pts = fake.slave_path();
    alpacacore::vendor::ioptron::IefwProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = pts;
    wrapper.connect(config);
    REQUIRE(wrapper.link_alive());
    std::atomic<int> thrown{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view text) {
        if (text.starts_with("iEFW link lost on ") && thrown.fetch_add(1) == 0) {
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

// Issue #3481: set_position() runs the node check unlocked, then re-reads the latched verdict under mutex_. A loss
// latched in between (another caller's node check) is NotConnected, as a loss before the move is, never the
// out-of-range InvalidValue that the slot count still in place would give.
// Falsified by: ioptron_filterwheel_driver.cpp:385 ensure_connected_locked() without its link_verdict_alive() check
// (the move to slot 7 of 5 throws InvalidValue "Filter position out of range").
TEST_CASE("iEFW Link - a pull between a move's two connection checks is NotConnected and not out of range",
          "[ioptron][filterwheel][unit][fake][link-lost][issue3481]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which reads it
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    const std::string pts = fake.slave_path();
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, pts, "iefw15", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    int hooks = 0;
    alpacacore::vendor::ioptron::seams_for_testing(*driver).move_check.set([&] {
        ++hooks;
        fake.unplug();
        // Another caller's node check latches the loss in the window (once the kernel has removed the node).
        REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    });

    CHECK(alpaca_what_of([&] { driver->set_position(7); }) == kLostCall);
    CHECK(hooks == 1);
    alpacacore::vendor::ioptron::seams_for_testing(*driver).move_check.set(nullptr);
    require_alpaca_error([&] { driver->set_position(7); }, kNotConnected);
    CHECK(fake.count(":WM") == 0);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Decision 0009 rule 1: a latched fault refuses writes as well as reads. A wheel that does not answer :WP# would
// otherwise take :WM with no ack and report the move done.
// Falsified by: ioptron_filterwheel_driver.cpp:284 the move's fault check (the move returns and :WM01# is sent).
TEST_CASE("iEFW Link - a move on a wheel with a latched fault is refused and a good reply restores",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    FaultedIefw wheel;
    const std::string fault = wheel.driver->get_link_fault();
    CHECK(alpaca_what_of([&] { wheel.driver->set_position(1); }) ==
          "iOptron iEFW communications compromised: " + fault);
    CHECK(alpacacore::test::error_code_of([&] { wheel.driver->set_position(1); }) == kDriverException);
    CHECK(wheel.fake.count(":WM") == 0);
    CHECK(wheel.driver->get_connected());

    wheel.fake.fail_wheel_position(false);
    CHECK(wheel.driver->get_position() == 3);  // the first good reply restores, no reconnect
    CHECK(wheel.driver->get_link_fault().empty());
    REQUIRE_NOTHROW(wheel.driver->set_position(1));
    CHECK(wheel.fake.count(":WM01#") == 1);
}

// Decision 0009 rule 2: a fault that has stood for util::kLinkStalenessBound is a lost link, found by the next
// failed Position read: Connected false, operations NotConnected, port released, the reason kept until the next
// Connect (rule 5); only that Connect reopens.
// Falsified by: ttl_status_cache.h:103 get() calling the unstamped note_failure() (the read throws
// DriverException, Connected stays true); ioptron_filterwheel_driver.cpp:223 get_position() without the
// staleness check in its catch (the same); :375 the check without its ensure_connected() (the port is released but
// the read throws the cache's DriverException).
TEST_CASE("iEFW Link - a fault standing past the staleness bound loses the link on the next Position read",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    FaultedIefw wheel;
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound);
    CHECK(wheel.driver->get_connected());  // nothing loses it until a read or a move fails

    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, kNotConnected);
    require_lost(*wheel.driver, wheel.pts);
    const std::string reason = wheel.driver->get_link_fault();
    CHECK(reason.rfind(kStaleReasonStart, 0) == 0);
    CHECK(reason.find("consecutive failures") != std::string::npos);
    const int connects = wheel.fake.connects();
    CHECK(alpaca_what_of([&] { (void)wheel.driver->get_position(); }) == kLostCall);
    CHECK(wheel.driver->get_link_fault() == reason);
    CHECK(wheel.fake.connects() == connects);  // nothing reopens it on its own

    wheel.fake.fail_wheel_position(false);
    wheel.driver->set_connected(true);  // a client Connect over the lost link reopens and clears the reason
    REQUIRE(wheel.driver->get_connected());
    CHECK(wheel.driver->get_link_fault().empty());
    CHECK(wheel.driver->get_position() == 3);
}

// The same loss found by a refused move; a Disconnect clears the kept reason (rule 5).
// Falsified by: ioptron_filterwheel_driver.cpp:283 set_position() without the staleness check (the move is
// refused with DriverException and Connected stays true); :375 the check without its ensure_connected() (the port
// is released but the move is refused with DriverException).
TEST_CASE("iEFW Link - a fault standing past the staleness bound loses the link on a refused move",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    FaultedIefw wheel;
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(5));
    require_alpaca_error([&] { wheel.driver->set_position(1); }, kNotConnected);
    CHECK(wheel.fake.count(":WM") == 0);
    require_lost(*wheel.driver, wheel.pts);
    CHECK(wheel.driver->get_link_fault().rfind(kStaleReasonStart, 0) == 0);
    REQUIRE_NOTHROW(wheel.driver->set_connected(false));
    CHECK(wheel.driver->get_link_fault().empty());
}

// Just under the bound the fault is still only a fault (rule 1): reads and moves throw DriverException and
// Connected stays true.
// Falsified by: ioptron_filterwheel_driver.cpp:370 the staleness check losing the link on any latched fault
// (the read throws NotConnected).
TEST_CASE("iEFW Link - a fault just under the staleness bound does not lose the link",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    FaultedIefw wheel;
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::milliseconds(1));
    CHECK(alpacacore::test::error_code_of([&] { (void)wheel.driver->get_position(); }) == kDriverException);
    CHECK(alpacacore::test::error_code_of([&] { wheel.driver->set_position(1); }) == kDriverException);
    CHECK(wheel.driver->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(wheel.pts));
    CHECK(wheel.driver->get_link_fault().find("consecutive failures") != std::string::npos);
}

// #2204: an unknown wheel takes its slot count from the configured model.
// Falsified by: ioptron_filterwheel_driver.cpp publish_connect_state() using iefw_slot_count(info.model) unchecked.
TEST_CASE("iOptron iEFW - an unknown model code connects with the configured slot count (#2204)",
          "[ioptron][filterwheel][unit]") {
    const bool configure_eight_slots = GENERATE(false, true);
    CAPTURE(configure_eight_slots);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(97);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(
        0, fake.slave_path(), configure_eight_slots ? "iefw18" : "iefw15", clock);
    std::vector<std::string> warnings;
    {
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn,
            [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
        driver->set_connected(true);
    }
    CHECK(
        std::find(warnings.begin(), warnings.end(),
                  "Filter wheel reports an unlisted model code 97; connecting as iOptron Filter Wheel, unvalidated") !=
        warnings.end());
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "iOptron Filter Wheel");
    CHECK(driver->get_names().size() == (configure_eight_slots ? 8 : 5));
    driver->set_connected(false);
}

TEST_CASE("iOptron iEFW - a recognized hardware model supplies the slot count despite a different config",
          "[ioptron][filterwheel][unit]") {
    const bool reports_eight_slots = GENERATE(false, true);
    CAPTURE(reports_eight_slots);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(reports_eight_slots ? 98 : 99);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(
        0, fake.slave_path(), reports_eight_slots ? "iefw15" : "iefw18", clock);
    std::vector<std::string> messages;
    {
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Info,
            [&](alpacacore::logging::LogLevel, std::string_view message) { messages.emplace_back(message); });
        driver->set_connected(true);
    }

    REQUIRE(driver->get_connected());
    CHECK(driver->get_names().size() == (reports_eight_slots ? 8 : 5));
    CHECK(driver->get_name() == (reports_eight_slots ? "iOptron iEFW-15" : "iOptron iEFW-18"));
    const std::string expected_message =
        reports_eight_slots ? "iEFW-15 filter wheel connected (8 slots)" : "iEFW-18 filter wheel connected (5 slots)";
    CHECK(std::find(messages.begin(), messages.end(), expected_message) != messages.end());
    driver->set_connected(false);
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp iefw_refuses_model() returning false for the focuser codes.
TEST_CASE("iOptron iEFW - a code naming a focuser is refused (#2204)", "[ioptron][filterwheel][unit]") {
    const int code = GENERATE(2, 3, 4, 5);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(code);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path(), "iefw15", clock);
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("iOptron iEFW - an empty firmware reply falls back only to a positive handshake build",
          "[ioptron][filterwheel][unit]") {
    const int build = GENERATE(0, 1234);
    CAPTURE(build);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.set_firmware_build(build);
    fake.override_reply(":FW1#", "#");
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path(), "iefw15", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    const auto firmware = driver->get_device_firmware();
    if (build == 0) {
        CHECK_FALSE(firmware.has_value());
    } else {
        CHECK(firmware == std::optional<std::string>("1234"));
    }
    CHECK(fake.count(":FW1#") == 1);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

// #1991: the slot count is known from a connect until the next Disconnect; while it is unknown names and offsets
// are taken as given and a lone token is not expanded.
// Falsified by: ioptron_filterwheel_driver.cpp teardown_locked() without slots_.clear_slot_count() (the lone token
// still expands to five names after the disconnect).
TEST_CASE("iOptron iEFW - names and offsets follow the slot count only until a Disconnect (#1991)",
          "[ioptron][filterwheel][unit]") {
    ConnectedIefw wheel;
    CHECK(wheel.driver->get_focus_offsets() == std::vector<int>(5, 0));
    require_alpaca_error([&] { wheel.driver->set_names({"L", "R"}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { wheel.driver->set_focus_offsets({1}); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(wheel.driver->get_names().size() == 5);

    wheel.driver->set_connected(false);
    wheel.driver->set_names({"LRGBS"});
    CHECK(wheel.driver->get_names() == std::vector<std::string>{"LRGBS"});
    wheel.driver->set_names({"L", "R"});
    CHECK(wheel.driver->get_names() == std::vector<std::string>{"L", "R"});
    wheel.driver->set_focus_offsets({1});
    CHECK(wheel.driver->get_focus_offsets() == std::vector<int>{1});
}

// #1991: offsets stored on the wheel fill FocusOffsets at connect when no client has written any.
// Falsified by: ioptron_filterwheel_driver.cpp publish_connect_state() without slots_.seed_offsets() (the offsets
// read back as five zeros).
TEST_CASE("iOptron iEFW - offsets stored on the wheel seed FocusOffsets at connect (#1991)",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.set_stored_offset(0, 120);
    fake.set_stored_offset(2, -45);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path(), "iefw15", clock);
    driver->set_connected(true);
    CHECK(driver->get_focus_offsets() == std::vector<int>{120, 0, -45, 0, 0});
    driver->set_connected(false);
}

// Issue #2262: EBADF on the wheel's own fd is a lost link, as on every serial vendor (the shared util::SerialLink
// verdict). Before #2262 the wrapper said "EBADF is not one": the move failed with DriverException "Write failed"
// and Connected kept reading true over a dead fd.
TEST_CASE("iEFW Link - EBADF on a command write loses the link at once",
          "[ioptron][filterwheel][unit][fake][link-lost][issue2262]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    ReplugPort port(fake);
    auto driver = make_replug_wheel(port);
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&] { driver->set_position(2); }, kNotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == "iEFW serial link lost (errno 9)");
    CHECK(alpacacore::test::fds_open_on(fake.slave_path()) == before);  // the port was released
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());  // a Disconnect clears the reason
}

// ioptron_schema.cpp: each descriptor's normalize keeps the config and carries its refusal.
TEST_CASE("iOptron catalog - the wheel iGuider iFR and PowerBox normalizers keep the config and carry the refusal",
          "[ioptron][catalog][unit]") {
    namespace catalog_ns = alpacacore::catalog;
    catalog_ns::DeviceCatalog catalog;
    catalog_ns::register_builtin_schemas(catalog);
    const auto api = catalog_ns::Source::Api;
    const auto text_of = [](const catalog_ns::DeviceConfig& config, std::string_view key) {
        const catalog_ns::ConfigValue* value = config.find_value(key);
        return value != nullptr && std::holds_alternative<std::string>(*value) ? std::get<std::string>(*value)
                                                                               : std::string("<unset>");
    };

    catalog_ns::DeviceConfig wheel;
    wheel.set("connectionType", std::string("serial"));
    const auto wheel_result = catalog.normalize({"ioptron", alpacacore::DeviceType::FilterWheel}, wheel, api);
    REQUIRE(wheel_result.rejection.has_value());
    CHECK(*wheel_result.rejection == "portPath is required when connectionType is 'serial' (or use 'auto').");
    CHECK(text_of(wheel_result.config, "connectionType") == "serial");

    catalog_ns::DeviceConfig guider;
    guider.set("devicePath", std::string("/tmp/not-a-camera"));
    const auto guider_result = catalog.normalize({"iguider", alpacacore::DeviceType::Camera}, guider, api);
    REQUIRE(guider_result.rejection.has_value());
    CHECK(guider_result.rejection->find("devicePath must be empty") == 0);
    guider.set("devicePath", std::string("/dev/video0"));
    CHECK_FALSE(catalog.normalize({"iguider", alpacacore::DeviceType::Camera}, guider, api).rejection.has_value());

    catalog_ns::DeviceConfig ifr;
    ifr.set("model", std::string("ifr9"));
    const auto ifr_result = catalog.normalize({"ifr", alpacacore::DeviceType::Rotator}, ifr, api);
    CHECK(ifr_result.rejection == std::optional<std::string>("model must be 'ifr2', 'ifr3' or 'ifr4'."));

    catalog_ns::DeviceConfig powerbox;
    powerbox.set("gpioChip", std::string("/dev/gpiochip1"));
    const auto powerbox_result = catalog.normalize({"ioptron", alpacacore::DeviceType::Switch}, powerbox, api);
    CHECK_FALSE(powerbox_result.rejection.has_value());
    CHECK(text_of(powerbox_result.config, "gpioChip") == "/dev/gpiochip1");
}

// --- Auto-detect scan over a fake /dev tree (enumerate_iefw_ports(roots)) ---

namespace {

// The iEFW's Prolific bridge as udev and sysfs name it.
constexpr const char* kProlificById = "usb-Prolific_Technology_Inc._USB-Serial_Controller_D-if00-port0";

std::string add_iefw_port(alpacacore::test::FakeUsbSerialTree& tree, const std::string& node,
                          const alpacacore::test::FakeIoptronIeaf& unit, const std::string& by_id = "") {
    return tree.add_linked_port(node, unit.slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller D",
                                by_id);
}

std::string canonical_path(const std::string& path) { return std::filesystem::canonical(path).string(); }

}  // namespace

TEST_CASE("iOptron iEFW probe retries a truncated identity once", "[ioptron][filterwheel][unit]") {
    using namespace alpacacore::vendor::ioptron;
    alpacacore::test::FakeIoptronIeaf wheel;
    wheel.set_model(99);
    wheel.set_position(3);
    IefwDeviceInfo identity{};
    const bool next_reply_valid = GENERATE(false, true);
    wheel.override_reply(":DeviceInfo#", "00000399#", next_reply_valid ? 1 : 3);

    CHECK(probe_iefw_port(wheel.slave_path(), identity) == next_reply_valid);
    CHECK(wheel.connects() == 2);
    if (next_reply_valid) {
        CHECK(identity.position == 3);
        CHECK(identity.model == 99);
        CHECK(identity.firmware == 100);
    } else {
        CHECK(identity.model == 0);
    }
}

TEST_CASE("iOptron iEFW probe keeps all identity digits when the terminator is missing",
          "[ioptron][filterwheel][unit]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    alpacacore::test::FakeIoptronIeaf wheel;
    wheel.override_reply(":DeviceInfo#", "000003991234");

    ioptron::IefwDeviceInfo identity{};
    REQUIRE(ioptron::probe_iefw_port(wheel.slave_path(), identity));
    CHECK(identity.position == 3);
    CHECK(identity.model == 99);
    CHECK(identity.firmware == 1234);
    CHECK(wheel.connects() == 1);
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp allowing the probe to read byte 33.
TEST_CASE("iOptron iEFW probe retries when a firmware digit is beyond the reply limit",
          "[ioptron][filterwheel][unit]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    const bool past_limit = GENERATE(false, true);
    CAPTURE(past_limit);
    alpacacore::test::FakeIoptronIeaf wheel;
    wheel.set_model(98);
    wheel.set_firmware_build(4321);
    // The firmware digit is byte 32 or 33. Without it, a complete identity cannot be decoded.
    wheel.override_reply(":DeviceInfo#", std::string(past_limit ? 24 : 23, ' ') + "000003997#");

    ioptron::IefwDeviceInfo identity{};
    REQUIRE(ioptron::probe_iefw_port(wheel.slave_path(), identity));
    CHECK(identity.model == (past_limit ? 98 : 99));
    CHECK(identity.firmware == (past_limit ? 4321 : 7));
    CHECK(wheel.connects() == (past_limit ? 2 : 1));
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp sending trailing command bytes, reversing the retry delay,
// or removing the discovery probe's pre-command flush.
TEST_CASE("iOptron iEFW identity retry sends the exact request after settling and discards a stale reply",
          "[ioptron][filterwheel][unit]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    namespace util = alpacacore::util;
    const bool live_connection = GENERATE(false, true);
    CAPTURE(live_connection);
    alpacacore::test::PtyPair serial("iEFW identity retry");
    const std::atomic<bool> stop{false};
    auto result = std::async(std::launch::async, [&] {
        if (live_connection) {
            ioptron::IefwConnectionConfig config;
            config.serial_port = serial.slave_path();
            ioptron::IefwProtocolWrapper wrapper;
            return wrapper.connect(config);
        }
        ioptron::IefwDeviceInfo identity{};
        (void)ioptron::probe_iefw_port(serial.slave_path(), identity);
        return identity;
    });

    constexpr std::string_view expected = ":DeviceInfo#";
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::IdleGap;
    spec.idle_gap = 20ms;
    spec.skip.clear();
    const auto receive = [&] {
        return util::read_until(serial.master_fd(), spec, std::chrono::steady_clock::now() + 4s);
    };
    const auto first = receive();
    REQUIRE(first.outcome == util::ReadOutcome::Idle);
    CHECK(first.bytes.size() == expected.size());
    CHECK(first.bytes.substr(0, expected.size()) == expected);
    const auto retry_start = std::chrono::steady_clock::now();
    constexpr std::string_view malformed_and_stale = "ERR#000003981234#";
    REQUIRE(alpacacore::test::pty_write_bounded(serial.master_fd(), malformed_and_stale.data(),
                                                malformed_and_stale.size(), stop) == malformed_and_stale.size());

    const auto second = receive();
    REQUIRE(second.outcome == util::ReadOutcome::Idle);
    CHECK(std::chrono::steady_clock::now() - retry_start >= 750ms);
    CHECK(second.bytes.size() == expected.size());
    CHECK(second.bytes.substr(0, expected.size()) == expected);
    constexpr std::string_view fresh = "000004994321#";
    REQUIRE(alpacacore::test::pty_write_bounded(serial.master_fd(), fresh.data(), fresh.size(), stop) == fresh.size());
    const auto identity = result.get();
    CHECK(identity.model == 99);
    CHECK(identity.position == 4);
    CHECK(identity.firmware == 4321);
}

TEST_CASE("iOptron iEFW scan - finds wheels by by-id name and by raw node and skips focusers and other adapters",
          "[ioptron][filterwheel][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeIoptronIeaf by_id_wheel;
    by_id_wheel.set_model(99);
    by_id_wheel.set_position(3);
    alpacacore::test::FakeIoptronIeaf raw_wheel;
    raw_wheel.set_model(98);
    raw_wheel.set_position(6);
    alpacacore::test::FakeIoptronIeaf focuser;                   // model 2: the same handshake, refused
    alpacacore::test::FakeIoptronIeaf other;                     // an FTDI adapter: never opened
    add_iefw_port(tree, "ttyUSB3", by_id_wheel, kProlificById);  // also a raw node: probed once
    add_iefw_port(tree, "ttyUSB1", raw_wheel);
    add_iefw_port(tree, "ttyUSB2", focuser);
    tree.add_linked_port("ttyUSB0", other.slave_path(), "0403", "FTDI", "FT232R USB UART",
                         "usb-FTDI_FT232R_USB_UART_A1-if00-port0");
    constexpr std::string_view unplugged = "usb-Prolific_Technology_Inc._USB-Serial_Controller_gone-if00-port0";
    tree.add_by_id_link(std::string(unplugged),
                        (tree.dev() / "ttyUSB9").string());  // unplugged mid-scan: a dangling link
    bool probed_unplugged = false;
    const alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.starts_with("Probing ") && message.find(unplugged) != std::string_view::npos) {
                probed_unplugged = true;
            }
        });

    const auto ports = alpacacore::vendor::ioptron::enumerate_iefw_ports(tree.roots());

    CHECK_FALSE(probed_unplugged);
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].port_path == canonical_path(by_id_wheel.slave_path()));
    CHECK(ports[0].device_id == kProlificById);
    CHECK(ports[0].info.model == 99);
    CHECK(ports[0].info.firmware == 100);
    CHECK(ports[0].info.position == 3);
    CHECK(ports[1].port_path == canonical_path(raw_wheel.slave_path()));
    CHECK(ports[1].device_id.empty());
    CHECK(ports[1].info.model == 98);
    CHECK(ports[1].info.position == 6);
    CHECK(by_id_wheel.connects() == 1);
    CHECK(focuser.connects() >= 1);  // probed, then refused on its model code
    CHECK(other.commands().empty());
}

// Falsified by: dropping high raw ports or probing a node without a USB descriptor.
TEST_CASE("iOptron iEFW scan requires raw descriptors on ttyUSB10 and ttyACM0", "[ioptron][filterwheel][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeIoptronIeaf acm;
    alpacacore::test::FakeIoptronIeaf usb;
    alpacacore::test::FakeIoptronIeaf missing_descriptor;
    acm.set_model(99);
    usb.set_model(98);
    missing_descriptor.set_model(99);
    add_iefw_port(tree, "ttyACM0", acm);
    add_iefw_port(tree, "ttyUSB10", usb);
    std::filesystem::create_symlink(missing_descriptor.slave_path(), tree.dev() / "ttyUSB0");

    const auto ports = alpacacore::vendor::ioptron::enumerate_iefw_ports(tree.roots());

    REQUIRE(ports.size() == 2);
    CHECK(ports.front().port_path == canonical_path(usb.slave_path()));
    CHECK(ports.back().port_path == canonical_path(acm.slave_path()));
    CHECK(acm.connects() == 1);
    CHECK(usb.connects() == 1);
    CHECK(missing_descriptor.commands().empty());
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp probing when canonicalizing a raw node failed.
TEST_CASE("iOptron iEFW scan - a vanished raw node never becomes a probe candidate", "[ioptron][filterwheel][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    const auto gone = tree.dev() / "gone";
    struct OpenFile {
        int fd;
        ~OpenFile() {
            if (fd >= 0) close(fd);
        }
    } held{open(gone.c_str(), O_WRONLY | O_CREAT | O_CLOEXEC, 0600)};
    REQUIRE(held.fd >= 0);
    REQUIRE(std::filesystem::remove(gone));
    const auto raw_node = tree.dev() / "ttyUSB0";
    // The procfs link can still be stat'ed, but canonicalizing the unlinked filename fails.
    std::filesystem::create_symlink("/proc/self/fd/" + std::to_string(held.fd), raw_node);
    REQUIRE(std::filesystem::exists(raw_node));
    std::error_code canonical_error;
    CHECK(std::filesystem::canonical(raw_node, canonical_error).empty());
    REQUIRE(canonical_error);
    // An empty basename must never reach descriptor lookup, even when the supplied sysfs root contains a device link.
    tree.add_linked_port("unused", "/", "067b", "Prolific", "USB-Serial");

    bool probed = false;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.starts_with("Probing ")) {
                                                     probed = true;
                                                 }
                                             });
    CHECK(alpacacore::vendor::ioptron::enumerate_iefw_ports(tree.roots()).empty());
    CHECK_FALSE(probed);
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp sizing either probe-result vector to a fixed 42 entries.
TEST_CASE("iOptron iEFW scan - probes the wheel after 42 held ports", "[ioptron][filterwheel][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    std::vector<alpacacore::util::SerialPortClaim> claims;
    // Held siblings are counted without opening them. Keep them distinct so the last probe uses index 42.
    for (int i = 0; i < 42; ++i) {
        const auto suffix = std::to_string(i);
        const auto path =
            tree.add_port("held" + suffix, "067b", "Prolific", "USB-Serial", std::string(kProlificById) + "-" + suffix);
        claims.push_back(alpacacore::util::SerialPortClaim::acquire(path, alpacacore::util::SerialClaimKind::Link,
                                                                    "iOptron filter wheel"));
        REQUIRE(claims.back().held());
    }
    alpacacore::test::FakeIoptronIeaf wheel;
    wheel.set_model(98);
    wheel.set_position(6);
    add_iefw_port(tree, "ttyUSB0", wheel);

    const auto ports = alpacacore::vendor::ioptron::enumerate_iefw_ports(tree.roots());

    REQUIRE(ports.size() == 43);
    CHECK(ports.back().port_path == canonical_path(wheel.slave_path()));
    CHECK(ports.back().info.model == 98);
    CHECK(ports.back().info.position == 6);
    CHECK(wheel.connects() == 1);
}

TEST_CASE("iOptron iEFW scan - a held port and a plain file are skipped and a sibling wheel's port is counted unprobed",
          "[ioptron][filterwheel][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeIoptronIeaf sibling;  // a connected wheel: counted, never probed
    sibling.set_model(99);
    alpacacore::test::FakeIoptronIeaf held;  // another device's link: never opened
    held.set_model(99);
    add_iefw_port(tree, "ttyUSB0", sibling);
    add_iefw_port(tree, "ttyUSB1", held);
    // A regular file under a Prolific by-id name: the probe's open fails and the port is skipped.
    tree.add_port("ttyUSB5", "067b", "Prolific Technology Inc.", "USB-Serial Controller", kProlificById);

    alpacacore::vendor::ioptron::IefwProtocolWrapper connected;
    alpacacore::vendor::ioptron::IefwConnectionConfig cfg;
    cfg.serial_port = sibling.slave_path();
    connected.connect(cfg);
    REQUIRE(sibling.connects() == 1);
    auto other_claim = alpacacore::util::SerialPortClaim::acquire(
        held.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other device");
    REQUIRE(other_claim.held());

    const auto ports = alpacacore::vendor::ioptron::enumerate_iefw_ports(tree.roots());

    REQUIRE(ports.size() == 1);
    CHECK(ports[0].port_path == canonical_path(sibling.slave_path()));
    CHECK(ports[0].info.model == 0);  // identity unknown: not probed
    CHECK(sibling.connects() == 1);
    CHECK(held.commands().empty());
    connected.disconnect();
}

TEST_CASE("iOptron iEFW scan - auto mode connects to the wheel at its index and refuses an index or a tree with none",
          "[ioptron][filterwheel][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeIoptronIeaf wheel;
    wheel.set_model(98);
    wheel.set_wheel_slot(2);
    add_iefw_port(tree, "ttyUSB0", wheel, kProlificById);

    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0, 0, "iefw18", clock, tree.roots());
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK(driver->get_names().size() == 8);
    CHECK(driver->get_position() == 2);
    driver->set_connected(false);

    std::string message;
    auto beyond = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0, 1, "iefw18", clock, tree.roots());
    CHECK(alpacacore::test::error_code_of([&] { beyond->set_connected(true); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::InvalidValue));
    CHECK(message == "Filter wheel index 1 out of range (detected 1)");

    alpacacore::test::FakeUsbSerialTree empty;
    auto none = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0, 0, "iefw15", clock, empty.roots());
    CHECK(alpacacore::test::error_code_of([&] { none->set_connected(true); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(message == alpacacore::util::serial_auto_detect_failed_message("iOptron iEFW filter wheel"));
}

TEST_CASE("iOptron iEFW protocol wrapper - a refused ack is logged and an overlong reply is a DriverException",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();

    std::vector<std::string> warnings;
    {
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn,
            [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
        wheel.connect(cfg);
        CHECK(warnings.empty());
        fake.override_reply(":WM", "0");  // a refused move: the ack is read, logged, and the move returns
        REQUIRE_NOTHROW(wheel.move_to(3));
    }
    CHECK(fake.count(":WM03#") == 1);
    CHECK(std::find(warnings.begin(), warnings.end(), "iEFW unexpected ack byte: 0") != warnings.end());

    fake.override_reply(":WP#", std::string(31, '0') + '#');  // the terminator fits in the 32-byte limit
    CHECK(wheel.get_position() == 0);
    fake.override_reply(":WP#", std::string(32, '0') + '#');  // the terminator is now one byte past the limit
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wheel.get_position(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message == "iEFW response too long");

    fake.override_reply(":WF01#", "XYZ#");
    CHECK(alpacacore::test::error_code_of([&] { (void)wheel.get_stored_offset(1); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message == "Failed to parse iEFW offset: XYZ#");
    CHECK(wheel.link_alive());
    wheel.disconnect();
}

TEST_CASE("iOptron iEFW protocol wrapper - three malformed handshakes release the serial port",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.override_reply(":DeviceInfo#", "00000399#", 4);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();

    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wheel.connect(config); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(message == "iEFW handshake failed after 3 attempts");
    CHECK(fake.connects() == 3);
    CHECK_FALSE(wheel.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp allowing a three-second handshake read.
TEST_CASE("iOptron iEFW protocol wrapper - a handshake reply after two seconds triggers a retry",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.hold_reply_to(":DeviceInfo#", 2500ms);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();

    CHECK(wheel.connect(config).model == 99);
    CHECK(fake.connects() == 2);
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp dropping the receive flush before a query or an acknowledged write.
TEST_CASE("iOptron iEFW protocol wrapper - discards stale input before the next command",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.set_wheel_slot(2);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();
    wheel.connect(config);
    fake.override_reply(":WM03#", "19#");  // one ack byte followed by a stale position reply
    wheel.move_to(3);

    SECTION("Position query") { CHECK(wheel.get_position() == 2); }
    SECTION("Acknowledged move") {
        std::vector<std::string> warnings;
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn,
            [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
        wheel.move_to(4);
        CHECK(fake.count(":WM04#") == 1);
        CHECK(warnings.empty());
    }
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp flushing a different serial descriptor at connect.
TEST_CASE("iOptron iEFW protocol wrapper - connecting preserves input on another tty", "[ioptron][filterwheel][unit]") {
    const int fd = GENERATE(0, 42);
    alpacacore::test::PtyPair unrelated("iEFW unrelated tty");
    const int original_flags = fcntl(fd, F_GETFD);
    const int saved_fd = original_flags >= 0 ? fcntl(fd, F_DUPFD_CLOEXEC, 43) : -1;
    REQUIRE((original_flags >= 0 ? saved_fd >= 0 : errno == EBADF));
    struct RestoreFd {
        int target;
        int backup;
        int flags;

        ~RestoreFd() {
            if (backup >= 0) {
                (void)dup2(backup, target);
                (void)fcntl(target, F_SETFD, flags);
                close(backup);
            } else {
                close(target);
            }
        }
    } restore{fd, saved_fd, original_flags};
    REQUIRE(dup2(unrelated.keepalive_fd(), fd) == fd);

    constexpr std::string_view queued = "unrelated reply";
    const int queued_size = static_cast<int>(queued.size());
    const int master_fd = unrelated.master_fd() == fd ? saved_fd : unrelated.master_fd();
    const std::atomic<bool> stop{false};
    REQUIRE(alpacacore::test::pty_write_bounded(master_fd, queued.data(), queued.size(), stop) == queued.size());
    int ready = 0;
    REQUIRE(alpacacore::test::wait_until([&] { return ioctl(fd, FIONREAD, &ready) == 0 && ready == queued_size; }));

    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();
    REQUIRE(wheel.connect(config).model == 99);
    REQUIRE(ioctl(fd, FIONREAD, &ready) == 0);
    CHECK(ready == queued_size);
}

// Falsified by: ioptron_iefw_protocol_wrapper.cpp removing the five-millisecond command settling delay.
TEST_CASE("iOptron iEFW protocol wrapper - an immediate reply still gets the command settling delay",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.set_wheel_slot(2);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();
    wheel.connect(config);

    for (int attempt = 0; attempt < 5; ++attempt) {
        const auto start = std::chrono::steady_clock::now();
        const auto position = wheel.get_position();
        const auto elapsed = std::chrono::steady_clock::now() - start;
        CHECK(position == 2);
        CHECK(elapsed >= 5ms);
    }
}

TEST_CASE("iOptron iEFW protocol wrapper - reconnect and explicit disconnect clear a lost link reason",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();
    wheel.connect(config);

    wheel.lose_link("first serial fault");
    REQUIRE_FALSE(wheel.is_connected());
    CHECK_FALSE(wheel.link_alive());
    CHECK(wheel.link_fault() == "first serial fault");
    wheel.lose_link("second serial fault");
    CHECK(wheel.link_fault() == "first serial fault");

    wheel.connect(config);
    REQUIRE(wheel.is_connected());
    CHECK(wheel.link_alive());
    CHECK(wheel.link_fault().empty());

    wheel.lose_link("fault before disconnect");
    REQUIRE(wheel.link_fault() == "fault before disconnect");
    wheel.disconnect();
    CHECK(wheel.link_fault().empty());
}

TEST_CASE("iOptron iEFW protocol wrapper - firmware excludes the reply terminator", "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.override_reply(":FW1#", "210101220202#");
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();
    wheel.connect(config);

    CHECK(wheel.get_firmware() == "210101220202");
    CHECK(fake.count(":FW1#") == 1);
}

TEST_CASE("iOptron iEFW protocol wrapper - transmits both valid two-digit slot boundaries",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.override_reply(":WO", "1");
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig config;
    config.serial_port = fake.slave_path();
    wheel.connect(config);

    // The wire admits 00 through 99; the driver checks the particular
    // wheel's physical slot count before it reaches this wrapper.
    REQUIRE_NOTHROW(wheel.move_to(0));
    REQUIRE_NOTHROW(wheel.move_to(99));
    CHECK(wheel.get_stored_offset(0) == 0);
    CHECK(wheel.get_stored_offset(99) == 0);
    REQUIRE_NOTHROW(wheel.set_stored_offset(0, -99999));
    REQUIRE_NOTHROW(wheel.set_stored_offset(99, 99999));
    REQUIRE_NOTHROW(wheel.set_stored_offset(0, 0));
    for (const char* command :
         {":WM00#", ":WM99#", ":WF00#", ":WF99#", ":WO00-99999#", ":WO99+99999#", ":WO00+00000#"}) {
        CAPTURE(command);
        CHECK(fake.count(command) == 1);
    }
}

TEST_CASE("iOptron iEFW protocol wrapper - slot and offset ranges are InvalidValue and :WO carries sign and padding",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wheel;
    alpacacore::vendor::ioptron::IefwConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();
    wheel.connect(cfg);
    const auto invalid = static_cast<int>(alpacacore::AlpacaError::InvalidValue);

    CHECK(alpacacore::test::error_code_of([&] { wheel.move_to(100); }) == invalid);
    CHECK(alpacacore::test::error_code_of([&] { (void)wheel.get_stored_offset(-1); }) == invalid);
    CHECK(alpacacore::test::error_code_of([&] { wheel.set_stored_offset(100, 0); }) == invalid);
    CHECK(alpacacore::test::error_code_of([&] { wheel.set_stored_offset(0, 100000); }) == invalid);
    CHECK(alpacacore::test::error_code_of([&] { wheel.set_stored_offset(0, -100000); }) == invalid);
    CHECK(fake.count(":WO") == 0);

    REQUIRE_NOTHROW(wheel.set_stored_offset(4, -321));  // the fake never acks :WO: silence only costs the wait
    CHECK(fake.count(":WO04-00321#") == 1);
    wheel.disconnect();
    CHECK(alpacacore::test::error_code_of([&] { wheel.set_stored_offset(0, 0); }) ==
          static_cast<int>(alpacacore::AlpacaError::NotConnected));
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - a throw from the destructor's disconnect is logged and the port released",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    std::vector<std::string> warnings;
    bool thrown = false;
    {
        // The teardown has run when it logs; a throw there leaves the destructor's catch to report it.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (message == "iEFW filter wheel disconnected" && !thrown) {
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
    CHECK(std::find(warnings.begin(), warnings.end(), "Error during iEFW destruction: boom") != warnings.end());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - a repeated Connect is a no-op and a slot past the count is InvalidValue",
          "[ioptron][filterwheel][unit]") {
    ConnectedIefw wheel;
    REQUIRE_NOTHROW(wheel.driver->set_connected(true));  // already connected: no second handshake
    CHECK(wheel.fake.connects() == 1);
    CHECK(wheel.driver->get_last_connect_error().empty());
    CHECK(wheel.driver->get_connecting_error().empty());
    require_alpaca_error([&] { wheel.driver->set_position(5); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(wheel.fake.count(":WM") == 0);
}

// Falsified by: ioptron_filterwheel_driver.cpp treating a repeated Disconnect as a connection transition.
TEST_CASE("iOptron iEFW Filter Wheel Driver - only an actual disconnect is logged", "[ioptron][filterwheel][unit]") {
    ConnectedIefw wheel;
    int disconnects = 0;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "iEFW filter wheel disconnected") {
                                               ++disconnects;
                                           }
                                       });
    wheel.driver->set_connected(false);
    CHECK(disconnects == 1);
    wheel.driver->set_connected(false);
    CHECK(disconnects == 1);
}

TEST_CASE("iOptron iEFW Filter Wheel Driver - a frame still showing the old slot after a move reads -1",
          "[ioptron][filterwheel][unit]") {
    ConnectedIefw wheel;
    wheel.fake.set_wheel_slot(1);
    wheel.driver->set_position(3);
    wheel.fake.override_reply(":WP#", "1#");  // the motor has not started: the wheel still reports slot 1
    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.driver->get_position() == 3);  // the -1 frame was not held: the next read sees the arrival
}

// Falsified by: ioptron_filterwheel_driver.cpp treating a connected wheel as down in the synchronous disconnect gate.
TEST_CASE("iOptron iEFW Filter Wheel Driver - a Disconnect before the connect task runs takes effect immediately",
          "[ioptron][filterwheel][unit]") {
    const bool initially_connected = GENERATE(false, true);
    CAPTURE(initially_connected);
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path());
    if (initially_connected) {
        driver->set_connected(true);
    }
    // Hold the connect task at its entry log line, before it reaches set_connected(true), so the synchronous
    // disconnect cannot rely on the connect task to release the serial port.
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

TEST_CASE("iOptron iEFW protocol wrapper - a write that fails without losing the port throws DriverException",
          "[ioptron][filterwheel][unit]") {
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    alpacacore::vendor::ioptron::IefwProtocolWrapper wrapper;
    alpacacore::vendor::ioptron::IefwConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    wrapper.connect(cfg);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // a short write is EINVAL, not a loss errno
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.get_position(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message == "Write failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK(wrapper.link_alive());
    wrapper.disconnect();
}

// Falsified by: ioptron_filterwheel_driver.cpp restoring the wrong target or moving flag after a failed write.
TEST_CASE("iOptron iEFW Filter Wheel Driver - a failed replacement move preserves the previous motion state",
          "[ioptron][filterwheel][unit]") {
    const bool moving = GENERATE(false, true);
    CAPTURE(moving);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    fake.set_wheel_slot(2);
    auto driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, fake.slave_path(), "iefw15", clock);
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    driver->set_connected(true);
    if (moving) {
        fake.set_wheel_moving_polls(1);
        driver->set_position(3);
    }
    REQUIRE(driver->get_position() == (moving ? -1 : 2));

    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    struct SavedFd {
        int fd;
        ~SavedFd() { close(fd); }
    } backup{fcntl(fd, F_DUPFD_CLOEXEC, 0)};
    REQUIRE(backup.fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(driver->get_connected());
    REQUIRE(dup3(backup.fd, fd, O_CLOEXEC) == fd);

    CHECK(fake.count(":WM01#") == 0);
    if (!moving) {
        fake.set_wheel_slot(4);  // the failed write invalidated the cached stationary position
    }
    CHECK(driver->get_position() == (moving ? 3 : 4));
}

// Decision 0009 rule 3 (#3251): the stamp is set at the loss, a second failure while lost does not move it, and
// the next Connect clears it. Each Connect here gets a fresh fake behind the same path.
// Falsified by: ioptron_filterwheel_driver.cpp:342 LossStamp::~LossStamp() without driver.stamp_lost_link()
// (no stamp at the loss); the (void)link_lost_at_.consume() call in set_connected() (the stamp survives the
// Connect).
TEST_CASE("iOptron iEFW - a lost link is stamped once on the task clock and the next Connect clears it",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    const auto one = std::chrono::seconds(1);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf first;
    first.set_model(99);
    alpacacore::test::FakeIoptronIeaf second;
    second.set_model(99);
    alpacacore::test::FakeIoptronIeaf third;
    third.set_model(99);
    alpacacore::test::ReplugPort port(first);
    auto driver = ioptron::create_iefw_filterwheel(0, port.path.string(), "iefw15", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_NOTHROW(driver->get_position());
    CHECK_FALSE(ioptron::consume_iefw_link_lost_at_for_testing(*driver).has_value());  // a live link has no stamp

    clock.advance(one);  // past the status cache TTL, so the next read goes to the wheel
    const auto lost_at = clock.now();
    first.unplug();
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_position(); }, kNotConnected);
    clock.advance(10 * one);
    alpacacore::test::require_alpaca_error([&] { driver->set_position(1); }, kNotConnected);  // fails again, lost
    CHECK(ioptron::consume_iefw_link_lost_at_for_testing(*driver) == lost_at);

    port.replug(second);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    clock.advance(one);
    second.unplug();
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_position(); }, kNotConnected);
    port.replug(third);
    driver->set_connected(true);  // the stamp of the second loss is still held: this Connect consumes it
    REQUIRE(driver->get_connected());
    CHECK_FALSE(ioptron::consume_iefw_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
    alpacacore::test::require_alpaca_error([&] { (void)driver->get_position(); }, kNotConnected);
    CHECK_FALSE(ioptron::consume_iefw_link_lost_at_for_testing(*driver).has_value());
}

// Falsified by: stamping a lost wheel after Disconnect has cleared its connection flag.
TEST_CASE("iOptron iEFW - a Position call during teardown cannot stamp the old loss",
          "[ioptron][filterwheel][unit][fake][link-lost]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeIoptronIeaf fake;
    fake.set_model(99);
    auto driver = ioptron::create_iefw_filterwheel(0, fake.slave_path(), "iefw15", clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Hold the failing refill after the wrapper latched the loss. Disconnect clears
    // Connected, then waits for this cache refill before it clears the old loss.
    alpacacore::test::Latch refill;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view text) {
        if (text.starts_with("iOptron iEFW status read failed:")) refill.block();
    });
    // The refill meets the pull in the middle of its exchange: an idle pull would be refused by the node check
    // (issue #3481) before the refill runs.
    const int polls = fake.count(":WP#");
    fake.hold_next_reply(300ms);
    auto read = std::async(std::launch::async,
                           [&] { return alpacacore::test::error_code_of([&] { (void)driver->get_position(); }); });
    REQUIRE(alpacacore::test::wait_until([&] { return fake.count(":WP#") == polls + 1; }, 2s));
    fake.unplug();
    REQUIRE(refill.wait_entered());
    REQUIRE(driver->get_link_fault() == kLostReason);
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const auto position_error = [&] { return alpaca_what_of([&] { (void)driver->get_position(); }); };
    CHECK(alpacacore::test::wait_until([&] { return position_error() == "Filter wheel not connected"; }, 1s));
    CHECK(disconnect.wait_for(0s) == std::future_status::timeout);
    // A probe made before teardown began may legitimately have stamped the loss.
    (void)ioptron::consume_iefw_link_lost_at_for_testing(*driver);
    CHECK(position_error() == "Filter wheel not connected");
    CHECK_FALSE(ioptron::consume_iefw_link_lost_at_for_testing(*driver).has_value());
    refill.release();
    CHECK(read.get() == kNotConnected);
    disconnect.get();
}

#ifdef ALPACACORE_ENABLE_ZWO
TEST_CASE("iOptron iEFW Filter Wheel Driver - the test seams refuse another vendor's driver",
          "[ioptron][filterwheel][unit][test-seams]") {
    auto other = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(0, 0);
    CHECK_THROWS_AS(alpacacore::vendor::ioptron::seams_for_testing(*other), std::bad_cast);
}
#endif
