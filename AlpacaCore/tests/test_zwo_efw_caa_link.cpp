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

// ZWO EFW filter wheel and CAA rotator after a USB replug (issue #1668, decision 0009): the EAF shape of
// #1500 and #1666 over the shared open table. A removal code is a lost link at once, a Connect rebinds by
// serial, and a status fault standing past util::kLinkStalenessBound is a lost link found by the next read.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/vendor/zwo/zwo_filterwheel_driver.h>
#include <alpacacore/vendor/zwo/zwo_rotator_driver.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_caa_sdk.h"
#include "fake_zwo_efw_sdk.h"
#include "rotator_sync_offset_test_dir.h"

namespace {

using alpacacore::AlpacaError::DriverException;
using alpacacore::AlpacaError::NotConnected;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZWOCAASDK;
using alpacacore::test::FakeZWOEFWSDK;
using alpacacore::test::require_alpaca_error;

constexpr auto kPastTtl = std::chrono::milliseconds(150);

// Every WARN logged while it lives; restores the previous sink on any exit.
struct WarnCapture {
    std::vector<std::string> messages;
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    WarnCapture() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) messages.emplace_back(message);
            });
    }
    ~WarnCapture() { alpacacore::logging::set_log_sink(previous); }
    WarnCapture(const WarnCapture&) = delete;
    WarnCapture& operator=(const WarnCapture&) = delete;
};

std::size_t lost_lines(const WarnCapture& log, const std::string& serial) {
    std::size_t count = 0;
    for (const auto& message : log.messages) {
        if (message.find(" lost") != std::string::npos && message.find(serial) != std::string::npos) ++count;
    }
    return count;
}

// A connected wheel on a fake clock.
struct Wheel {
    FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeZWOEFWSDK sdk;
    std::unique_ptr<alpacacore::FilterWheelDriver> driver;

    Wheel() {
        driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
        driver->set_connected(true);
    }
    // Three failed Position reads, one TTL apart: the cache latches its fault.
    void latch() {
        sdk.fail_reads = true;
        for (int i = 0; i < 3; ++i) {
            clock.advance(kPastTtl);
            require_alpaca_error([&] { (void)driver->get_position(); }, DriverException);
        }
        REQUIRE_FALSE(driver->get_link_fault().empty());
    }
};

// A connected rotator on a fake clock.
struct Rotator {
    FakeTaskClock clock;  // first: it and the SDK outlive the driver
    FakeZWOCAASDK sdk;
    std::unique_ptr<alpacacore::RotatorDriver> driver;

    Rotator() {
        driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
        driver->set_connected(true);
    }
    void latch() {
        sdk.fail_reads = true;
        for (int i = 0; i < 3; ++i) {
            clock.advance(kPastTtl);
            require_alpaca_error([&] { (void)driver->get_position(); }, DriverException);
        }
        REQUIRE_FALSE(driver->get_link_fault().empty());
    }
};

}  // namespace

// ---- EFW filter wheel ----

// Falsified by: zwo_filterwheel_driver.cpp call_locked() rethrowing a NotConnected from the SDK without
// link_.mark_lost() (Connected stays true).
TEST_CASE("ZWO EFW link - a wheel removed from USB reads Connected false at once", "[zwo][filterwheel][unit][link]") {
    WarnCapture log;
    Wheel rig;
    CHECK(rig.driver->get_position() == 0);

    rig.sdk.remove();
    rig.clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);

    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_state().empty());
    CHECK(rig.driver->get_link_fault().find("ZWO EFW EFW-SN-1 was removed from USB") != std::string::npos);
    require_alpaca_error([&] { rig.driver->set_position(1); }, NotConnected);
    CHECK(rig.sdk.holders(5) == 0);  // the table closed the dead handle
    CHECK(lost_lines(log, "EFW-SN-1") == 1);

    rig.driver->set_connected(false);  // a lost wheel's Disconnect completes and clears the reason (rule 5)
    CHECK(rig.driver->get_link_fault().empty());
}

// Falsified by: zwo_filterwheel_driver.cpp bind_wheel_locked() opening resolve_wheel_id() on every Connect (the
// configured id 5, gone after the replug).
TEST_CASE("ZWO EFW link - a replugged wheel is reopened by one Connect under its new id",
          "[zwo][filterwheel][unit][link]") {
    Wheel rig;
    rig.sdk.remove();
    rig.clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);
    rig.sdk.replug(9);

    rig.driver->set_connected(true);  // Connect over the lost link: no Disconnect needed (rule 4)
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.sdk.last_open_id == 9);
    rig.clock.advance(kPastTtl);
    CHECK(rig.driver->get_position() == 0);
    CHECK(rig.sdk.last_read_id == 9);
    rig.driver->set_position(2);
    CHECK(rig.sdk.last_move_id == 9);
}

// Falsified by: zwo_filterwheel_driver.cpp bind_wheel_locked() keeping the first candidate it opened instead of
// the one whose serial matches.
TEST_CASE("ZWO EFW link - two wheels swapped while disconnected are told apart by serial",
          "[zwo][filterwheel][unit][link]") {
    FakeTaskClock clock;
    FakeZWOEFWSDK sdk;
    sdk.second_id = 6;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->set_connected(false);

    // The wheels come back with their ids swapped: EFW-SN-2 on 5 (enumerated first), EFW-SN-1 on 6.
    sdk.remove();
    sdk.second_id = 5;
    sdk.replug(6);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(sdk.holders(6) == 1);
    CHECK(sdk.holders(5) == 0);
    clock.advance(kPastTtl);
    (void)driver->get_position();
    CHECK(sdk.last_read_id == 6);
}

// Falsified by: zwo_filterwheel_driver.cpp get_position() without lose_link_if_fault_stale_locked() in its catch
// (the fault stands for ever with Connected true). Also: lose_link_if_fault_stale_locked() without
// link_lost_at_.note() (no loss stamp).
TEST_CASE("ZWO EFW link - a Position fault standing past the staleness bound loses the link",
          "[zwo][filterwheel][unit][link]") {
    Wheel rig;
    rig.latch();

    rig.clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, DriverException);
    CHECK(rig.driver->get_connected());  // inside the bound: a fault (rule 1)

    rig.clock.advance(std::chrono::seconds(2));
    const auto lost_at = rig.clock.now();
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().find("did not answer for 30 s") != std::string::npos);
    CHECK(alpacacore::vendor::zwo::consume_link_lost_at_for_testing(*rig.driver) == lost_at);  // rule 3, once
    CHECK(rig.sdk.holders(5) == 0);  // the wheel may still be attached: the driver closed its open
    CHECK(rig.sdk.open_calls == 1);  // nothing reopened it (rule 4)

    rig.sdk.fail_reads = false;
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_position() == 0);
}

// Falsified by: zwo_filterwheel_driver.cpp set_position() without the latched-fault refusal (the move reaches the
// SDK).
TEST_CASE("ZWO EFW link - a latched Position fault refuses a move", "[zwo][filterwheel][unit][link]") {
    Wheel rig;
    rig.latch();
    const int moves = rig.sdk.set_position_calls;

    require_alpaca_error([&] { rig.driver->set_position(3); }, DriverException);
    CHECK(rig.sdk.set_position_calls == moves);
    CHECK(rig.driver->get_connected());
}

// ---- CAA rotator ----

// Falsified by: zwo_rotator_driver.cpp call_locked() rethrowing a NotConnected from the SDK without
// link_.mark_lost() (Connected stays true).
TEST_CASE("ZWO CAA link - a rotator removed from USB reads Connected false at once", "[zwo][rotator][unit][link]") {
    WarnCapture log;
    Rotator rig;
    CHECK(rig.driver->get_position() == Catch::Approx(0.0));

    rig.sdk.remove();
    require_alpaca_error([&] { rig.driver->move_absolute(90.0); }, NotConnected);  // a move meets it first

    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_state().empty());
    CHECK(rig.driver->get_link_fault().find("ZWO CAA CAA-SN-1 was removed from USB") != std::string::npos);
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);
    require_alpaca_error([&] { rig.driver->halt(); }, NotConnected);
    CHECK(rig.sdk.holders(7) == 0);
    CHECK(lost_lines(log, "CAA-SN-1") == 1);

    rig.driver->set_connected(false);
    CHECK(rig.driver->get_link_fault().empty());
}

// Falsified by: zwo_rotator_driver.cpp bind_rotator_locked() opening resolve_rotator_id() on every Connect (the
// configured id 7, gone after the replug).
TEST_CASE("ZWO CAA link - a replugged rotator is reopened by one Connect under its new id",
          "[zwo][rotator][unit][link]") {
    Rotator rig;
    rig.sdk.remove();
    rig.clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);
    rig.sdk.replug(11);

    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.sdk.last_open_id == 11);
    CHECK(rig.sdk.move_calls == 0);  // the Connect moved nothing
    rig.clock.advance(kPastTtl);
    (void)rig.driver->get_position();
    CHECK(rig.sdk.last_read_id == 11);
    rig.driver->move_absolute(45.0);
    CHECK(rig.sdk.last_move_id == 11);
}

// Falsified by: zwo_rotator_driver.cpp bind_rotator_locked() keeping the first candidate it opened instead of the
// one whose serial matches.
TEST_CASE("ZWO CAA link - two rotators swapped while disconnected are told apart by serial",
          "[zwo][rotator][unit][link]") {
    FakeTaskClock clock;
    FakeZWOCAASDK sdk;
    sdk.second_id = 8;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->set_connected(false);

    // The rotators come back with their ids swapped: CAA-SN-2 on 7 (enumerated first), CAA-SN-1 on 8.
    sdk.remove();
    sdk.second_id = 7;
    sdk.replug(8);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(sdk.holders(8) == 1);
    CHECK(sdk.holders(7) == 0);
    clock.advance(kPastTtl);
    (void)driver->get_position();
    CHECK(sdk.last_read_id == 8);
}

// Falsified by: zwo_rotator_driver.cpp read_status() without lose_link_if_fault_stale_locked() in its catch (the
// fault stands for ever with Connected true). Also: lose_link_if_fault_stale_locked() without
// link_lost_at_.note() (no loss stamp).
TEST_CASE("ZWO CAA link - a status fault standing past the staleness bound loses the link",
          "[zwo][rotator][unit][link]") {
    Rotator rig;
    rig.latch();

    rig.clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, DriverException);
    CHECK(rig.driver->get_connected());

    rig.clock.advance(std::chrono::seconds(2));
    const auto lost_at = rig.clock.now();
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().find("did not answer for 30 s") != std::string::npos);
    CHECK(alpacacore::vendor::zwo::consume_link_lost_at_for_testing(*rig.driver) == lost_at);  // rule 3, once
    CHECK(rig.sdk.holders(7) == 0);
    CHECK(rig.sdk.open_calls == 1);

    rig.sdk.fail_reads = false;
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_position() == Catch::Approx(0.0));
}

// Falsified by: zwo_rotator_driver.cpp move_absolute() without refuse_if_faulted() (the move reaches the SDK).
TEST_CASE("ZWO CAA link - a latched status fault refuses a move but not a Halt", "[zwo][rotator][unit][link]") {
    Rotator rig;
    rig.latch();
    const int moves = rig.sdk.move_calls;

    require_alpaca_error([&] { rig.driver->move_absolute(30.0); }, DriverException);
    require_alpaca_error([&] { rig.driver->move_mechanical(30.0); }, DriverException);
    CHECK(rig.sdk.move_calls == moves);
    CHECK_NOTHROW(rig.driver->halt());
    CHECK(rig.driver->get_connected());
}

// Falsified by: zwo_rotator_driver.cpp set_reverse() without refuse_if_faulted() (the Reverse write reaches the SDK).
TEST_CASE("ZWO CAA link - a latched status fault refuses a Reverse write", "[zwo][rotator][unit][link]") {
    Rotator rig;
    rig.latch();

    require_alpaca_error([&] { rig.driver->set_reverse(true); }, DriverException);
    CHECK_FALSE(rig.sdk.reverse);  // the write never reached the rotator
    CHECK(rig.driver->get_connected());
}

// Falsified by: zwo_rotator_driver.cpp bind_rotator_locked() publishing rotator_id_ and rotator_info_ when the scan
// matches the serial, before publish_connect_state() (the failed reconnect leaves the scanned rotator's name).
TEST_CASE("ZWO CAA link - a reconnect that fails after the serial scan publishes no identity",
          "[zwo][rotator][unit][link]") {
    FakeTaskClock clock;
    FakeZWOCAASDK sdk;
    sdk.name = "CAA M54";  // apart from the "ZWO CAA" fallback, so a kept identity shows
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(0, 0, sdk, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_name() == "ZWO CAA M54");
    driver->set_connected(false);  // an index binding forgets its id and info
    REQUIRE(driver->get_name() == "ZWO CAA");

    sdk.fail_info = true;  // the scan finds the serial, then the connect's info read fails
    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "ZWO CAA");
    CHECK(sdk.holders(sdk.id) == 0);  // the failed connect closed what it opened
}

// Falsified by: zwo_rotator_driver.cpp resolve_rotator_id() publishing rotator_id_ and rotator_info_ for the slot it
// found, before publish_connect_state() (the failed first connect leaves the slot's name).
TEST_CASE("ZWO CAA link - a first connect that fails after resolving the index publishes no identity",
          "[zwo][rotator][unit][link]") {
    FakeTaskClock clock;
    FakeZWOCAASDK sdk;
    sdk.name = "CAA M54";  // apart from the "ZWO CAA" fallback, so a published identity shows
    sdk.fail_info = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator_by_index(0, 0, sdk, clock);

    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "ZWO CAA");
    CHECK(sdk.holders(sdk.id) == 0);
}

// ---- #2895: the paths no case reached ----

namespace {

bool logged(const WarnCapture& log, const std::string& text) {
    for (const auto& message : log.messages) {
        if (message.find(text) != std::string::npos) return true;
    }
    return false;
}

}  // namespace

TEST_CASE("FakeZWOEFWSDK - open_failures, close_failures, sdk_version and fail_reads_unmapped",
          "[zwo][filterwheel][unit][fake-sdk]") {
    FakeZWOEFWSDK sdk;
    CHECK(sdk.get_sdk_version() == "1, 7, 0, 0");
    sdk.sdk_version = "unknown";
    CHECK(sdk.get_sdk_version() == "unknown");

    sdk.open_failures = 1;
    CHECK(alpacacore::test::error_code_of([&] { (void)sdk.open_wheel_link(sdk.id); }) == DriverException);
    CHECK(sdk.open_calls == 0);
    const auto opened = sdk.open_wheel_link(sdk.id);
    CHECK(sdk.open_calls == 1);

    sdk.fail_reads_unmapped = true;
    CHECK_THROWS_AS(sdk.with_link(sdk.id, opened.link, [&] { (void)sdk.get_position(sdk.id); }), std::runtime_error);
    sdk.fail_reads_unmapped = false;

    sdk.close_failures = 1;
    CHECK(alpacacore::test::error_code_of([&] { sdk.close_wheel_link(sdk.id, opened.link); }) == DriverException);
    CHECK(sdk.close_calls == 1);
    CHECK(sdk.holders(sdk.id) == 0);  // the table dropped the entry before the close failed
}

TEST_CASE("FakeZWOCAASDK - open_failures, close_failures, sdk_version and the max degree and type reads",
          "[zwo][rotator][unit][fake-sdk]") {
    FakeZWOCAASDK sdk;
    CHECK(sdk.get_sdk_version() == "1, 7, 0, 0");
    sdk.sdk_version = "unknown";
    CHECK(sdk.get_sdk_version() == "unknown");

    sdk.open_failures = 1;
    CHECK(alpacacore::test::error_code_of([&] { (void)sdk.open_rotator_link(sdk.id); }) == DriverException);
    CHECK(sdk.open_calls == 0);
    const auto opened = sdk.open_rotator_link(sdk.id);
    CHECK(sdk.open_calls == 1);

    const auto code_of = [&](const std::function<void()>& fn) {
        return alpacacore::test::error_code_of([&] { sdk.with_link(sdk.id, opened.link, fn); });
    };
    CHECK(code_of([&] { CHECK(sdk.get_max_degree(sdk.id) == 360.0); }) == 0);
    sdk.fail_max_degree = true;
    CHECK(code_of([&] { (void)sdk.get_max_degree(sdk.id); }) == DriverException);
    sdk.max_degree_removed = true;
    CHECK(code_of([&] { (void)sdk.get_max_degree(sdk.id); }) == NotConnected);
    CHECK(sdk.holders(sdk.id) == 0);  // a loss code retires the open
    sdk.max_degree_removed = false;

    const auto again = sdk.open_rotator_link(sdk.id);
    const auto type_code = [&] {
        return alpacacore::test::error_code_of(
            [&] { sdk.with_link(sdk.id, again.link, [&] { (void)sdk.get_rotator_type(sdk.id); }); });
    };
    CHECK(type_code() == 0);
    sdk.fail_type = true;
    CHECK(type_code() == DriverException);
    sdk.type_removed = true;
    CHECK(type_code() == NotConnected);

    const auto third = sdk.open_rotator_link(sdk.id);
    sdk.close_failures = 1;
    CHECK(alpacacore::test::error_code_of([&] { sdk.close_rotator_link(sdk.id, third.link); }) == DriverException);
    CHECK(sdk.holders(sdk.id) == 0);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - an SDK version the library cannot name is no version",
          "[zwo][filterwheel][unit][fake-sdk]") {
    Wheel rig;
    CHECK(rig.driver->get_device_sdk_version() == std::optional<std::string>("1.7.0.0"));
    rig.sdk.sdk_version = "unknown";
    CHECK_FALSE(rig.driver->get_device_sdk_version().has_value());
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a wheel built by id with no serial yet has an id-based fallback UniqueID",
          "[zwo][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(2, sdk.id, sdk, clock);
    CHECK(driver->get_unique_id() == "ZWO_EFW_ID_5");
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a wheel that reports no slots refuses a move as a driver error",
          "[zwo][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeZWOEFWSDK sdk;
    sdk.slot_count = 0;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_position(0); }, &message) == DriverException);
    CHECK(message == "Filter wheel slot count unavailable");
    CHECK(sdk.set_position_calls == 0);
}

// Falsified by: zwo_filterwheel_driver.cpp set_position() without the `if (!link_.is_open())` NotConnected branch (the
// Disconnect that cleared the slot info then reads as a DriverException).
TEST_CASE(
    "ZWO EFW Filter Wheel Driver - a Disconnect between the connection check and the slot check refuses "
    "SetPosition as NotConnected",
    "[zwo][filterwheel][unit][fake-sdk]") {
    FakeTaskClock clock;
    FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(0, 0, sdk, clock);
    driver->set_connected(true);
    alpacacore::vendor::zwo::set_after_connection_check_hook_for_testing(*driver,
                                                                         [&] { driver->set_connected(false); });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_position(0); }, &message) == NotConnected);
    CHECK(message == "Filter wheel not connected");
    CHECK(sdk.set_position_calls == 0);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a wheel with no serial warns that a replug cannot be told apart",
          "[zwo][filterwheel][unit][fake-sdk]") {
    WarnCapture log;
    FakeTaskClock clock;
    FakeZWOEFWSDK sdk;
    sdk.serial.clear();
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(logged(log, "EFW serial number unavailable"));
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a Position read failure outside the SDK codes is a DriverException",
          "[zwo][filterwheel][unit][fake-sdk]") {
    Wheel rig;
    rig.sdk.fail_reads_unmapped = true;
    rig.clock.advance(kPastTtl);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_position(); }, &message) == DriverException);
    CHECK(message == "EFW position read failed outside the SDK");
    CHECK(rig.driver->get_connected());
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a Disconnect whose close fails surfaces the error and reads disconnected",
          "[zwo][filterwheel][unit][fake-sdk]") {
    Wheel rig;
    rig.sdk.close_failures = 1;
    require_alpaca_error([&] { rig.driver->set_connected(false); }, DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.sdk.holders(rig.sdk.id) == 0);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - a Disconnect of a wheel removed while idle completes",
          "[zwo][filterwheel][unit][fake-sdk][link]") {
    WarnCapture log;
    Wheel rig;
    rig.sdk.remove();  // no call meets it: the Disconnect's close is the first to see it
    CHECK_NOTHROW(rig.driver->set_connected(false));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(logged(log, "EFW close of a removed wheel"));
}

TEST_CASE("ZWO EFW Filter Wheel Driver - the destructor of a connected wheel whose close fails logs and does not throw",
          "[zwo][filterwheel][unit][fake-sdk]") {
    WarnCapture log;
    Wheel rig;
    rig.sdk.close_failures = 1;
    CHECK_NOTHROW(rig.driver.reset());
    CHECK(rig.sdk.close_calls == 1);
    CHECK(logged(log, "Error during EFW destruction"));
}

TEST_CASE("ZWO EFW link - a close that fails at a staleness loss still loses the link",
          "[zwo][filterwheel][unit][link]") {
    WarnCapture log;
    Wheel rig;
    rig.latch();
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    rig.sdk.close_failures = 1;
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.sdk.close_calls == 1);
    CHECK(logged(log, "EFW close at a lost link failed"));
}

TEST_CASE("ZWO EFW link - a Connect scan skips a wheel that will not open", "[zwo][filterwheel][unit][link]") {
    Wheel rig;  // bound to EFW-SN-1 on id 5
    rig.driver->set_connected(false);
    rig.sdk.second_id = 4;  // enumerated first
    rig.sdk.open_failures = 1;
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.sdk.last_open_id == 5);
}

TEST_CASE("ZWO EFW link - a Connect scan skips a held wheel that reports no serial", "[zwo][filterwheel][unit][link]") {
    FakeTaskClock clock;
    FakeZWOEFWSDK sdk;
    sdk.serial.clear();  // the wheel on id 5 reports none
    sdk.second_id = 6;   // EFW-SN-2, enumerated after id 5
    auto held = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, 5, sdk, clock);
    auto ours = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(1, 6, sdk, clock);
    ours->set_connected(true);  // binds EFW-SN-2
    held->set_connected(true);
    ours->set_connected(false);
    const int opens = sdk.open_calls;

    ours->set_connected(true);
    CHECK(ours->get_connected());
    CHECK(sdk.holders(5) == 1);  // the no-serial open was not shared
    CHECK(sdk.open_calls == opens + 1);
    CHECK(sdk.last_open_id == 6);
}

TEST_CASE("ZWO EFW link - a Connect scan whose close of another wheel fails still binds its own",
          "[zwo][filterwheel][unit][link]") {
    Wheel rig;  // bound to EFW-SN-1 on id 5
    rig.driver->set_connected(false);
    rig.sdk.second_id = 4;  // EFW-SN-2, enumerated first: opened, not ours, closed
    rig.sdk.close_failures = 1;
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.sdk.last_open_id == 5);
    CHECK(rig.sdk.close_calls == 2);  // the Disconnect, then the scan's close of id 4
    CHECK(rig.sdk.holders(4) == 0);
}

TEST_CASE("ZWO CAA Rotator Driver - an SDK version the library cannot name is no version",
          "[zwo][rotator][unit][fake-sdk]") {
    Rotator rig;
    CHECK(rig.driver->get_device_sdk_version() == std::optional<std::string>("1.7.0.0"));
    rig.sdk.sdk_version = "unknown";
    CHECK_FALSE(rig.driver->get_device_sdk_version().has_value());
}

TEST_CASE("ZWO CAA Rotator Driver - StepSize is not implemented while connected", "[zwo][rotator][unit][fake-sdk]") {
    Rotator rig;
    require_alpaca_error([&] { (void)rig.driver->get_step_size(); }, alpacacore::AlpacaError::PropertyNotImplemented);
}

TEST_CASE("ZWO CAA Rotator Driver - a max degree read that fails keeps the info's limit, or 360 without one",
          "[zwo][rotator][unit][fake-sdk]") {
    {
        FakeTaskClock clock;
        FakeZWOCAASDK sdk;
        sdk.max_degree = 180.0;  // the info read names it
        sdk.fail_max_degree = true;
        auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
        driver->set_connected(true);
        driver->move_absolute(200.0);  // wraps at the info's 180
        CHECK(sdk.last_move_absolute == Catch::Approx(20.0));
    }
    {
        FakeTaskClock clock;
        FakeZWOCAASDK sdk;
        sdk.max_degree = 180.0;
        auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
        driver->set_connected(true);  // learns 180 from the read
        driver->set_connected(false);
        sdk.max_degree = 0.0;  // now neither the info nor the failed read names a limit
        sdk.fail_max_degree = true;
        driver->set_connected(true);
        driver->move_absolute(200.0);  // 360, not the 180 the last connect learned
        CHECK(sdk.last_move_absolute == Catch::Approx(200.0));
    }
}

TEST_CASE("ZWO CAA Rotator Driver - a rotator removed during the max degree or type read fails the connect",
          "[zwo][rotator][unit][fake-sdk]") {
    for (const bool max_degree : {true, false}) {
        FakeTaskClock clock;
        FakeZWOCAASDK sdk;
        (max_degree ? sdk.max_degree_removed : sdk.type_removed) = true;
        auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
        require_alpaca_error([&] { driver->set_connected(true); }, NotConnected);
        CHECK_FALSE(driver->get_connected());
        CHECK(sdk.holders(sdk.id) == 0);
    }
}

TEST_CASE("ZWO CAA Rotator Driver - a type read that fails still connects", "[zwo][rotator][unit][fake-sdk]") {
    WarnCapture log;
    FakeTaskClock clock;
    FakeZWOCAASDK sdk;
    sdk.fail_type = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(logged(log, "CAA type unavailable"));
}

TEST_CASE("ZWO CAA Rotator Driver - adopt_legacy_state with no assigned ID moves nothing",
          "[zwo][rotator][unit][fake-sdk]") {
    alpacacore::test::TempSyncOffsetDir dir;
    FakeZWOCAASDK sdk;
    sdk.serial.clear();
    const std::string legacy = "ZWO_CAA_ID_" + std::to_string(sdk.id);
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save(legacy, 20.0));
    auto driver = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, sdk.id, sdk);
    driver->adopt_legacy_state();
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(legacy) == 20.0);
}

TEST_CASE("ZWO CAA Rotator Driver - a Disconnect whose close fails surfaces the error and reads disconnected",
          "[zwo][rotator][unit][fake-sdk]") {
    Rotator rig;
    rig.sdk.close_failures = 1;
    require_alpaca_error([&] { rig.driver->set_connected(false); }, DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.sdk.holders(rig.sdk.id) == 0);
}

TEST_CASE("ZWO CAA Rotator Driver - a Disconnect of a rotator removed while idle completes",
          "[zwo][rotator][unit][fake-sdk][link]") {
    WarnCapture log;
    Rotator rig;
    rig.sdk.remove();
    CHECK_NOTHROW(rig.driver->set_connected(false));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(logged(log, "CAA close of a removed rotator"));
}

TEST_CASE("ZWO CAA Rotator Driver - the destructor of a connected rotator whose close fails logs and does not throw",
          "[zwo][rotator][unit][fake-sdk]") {
    WarnCapture log;
    Rotator rig;
    rig.sdk.close_failures = 1;
    CHECK_NOTHROW(rig.driver.reset());
    CHECK(rig.sdk.close_calls == 1);
    CHECK(logged(log, "Error during CAA destruction"));
}

TEST_CASE("ZWO CAA link - a close that fails at a staleness loss still loses the link", "[zwo][rotator][unit][link]") {
    WarnCapture log;
    Rotator rig;
    rig.latch();
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    rig.sdk.close_failures = 1;
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.sdk.close_calls == 1);
    CHECK(logged(log, "CAA close at a lost link failed"));
}

TEST_CASE("ZWO CAA link - a Connect scan skips a rotator that will not open", "[zwo][rotator][unit][link]") {
    Rotator rig;  // bound to CAA-SN-1 on id 7
    rig.driver->set_connected(false);
    rig.sdk.second_id = 6;  // enumerated first
    rig.sdk.open_failures = 1;
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.sdk.last_open_id == 7);
}

TEST_CASE("ZWO CAA link - a Connect scan skips a held rotator that reports no serial", "[zwo][rotator][unit][link]") {
    FakeTaskClock clock;
    FakeZWOCAASDK sdk;
    sdk.serial.clear();  // the rotator on id 7 reports none
    sdk.second_id = 8;   // CAA-SN-2, enumerated after id 7
    auto held = alpacacore::vendor::zwo::create_zwo_caa_rotator(0, 7, sdk, clock);
    auto ours = alpacacore::vendor::zwo::create_zwo_caa_rotator(1, 8, sdk, clock);
    ours->set_connected(true);  // binds CAA-SN-2
    held->set_connected(true);
    ours->set_connected(false);
    const int opens = sdk.open_calls;

    ours->set_connected(true);
    CHECK(ours->get_connected());
    CHECK(sdk.holders(7) == 1);  // the no-serial open was not shared
    CHECK(sdk.open_calls == opens + 1);
    CHECK(sdk.last_open_id == 8);
}

TEST_CASE("ZWO CAA link - a Connect scan whose close of another rotator fails still binds its own",
          "[zwo][rotator][unit][link]") {
    Rotator rig;  // bound to CAA-SN-1 on id 7
    rig.driver->set_connected(false);
    rig.sdk.second_id = 6;  // CAA-SN-2, enumerated first: opened, not ours, closed
    rig.sdk.close_failures = 1;
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.sdk.last_open_id == 7);
    CHECK(rig.sdk.close_calls == 2);
    CHECK(rig.sdk.holders(6) == 0);
}

// ---- The loss stamp (decision 0009 rule 3) ----

// Falsified by: zwo_filterwheel_driver.cpp call_locked() not calling link_lost_at_.note() (no stamp), or
// set_connected() not consuming the stamp on Connect (the last check finds the second loss's stamp).
TEST_CASE("ZWO EFW link - a lost link is stamped once on the task clock and the next Connect clears it",
          "[zwo][filterwheel][unit][link]") {
    using alpacacore::vendor::zwo::consume_link_lost_at_for_testing;
    Wheel rig;
    CHECK_FALSE(consume_link_lost_at_for_testing(*rig.driver).has_value());

    rig.sdk.remove();
    rig.clock.advance(kPastTtl);
    const auto lost_at = rig.clock.now();
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);  // the loss
    rig.clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);
    CHECK(consume_link_lost_at_for_testing(*rig.driver) == lost_at);  // the second failure did not move it

    rig.sdk.replug(6);
    rig.driver->set_connected(true);
    rig.sdk.remove();
    rig.clock.advance(kPastTtl);
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, NotConnected);  // a second loss, stamped
    rig.sdk.replug(8);
    rig.driver->set_connected(true);
    CHECK_FALSE(consume_link_lost_at_for_testing(*rig.driver).has_value());  // the Connect consumed it
    rig.driver->set_connected(false);
}

// Falsified by: zwo_rotator_driver.cpp call_locked() not calling link_lost_at_.note() (no stamp), or set_connected()
// not consuming the stamp on Connect (the last check finds the second loss's stamp).
TEST_CASE("ZWO CAA link - a lost link is stamped once on the task clock and the next Connect clears it",
          "[zwo][rotator][unit][link]") {
    using alpacacore::vendor::zwo::consume_link_lost_at_for_testing;
    Rotator rig;
    CHECK_FALSE(consume_link_lost_at_for_testing(*rig.driver).has_value());

    rig.sdk.remove();
    rig.clock.advance(std::chrono::seconds(1));
    const auto lost_at = rig.clock.now();
    require_alpaca_error([&] { rig.driver->move_absolute(90.0); }, NotConnected);  // the loss
    rig.clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { rig.driver->move_absolute(90.0); }, NotConnected);
    CHECK(consume_link_lost_at_for_testing(*rig.driver) == lost_at);  // the second failure did not move it

    rig.sdk.replug(8);
    rig.driver->set_connected(true);
    rig.sdk.remove();
    require_alpaca_error([&] { rig.driver->move_absolute(90.0); }, NotConnected);  // a second loss, stamped
    rig.sdk.replug(9);
    rig.driver->set_connected(true);
    CHECK_FALSE(consume_link_lost_at_for_testing(*rig.driver).has_value());  // the Connect consumed it
    rig.driver->set_connected(false);
}
