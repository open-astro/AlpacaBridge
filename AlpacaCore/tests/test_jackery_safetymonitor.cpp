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

// The Jackery Explorer SafetyMonitor (decision 0028) over FakeJackeryUnit / FakeJackeryBle, with the poll on the fake
// task clock (decision 0005). Fake evidence only: no bus, no radio. Cases 3 and 4 (and part of 6) of the required set
// come from the driver's contract_sweep.h entry; case 9 is in
// AlpacaHTTP/tests/test_routing_vendor_config_round_trips.cpp. The cases the SafetyMonitor shares with the Switch on
// one unit (coalescing, one loss for both) are in test_jackery_switch.cpp.
//
// Every Rig checks at its end that the unit saw no write other than the status query and no second session (decision
// 0028 rule 7), that every bus it opened was closed, and that no seam call is still running.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/safetymonitor_driver.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/jackery/jackery_protocol_wrapper.h>
#include <alpacacore/vendor/jackery/jackery_safetymonitor_driver.h>
#include <alpacacore/vendor/jackery/jackery_switch_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_safetymonitor_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <variant>

#include "../src/vendors/jackery/jackery_session.h"
#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_jackery_ble.h"
#include "fake_task_clock.h"
#include "getter_stall_probe.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace jackery = alpacacore::vendor::jackery;
using alpacacore::SafetyMonitorDriver;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakeJackeryUnit;
using alpacacore::test::require_alpaca_error;
using namespace std::chrono_literals;

constexpr std::chrono::milliseconds kBound{5000};
const std::string kSerial(FakeJackeryUnit::kSerial);

// A status reply with this battery charge (one page).
std::string charge(std::int64_t percent) {
    return R"({"rb":)" + std::to_string(percent) + R"(,"ip":0,"op":12,"bt":233,"it":999,"ot":57,"ec":0})";
}

jackery::JackeryConfig config_of(std::string serial = kSerial, std::int64_t unsafe_below = 20,
                                 std::int64_t hysteresis = 5) {
    return jackery::JackeryConfig{std::move(serial), unsafe_below, hysteresis};
}

jackery::JackeryLinkTiming fast_timing() {
    jackery::JackeryLinkTiming timing;
    timing.retry_pause = 0ms;
    return timing;
}

// The fake clock (first: it outlives the driver), the unit and the driver, destroyed in reverse.
struct Rig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<FakeJackeryUnit> unit = std::make_shared<FakeJackeryUnit>();
    std::unique_ptr<SafetyMonitorDriver> driver;

    explicit Rig(int device_number = 0, const jackery::JackeryConfig& config = config_of(), bool bare = false) {
        jackery::reset_jackery_link_registry_for_testing();
        driver = jackery::create_jackery_safetymonitor(device_number, config,
                                                       bare ? alpacacore::test::bare_fake_jackery_ble_factory(unit)
                                                            : alpacacore::test::fake_jackery_ble_factory(unit),
                                                       clock, fast_timing());
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
    ~Rig() {
        driver.reset();
        jackery::reset_jackery_link_registry_for_testing();
        if (std::uncaught_exceptions() > 0) return;
        CHECK(unit->violations().empty());
        CHECK(unit->opens() == unit->closes());
        CHECK(unit->in_flight() == 0);
    }

    // Connect, then wait for the poll to park on the clock.
    void connect() {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
        REQUIRE(driver->get_connected());
    }

    // One poll period on the clock; returns when the woken poll has parked again or ended.
    void poll(std::chrono::nanoseconds by = 5s) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(kBound));
    }
};

bool contains(const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; }

}  // namespace

TEST_CASE("Jackery SafetyMonitor Driver - Defaults", "[jackery][safetymonitor][unit]") {
    Rig rig;
    REQUIRE(rig.driver->get_device_type() == alpacacore::DeviceType::SafetyMonitor);
    REQUIRE(rig.driver->get_device_number() == 0);
    REQUIRE_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_connecting());
    CHECK(rig.driver->get_name() == "Jackery Explorer");
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_device_state().empty());
    CHECK(rig.unit->call_count() == 0);  // building the driver touches no bus
}

TEST_CASE("Jackery SafetyMonitor Driver - Device metadata", "[jackery][safetymonitor][unit]") {
    // A lower-case serial in the configuration is the same unit: the registry keys it upper-cased.
    Rig rig(3, config_of("testjackery0001", 30, 10));
    CHECK(rig.driver->get_device_number() == 3);
    const std::string description =
        "Jackery Explorer power station over Bluetooth LE, serial ...0001; unsafe below 30%, safe again at 40%";
    CHECK(rig.driver->get_description() == description);
    CHECK(rig.driver->get_driver_info() == "AlpacaCore Jackery SafetyMonitor driver (Bluetooth LE through BlueZ)");
    CHECK(rig.driver->get_driver_version() == alpacacore::kVersion);
    CHECK(rig.driver->get_interface_version() == 3);
    CHECK(rig.driver->get_unique_id() == "JACKERY_SM_3");
    rig.connect();
    // Decision 0024: the brand and the model once a Connect identified the unit; the Description never carries the
    // full serial (decision 0028 rule 11).
    CHECK(rig.driver->get_name() == "Jackery Explorer 1000 v2");
    CHECK(rig.driver->get_description() == description);
    CHECK_FALSE(contains(rig.driver->get_description(), kSerial));
    CHECK(rig.driver->get_unique_id() == "JACKERY_SM_3");
    rig.driver->set_connected(false);
    CHECK(rig.driver->get_name() == "Jackery Explorer 1000 v2");  // the identified model stays
}

// Falsified by: jackery_safetymonitor_driver.cpp probe() passing std::nullopt as the previous verdict (every frame
// fails closed, so 22 after 25 reads unsafe), or next_is_safe() computed from the client's read instead of each frame.
TEST_CASE("Jackery SafetyMonitor Driver - IsSafe has hysteresis and the first frame fails closed",
          "[jackery][safetymonitor][unit]") {
    Rig rig;
    auto& sm = *rig.driver;
    rig.unit->set_status(charge(22));
    rig.connect();
    CHECK_FALSE(sm.get_is_safe());  // first frame: 22 is under 20 + 5, with no earlier verdict to keep
    rig.unit->set_status(charge(25));
    rig.poll();
    CHECK(sm.get_is_safe());  // at the higher mark: safe
    rig.unit->set_status(charge(22));
    rig.poll();
    CHECK(sm.get_is_safe());  // previously safe: safe while at or above 20
    rig.unit->set_status(charge(20));
    rig.poll();
    CHECK(sm.get_is_safe());
    rig.unit->set_status(charge(19));
    rig.poll();
    CHECK_FALSE(sm.get_is_safe());  // under 20: unsafe
    rig.unit->set_status(charge(24));
    rig.poll();
    CHECK_FALSE(sm.get_is_safe());  // previously unsafe: unsafe until 25
    rig.unit->set_status(charge(25));
    rig.poll();
    CHECK(sm.get_is_safe());

    // A dip no client read saw still counts: every frame goes through the verdict.
    rig.unit->set_status(charge(19));
    rig.poll();
    rig.unit->set_status(charge(22));
    rig.poll();
    CHECK_FALSE(sm.get_is_safe());

    const auto state = sm.get_device_state();
    REQUIRE(state.size() == 2);  // IsSafe and TimeStamp
    CHECK(state.front().name == "IsSafe");
    CHECK_FALSE(std::get<bool>(state.front().value));
    CHECK(state.back().name == "TimeStamp");

    // A reconnect starts over: the first frame fails closed again.
    sm.set_connected(false);
    rig.unit->set_status(charge(24));
    rig.connect();
    CHECK_FALSE(sm.get_is_safe());
}

TEST_CASE("Jackery SafetyMonitor Driver - IsSafe is served from the frame and never queries the unit",
          "[jackery][safetymonitor][unit]") {
    Rig rig;
    rig.connect();
    auto& sm = *rig.driver;
    const int queries = rig.unit->queries();
    CHECK(queries == 1);  // the Connect's first frame
    for (int i = 0; i < 10; ++i) CHECK(sm.get_is_safe());
    CHECK(sm.get_device_state().size() == 2);
    CHECK(rig.unit->queries() == queries);
    rig.poll();
    CHECK(rig.unit->queries() == queries + 1);  // one query per 5 s poll
}

TEST_CASE("Jackery SafetyMonitor Driver - a reply without the battery charge fails the exchange",
          "[jackery][safetymonitor][unit]") {
    SECTION("at Connect: the Connect fails with the reason and holds nothing") {
        Rig rig;
        rig.unit->set_status(R"({"ip":0,"op":12})");
        const std::string text =
            alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
        CHECK(text ==
              "The Jackery did not answer the first status query: Jackery status reply carried no battery "
              "charge");
        CHECK_FALSE(rig.driver->get_connected());
        CHECK(rig.unit->sessions() == 0);  // the radio closed
        require_alpaca_error([&] { (void)rig.driver->get_is_safe(); }, AlpacaError::NotConnected);
    }
    SECTION("while connected: three such polls latch a fault") {
        Rig rig;
        rig.connect();
        rig.unit->set_status(R"({"ip":0})");
        rig.poll();
        rig.poll();
        CHECK(rig.driver->get_is_safe());
        rig.poll();
        CHECK(alpaca_error_message([&] { (void)rig.driver->get_is_safe(); }, AlpacaError::DriverException)
                  .find("communications compromised") != std::string::npos);
        CHECK(rig.driver->get_link_fault() == "Jackery status reply carried no battery charge");
    }
}

// A charge outside 0-100 (a sentinel such as 255 or 999, or a garbled value) fails the exchange, so it never reaches
// the hysteresis verdict, where any large number reads safe. The check runs on the merged status, pushes included.
// Falsified by: jackery_protocol_wrapper.cpp checked_status_locked() returning status_from(properties_) unchecked
// (255 after an unsafe frame reads safe).
TEST_CASE("Jackery SafetyMonitor Driver - a battery charge outside 0-100 fails the exchange and never reads safe",
          "[jackery][safetymonitor][unit]") {
    Rig rig;
    auto& sm = *rig.driver;
    rig.unit->set_status(charge(10));
    rig.connect();
    REQUIRE_FALSE(sm.get_is_safe());
    for (const std::int64_t bad : {255, 999}) {
        CAPTURE(bad);
        rig.unit->set_status(charge(bad));
        rig.poll();
        CHECK_FALSE(sm.get_is_safe());  // the last verdict is served; the bad charge is not judged
    }
    rig.unit->set_status(charge(-1));
    rig.poll();  // the third failed poll latches the fault
    CHECK(sm.get_link_fault() == "Jackery reported a battery charge outside 0-100% (-1)");
    CHECK(contains(alpaca_error_message([&] { (void)sm.get_is_safe(); }, AlpacaError::DriverException),
                   "communications compromised"));
    rig.unit->set_status(charge(60));
    rig.poll();
    CHECK(sm.get_is_safe());  // a good reply clears the fault
    CHECK(sm.get_link_fault().empty());
}

// The factory refuses a configuration before any bus call; the catalog's normalize gives the same texts.
TEST_CASE("Jackery SafetyMonitor Driver - Value range validation", "[jackery][safetymonitor][unit]") {
    alpacacore::test::FakeTaskClock clock;
    auto unit = std::make_shared<FakeJackeryUnit>();
    const auto make = [&](const jackery::JackeryConfig& config) {
        (void)jackery::create_jackery_safetymonitor(0, config, alpacacore::test::fake_jackery_ble_factory(unit), clock);
    };
    const std::string serial_text =
        "serialNumber must be the 15 letters and digits on the unit's label or in the Jackery app";
    CHECK(alpaca_error_message([&] { make(config_of("TESTJACKERY001")); }, AlpacaError::InvalidValue) == serial_text);
    CHECK(alpaca_error_message([&] { make(config_of("TESTJACKERY00011")); }, AlpacaError::InvalidValue) == serial_text);
    CHECK(alpaca_error_message([&] { make(config_of("TESTJACKERY-001")); }, AlpacaError::InvalidValue) == serial_text);
    CHECK(alpaca_error_message([&] { make(config_of("")); }, AlpacaError::InvalidValue) == serial_text);
    CHECK(alpaca_error_message([&] { make(config_of(kSerial, 0, 5)); }, AlpacaError::InvalidValue) ==
          "unsafeBelowPercent must be between 1 and 99");
    CHECK(alpaca_error_message([&] { make(config_of(kSerial, 100, 0)); }, AlpacaError::InvalidValue) ==
          "unsafeBelowPercent must be between 1 and 99");
    CHECK(alpaca_error_message([&] { make(config_of(kSerial, 20, -1)); }, AlpacaError::InvalidValue) ==
          "hysteresisPercent must be between 0 and 20");
    CHECK(alpaca_error_message([&] { make(config_of(kSerial, 20, 21)); }, AlpacaError::InvalidValue) ==
          "hysteresisPercent must be between 0 and 20");
    CHECK(alpaca_error_message([&] { make(config_of(kSerial, 90, 15)); }, AlpacaError::InvalidValue) ==
          "unsafeBelowPercent + hysteresisPercent must not exceed 100");
    CHECK(unit->call_count() == 0);
    // The bounds themselves are accepted.
    CHECK_NOTHROW(make(config_of(kSerial, 1, 0)));
    CHECK_NOTHROW(make(config_of(kSerial, 99, 1)));
    CHECK_NOTHROW(make(config_of(kSerial, 80, 20)));
    CHECK_NOTHROW(make(config_of("0123456789abcDE")));
    CHECK(unit->call_count() == 0);
}

TEST_CASE("Jackery SafetyMonitor Driver - State machine contracts", "[jackery][safetymonitor][unit]") {
    Rig rig;
    auto& sm = *rig.driver;
    CHECK_FALSE(sm.get_connected());
    CHECK_FALSE(sm.get_connecting());
    CHECK(sm.get_device_state().empty());
    // Never connected: NotConnected, not false (only a lost link reads false).
    require_alpaca_error([&] { (void)sm.get_is_safe(); }, AlpacaError::NotConnected);
    sm.set_connected(false);  // nothing held: a no-op
    CHECK(rig.unit->call_count() == 0);

    rig.connect();
    CHECK_FALSE(sm.get_connecting());
    CHECK(sm.get_is_safe());
    CHECK(sm.get_link_fault().empty());
    CHECK(rig.unit->opens() == 1);
    CHECK(rig.unit->sessions() == 1);
    const auto calls = rig.unit->call_count();
    sm.set_connected(true);  // idempotent: no second open, no query
    CHECK(rig.unit->call_count() == calls);

    // Disconnected by the client: NotConnected again, the radio closed and the poll ended (the clock moving calls
    // nothing).
    sm.set_connected(false);
    CHECK_FALSE(sm.get_connected());
    CHECK(sm.get_device_state().empty());
    require_alpaca_error([&] { (void)sm.get_is_safe(); }, AlpacaError::NotConnected);
    CHECK(rig.unit->closes() == 1);
    CHECK(rig.unit->sessions() == 0);
    const auto after = rig.unit->call_count();
    rig.clock.advance(20s);
    CHECK(rig.unit->call_count() == after);

    // A Connect after a Disconnect scans afresh.
    rig.connect();
    CHECK(rig.unit->opens() == 2);
    CHECK(sm.get_is_safe());
    sm.set_connected(false);
}

TEST_CASE("Jackery SafetyMonitor Driver - a refused Connect says why and holds nothing",
          "[jackery][safetymonitor][unit]") {
    Rig rig;
    rig.unit->absent();
    const std::string text = alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(text ==
          "No Jackery with serial ...0001 answered a 30 s Bluetooth scan; check it is on, the Wi-Fi/Bluetooth "
          "icon shows on its screen, it is in range and not connected to the phone app");
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());  // a refused Connect is not a lost link
    require_alpaca_error([&] { (void)rig.driver->get_is_safe(); }, AlpacaError::NotConnected);

    rig.unit->absent(false);
    rig.unit->adapter(jackery::BleFailure::AdapterUnavailable);
    CHECK(alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::NotConnected) ==
          "Bluetooth adapter hci0 is blocked (rfkill). Run once: sudo rfkill unblock bluetooth, then Connect again");
    rig.unit->adapter_ok();
    rig.connect();  // the next Connect the unit answers links as usual
    CHECK(rig.driver->get_is_safe());
}

// #1757: a Disconnect during a held connect returns at once and the connect ends with the cancel text.
// Falsified by: jackery_safetymonitor_driver.cpp open() passing nullptr instead of connect_cancel() to
// session_.open() (the held connect completes, and Connected reads true after the Disconnect).
TEST_CASE("Jackery SafetyMonitor Driver - a Disconnect during a held connect cancels it",
          "[jackery][safetymonitor][unit]") {
    Rig rig(0, config_of(), true);
    alpacacore::test::ConnectHoldGate gate;
    rig.unit->hold_next_connect(5s);
    rig.driver->connect();
    REQUIRE(gate.wait_entered(kBound));
    CHECK(rig.driver->get_connecting());
    const auto took = alpacacore::test::timed([&] { rig.driver->disconnect(); });
    CHECK(took < std::chrono::milliseconds(1000));
    gate.release();
    CHECK(alpacacore::test::wait_until([&] { return !rig.driver->get_connecting(); }, kBound));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.unit->sessions() == 0);
    CHECK(rig.driver->get_last_connect_error() == "Jackery connection cancelled by Disconnect");
    require_alpaca_error([&] { (void)rig.driver->get_is_safe(); }, AlpacaError::NotConnected);
}

TEST_CASE("Jackery SafetyMonitor Driver - members it does not support are not implemented",
          "[jackery][safetymonitor][unit]") {
    Rig rig;
    rig.connect();
    auto& sm = *rig.driver;
    CHECK(sm.get_supported_actions().empty());
    CHECK_FALSE(sm.can_action("anything"));
    require_alpaca_error([&] { (void)sm.action("anything", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { sm.command_blind("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)sm.command_bool("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)sm.command_string("x", false); }, AlpacaError::NotImplemented);
    CHECK(rig.unit->queries() == 1);  // none of them reaches the unit
}

// ---- link health (decision 0009) ----

// Falsified by: jackery_safetymonitor_driver.cpp get_is_safe() returning the frame's verdict without served()'s fault
// check (a faulted link keeps reading safe).
TEST_CASE("Jackery SafetyMonitor Driver - a silent unit faults IsSafe, then reads unsafe once lost",
          "[jackery][safetymonitor][unit][link]") {
    Rig rig;
    rig.connect();
    auto& sm = *rig.driver;
    rig.unit->silence(true);
    rig.poll();
    rig.poll();
    CHECK(sm.get_is_safe());  // two failed polls: the last frame is still served
    CHECK(sm.get_link_fault().empty());
    rig.poll();
    // The third latches the fault: Connected stays true and IsSafe refuses the frame (decision 0009 rule 1).
    CHECK(sm.get_connected());
    CHECK(alpaca_error_message([&] { (void)sm.get_is_safe(); }, AlpacaError::DriverException)
              .find("Jackery safety monitor communications compromised") != std::string::npos);
    CHECK(sm.get_link_fault() == "Jackery did not answer the status query within 5 s");
    CHECK(sm.get_device_state().empty());

    SECTION("a good reply clears the fault") {
        rig.unit->silence(false);
        rig.poll();
        CHECK(sm.get_is_safe());
        CHECK(sm.get_link_fault().empty());
        CHECK(sm.get_device_state().size() == 2);
    }
    SECTION("30 s with no reply loses the link: IsSafe false, no throw, and nothing calls the unit again") {
        rig.poll();
        rig.poll();
        CHECK(sm.get_connected());  // 25 s after the last frame
        rig.poll();
        CHECK_FALSE(sm.get_connected());
        CHECK_FALSE(sm.get_is_safe());
        CHECK(sm.get_device_state().empty());
        CHECK(sm.get_link_fault() == "Jackery status queries have had no valid reply for 30 s");
        CHECK(rig.unit->sessions() == 0);  // on_lost closed the radio
        CHECK(rig.unit->opens() == rig.unit->closes());
        const auto calls = rig.unit->call_count();
        rig.clock.advance(60s);  // no autonomous reconnect (decision 0009 rule 4)
        CHECK(rig.unit->call_count() == calls);
        CHECK_FALSE(sm.get_is_safe());
    }
}

// Falsified by: jackery_safetymonitor_driver.cpp probe() not calling state_.lose_link() when the exchange finds the
// link gone (Connected stays true until the 30 s bound).
TEST_CASE("Jackery SafetyMonitor Driver - BlueZ's loss evidence loses the link at the next poll",
          "[jackery][safetymonitor][unit][link]") {
    Rig rig;
    rig.connect();
    auto& sm = *rig.driver;
    rig.unit->drop_link("org.bluez.Device1 Connected false");
    CHECK(sm.get_connected());  // seen at the next exchange, as a TCP peer close is
    rig.poll();
    CHECK_FALSE(sm.get_connected());
    CHECK_FALSE(sm.get_is_safe());
    CHECK(sm.get_device_state().empty());
    const std::string fault = sm.get_link_fault();
    CHECK(fault == "Jackery Bluetooth link lost: org.bluez.Device1 Connected false");
    CHECK_FALSE(contains(fault, kSerial));
    const auto calls = rig.unit->call_count();
    rig.clock.advance(60s);
    CHECK(rig.unit->call_count() == calls);

    SECTION("Connect relinks over a fresh scan") {
        rig.connect();
        CHECK(rig.unit->opens() == 2);
        CHECK(sm.get_link_fault().empty());
        CHECK(sm.get_is_safe());
    }
    SECTION("Disconnect ends the loss: NotConnected, never false") {
        sm.set_connected(false);
        CHECK(sm.get_link_fault().empty());
        require_alpaca_error([&] { (void)sm.get_is_safe(); }, AlpacaError::NotConnected);
        CHECK(sm.get_device_state().empty());
    }
}

// #3371: the other holder of the session found the loss first, so this device's poll starts on a link already lost.
// Falsified by: jackery_safetymonitor_driver.cpp probe() not calling state_.lose_link() when it finds the link down
// (its poll runs on every period for a lost link).
TEST_CASE("Jackery SafetyMonitor Driver - a poll that starts on a link already lost sends nothing and ends the poll",
          "[jackery][safetymonitor][unit][link]") {
    Rig rig;
    rig.connect();
    const auto sibling = jackery::JackeryLink::acquire(
        {kSerial, alpacacore::test::fake_jackery_ble_factory(rig.unit), fast_timing()}, nullptr);
    sibling->declare_link_lost("lost by the sibling");
    const auto queries = rig.unit->queries();
    rig.poll();
    CHECK(rig.unit->queries() == queries);
    CHECK(rig.clock.waiter_count() == 0);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_is_safe());
    CHECK(rig.driver->get_link_fault() == "lost by the sibling");
    sibling->detach();
    rig.driver->set_connected(false);
}

// Decision 0009 rule 4 (#1289): over a lost link Connected already reads false, yet a Disconnect queued against the
// client's Connect before that Connect runs still reaches the driver. The spawn hook holds the connect task until the
// Disconnect is recorded, so the task's own entry gate consumes it.
// Falsified by: jackery_safetymonitor_driver.cpp set_connected() returning on a consumed Disconnect without
// teardown() (connected_ stays true over the lost session, so IsSafe reads false and LinkFault keeps the loss).
TEST_CASE("Jackery SafetyMonitor Driver - a Disconnect queued against a relink over a lost link disconnects",
          "[jackery][safetymonitor][unit][link]") {
    std::atomic<bool> go{false};
    Rig rig;
    auto& sm = *rig.driver;
    rig.connect();
    rig.unit->drop_link("org.bluez.Device1 Connected false");
    rig.poll();
    REQUIRE_FALSE(sm.get_connected());
    REQUIRE_FALSE(sm.get_link_fault().empty());

    jackery::seams_for_testing(sm).connection_spawn.set([&go](std::function<void()> task) {
        return std::thread([&go, task = std::move(task)] {
            alpacacore::test::hold_until(go);
            task();
        });
    });
    sm.connect();     // the relink task is held before it runs
    sm.disconnect();  // recorded against the Connect in flight
    go = true;
    REQUIRE(alpacacore::test::wait_until([&] { return !sm.get_connecting(); }, kBound));
    CHECK_FALSE(sm.get_connected());
    require_alpaca_error([&] { (void)sm.get_is_safe(); }, AlpacaError::NotConnected);
    CHECK(sm.get_link_fault().empty());
    CHECK(rig.unit->opens() == 1);  // no relink ran
    CHECK(rig.unit->sessions() == 0);
}

// The getter, not the poll, finds the loss here: the poll is paused, so the frame ages past the bound with no failed
// poll. IsSafe's own read latches the loss (PolledState::served()) and answers false, not NotConnected.
// Falsified by: jackery_safetymonitor_driver.cpp get_is_safe() rethrowing every NotConnected from served() (the read
// that finds the loss throws instead of reading false).
TEST_CASE("Jackery SafetyMonitor Driver - a frame past the bound reads unsafe from the getter that finds it",
          "[jackery][safetymonitor][unit][link]") {
    Rig rig;
    rig.connect();
    auto& sm = *rig.driver;
    REQUIRE(sm.get_is_safe());
    jackery::set_poll_paused_for_testing(sm, true);
    rig.poll(alpacacore::util::kLinkStalenessBound - 1s);
    CHECK(sm.get_is_safe());  // stale, still served (decision 0010 rule 6)
    rig.poll(1s);
    CHECK_FALSE(sm.get_is_safe());
    CHECK_FALSE(sm.get_connected());
    CHECK(sm.get_device_state().empty());
    jackery::set_poll_paused_for_testing(sm, false);
    sm.set_connected(false);
    require_alpaca_error([&] { (void)sm.get_is_safe(); }, AlpacaError::NotConnected);
}

// The read is past its first link check when the poll finds the loss and closes the session.
// Falsified by: jackery_safetymonitor_driver.cpp get_is_safe() rethrowing every NotConnected from served() (the client
// whose read meets the loss gets an error instead of "unsafe").
TEST_CASE("Jackery SafetyMonitor Driver - a link lost during an IsSafe read reads unsafe",
          "[jackery][safetymonitor][unit][link]") {
    Rig rig;
    rig.connect();
    auto& sm = *rig.driver;
    int reads = 0;
    rig.clock.set_before_now([&, reader = std::this_thread::get_id()] {
        // The second clock read of a getter's served(): the frame's age, with no lock held.
        if (std::this_thread::get_id() != reader || ++reads != 2) return;
        rig.unit->drop_link("org.bluez.Device1 Connected false");
        rig.poll(alpacacore::util::kLinkStalenessBound);
    });
    CHECK_FALSE(sm.get_is_safe());
    CHECK(reads >= 2);
    CHECK_FALSE(sm.get_connected());
    CHECK(sm.get_link_fault() == "Jackery Bluetooth link lost: org.bluez.Device1 Connected false");
    rig.clock.set_before_now(nullptr);
}

// A getter can read the holder after a Disconnect has dropped the session.
// Falsified by: jackery_session.h link_fault() answering no_reply_text() when nothing is held (a client reads a link
// fault on a unit it has disconnected).
TEST_CASE("Jackery session holder - no session held has no link fault", "[jackery][safetymonitor][unit][link]") {
    alpacacore::test::FakeTaskClock clock;
    jackery::detail::JackerySessionHolder holder(jackery::JackeryLinkConfig{kSerial, {}, {}}, clock);
    CHECK(holder.link_fault().empty());
    CHECK_FALSE(holder.alive());
    holder.close();  // nothing held: a no-op
    CHECK(holder.link_fault().empty());
}

// Decision 0009 rule 3, the OnStep switch shape: the loss is found by the sibling Switch's poll while this device's
// poll is paused, so only this device's own operation can stamp it.
// Falsified by: jackery_session.h note_if_lost() never calling link_lost_at_.note() (no stamp at the operation), or
// jackery_safetymonitor_driver.cpp open() not consuming the stamp (the relink finds the second loss's stamp).
TEST_CASE("Jackery SafetyMonitor Driver - a lost link is stamped once on the task clock and the next Connect clears it",
          "[jackery][safetymonitor][unit][link]") {
    Rig rig;
    auto& sm = *rig.driver;
    auto sibling = jackery::create_jackery_switch(0, config_of(), alpacacore::test::fake_jackery_ble_factory(rig.unit),
                                                  rig.clock, fast_timing());
    rig.connect();
    REQUIRE(alpacacore::test::connect_and_park(*sibling, rig.clock, kBound, 2));
    jackery::set_poll_paused_for_testing(sm, true);
    CHECK_FALSE(jackery::consume_link_lost_at_for_testing(sm).has_value());  // a Connect stamps nothing

    rig.unit->drop_link("org.bluez.Device1 Connected false");
    rig.poll();  // the Switch's poll finds the loss
    const auto lost_at = rig.clock.now();
    REQUIRE_FALSE(sibling->get_connected());
    CHECK_FALSE(sm.get_connected());
    CHECK_FALSE(jackery::consume_link_lost_at_for_testing(sm).has_value());  // Connected reads it, never stamps
    rig.clock.advance(1s);
    const auto seen_at = rig.clock.now();
    CHECK_FALSE(sm.get_is_safe());  // an operation stamps it
    rig.clock.advance(5s);
    CHECK_FALSE(sm.get_is_safe());                                    // the second sight
    CHECK(jackery::consume_link_lost_at_for_testing(sm) == seen_at);  // the second sight did not move it
    CHECK(seen_at > lost_at);

    // Both relink to a fresh session; the Switch's poll finds its loss again while this device's poll is paused.
    jackery::set_poll_paused_for_testing(sm, false);
    sm.set_connected(true);
    REQUIRE(sm.get_connected());
    sibling->set_connected(true);
    REQUIRE(sibling->get_connected());
    REQUIRE(rig.clock.wait_for_waiters(2, kBound));
    jackery::set_poll_paused_for_testing(sm, true);
    rig.unit->drop_link("org.bluez.Device1 Connected false");
    rig.poll();
    REQUIRE_FALSE(sibling->get_connected());
    CHECK_FALSE(sm.get_is_safe());  // stamps the second loss
    sm.set_connected(true);         // the relink after a second loss, stamped
    REQUIRE(sm.get_connected());
    CHECK_FALSE(jackery::consume_link_lost_at_for_testing(sm).has_value());  // the Connect consumed it
    jackery::set_poll_paused_for_testing(sm, false);
    sm.set_connected(false);
    sibling->set_connected(false);
    sibling.reset();
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Jackery SafetyMonitor Driver - the test seams refuse another vendor's driver",
          "[jackery][safetymonitor][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_safetymonitor(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::jackery::seams_for_testing(*other), std::bad_cast);
}
#endif
