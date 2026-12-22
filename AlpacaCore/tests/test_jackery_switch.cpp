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

// The Jackery Explorer power gauges as a read-only Switch (decision 0028) over FakeJackeryUnit / FakeJackeryBle, with
// the poll on the fake task clock (decision 0005). Fake evidence only: no bus, no radio. Cases 3 and 4 (and part of
// 6) of the required set come from the driver's contract_sweep.h entry; case 9 is in
// AlpacaHTTP/tests/test_routing_vendor_config_round_trips.cpp. The cases the Switch shares with the SafetyMonitor on
// one unit (one session, one query per period, one loss for both) are here too.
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
#include <alpacacore/vendor/remotealpaca/remotealpaca_switch_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_jackery_ble.h"
#include "fake_task_clock.h"
#include "getter_stall_probe.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace jackery = alpacacore::vendor::jackery;
using alpacacore::SwitchDriver;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakeJackeryUnit;
using alpacacore::test::require_alpaca_error;
using namespace std::chrono_literals;

constexpr std::chrono::milliseconds kBound{5000};
const std::string kSerial(FakeJackeryUnit::kSerial);

// A status reply with exactly these integer fields.
std::string status_json(std::initializer_list<std::pair<const char*, std::int64_t>> fields) {
    std::string json = "{";
    for (const auto& [key, value] : fields) {
        if (json.size() > 1) json += ",";
        json += std::string("\"") + key + "\":" + std::to_string(value);
    }
    return json + "}";
}

jackery::JackeryConfig config_of(std::string serial = kSerial) {
    return jackery::JackeryConfig{std::move(serial), 20, 5};
}

jackery::JackeryLinkTiming fast_timing() {
    jackery::JackeryLinkTiming timing;
    timing.retry_pause = 0ms;
    return timing;
}

// The fake clock (first: it outlives the drivers), the unit, the Switch and, when a case asks, the SafetyMonitor on the
// same unit; destroyed in reverse.
struct Rig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<FakeJackeryUnit> unit = std::make_shared<FakeJackeryUnit>();
    std::unique_ptr<SwitchDriver> driver;
    std::unique_ptr<alpacacore::SafetyMonitorDriver> monitor;

    explicit Rig(int device_number = 0, const jackery::JackeryConfig& config = config_of(), bool bare = false) {
        jackery::reset_jackery_link_registry_for_testing();
        driver = jackery::create_jackery_switch(device_number, config,
                                                bare ? alpacacore::test::bare_fake_jackery_ble_factory(unit)
                                                     : alpacacore::test::fake_jackery_ble_factory(unit),
                                                clock, fast_timing());
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
    ~Rig() {
        monitor.reset();
        driver.reset();
        jackery::reset_jackery_link_registry_for_testing();
        if (std::uncaught_exceptions() > 0) return;
        CHECK(unit->violations().empty());
        CHECK(unit->opens() == unit->closes());
        CHECK(unit->in_flight() == 0);
    }

    // The unit's SafetyMonitor, built on the same unit and clock.
    alpacacore::SafetyMonitorDriver& add_monitor() {
        monitor = jackery::create_jackery_safetymonitor(
            0, config_of(), alpacacore::test::fake_jackery_ble_factory(unit), clock, fast_timing());
        return *monitor;
    }

    // Connect, then wait for the poll to park on the clock.
    void connect(std::size_t waiters = 1) {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound, waiters));
        REQUIRE(driver->get_connected());
    }

    // One poll period on the clock; returns when the woken polls have parked again or ended.
    void poll(std::chrono::nanoseconds by = 5s) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(kBound));
    }
};

bool contains(const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; }

// The production-shaped fake seam, whose first disconnect() once armed waits on a Latch before it closes the radio:
// a last detach held between giving up its hold and closing the unit's one session.
struct HeldClose {
    std::atomic<bool> armed{false};
    alpacacore::test::Latch latch;
};

class HeldCloseBle final : public jackery::JackeryBle {
public:
    HeldCloseBle(std::unique_ptr<jackery::JackeryBle> inner, std::shared_ptr<HeldClose> held)
        : inner_(std::move(inner)), held_(std::move(held)) {}
    void start_scan(const std::atomic<bool>* cancel) override { inner_->start_scan(cancel); }
    std::optional<jackery::BleAdvert> next_advert(std::chrono::steady_clock::time_point deadline,
                                                  const std::atomic<bool>* cancel) override {
        return inner_->next_advert(deadline, cancel);
    }
    void stop_scan() noexcept override { inner_->stop_scan(); }
    std::uint16_t connect(const std::string& address, std::chrono::steady_clock::time_point deadline,
                          const std::atomic<bool>* cancel) override {
        return inner_->connect(address, deadline, cancel);
    }
    void write(std::span<const std::uint8_t> bytes) override { inner_->write(bytes); }
    std::vector<std::vector<std::uint8_t>> read(std::chrono::steady_clock::time_point deadline) override {
        return inner_->read(deadline);
    }
    void disconnect() noexcept override {
        if (held_->armed.exchange(false)) held_->latch.block();
        inner_->disconnect();
    }

private:
    std::unique_ptr<jackery::JackeryBle> inner_;
    std::shared_ptr<HeldClose> held_;
};

// Every per-id member, each called with `id`, with the Alpaca code it throws (0 when it answers).
std::vector<std::pair<std::string, int>> codes_for(SwitchDriver& sw, int id) {
    using alpacacore::test::error_code_of;
    return {
        {"CanWrite", error_code_of([&] { (void)sw.get_can_write(id); })},
        {"CanAsync", error_code_of([&] { (void)sw.get_can_async(id); })},
        {"GetSwitch", error_code_of([&] { (void)sw.get_switch(id); })},
        {"SetSwitch", error_code_of([&] { sw.set_switch(id, true); })},
        {"SetAsync", error_code_of([&] { sw.set_async(id, true); })},
        {"GetSwitchValue", error_code_of([&] { (void)sw.get_switch_value(id); })},
        {"SetSwitchValue", error_code_of([&] { sw.set_switch_value(id, 1.0); })},
        {"SetAsyncValue", error_code_of([&] { sw.set_async_value(id, 1.0); })},
        {"StateChangeComplete", error_code_of([&] { (void)sw.get_state_change_complete(id); })},
        {"GetSwitchName", error_code_of([&] { (void)sw.get_switch_name(id); })},
        {"SetSwitchName", error_code_of([&] { sw.set_switch_name(id, "x"); })},
        {"GetSwitchDescription", error_code_of([&] { (void)sw.get_switch_description(id); })},
        {"MinSwitchValue", error_code_of([&] { (void)sw.get_min_switch_value(id); })},
        {"MaxSwitchValue", error_code_of([&] { (void)sw.get_max_switch_value(id); })},
        {"SwitchStep", error_code_of([&] { (void)sw.get_switch_step(id); })},
    };
}

}  // namespace

TEST_CASE("Jackery Switch Driver - Defaults", "[jackery][switch][unit]") {
    Rig rig;
    REQUIRE(rig.driver->get_device_type() == alpacacore::DeviceType::Switch);
    REQUIRE(rig.driver->get_device_number() == 0);
    REQUIRE_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_connecting());
    CHECK(rig.driver->get_name() == "Jackery Explorer");
    CHECK(rig.driver->get_max_switch() == 6);  // the fixed gauge table answers disconnected too
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_device_state().empty());
    CHECK(rig.unit->call_count() == 0);  // building the driver touches no bus
}

TEST_CASE("Jackery Switch Driver - Device metadata", "[jackery][switch][unit]") {
    Rig rig(3, config_of("testjackery0001"));
    CHECK(rig.driver->get_device_number() == 3);
    const std::string description = "Jackery power station, serial ...0001";
    CHECK(rig.driver->get_description() == description);
    CHECK(rig.driver->get_driver_info() ==
          "AlpacaCore Jackery Switch driver (read-only gauges, Bluetooth LE through BlueZ)");
    CHECK(rig.driver->get_driver_version() == alpacacore::kVersion);
    CHECK(rig.driver->get_interface_version() == 3);
    CHECK(rig.driver->get_unique_id() == "JACKERY_SWITCH_3");
    rig.connect();
    CHECK(rig.driver->get_name() == "Jackery Explorer 1000 v2");
    CHECK(rig.driver->get_description() == description);  // ec 0: no fault code
    CHECK(rig.driver->get_unique_id() == "JACKERY_SWITCH_3");

    // A fault code the unit reports shows in the Description, never the full serial (decision 0028 rule 11).
    rig.unit->set_status(status_json({{"rb", 75}, {"ec", 7}}));
    rig.poll();
    CHECK(rig.driver->get_description() == description + "; fault code 7");
    CHECK_FALSE(contains(rig.driver->get_description(), kSerial));
    rig.driver->set_connected(false);
    CHECK(rig.driver->get_description() == description);
}

// Falsified by: jackery_switch_driver.cpp unclamped_value() returning the raw tenths for BatteryTemp (23.3 deg C reads
// 233, clamped to 100).
TEST_CASE("Jackery Switch Driver - the gauges read the unit's status in their units", "[jackery][switch][unit]") {
    Rig rig;
    rig.connect();
    auto& sw = *rig.driver;
    // The default status: rb 75, ip 0, op 12, bt 233, ot 57, it 999.
    CHECK(sw.get_switch_value(0) == 75.0);
    CHECK(sw.get_switch_value(1) == 0.0);
    CHECK(sw.get_switch_value(2) == 12.0);
    CHECK(sw.get_switch_value(3) == Catch::Approx(23.3));
    CHECK(sw.get_switch_value(4) == Catch::Approx(5.7));
    CHECK(sw.get_switch_value(5) == Catch::Approx(99.9));  // 999: not charging
    // GetSwitch is value > Min.
    CHECK(sw.get_switch(0));
    CHECK_FALSE(sw.get_switch(1));
    CHECK(sw.get_switch(2));
    CHECK(sw.get_switch(3));
    CHECK(sw.get_switch(4));
    CHECK(sw.get_switch(5));

    const char* names[] = {"Battery",        "Input Power",  "Output Power", "Battery Temperature",
                           "Hours To Empty", "Hours To Full"};
    const double mins[] = {0.0, 0.0, 0.0, -40.0, 0.0, 0.0};
    const double maxes[] = {100.0, 5000.0, 5000.0, 100.0, 99.9, 99.9};
    const double steps[] = {1.0, 1.0, 1.0, 0.1, 0.1, 0.1};
    for (int id = 0; id < 6; ++id) {
        CAPTURE(id);
        CHECK(sw.get_switch_name(id) == names[id]);
        CHECK(contains(sw.get_switch_description(id), "read-only"));
        CHECK(sw.get_min_switch_value(id) == mins[id]);
        CHECK(sw.get_max_switch_value(id) == maxes[id]);
        CHECK(sw.get_switch_step(id) == steps[id]);
        CHECK_FALSE(sw.get_can_write(id));
        CHECK_FALSE(sw.get_can_async(id));
        CHECK(sw.get_state_change_complete(id));
        CHECK(sw.get_switch_value(id) >= mins[id]);
        CHECK(sw.get_switch_value(id) <= maxes[id]);
    }
    CHECK(sw.get_switch_description(0) == "Battery charge (%, read-only)");
    CHECK(sw.get_switch_description(4) == "Hours left at the present load (h; 99.9 = not discharging; read-only)");

    // A reading outside a gauge's range is clamped into it; 999 tenths or more is the app's 99.9 h. (A charge outside
    // 0-100 fails the exchange instead: the SafetyMonitor's out-of-range case.)
    rig.unit->set_status(status_json({{"rb", 100}, {"ip", 6000}, {"op", -3}, {"bt", -500}, {"ot", 998}, {"it", 1500}}));
    rig.poll();
    CHECK(sw.get_switch_value(0) == 100.0);
    CHECK(sw.get_switch_value(1) == 5000.0);
    CHECK(sw.get_switch_value(2) == 0.0);
    CHECK(sw.get_switch_value(3) == -40.0);
    CHECK(sw.get_switch_value(4) == Catch::Approx(99.8));
    CHECK(sw.get_switch_value(5) == Catch::Approx(99.9));
    CHECK_FALSE(sw.get_switch(3));  // at Min

    // DeviceState: every gauge's three members and the TimeStamp.
    const auto state = sw.get_device_state();
    CHECK(state.size() == 6 * 3 + 1);
    CHECK(state.back().name == "TimeStamp");
}

// Falsified by: jackery_switch_driver.cpp value_of() returning 0 for a gauge the frame does not hold (a made-up
// reading instead of DriverException).
TEST_CASE("Jackery Switch Driver - a gauge the unit did not report is an error, never a made-up 0",
          "[jackery][switch][unit]") {
    Rig rig;
    rig.unit->set_status(status_json({{"rb", 50}, {"ip", 100}}));
    rig.connect();
    auto& sw = *rig.driver;
    CHECK(sw.get_switch_value(0) == 50.0);
    CHECK(sw.get_switch_value(1) == 100.0);
    CHECK(alpaca_error_message([&] { (void)sw.get_switch_value(3); }, AlpacaError::DriverException) ==
          "Jackery did not report Battery Temperature");
    require_alpaca_error([&] { (void)sw.get_switch(5); }, AlpacaError::DriverException);
    // The metadata does not depend on the reading.
    CHECK(sw.get_switch_name(3) == "Battery Temperature");
    // DeviceState omits the gauges it cannot read: ids 0 and 1 and the TimeStamp.
    const auto state = sw.get_device_state();
    CHECK(state.size() == 2 * 3 + 1);
    // A push that arrives with the next reply fills a gauge the reply lacks (a reply alone replaces the map).
    rig.unit->push_mid_reply(R"({"bt":215})");
    rig.poll();
    CHECK(sw.get_switch_value(3) == Catch::Approx(21.5));
}

TEST_CASE("Jackery Switch Driver - Value range validation", "[jackery][switch][unit]") {
    Rig rig;
    auto& sw = *rig.driver;
    // An id outside 0..5 is InvalidValue before the connection check, disconnected and connected.
    for (const int id : {-1, 6}) {
        CAPTURE(id);
        for (const auto& [member, code] : codes_for(sw, id)) {
            CAPTURE(member);
            CHECK(code == AlpacaError::InvalidValue);
        }
    }
    // A non-finite value is InvalidValue before NotConnected.
    for (const double bad : {std::nan(""), std::numeric_limits<double>::infinity()}) {
        require_alpaca_error([&] { sw.set_switch_value(0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { sw.set_async_value(0, bad); }, AlpacaError::InvalidValue);
    }
    // So is a value outside the gauge's fixed range; one inside it gets the connection check.
    require_alpaca_error([&] { sw.set_switch_value(0, 101.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { sw.set_switch_value(3, -41.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { sw.set_switch_value(3, -40.0); }, AlpacaError::NotConnected);
    rig.connect();
    for (const int id : {-1, 6}) {
        CAPTURE(id);
        for (const auto& [member, code] : codes_for(sw, id)) {
            CAPTURE(member);
            CHECK(code == AlpacaError::InvalidValue);
        }
    }
    require_alpaca_error([&] { sw.set_switch_value(0, std::nan("")); }, AlpacaError::InvalidValue);

    // The factory refuses what the catalog refuses, thresholds included, before any bus call.
    alpacacore::test::FakeTaskClock clock;
    auto unit = std::make_shared<FakeJackeryUnit>();
    const auto make = [&](const jackery::JackeryConfig& config) {
        (void)jackery::create_jackery_switch(0, config, alpacacore::test::fake_jackery_ble_factory(unit), clock);
    };
    CHECK(alpaca_error_message([&] { make(config_of("TESTJACKERY001")); }, AlpacaError::InvalidValue) ==
          "serialNumber must be the 15 letters and digits on the unit's label or in the Jackery app");
    CHECK(alpaca_error_message([&] { make(config_of("TESTJACKERY 001")); }, AlpacaError::InvalidValue) ==
          "serialNumber must be the 15 letters and digits on the unit's label or in the Jackery app");
    CHECK(alpaca_error_message([&] { make(jackery::JackeryConfig{kSerial, 90, 15}); }, AlpacaError::InvalidValue) ==
          "unsafeBelowPercent + hysteresisPercent must not exceed 100");
    CHECK_NOTHROW(make(config_of()));
    CHECK(unit->call_count() == 0);
}

TEST_CASE("Jackery Switch Driver - State machine contracts", "[jackery][switch][unit]") {
    Rig rig;
    auto& sw = *rig.driver;
    // Never connected: every per-id member is NotConnected for a valid id.
    for (const auto& [member, code] : codes_for(sw, 0)) {
        CAPTURE(member);
        CHECK(code == AlpacaError::NotConnected);
    }
    CHECK(sw.get_device_state().empty());
    CHECK(alpaca_error_message([&] { (void)sw.get_switch_value(0); }, AlpacaError::NotConnected) ==
          "Jackery switch not connected");

    rig.connect();
    CHECK_FALSE(sw.get_connecting());
    CHECK(sw.get_switch_value(0) == 75.0);
    CHECK(rig.unit->opens() == 1);
    const auto calls = rig.unit->call_count();
    sw.set_connected(true);  // idempotent
    CHECK(rig.unit->call_count() == calls);

    sw.set_connected(false);
    CHECK_FALSE(sw.get_connected());
    CHECK(sw.get_device_state().empty());
    require_alpaca_error([&] { (void)sw.get_switch_value(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)sw.get_switch_name(0); }, AlpacaError::NotConnected);
    CHECK(sw.get_max_switch() == 6);
    CHECK(rig.unit->sessions() == 0);
    const auto after = rig.unit->call_count();
    rig.clock.advance(20s);
    CHECK(rig.unit->call_count() == after);

    rig.connect();
    CHECK(rig.unit->opens() == 2);
    sw.set_connected(false);
}

// #1757: a Disconnect during a held connect returns at once and the connect ends with the cancel text.
// Falsified by: jackery_switch_driver.cpp open() passing nullptr instead of connect_cancel() to session_.open() (the
// held connect completes, and Connected reads true after the Disconnect).
TEST_CASE("Jackery Switch Driver - a Disconnect during a held connect cancels it", "[jackery][switch][unit]") {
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
}

TEST_CASE("Jackery Switch Driver - members it does not support are not implemented", "[jackery][switch][unit]") {
    Rig rig;
    auto& sw = *rig.driver;
    // Disconnected: the connection check comes first.
    require_alpaca_error([&] { sw.set_switch(0, true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { sw.set_async(0, true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { sw.set_switch_name(0, "x"); }, AlpacaError::NotConnected);

    rig.connect();
    const int queries = rig.unit->queries();
    for (int id = 0; id < 6; ++id) {
        CAPTURE(id);
        require_alpaca_error([&] { sw.set_switch(id, true); }, AlpacaError::NotImplemented);
        require_alpaca_error([&] { sw.set_switch_value(id, 1.0); }, AlpacaError::NotImplemented);
        require_alpaca_error([&] { sw.set_async(id, true); }, AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { sw.set_async_value(id, 1.0); }, AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { sw.set_switch_name(id, "x"); }, AlpacaError::MethodNotImplemented);
    }
    CHECK(alpaca_error_message([&] { sw.set_switch(0, false); }, AlpacaError::NotImplemented) ==
          "Switch 0 (Battery) is read-only");
    CHECK(alpaca_error_message([&] { sw.set_switch_name(1, "Solar"); }, AlpacaError::MethodNotImplemented) ==
          "Jackery gauge names are fixed");
    CHECK(sw.get_switch_name(1) == "Input Power");
    CHECK(sw.get_supported_actions().empty());
    CHECK_FALSE(sw.can_action("anything"));
    require_alpaca_error([&] { (void)sw.action("anything", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { sw.command_blind("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)sw.command_bool("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)sw.command_string("x", false); }, AlpacaError::NotImplemented);
    CHECK(rig.unit->queries() == queries);  // nothing reaches the unit (decision 0028 rule 7)
}

// ---- link health (decision 0009) ----

// Falsified by: jackery_switch_driver.cpp refuse_write() dropping the state_.served() check (a write on a faulted link
// answers read-only instead of the fault).
TEST_CASE("Jackery Switch Driver - a silent unit faults the readings while the metadata keeps answering",
          "[jackery][switch][unit][link]") {
    Rig rig;
    rig.connect();
    auto& sw = *rig.driver;
    rig.unit->silence(true);
    rig.poll();
    rig.poll();
    CHECK(sw.get_switch_value(0) == 75.0);  // two failed polls: the last frame is still served
    rig.poll();
    CHECK(sw.get_connected());
    CHECK(alpaca_error_message([&] { (void)sw.get_switch_value(0); }, AlpacaError::DriverException)
              .find("Jackery switch communications compromised") != std::string::npos);
    require_alpaca_error([&] { (void)sw.get_switch(0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { sw.set_switch(0, true); }, AlpacaError::DriverException);
    require_alpaca_error([&] { sw.set_switch_value(0, 1.0); }, AlpacaError::DriverException);
    CHECK(sw.get_switch_name(0) == "Battery");
    CHECK(sw.get_min_switch_value(0) == 0.0);
    CHECK_FALSE(sw.get_can_write(0));
    CHECK(sw.get_state_change_complete(0));
    CHECK(sw.get_link_fault() == "Jackery did not answer the status query within 5 s");
    CHECK(sw.get_device_state().empty());

    SECTION("a good reply clears the fault") {
        rig.unit->silence(false);
        rig.poll();
        CHECK(sw.get_switch_value(0) == 75.0);
        CHECK(sw.get_link_fault().empty());
    }
    SECTION("30 s with no reply loses the link") {
        rig.poll();
        rig.poll();
        rig.poll();
        CHECK_FALSE(sw.get_connected());
        CHECK(alpaca_error_message([&] { (void)sw.get_switch_value(0); }, AlpacaError::NotConnected) ==
              "Jackery link lost; Connect again once the power station is back");
        require_alpaca_error([&] { (void)sw.get_switch_name(0); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { sw.set_switch(0, true); }, AlpacaError::NotConnected);
        CHECK(sw.get_max_switch() == 6);
        CHECK(sw.get_device_state().empty());
        CHECK(sw.get_link_fault() == "Jackery status queries have had no valid reply for 30 s");
        CHECK(rig.unit->sessions() == 0);
        const auto calls = rig.unit->call_count();
        rig.clock.advance(60s);
        CHECK(rig.unit->call_count() == calls);
        sw.set_connected(false);
        CHECK(sw.get_link_fault().empty());
        require_alpaca_error([&] { (void)sw.get_switch_value(0); }, AlpacaError::NotConnected);
    }
}

// Decision 0010: DeviceState's TimeStamp is when the served frame was measured, not the request time.
// Falsified by: jackery_switch_driver.cpp device_state_age() delete the override (the TimeStamp is the request time).
TEST_CASE("Jackery Switch Driver - DeviceState TimeStamp is when the frame was measured", "[jackery][switch][unit]") {
    Rig rig;
    rig.connect();
    auto& sw = *rig.driver;
    jackery::set_poll_paused_for_testing(sw, true);
    rig.poll(7s);                           // paused: no poll, the frame ages past its 5 s period
    CHECK(sw.get_switch_value(0) == 75.0);  // stale is still served
    const std::string stamp = alpacacore::test::time_stamp_of(sw);
    const auto taken = std::chrono::system_clock::now();
    REQUIRE_FALSE(stamp.empty());
    const auto behind =
        std::chrono::duration_cast<std::chrono::milliseconds>(taken - alpacacore::test::parse_timestamp(stamp));
    INFO("TimeStamp is " << behind.count() << " ms behind now");
    CHECK(behind >= 6900ms);  // the 7 s frame age; a request-time stamp is ~0
    CHECK(behind < 12000ms);
    jackery::set_poll_paused_for_testing(sw, false);
    sw.set_connected(false);
}

TEST_CASE("Jackery Switch Driver - a lost link is stamped once on the task clock and the next Connect clears it",
          "[jackery][switch][unit][link]") {
    Rig rig;
    auto& sw = *rig.driver;
    auto& sm = rig.add_monitor();
    rig.connect();
    REQUIRE(alpacacore::test::connect_and_park(sm, rig.clock, kBound, 2));
    jackery::set_poll_paused_for_testing(sw, true);
    CHECK_FALSE(jackery::consume_link_lost_at_for_testing(sw).has_value());  // a Connect stamps nothing

    rig.unit->drop_link("org.bluez.Device1 Connected false");
    rig.poll();  // the SafetyMonitor's poll finds the loss
    REQUIRE_FALSE(sm.get_connected());
    CHECK_FALSE(sw.get_connected());
    CHECK_FALSE(jackery::consume_link_lost_at_for_testing(sw).has_value());  // Connected reads it, never stamps
    rig.clock.advance(1s);
    const auto seen_at = rig.clock.now();
    require_alpaca_error([&] { (void)sw.get_switch_value(0); }, AlpacaError::NotConnected);  // an operation stamps it
    rig.clock.advance(5s);
    require_alpaca_error([&] { (void)sw.get_switch_name(0); }, AlpacaError::NotConnected);  // the second sight
    CHECK(jackery::consume_link_lost_at_for_testing(sw) == seen_at);
    require_alpaca_error([&] { (void)sw.get_switch_value(0); }, AlpacaError::NotConnected);
    jackery::set_poll_paused_for_testing(sw, false);
    sw.set_connected(true);  // the relink consumes the stamp
    REQUIRE(sw.get_connected());
    CHECK_FALSE(jackery::consume_link_lost_at_for_testing(sw).has_value());
    sw.set_connected(false);
    sm.set_connected(false);
}

// ---- one unit, two devices ----

// Falsified by: jackery_protocol_wrapper.cpp status() never reusing a reply younger than timing.coalesce (two queries
// per period).
TEST_CASE("Jackery Switch Driver - the SafetyMonitor and the Switch share one session and one query per period",
          "[jackery][switch][unit]") {
    Rig rig;
    auto& sm = rig.add_monitor();
    rig.connect();
    REQUIRE(alpacacore::test::connect_and_park(sm, rig.clock, kBound, 2));
    CHECK(rig.unit->opens() == 1);  // the second Connect attached to the open session
    CHECK(rig.unit->sessions() == 1);
    CHECK(rig.unit->queries() == 1);
    for (int i = 1; i <= 3; ++i) {
        rig.poll();
        CHECK(rig.unit->queries() == 1 + i);
    }
    CHECK(rig.driver->get_switch_value(0) == 75.0);
    CHECK(sm.get_is_safe());

    // One device's Disconnect leaves the other on the session; the last one closes the radio.
    sm.set_connected(false);
    CHECK(rig.unit->sessions() == 1);
    CHECK(rig.unit->closes() == 0);
    rig.poll();
    CHECK(rig.driver->get_switch_value(0) == 75.0);
    rig.driver->set_connected(false);
    CHECK(rig.unit->sessions() == 0);
    CHECK(rig.unit->closes() == 1);
}

// Falsified by: jackery_switch_driver.cpp get_connected() reading only connected_ and the poll's latch (the Switch
// reads Connected after the SafetyMonitor's poll lost the shared session).
TEST_CASE("Jackery Switch Driver - BlueZ's loss evidence loses both devices at the first poll that sees it",
          "[jackery][switch][unit][link]") {
    Rig rig;
    auto& sm = rig.add_monitor();
    rig.connect();
    REQUIRE(alpacacore::test::connect_and_park(sm, rig.clock, kBound, 2));
    rig.unit->drop_link("org.bluez.Device1 Connected false");
    rig.poll();
    CHECK_FALSE(sm.get_connected());
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(sm.get_is_safe());
    require_alpaca_error([&] { (void)rig.driver->get_switch_value(0); }, AlpacaError::NotConnected);
    CHECK(rig.driver->get_link_fault() == "Jackery Bluetooth link lost: org.bluez.Device1 Connected false");
    CHECK(sm.get_link_fault() == rig.driver->get_link_fault());
    CHECK(rig.unit->sessions() == 0);
    const auto calls = rig.unit->call_count();
    rig.clock.advance(60s);
    CHECK(rig.unit->call_count() == calls);  // no autonomous reconnect

    // Either device's Connect opens a fresh session, and the other joins it.
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK(rig.unit->opens() == 2);
    CHECK_FALSE(sm.get_connected());
    sm.set_connected(true);
    REQUIRE(sm.get_connected());
    CHECK(rig.unit->opens() == 2);
    CHECK(sm.get_is_safe());
    sm.set_connected(false);
    rig.driver->set_connected(false);
}

// #3371: the other holder of the session found the loss first, so the Switch's poll starts on a link already lost.
// Falsified by: jackery_switch_driver.cpp probe() not calling state_.lose_link() when it finds the link down (its poll
// runs on every period for a lost link).
TEST_CASE("Jackery Switch Driver - a poll that starts on a link already lost sends nothing and ends the poll",
          "[jackery][switch][unit][link]") {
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
    CHECK(rig.driver->get_link_fault() == "lost by the sibling");
    sibling->detach();
    rig.driver->set_connected(false);
}

// Decision 0009 rule 4 (#1289), the SafetyMonitor's sibling site: a Disconnect queued against a relink over a lost link
// that has not run yet still reaches the driver.
// Falsified by: jackery_switch_driver.cpp set_connected() returning on a consumed Disconnect without teardown() (the
// lost session stays held, so LinkFault keeps the loss text after the client's Disconnect).
TEST_CASE("Jackery Switch Driver - a Disconnect queued against a relink over a lost link disconnects",
          "[jackery][switch][unit][link]") {
    std::atomic<bool> go{false};
    Rig rig;
    auto& sw = *rig.driver;
    rig.connect();
    rig.unit->drop_link("org.bluez.Device1 Connected false");
    rig.poll();
    REQUIRE_FALSE(sw.get_connected());
    REQUIRE_FALSE(sw.get_link_fault().empty());

    jackery::seams_for_testing(sw).connection_spawn.set([&go](std::function<void()> task) {
        return std::thread([&go, task = std::move(task)] {
            alpacacore::test::hold_until(go);
            task();
        });
    });
    sw.connect();     // the relink task is held before it runs
    sw.disconnect();  // recorded against the Connect in flight
    go = true;
    REQUIRE(alpacacore::test::wait_until([&] { return !sw.get_connecting(); }, kBound));
    CHECK_FALSE(sw.get_connected());
    CHECK(sw.get_link_fault().empty());
    require_alpaca_error([&] { (void)sw.get_switch_value(0); }, AlpacaError::NotConnected);
    CHECK(rig.unit->opens() == 1);  // no relink ran
}

// One session per unit (decision 0028; the fake's violation ledger): a Connect that finds the unit's session closing
// (its last holder's detach gave up the hold but has not closed the radio yet) waits for that close before it opens a
// new one. Without the wait, the new open's Device1.Connect lands on the still-connected device and the old close's
// Disconnect then drops the new session.
// Falsified by: jackery_protocol_wrapper.cpp acquire() opening a replacement without first closing the replaced
// link's radio under its io_mutex_ (the fake records "a second Bluetooth session connected at once").
TEST_CASE("Jackery Switch Driver - a Connect waits for the sibling's last Disconnect to close the radio",
          "[jackery][switch][unit]") {
    Rig rig;
    auto held = std::make_shared<HeldClose>();
    auto inner = alpacacore::test::fake_jackery_ble_factory(rig.unit);
    rig.monitor = jackery::create_jackery_safetymonitor(
        0, config_of(),
        [inner, held]() -> std::unique_ptr<jackery::JackeryBle> {
            return std::make_unique<HeldCloseBle>(inner(), held);
        },
        rig.clock, fast_timing());
    auto& sm = *rig.monitor;
    REQUIRE(alpacacore::test::connect_and_park(sm, rig.clock, kBound));  // the SafetyMonitor opens the session
    rig.connect(2);                                                      // the Switch attaches to it
    rig.driver->set_connected(false);                                    // the SafetyMonitor is the last holder
    REQUIRE(rig.unit->sessions() == 1);

    held->armed.store(true);
    std::thread closer([&] { sm.set_connected(false); });  // the last detach: held inside the radio close
    REQUIRE(held->latch.wait_entered());
    std::thread opener([&] { rig.driver->set_connected(true); });
    // Real time: room for an open that does not wait to reach the unit (a correct one is parked behind the close).
    (void)alpacacore::test::wait_until([&] { return rig.unit->connect_attempts() > 1; }, 300ms);
    held->latch.release();
    closer.join();
    opener.join();
    CHECK(rig.driver->get_connected());
    CHECK(rig.unit->sessions() == 1);
    CHECK(rig.unit->opens() == 2);
    for (const auto& violation : rig.unit->violations()) UNSCOPED_INFO("violation: " << violation);
    CHECK(rig.unit->violations().empty());
    rig.driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Jackery Switch Driver - the test seams refuse another vendor's driver",
          "[jackery][switch][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_switch(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::jackery::seams_for_testing(*other), std::bad_cast);
}
#endif
