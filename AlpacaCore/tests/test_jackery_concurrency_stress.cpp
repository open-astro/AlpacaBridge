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

// Connect/disconnect/operate concurrency stress for the Jackery SafetyMonitor and Switch (decision 0028), both
// CONNECTED over FakeJackeryUnit behind LockedJackeryBle, so the storms reach the post-connect paths, the poll and the
// shared JackeryLink. The cases only this unit has: the link dropping (BlueZ's loss evidence) while lifecycle threads
// connect and disconnect and readers race the getters, and both devices of one unit stormed at once, which is where a
// radio closed under a live holder, an open run twice, or a getter thread doing the last close would show. Run under
// TSan (sanitizers-tsan, RUN_TSAN=1 pre-flight).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/safetymonitor_driver.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/jackery/jackery_protocol_wrapper.h>
#include <alpacacore/vendor/jackery/jackery_safetymonitor_driver.h>
#include <alpacacore/vendor/jackery/jackery_switch_driver.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <initializer_list>
#include <memory>
#include <thread>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_jackery_ble.h"
#include "fake_task_clock.h"

using alpacacore::AlpacaDriver;

namespace {

namespace jackery = alpacacore::vendor::jackery;
using alpacacore::test::FakeJackeryUnit;

jackery::JackeryConfig stress_config() { return jackery::JackeryConfig{std::string(FakeJackeryUnit::kSerial), 20, 5}; }

jackery::JackeryLinkTiming stress_timing() {
    jackery::JackeryLinkTiming timing;
    timing.retry_pause = std::chrono::milliseconds(0);
    return timing;
}

// `clock` defaults to the real task clock; the loss storms pass a fake one a ticker advances.
std::unique_ptr<alpacacore::SafetyMonitorDriver> make_safetymonitor(
    const std::shared_ptr<FakeJackeryUnit>& unit,
    alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock()) {
    return jackery::create_jackery_safetymonitor(0, stress_config(), alpacacore::test::fake_jackery_ble_factory(unit),
                                                 clock, stress_timing());
}

std::unique_ptr<alpacacore::SwitchDriver> make_switch(
    const std::shared_ptr<FakeJackeryUnit>& unit,
    alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock()) {
    return jackery::create_jackery_switch(0, stress_config(), alpacacore::test::fake_jackery_ble_factory(unit), clock,
                                          stress_timing());
}

// Every member the SafetyMonitor serves, each in its own guard.
void operate_safetymonitor(alpacacore::test::StressCallGuard& guard, AlpacaDriver& d) {
    auto& sm = static_cast<alpacacore::SafetyMonitorDriver&>(d);
    guard([&] { static_cast<void>(sm.get_is_safe()); });
    guard([&] { static_cast<void>(sm.get_device_state()); });
    guard([&] { static_cast<void>(sm.get_name()); });
    guard([&] { static_cast<void>(sm.get_description()); });
    guard([&] { static_cast<void>(sm.get_link_fault()); });
}

// Every Switch member, reads and the refused writes, each in its own guard.
void operate_switch(alpacacore::test::StressCallGuard& guard, AlpacaDriver& d) {
    auto& sw = static_cast<alpacacore::SwitchDriver&>(d);
    guard([&] { static_cast<void>(sw.get_switch_value(0)); });
    guard([&] { static_cast<void>(sw.get_switch(3)); });
    guard([&] { static_cast<void>(sw.get_switch_value(5)); });
    guard([&] { static_cast<void>(sw.get_switch_name(1)); });
    guard([&] { static_cast<void>(sw.get_max_switch_value(4)); });
    guard([&] { static_cast<void>(sw.get_can_write(2)); });
    guard([&] { static_cast<void>(sw.get_state_change_complete(0)); });
    guard([&] { static_cast<void>(sw.get_device_state()); });
    guard([&] { static_cast<void>(sw.get_description()); });
    guard([&] { static_cast<void>(sw.get_link_fault()); });
    guard([&] { sw.set_switch(0, true); });
    guard([&] { sw.set_switch_value(1, 1.0); });
    guard([&] { sw.set_async(2, true); });
}

// One storm is 750 ms of wall clock; a case that checks something landed storms again until `landed()` holds, at most
// eight times (the remotealpaca storms' shape, for slow sanitizer runs).
void storm_until(AlpacaDriver& driver, const std::function<void(AlpacaDriver&)>& operate,
                 const std::function<bool()>& landed) {
    for (int storm = 0; storm < 8 && !landed(); ++storm) {
        alpacacore::test::run_lifecycle_stress(driver, operate);
    }
}

// Advances a fake clock one poll period at a time while a storm runs, so every parked poll samples. Free-running, it
// outruns the poll on an idle machine, so the 30 s loss bound (util::kLinkStalenessBound) takes the link down too:
// loss evidence the SafetyMonitor case wants. Given `paced`, it keeps pace with the unit instead: after
// kMaxUnanswered steps with no new status query it waits for one, so the clock alone never passes the bound and
// readings land between BlueZ's drops. Unpaced, the Switch case read no good battery level in a whole storm (#3810).
class Ticker {
public:
    static constexpr std::chrono::seconds kStep{5};
    // A frame is stamped before its query goes out, so up to kMaxUnanswered steps can pass on each side of the count
    // change: the worst gap is twice the cap.
    static constexpr int kMaxUnanswered = 2;
    static_assert(2 * kStep * kMaxUnanswered < alpacacore::util::kLinkStalenessBound);

    explicit Ticker(alpacacore::test::FakeTaskClock& clock, const FakeJackeryUnit* paced = nullptr)
        : thread_([&clock, paced, this] {
              int seen = paced ? paced->queries() : 0;
              int unanswered = 0;
              while (run_.load()) {
                  if (paced) {
                      const int now = paced->queries();
                      if (now != seen) {
                          seen = now;
                          unanswered = 0;
                      }
                  }
                  if (!paced || unanswered < kMaxUnanswered) {
                      clock.advance(kStep);
                      ++unanswered;
                  }
                  std::this_thread::yield();
              }
          }) {}
    ~Ticker() { stop(); }
    Ticker(const Ticker&) = delete;
    Ticker& operator=(const Ticker&) = delete;
    void stop() {
        run_.store(false);
        if (thread_.joinable()) thread_.join();
    }

private:
    std::atomic<bool> run_{true};
    std::thread thread_;
};

// Drops every connected session of the unit every few milliseconds, as BlueZ reporting the device gone would.
class Dropper {
public:
    explicit Dropper(FakeJackeryUnit& unit)
        : thread_([&unit, this] {
              while (run_.load()) {
                  unit.drop_link("org.bluez.Device1 Connected false");
                  std::this_thread::sleep_for(std::chrono::milliseconds(15));  // real time: the drop cadence
              }
          }) {}
    ~Dropper() { stop(); }
    Dropper(const Dropper&) = delete;
    Dropper& operator=(const Dropper&) = delete;
    void stop() {
        run_.store(false);
        if (thread_.joinable()) thread_.join();
    }

private:
    std::atomic<bool> run_{true};
    std::thread thread_;
};

}  // namespace

TEST_CASE("Jackery safety monitor - concurrent connect/disconnect/operate stress", "[jackery][safetymonitor][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    auto unit = std::make_shared<FakeJackeryUnit>();
    auto driver = make_safetymonitor(unit);
    REQUIRE(alpacacore::test::settle_connected(*driver, true));

    // NotConnected while a racing disconnect has the driver down; DriverException only if a Connect's first frame
    // is refused (never, with a healthy unit, but a fault is a documented answer).
    alpacacore::test::StressCallGuard guard{
        {alpacacore::AlpacaError::NotConnected, alpacacore::AlpacaError::DriverException}};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) { operate_safetymonitor(guard, d); });

    CHECK(alpacacore::test::settle_connected(*driver, false));
    CHECK(unit->in_flight() == 0);
    CHECK(unit->opens() == unit->closes());
    for (const auto& violation : unit->violations()) UNSCOPED_INFO("violation: " << violation);
    CHECK(unit->violations().empty());
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("Jackery switch - concurrent connect/disconnect/operate stress", "[jackery][switch][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    auto unit = std::make_shared<FakeJackeryUnit>();
    auto driver = make_switch(unit);
    REQUIRE(alpacacore::test::settle_connected(*driver, true));

    // A racing disconnect or a loss (NotConnected), a faulted frame (DriverException), and the read-only and async
    // refusals.
    alpacacore::test::StressCallGuard guard{
        {alpacacore::AlpacaError::NotConnected, alpacacore::AlpacaError::DriverException,
         alpacacore::AlpacaError::NotImplemented, alpacacore::AlpacaError::MethodNotImplemented}};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) { operate_switch(guard, d); });

    CHECK(alpacacore::test::settle_connected(*driver, false));
    CHECK(unit->in_flight() == 0);
    CHECK(unit->opens() == unit->closes());
    for (const auto& violation : unit->violations()) UNSCOPED_INFO("violation: " << violation);
    CHECK(unit->violations().empty());
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("Jackery safety monitor - destruction races an in-flight connect", "[jackery][safetymonitor][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<std::shared_ptr<FakeJackeryUnit>>(std::make_shared<FakeJackeryUnit>()); },
        [](std::shared_ptr<FakeJackeryUnit>& unit) -> std::unique_ptr<AlpacaDriver> {
            return make_safetymonitor(unit);
        },
        25);
}

TEST_CASE("Jackery switch - destruction races an in-flight connect", "[jackery][switch][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<std::shared_ptr<FakeJackeryUnit>>(std::make_shared<FakeJackeryUnit>()); },
        [](std::shared_ptr<FakeJackeryUnit>& unit) -> std::unique_ptr<AlpacaDriver> { return make_switch(unit); }, 25);
}

TEST_CASE("Jackery safety monitor - a racing disconnect is never dropped", "[jackery][safetymonitor][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    auto unit = std::make_shared<FakeJackeryUnit>();
    auto driver = make_safetymonitor(unit);
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
    driver.reset();
    CHECK(unit->opens() == unit->closes());
}

TEST_CASE("Jackery switch - a racing disconnect is never dropped", "[jackery][switch][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    auto unit = std::make_shared<FakeJackeryUnit>();
    auto driver = make_switch(unit);
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
    driver.reset();
    CHECK(unit->opens() == unit->closes());
}

// BlueZ drops the link every 15 ms while lifecycle threads connect and disconnect and readers race IsSafe. The storm is
// shorter than one real poll period, so the poll runs on a fake task clock a ticker advances a period at a time. A
// lost link reads IsSafe false with no exception; the unit always reads 75 %, safe, so a false read is a lost link's
// answer, and the case requires one. TSan checks the loss path (the link's lost_ latch, the radio close under the I/O
// lock, the holder's stamp) against IsSafe's lock-free reads.
TEST_CASE("Jackery safety monitor - link drops race connects, disconnects and IsSafe",
          "[jackery][safetymonitor][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    alpacacore::test::FakeTaskClock clock;
    auto unit = std::make_shared<FakeJackeryUnit>();
    auto driver = make_safetymonitor(unit, clock);
    std::atomic<int> unsafe_reads{0};
    alpacacore::test::StressCallGuard guard{
        {alpacacore::AlpacaError::NotConnected, alpacacore::AlpacaError::DriverException}};
    {
        Ticker ticker(clock);
        Dropper dropper(*unit);
        storm_until(
            *driver,
            [&guard, &unsafe_reads](AlpacaDriver& d) {
                auto& sm = static_cast<alpacacore::SafetyMonitorDriver&>(d);
                guard([&] {
                    if (!sm.get_is_safe()) unsafe_reads.fetch_add(1);
                });
                operate_safetymonitor(guard, d);
            },
            [&unsafe_reads] { return unsafe_reads.load() > 0; });
    }
    // The last connect() may still own its connection task: settle, then read the state.
    CHECK(alpacacore::test::settle_connected(*driver, false));
    CHECK(driver->get_link_fault().empty());  // the Disconnect ended any kept reason
    CHECK(unsafe_reads.load() > 0);           // the loss path ran during the storm
    driver.reset();
    CHECK(unit->in_flight() == 0);
    CHECK(unit->opens() == unit->closes());
    for (const auto& violation : unit->violations()) UNSCOPED_INFO("violation: " << violation);
    CHECK(unit->violations().empty());
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("Jackery switch - link drops race connects, disconnects and the gauges", "[jackery][switch][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    alpacacore::test::FakeTaskClock clock;
    auto unit = std::make_shared<FakeJackeryUnit>();
    auto driver = make_switch(unit, clock);
    std::atomic<int> reads{0};
    // A racing disconnect or a loss (NotConnected), a faulted frame (DriverException), and the read-only and async
    // refusals.
    alpacacore::test::StressCallGuard guard{
        {alpacacore::AlpacaError::NotConnected, alpacacore::AlpacaError::DriverException,
         alpacacore::AlpacaError::NotImplemented, alpacacore::AlpacaError::MethodNotImplemented}};
    {
        Ticker ticker(clock, unit.get());  // paced: a good reading must land
        Dropper dropper(*unit);
        storm_until(
            *driver,
            [&guard, &reads](AlpacaDriver& d) {
                auto& sw = static_cast<alpacacore::SwitchDriver&>(d);
                guard([&] {
                    if (sw.get_switch_value(0) == 75.0) reads.fetch_add(1);
                });
                operate_switch(guard, d);
            },
            [&reads] { return reads.load() > 0; });
    }
    CHECK(alpacacore::test::settle_connected(*driver, false));
    CHECK(driver->get_link_fault().empty());
    CHECK(reads.load() > 0);  // the gauges were read on a connected driver, not only refused
    driver.reset();
    CHECK(unit->in_flight() == 0);
    CHECK(unit->opens() == unit->closes());
    for (const auto& violation : unit->violations()) UNSCOPED_INFO("violation: " << violation);
    CHECK(unit->violations().empty());
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

// Both devices of one unit: the Switch's lifecycle storm while the SafetyMonitor connects, disconnects and reads on
// the same session from its own threads, and BlueZ drops the link. Where a radio closed under a live holder, an open
// run twice (the unit's violation ledger), a waiter left behind an open, or a getter thread running the last close
// would show.
TEST_CASE("Jackery shared unit - SafetyMonitor and Switch stormed while the link drops", "[jackery][switch][stress]") {
    jackery::reset_jackery_link_registry_for_testing();
    alpacacore::test::FakeTaskClock clock;
    auto unit = std::make_shared<FakeJackeryUnit>();
    auto monitor = make_safetymonitor(unit, clock);
    auto driver = make_switch(unit, clock);
    alpacacore::test::StressCallGuard monitor_guard{
        {alpacacore::AlpacaError::NotConnected, alpacacore::AlpacaError::DriverException}};
    // A racing disconnect or a loss (NotConnected), a faulted frame (DriverException), and the read-only and async
    // refusals.
    alpacacore::test::StressCallGuard guard{
        {alpacacore::AlpacaError::NotConnected, alpacacore::AlpacaError::DriverException,
         alpacacore::AlpacaError::NotImplemented, alpacacore::AlpacaError::MethodNotImplemented}};
    std::atomic<int> monitor_connects{0};
    {
        Ticker ticker(clock);
        Dropper dropper(*unit);
        std::atomic<bool> run{true};
        // The SafetyMonitor's own lifecycle, on a thread of its own.
        std::thread monitor_thread([&] {
            int n = 0;
            while (run.load()) {
                try {
                    switch (n++ % 4) {
                        case 0:
                            monitor->set_connected(true);
                            if (monitor->get_connected()) monitor_connects.fetch_add(1);
                            break;
                        case 1:
                            monitor->connect();
                            break;
                        case 2:
                            monitor->set_connected(false);
                            break;
                        default:
                            monitor->disconnect();
                            break;
                    }
                } catch (const std::exception&) {
                    // A Connect can fail while the link drops; the storm asserts no race, not success.
                }
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        });
        storm_until(
            *driver,
            [&](AlpacaDriver& d) {
                operate_switch(guard, d);
                operate_safetymonitor(monitor_guard, *monitor);
            },
            // The SafetyMonitor's thread can connect before the first storm: storm at least once.
            [&] { return monitor_connects.load() > 0 && guard.total_calls() > 0; });
        run.store(false);
        monitor_thread.join();
    }
    CHECK(alpacacore::test::settle_connected(*monitor, false));
    CHECK(alpacacore::test::settle_connected(*driver, false));
    CHECK(monitor_connects.load() > 0);
    monitor.reset();
    driver.reset();
    CHECK(unit->in_flight() == 0);
    CHECK(unit->opens() == unit->closes());
    CHECK(unit->sessions() == 0);
    for (const auto& violation : unit->violations()) UNSCOPED_INFO("violation: " << violation);
    CHECK(unit->violations().empty());
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    INFO(monitor_guard.report());
    CHECK(monitor_guard.unexpected_count() == 0);
    CHECK(monitor_guard.total_calls() > 0);
}
