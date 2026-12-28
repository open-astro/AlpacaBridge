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

// Issue #3274: cases that kill Mull survivors in the Celestron Smart DewHeater Controller switch driver, against the
// PTY fake on a fake task clock. Each case names the mutation it falsifies.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_scan.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_switch_driver.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_celestron_dew_heater.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace celestron = alpacacore::vendor::celestron;
namespace logging = alpacacore::logging;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakeCelestronDewHeater;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using Payload = std::vector<std::uint8_t>;
using namespace std::chrono_literals;

constexpr auto kTick = 2100ms;  // longer than the 2 s poll period
constexpr auto kBound = 5000ms;

// The driver on a PTY fake and a fake clock, not yet connected.
struct DewRig : alpacacore::test::PolledRig<FakeCelestronDewHeater, alpacacore::SwitchDriver> {
    DewRig()
        : PolledRig({kTick, kBound}, [](FakeCelestronDewHeater& fake, FakeTaskClock& clock) {
              return celestron::create_celestron_dew_heater_switch(0, fake.slave_path(), clock);
          }) {}
};

// The set commands (0x14, 0x16, 0x17) the fake received, in order.
std::vector<celestron::AuxFrame> set_requests(const FakeCelestronDewHeater& fake) {
    std::vector<celestron::AuxFrame> sets;
    for (const auto& request : fake.requests()) {
        if (request.command == 0x14 || request.command == 0x16 || request.command == 0x17) sets.push_back(request);
    }
    return sets;
}

std::uint8_t level(int percent) { return static_cast<std::uint8_t>(celestron::dew::level_from_percent(percent)); }

// The Manual levels (0x17) sent to one heater, in order.
std::vector<int> manual_levels(const FakeCelestronDewHeater& fake, std::uint8_t index) {
    std::vector<int> levels;
    for (const auto& request : set_requests(fake)) {
        if (request.command == 0x17 && request.payload.size() == 2 && request.payload[0] == index) {
            levels.push_back(request.payload[1]);
        }
    }
    return levels;
}

// Heater 1 regulating on the fake's thermal model, its ring held where the case puts it (no step_thermal()), so each
// poll's level follows from the PI arithmetic alone. Regulate on captures Auto 3.
void regulate_heater_1(DewRig& rig, double ambient_c, double dew_point_c, int humidity_pct, double ring_c) {
    auto& fake = rig.fake();
    fake.set_thermal_model();
    fake.set_environment(ambient_c, dew_point_c, humidity_pct);
    fake.set_ring_temperature(0, ring_c);
    REQUIRE(rig.connect());
    rig.driver().set_switch_value(17, 3.0);  // Dew Margin 3: target = dew point + 3
    rig.driver().set_switch_value(16, 1);
}

// The ring for the next poll, then the poll.
void poll_at(DewRig& rig, double ring_c) {
    rig.fake().set_ring_temperature(0, ring_c);
    rig.tick();
}

}  // namespace

// Falsified by: celestron_dew_heater_switch_driver.cpp:204 never taking the prefix path (rfind read as 42), so a later
// "Celestron CGX" in a prefixed message is renamed too; and :210 stepping back (at -= size) or 42 characters ahead
// (size read as 42) after a replacement, so a second name close behind the first keeps the transport's name.
TEST_CASE("Celestron Dew Heater message - a prefixed message keeps its body and every bare name is renamed",
          "[celestron][dewheater][switch][unit][mutation]") {
    using celestron::detail::dew_heater_message;
    CHECK(dew_heater_message("Celestron CGX USB: port held by Celestron CGX") ==
          "Celestron dew heater: port held by Celestron CGX");
    CHECK(dew_heater_message("Celestron CGX x Celestron CGX") == "Celestron dew heater x Celestron dew heater");
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:188 refusing a temperature at its maximum (value <= s.max to
// <), so an ambient of exactly 150 C reads as no sensor.
TEST_CASE("Celestron Dew Heater Switch Driver - a temperature at its 150 C maximum is served",
          "[celestron][dewheater][switch][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_environment(150.0, 10.0, 50);
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_switch_value(11) == 150.0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:441, :446, :492 and :498 dropping validate_id() from SetSwitch,
// SetAsync, SetAsyncValue and StateChangeComplete, so a bad id reads past the table or reports NotConnected.
TEST_CASE("Celestron Dew Heater Switch Driver - SetSwitch and the async members refuse a bad id first",
          "[celestron][dewheater][switch][unit][mutation]") {
    auto driver = celestron::create_celestron_dew_heater_switch(0, "/dev/ttyACM-dew-cd");
    for (const int id : {-1, 20}) {
        INFO("id " << id);
        require_alpaca_error([&] { driver->set_switch(id, true); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_async(id, true); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_async_value(id, 1.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_state_change_complete(id); }, AlpacaError::InvalidValue);
    }
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:416 keeping the firmware text through a Disconnect, and :419
// dropping the poll join from the disconnect, so the poll thread is still parked on the clock after it returns.
TEST_CASE("Celestron Dew Heater Switch Driver - Disconnect forgets the firmware and joins the state poll",
          "[celestron][dewheater][switch][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_device_firmware().has_value());
    REQUIRE(rig.clock().waiter_count() == 1);
    rig.driver().set_connected(false);
    CHECK_FALSE(rig.driver().get_device_firmware().has_value());
    CHECK(rig.clock().waiter_count() == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1006 losing the link on every exception that is not an
// AlpacaException (link_alive() read as false), so a log sink that throws during a poll drops Connected.
TEST_CASE("Celestron Dew Heater Switch Driver - a poll failing on a throwing log sink keeps the live link",
          "[celestron][dewheater][switch][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    rig.fake().set_shorted(0, true);
    {
        alpacacore::test::CaseLogSink sink(logging::LogLevel::Info, [](logging::LogLevel, std::string_view message) {
            if (message.find("is shorted") != std::string_view::npos) throw std::runtime_error("sink failed");
        });
        rig.tick();  // the shorted WARN throws out of the poll
    }
    CHECK(rig.driver().get_connected());
    CHECK_FALSE(celestron::consume_link_lost_at_for_testing(rig.driver()).has_value());
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1006 never losing the link on an exception that is not an
// AlpacaException (link_alive() read as true): a cable pulled under a poll whose pause WARN then throws from the log
// sink must still end the poll in that tick.
TEST_CASE("Celestron Dew Heater Switch Driver - a pull under a poll whose pause log throws ends the poll in that tick",
          "[celestron][dewheater][regulate][fake][link-lost][mutation]") {
    FakeTaskClock clock;
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    auto driver = celestron::create_celestron_dew_heater_switch(0, fake.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    driver->set_switch_value(16, 1);
    {
        alpacacore::test::CaseLogSink sink(logging::LogLevel::Info, [](logging::LogLevel, std::string_view message) {
            if (message.find("regulation paused") != std::string_view::npos) throw std::runtime_error("sink failed");
        });
        fake.gate_next(0x18);
        clock.advance(kTick);
        REQUIRE(fake.wait_gate_reached(kBound));
        fake.sever_link();
        REQUIRE(clock.wait_for_woken_settled(kBound));
    }
    CHECK(clock.waiter_count() == 0);  // the poll ended in that tick
    CHECK(celestron::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:560 dropping the snprintf() that formats the range bounds, so
// the InvalidValue message carries an unformatted buffer.
TEST_CASE("Celestron Dew Heater Switch Driver - an out-of-range value names the range",
          "[celestron][dewheater][switch][unit][mutation]") {
    auto driver = celestron::create_celestron_dew_heater_switch(0, "/dev/ttyACM-dew-cd");
    CHECK(alpaca_error_message([&] { driver->set_switch_value(0, 101); }, AlpacaError::InvalidValue) ==
          "Dew Heater 1 Power must be between 0 and 100");
    CHECK(alpaca_error_message([&] { driver->set_switch_value(17, 10.5); }, AlpacaError::InvalidValue) ==
          "Dew Heater 1 Dew Margin must be between 0 and 10");
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:299 tearing down a driver that is already disconnected
// (!connected_ read as false), which logs a disconnect that never happened.
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect while disconnected does nothing",
          "[celestron][dewheater][switch][unit][mutation]") {
    alpacacore::test::CaseLog log;
    auto driver = celestron::create_celestron_dew_heater_switch(0, "/dev/ttyACM-dew-cd");
    driver->set_connected(false);
    CHECK(log.count("Dew heater disconnected") == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:304 skipping the teardown before a reconnect over a lost link,
// so a reconnect that then fails leaves the driver marked connected and the next Disconnect tears it down again.
TEST_CASE("Celestron Dew Heater Switch Driver - a failed reconnect over a lost link leaves it disconnected",
          "[celestron][dewheater][switch][fake][link-lost][mutation]") {
    FakeTaskClock clock;
    auto fake = std::make_unique<FakeCelestronDewHeater>();
    REQUIRE(fake->ok());
    alpacacore::test::ReplugPort port(*fake);
    auto driver = celestron::create_celestron_dew_heater_switch(0, port.path.string(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    fake->sever_link();
    clock.advance(kTick);
    REQUIRE(clock.wait_for_woken_settled(kBound));
    REQUIRE_FALSE(driver->get_connected());
    std::filesystem::remove(port.path);  // nothing to reopen

    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }) != 0);
    alpacacore::test::CaseLog log;
    driver->set_connected(false);
    CHECK(log.count("Dew heater disconnected") == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:329 keeping the last session's shorted flags across a
// reconnect, so a heater still shorted is not reported again; and :1173 naming heater 1 "Dew heater 0".
TEST_CASE("Celestron Dew Heater Switch Driver - a shorted heater is reported at every connect",
          "[celestron][dewheater][switch][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_shorted(0, true);
    alpacacore::test::CaseLog log;
    REQUIRE(rig.connect());
    rig.driver().set_connected(true);  // already connected, so this is still the same session
    CHECK(log.count("Dew heater 1 is shorted", logging::LogLevel::Warn) == 1);
    rig.driver().set_connected(false);
    REQUIRE(rig.connect());
    CHECK(log.count("Dew heater 1 is shorted", logging::LogLevel::Warn) == 2);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:367 taking the first port a connected dew heater holds
// (!= HeldBySibling to ==), so auto-detect picks the held controller over the free one.
TEST_CASE("Celestron Dew Heater Switch Driver - auto-detect passes over a controller another driver holds",
          "[celestron][dewheater][autodetect][fake][mutation]") {
    struct ScanReset {
        ~ScanReset() { celestron::set_celestron_dew_heater_scan_hooks_for_testing({}); }
    } reset;
    FakeCelestronDewHeater held;
    FakeCelestronDewHeater free;
    REQUIRE(held.ok());
    REQUIRE(free.ok());
    const auto held_path = std::filesystem::canonical(held.slave_path()).string();
    const auto free_path = std::filesystem::canonical(free.slave_path()).string();
    FakeTaskClock clock;
    auto holder = celestron::create_celestron_dew_heater_switch(1, held.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*holder, clock, kBound));
    celestron::CelestronDewHeaterScanHooks hooks;
    hooks.enumerate = [&] { return std::vector<std::string>{held_path, free_path}; };
    celestron::set_celestron_dew_heater_scan_hooks_for_testing(std::move(hooks));

    FakeTaskClock other_clock;
    auto driver = celestron::create_celestron_dew_heater_switch(0, "", other_clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, other_clock, kBound));
    CHECK(driver->get_connected());
    CHECK(free.count(0xFE) == 1);
    driver->set_connected(false);
    holder->set_connected(false);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:459 overriding Power by id / 5 instead of id % 5, so heater 2's
// Power reads the live frame instead of the level Regulate off returns to.
TEST_CASE("Celestron Dew Heater Switch Driver - heater 2's Power while regulating is the level to return to",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(5, 30);  // Manual 30
    d.set_switch_value(18, 1);  // Regulate captures Manual 30
    d.set_switch_value(5, 40);  // the level to return to, nothing sent
    CHECK(d.get_switch_value(5) == 40);
    CHECK(d.get_switch_value(1) == 3);  // heater 1's Aggression is its own
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:806 publishing Power 1 instead of 0 for an Aggression 0 write.
TEST_CASE("Celestron Dew Heater Switch Driver - Aggression 0 reads Power 0 at once",
          "[celestron][dewheater][switch][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    REQUIRE(rig.driver().get_switch_value(0) == 100);
    rig.driver().set_switch_value(1, 0);
    CHECK(rig.driver().get_switch_value(0) == 0);
    CHECK(rig.driver().get_switch_value(2) == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:701 publishing the regulation view only for heater index > 0,
// so heater 1's Regulate still reads on after an Aggression write took it back.
TEST_CASE("Celestron Dew Heater Switch Driver - an Aggression write turns heater 1's Regulate off at once",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(16, 1);
    d.set_switch_value(1, 5);
    CHECK(d.get_switch_value(16) == 0);
    CHECK(d.get_switch_value(1) == 5);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:395 leaving Regulate on after the Disconnect's fallback took the
// heater back, so Regulate reads 1 while that fallback is on the wire.
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect turns Regulate off before its fallback goes out",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(16, 1);  // restore Auto 3
    rig.fake().gate_next(0x16);
    auto disconnect = std::async(std::launch::async, [&] { d.set_connected(false); });
    REQUIRE(rig.fake().wait_gate_reached(kBound));
    const double regulate = d.get_switch_value(16);
    rig.fake().release_gate();
    REQUIRE(disconnect.wait_for(kBound) == std::future_status::ready);
    disconnect.get();
    CHECK(regulate == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:397 trying the next heater's fallback on a link the previous
// one found pulled (!link_alive() read as false).
TEST_CASE("Celestron Dew Heater Switch Driver - a cable pulled during one Disconnect fallback skips the next",
          "[celestron][dewheater][regulate][fake][link-lost][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(16, 1);
    d.set_switch_value(18, 1);
    alpacacore::test::CaseLog log;
    rig.fake().gate_next(0x16);  // heater 1's fallback
    auto disconnect = std::async(std::launch::async, [&] { d.set_connected(false); });
    REQUIRE(rig.fake().wait_gate_reached(kBound));
    rig.fake().sever_link();
    REQUIRE(disconnect.wait_for(kBound) == std::future_status::ready);
    disconnect.get();
    CHECK(log.count("Dew heater 1 fallback on disconnect was not acknowledged", logging::LogLevel::Warn) == 1);
    CHECK(log.count("Dew heater 2 fallback") == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:763 taking the fallback's session as 0 or 42 instead of the
// wrapper's generation, so the Auto 0 fallback's lost manual-0 reply is not retried.
TEST_CASE("Celestron Dew Heater Switch Driver - a Disconnect falling back to Auto 0 retries a lost manual 0",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    {
        // Heater 1 in Auto at aggression 0 (the driver itself always follows that with Manual 0).
        celestron::CelestronCgxProtocol wire("Celestron dew heater mutation test");
        wire.connect_serial(rig.fake().slave_path(), celestron::AuxLinkSpeed::Baud115200);
        (void)wire.exchange(
            celestron::AuxFrame{.source = 0x21, .destination = 0x17, .command = 0x16, .payload = {0, 0}},
            std::chrono::milliseconds(500));
        wire.disconnect();
    }
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    REQUIRE(d.get_switch_value(2) == 1);
    REQUIRE(d.get_switch_value(1) == 0);
    d.set_switch_value(16, 1);  // restore Auto 0
    const auto before = rig.fake().count(0x17);
    rig.fake().drop_next_reply(0x17);
    alpacacore::test::CaseLog log;
    d.set_connected(false);
    CHECK(rig.fake().count(0x17) == before + 2);
    CHECK(log.count("may still be heating") == 0);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:914 and :915 reading an empty model reply as non-empty, which
// reads a model byte that is not there.
TEST_CASE("Celestron Dew Heater Switch Driver - an empty model reply refuses Connect",
          "[celestron][dewheater][switch][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().truncate_next_reply(0x05, 0);
    const auto message = alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
    CHECK(message.find("(model none)") != std::string::npos);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:937 always reporting "no port count" (count.empty() read as
// true), and :943 dropping the snprintf() of each port's id or reading every id as 00 (port.empty() read as true).
TEST_CASE("Celestron Dew Heater Switch Driver - a wrong port layout is named in the refusal",
          "[celestron][dewheater][switch][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_port_layout({0x01, 0x11, 0x02});
    const auto message = alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
    CHECK(message.find("port layout (3 ports 01 11 02); check portPath") != std::string::npos);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:937 and :938 reading an empty port count as non-empty, and :943
// and :945 reading an empty port reply as non-empty: each reads a byte that is not there.
TEST_CASE("Celestron Dew Heater Switch Driver - empty port count and port replies refuse Connect",
          "[celestron][dewheater][switch][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    std::string expected;
    SECTION("an empty port count") {
        rig.fake().truncate_next_reply(0x10, 0);
        expected = "port layout (no port count); check portPath";
    }
    SECTION("an empty first port") {
        rig.fake().truncate_next_reply(0x11, 0);
        expected = "port layout (3 ports 00 02 11); check portPath";
    }
    const auto message = alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
    CHECK(message.find(expected) != std::string::npos);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1063 dropping the deadband hold (last_level_sent read as false,
// or std::abs(error) read as 42) or narrowing it to < 0.5 C; :1064 back-calculating the integral as 42 % in the band;
// :1059 sending a level to a ring exactly 5 C above the target (>= to >); and :1060 leaving 1 % in the integral there.
TEST_CASE("Celestron Dew Heater Switch Driver - the regulator holds in its deadband and resets at 5 C above",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    regulate_heater_1(rig, 15.0, 10.0, 80, 5.5);  // target 13 C
    poll_at(rig, 5.5);                            // error 7.5: 60 + 0.4
    poll_at(rig, 12.5);                           // error 0.5, the band's edge: hold 60, integral 56
    poll_at(rig, 12.0);                           // error 1: 8 + 56.05
    poll_at(rig, 18.0);                           // 5 C above: level 0, integral 0
    poll_at(rig, 12.0);                           // error 1: 8 + 0.05
    CHECK(manual_levels(rig.fake(), 0) == std::vector<int>{level(60), level(64), level(0), level(8)});
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1068 dividing by the 2 s poll period instead of multiplying, so
// the integral grows four times slower.
TEST_CASE("Celestron Dew Heater Switch Driver - the regulator's integral grows by Kp x error x 2 s / 300 s a poll",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    regulate_heater_1(rig, 15.0, 10.0, 80, 11.0);  // error 2: 16 + 0.107 a poll
    for (int poll = 0; poll < 6; ++poll) rig.tick();
    CHECK(manual_levels(rig.fake(), 0) == std::vector<int>{level(16), level(17)});
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1070 not freezing the integral while the output is saturated
// below 0 (error < 0 to >= 0), so a warm ring drains it.
TEST_CASE("Celestron Dew Heater Switch Driver - the regulator's integral is frozen while saturated at 0",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    regulate_heater_1(rig, 15.0, 10.0, 80, 11.4);             // target 13 C
    poll_at(rig, 11.4);                                       // error 1.6: 12.8 + 0.085, level 13
    poll_at(rig, 12.6);                                       // error 0.4: hold 13, integral 9.8
    for (int poll = 0; poll < 3; ++poll) poll_at(rig, 17.0);  // error -4: -32 + 9.8 saturates at 0
    poll_at(rig, 12.0);                                       // error 1: 8 + 9.85
    CHECK(manual_levels(rig.fake(), 0) == std::vector<int>{level(13), level(0), level(18)});
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1081 reading the absent-sensor sentinel as ambient != -50 with
// humidity 0, or ambient -50 with humidity != 0, so a real reading pauses regulation.
TEST_CASE("Celestron Dew Heater Switch Driver - only ambient -50 C with 0 % humidity is an absent sensor",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    SECTION("a dry 20 C") { regulate_heater_1(rig, 20.0, 5.0, 0, 5.0); }
    SECTION("a humid -50 C") { regulate_heater_1(rig, -50.0, -60.0, 50, -60.0); }
    rig.tick();  // error 3: 24 + 0.16
    CHECK(manual_levels(rig.fake(), 0) == std::vector<int>{level(24)});
    CHECK(rig.fake().count(0x16) == 0);  // no fallback to Auto 3
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1082 reading the sanitized dew point as 0 or 42 instead of the
// -127 "no sensor" value, so a dew point below -127 C is regulated to.
TEST_CASE("Celestron Dew Heater Switch Driver - a dew point out of range pauses regulation",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    regulate_heater_1(rig, 20.0, -200.0, 50, 10.0);
    rig.tick();
    const auto sets = set_requests(rig.fake());
    REQUIRE(sets.size() == 1);
    CHECK(sets[0].command == 0x16);
    CHECK(sets[0].payload == Payload{0x00, 0x03});
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1103 leaving inputs_valid false when regulation resumes, so a
// second pause neither warns nor falls back.
TEST_CASE("Celestron Dew Heater Switch Driver - every pause after a resume falls back again",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    alpacacore::test::CaseLog log;
    regulate_heater_1(rig, 15.0, 10.0, 80, 10.0);
    auto& fake = rig.fake();
    rig.tick();
    fake.set_ambient_absent(true);
    rig.tick();
    fake.set_ambient_absent(false);
    rig.tick();
    fake.set_ambient_absent(true);
    rig.tick();
    CHECK(fake.count(0x16) == 2);
    CHECK(log.count("Dew heater 1 regulation paused", logging::LogLevel::Warn) == 2);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1119 keeping the last acknowledged level after a write is lost,
// so a return to that level is never sent although the lost one may have landed; :1114 leaving write_failing set after
// a level is acknowledged, so the next failure is only DEBUG; and :1120 naming heater 1 "Dew heater 0" in the WARN.
TEST_CASE("Celestron Dew Heater Switch Driver - an unacknowledged regulator level is resent and re-arms the WARN",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    alpacacore::test::CaseLog log;
    regulate_heater_1(rig, 15.0, 10.0, 80, 10.0);  // error 3: level 24
    auto& fake = rig.fake();
    fake.drop_next_reply(0x17);
    rig.tick();  // 24, lost
    rig.tick();  // 24 again, acknowledged
    fake.drop_next_reply(0x17);
    poll_at(rig, 11.0);   // error 2: level 16, lost
    poll_at(rig, 10.05);  // error 2.95: level 24 again, sent: the lost 16 may have landed
    CHECK(manual_levels(fake, 0) == std::vector<int>{level(24), level(24), level(16), level(24)});
    CHECK(log.count("Dew heater 1 regulation level", logging::LogLevel::Warn) == 2);
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:719 keeping the last regulation's level as sent when Regulate
// turns on again, so the same level is never sent and the heater stays at its restored setting.
TEST_CASE("Celestron Dew Heater Switch Driver - Regulate on again sends its level even when unchanged",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    regulate_heater_1(rig, 15.0, 10.0, 80, 10.0);  // error 3: level 24
    auto& d = rig.driver();
    rig.tick();
    d.set_switch_value(16, 0);  // back to Auto 3
    d.set_switch_value(16, 1);
    rig.tick();
    CHECK(manual_levels(rig.fake(), 0) == std::vector<int>{level(24), level(24)});
}

// Falsified by: celestron_dew_heater_switch_driver.cpp:1162 rethrowing every failed pause fallback (link_alive() read
// as false), so a fallback that only timed out fails the poll instead of being retried next poll.
TEST_CASE("Celestron Dew Heater Switch Driver - a pause fallback that times out is retried, the poll stands",
          "[celestron][dewheater][regulate][fake][mutation]") {
    DewRig rig;
    REQUIRE(rig.fake().ok());
    alpacacore::test::CaseLog log;
    regulate_heater_1(rig, 15.0, 10.0, 80, 10.0);
    auto& fake = rig.fake();
    rig.tick();
    fake.set_thermistor(0, false);
    fake.drop_next_reply(0x16);
    rig.tick();
    CHECK(log.count("Dew heater 1 fallback not acknowledged; retried next poll", logging::LogLevel::Debug) == 1);
    CHECK(log.count("State poll failed") == 0);
    rig.tick();
    CHECK(fake.count(0x16) == 2);
    CHECK(rig.driver().get_connected());
}
