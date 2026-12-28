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

// The remotealpaca Rotator proxied device (decision 0023, issue #1753 slice 5, #2708) over the scripted
// FakeHttpClient and a scripted upstream (alpaca_upstream_script.h), with the poll on the fake task clock (decision
// 0005). Fake evidence only: no socket, no network. Cases 3 and 4 (and part of 6) of the required set come from the
// driver's contract_sweep.h entry. The rules the Rotator shares with the other proxied devices (the snapshot, the loss
// bound, the self-loop check) live in UpstreamProxy (upstream_proxy.h) and are covered at length by
// test_remotealpaca_observingconditions.cpp; the cases here pin what the Rotator's own members do with each of them.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/rotator_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_rotator_driver.h>
#include <alpacacore/vendor/remotealpaca/self_loop.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <typeinfo>
#include <variant>
#include <vector>

#include "alpaca_upstream_script.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace remote = alpacacore::vendor::remotealpaca;
using alpacacore::RotatorDriver;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::AlpacaUpstreamScript;
using alpacacore::test::require_alpaca_error;

constexpr std::chrono::milliseconds kRendezvous{5000};
constexpr int kUpstreamPort = 11111;
const std::string kPrefix = "127.0.0.1:11111: ";

// The fake clock, the scripted upstream behind the fake HTTP client, and the driver, destroyed in reverse.
struct Rig {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeHttpClient http;
    AlpacaUpstreamScript upstream{AlpacaUpstreamScript::Kind::Rotator};
    std::unique_ptr<RotatorDriver> driver;

    explicit Rig(std::chrono::seconds poll = std::chrono::seconds(1), remote::ServerAddressSource self = {},
                 int device_number = 0) {
        upstream.install(http);
        driver =
            remote::create_remotealpaca_rotator(device_number, config(poll), http.client(), std::move(self), clock);
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
    ~Rig() { driver.reset(); }

    static remote::RemoteDeviceConfig config(std::chrono::seconds poll) {
        remote::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = kUpstreamPort;
        config.upstream_device_number = 0;
        config.poll_period = poll;
        return config;
    }

    // Connect, then wait for the poll to park on the clock.
    void connect() {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kRendezvous));
        REQUIRE(driver->get_connected());
    }

    // One poll period on the clock; returns when the woken poll has parked again or ended.
    void poll(std::chrono::nanoseconds by = std::chrono::seconds(1)) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }

    // Three failed polls in a row latch the fault (decision 0009 rule 1); the upstream answers again after them.
    void fault() {
        http.fail_next(3);
        poll();
        poll();
        poll();
        REQUIRE(driver->get_connected());
        REQUIRE_FALSE(driver->get_link_fault().empty());
    }
};

double nan() { return std::numeric_limits<double>::quiet_NaN(); }

}  // namespace

TEST_CASE("Remote Alpaca Rotator Driver - Defaults", "[remotealpaca][rotator][unit]") {
    Rig rig;
    REQUIRE(rig.driver->get_device_type() == alpacacore::DeviceType::Rotator);
    REQUIRE(rig.driver->get_device_number() == 0);
    REQUIRE_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_connecting());
    CHECK(rig.driver->get_name() == "Remote Alpaca Rotator");
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_device_state().empty());
    // CanReverse answers while disconnected: true before any Connect has read the upstream's (IRotatorV3 and later
    // must answer true). StepSize is the upstream's, read at Connect, so it is NotConnected.
    CHECK(rig.driver->get_can_reverse());
    require_alpaca_error([&] { (void)rig.driver->get_step_size(); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);  // building the driver touches no network
}

TEST_CASE("Remote Alpaca Rotator Driver - Device metadata", "[remotealpaca][rotator][unit]") {
    Rig rig(std::chrono::seconds(1), {}, 3);
    CHECK(rig.driver->get_device_number() == 3);
    CHECK(rig.driver->get_description() == "Remote Rotator on 127.0.0.1:11111 device 0");
    CHECK(rig.driver->get_driver_info() == "AlpacaCore Remote Alpaca Rotator Driver");
    CHECK(rig.driver->get_driver_version() == alpacacore::kVersion);
    CHECK(rig.driver->get_interface_version() == 4);
    CHECK(rig.driver->get_unique_id() == "REMOTEALPACA_ROT_3");
    // Decision 0023 rule 5: the UniqueID is this server's own, never the upstream's, connected or not.
    rig.upstream.set("uniqueid", "\"upstream-unique-id-0000\"");
    rig.connect();
    CHECK(rig.driver->get_unique_id() == "REMOTEALPACA_ROT_3");
    CHECK(rig.upstream.calls("uniqueid") == 0);
    // Once a Connect read them: the brand and the upstream's Name (decision 0024), and the upstream's Description.
    CHECK(rig.driver->get_name() == "Remote Alpaca Alpaca Simulator Rotator");
    CHECK(rig.driver->get_description() == "ASCOM Alpaca Simulator Rotator");
}

TEST_CASE("Remote Alpaca Rotator Driver - the getters serve the snapshot and the Connect's limits, calling nothing",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    auto& r = *rig.driver;
    const int calls_after_connect = rig.http.calls();
    CHECK(r.get_can_reverse());
    CHECK(r.get_step_size() == 0.5);
    CHECK_FALSE(r.get_reverse());
    CHECK_FALSE(r.get_is_moving());
    CHECK(r.get_position() == 100.0);
    CHECK(r.get_mechanical_position() == 90.0);
    CHECK(r.get_target_position() == 100.0);
    const auto state = r.get_device_state();
    REQUIRE(state.size() == 4);  // IsMoving, MechanicalPosition, Position and TimeStamp
    CHECK(state[0].name == "IsMoving");
    CHECK_FALSE(std::get<bool>(state[0].value));
    CHECK(state[1].name == "MechanicalPosition");
    CHECK(std::get<double>(state[1].value) == 90.0);
    CHECK(state[2].name == "Position");
    CHECK(std::get<double>(state[2].value) == 100.0);
    CHECK(state.back().name == "TimeStamp");
    CHECK(rig.http.calls() == calls_after_connect);

    // CanReverse and StepSize are read once at Connect; the next poll measures the frame members only.
    CHECK(rig.upstream.calls("stepsize") == 1);
    rig.upstream.set("position", "120");
    rig.upstream.set("reverse", "true");
    rig.upstream.set("stepsize", "1.0");
    CHECK(r.get_position() == 100.0);  // until the next poll the frame holds
    rig.poll();
    CHECK(r.get_position() == 120.0);
    CHECK(r.get_reverse());
    CHECK(r.get_step_size() == 0.5);
    CHECK(rig.upstream.calls("stepsize") == 1);
    CHECK(rig.upstream.calls("canreverse") == 1);
}

// DeviceState's TimeStamp is when the frame was measured (decision 0010), through the rotator base's
// device_state_age(): a frame the poll stopped refreshing carries its age.
TEST_CASE("Remote Alpaca Rotator Driver - DeviceState is stamped with the frame's age",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    remote::set_poll_paused_for_testing(*rig.driver, true);
    rig.poll(std::chrono::seconds(20));
    const auto stamp = alpacacore::test::parse_timestamp(alpacacore::test::time_stamp_of(*rig.driver));
    const auto age = std::chrono::system_clock::now() - stamp;
    CHECK(age >= std::chrono::seconds(19));
    CHECK(age <= std::chrono::seconds(25));
    remote::set_poll_paused_for_testing(*rig.driver, false);
}

TEST_CASE("Remote Alpaca Rotator Driver - MoveAbsolute is forwarded and IsMoving and TargetPosition read at once",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    auto& r = *rig.driver;
    r.move_absolute(200.0);
    CHECK(rig.upstream.last_move() == "moveabsolute 200");
    // Written through: IsMoving and TargetPosition before any poll; Position stays the measured one.
    CHECK(r.get_is_moving());
    CHECK(r.get_target_position() == 200.0);
    CHECK(r.get_position() == 100.0);
    rig.poll();
    CHECK(r.get_is_moving());  // the upstream still moves
    rig.upstream.finish_move();
    rig.poll();
    CHECK_FALSE(r.get_is_moving());
    CHECK(r.get_position() == 200.0);
    CHECK(r.get_mechanical_position() == 190.0);
    // A MoveAbsolute to the frame's Position still reads IsMoving true: that Position can be a poll period old
    // (another client may have moved the rotator), so only the upstream's next answer says it is still.
    r.move_absolute(200.0);
    CHECK(r.get_is_moving());
    rig.upstream.finish_move();
    rig.poll();
    CHECK_FALSE(r.get_is_moving());
    // The same for a MoveMechanical to the frame's MechanicalPosition.
    r.move_mechanical(190.0);
    CHECK(r.get_is_moving());
    CHECK(rig.upstream.calls("moveabsolute") == 2);
}

TEST_CASE("Remote Alpaca Rotator Driver - Move and MoveMechanical forward the angle and write the target through",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    auto& r = *rig.driver;
    // Relative to Position 100: the target is 100 + 300, wrapped.
    r.move(300.0);
    CHECK(rig.upstream.last_move() == "move 300");
    CHECK(r.get_is_moving());
    CHECK(r.get_target_position() == 40.0);
    rig.upstream.finish_move();
    rig.poll();
    CHECK(r.get_position() == 40.0);
    CHECK(r.get_mechanical_position() == 30.0);
    // A raw mechanical angle: the target is it plus the Sync offset (Position 40 less MechanicalPosition 30).
    r.move_mechanical(50.0);
    CHECK(rig.upstream.last_move() == "movemechanical 50");
    CHECK(r.get_is_moving());
    CHECK(r.get_target_position() == 60.0);
    rig.upstream.finish_move();
    rig.poll();
    CHECK(r.get_mechanical_position() == 50.0);
    CHECK(r.get_position() == 60.0);
    // A relative Move of 0 has nowhere to go.
    r.move(0.0);
    CHECK_FALSE(r.get_is_moving());
}

// TargetPosition is the upstream's own, read after the move's PUT. A read that gets no reply does not fail a move the
// upstream took: TargetPosition is left to the next poll.
TEST_CASE("Remote Alpaca Rotator Driver - TargetPosition is the upstream's, read after the move",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    std::atomic<bool> target_silent{false};     // the TargetPosition read gets HTTP 500, no usable reply
    std::atomic<bool> target_unwrapped{false};  // the upstream answers an unwrapped target, 370
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (request.method == "GET" && request.url.find("/targetposition") != std::string::npos) {
            if (target_silent.load()) return alpacacore::util::HttpResponse{500, "", {}};
            if (target_unwrapped.load()) rig.upstream.set("targetposition", "370");
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& r = *rig.driver;
    r.move_absolute(200.0);
    CHECK(r.get_target_position() == 200.0);
    // The driver serves what the upstream answers, not its own arithmetic (100 + 10 would be 110).
    target_unwrapped.store(true);
    r.move(10.0);
    CHECK(r.get_target_position() == 370.0);
    target_unwrapped.store(false);
    // The read after the PUT gets no reply: the move stands, the link stays up, and the next poll brings the target.
    target_silent.store(true);
    CHECK(alpacacore::test::error_code_of([&] { r.move_absolute(250.0); }) == 0);
    CHECK(rig.upstream.last_move() == "moveabsolute 250");
    CHECK(r.get_target_position() == 370.0);
    CHECK(r.get_link_fault().empty());
    target_silent.store(false);
    rig.poll();
    CHECK(r.get_target_position() == 250.0);
}

TEST_CASE("Remote Alpaca Rotator Driver - Value range validation", "[remotealpaca][rotator][unit]") {
    SECTION("a non-finite angle is InvalidValue before NotConnected, and sends nothing") {
        Rig rig;
        auto& r = *rig.driver;
        const double inf = std::numeric_limits<double>::infinity();
        require_alpaca_error([&] { r.move(nan()); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { r.move_absolute(inf); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { r.move_mechanical(-inf); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { r.sync(nan()); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { r.set_target_position(nan()); }, AlpacaError::InvalidValue);
        rig.connect();
        require_alpaca_error([&] { r.move_absolute(nan()); }, AlpacaError::InvalidValue);
        CHECK(rig.upstream.calls("moveabsolute") == 0);
    }
    SECTION("a finite angle goes to the upstream as given, and its InvalidValue passes through unchanged") {
        Rig rig;
        rig.connect();
        rig.upstream.set_put_error("moveabsolute", 0x401, "MoveAbsolute 400 is outside 0 to 360");
        CHECK(alpaca_error_message([&] { rig.driver->move_absolute(400.0); }, AlpacaError::InvalidValue) ==
              kPrefix + "MoveAbsolute 400 is outside 0 to 360");
        CHECK(rig.upstream.calls("moveabsolute") == 1);
        CHECK_FALSE(rig.driver->get_is_moving());  // a refused move writes nothing through
    }
    SECTION("the factory refuses each config field out of range before any network call") {
        alpacacore::test::FakeTaskClock clock;
        alpacacore::test::FakeHttpClient http;
        for (const auto bad : {std::chrono::seconds(0), std::chrono::seconds(61)}) {
            require_alpaca_error(
                [&] { (void)remote::create_remotealpaca_rotator(0, Rig::config(bad), http.client(), {}, clock); },
                AlpacaError::InvalidValue);
        }
        for (const int port : {0, 65536}) {
            remote::RemoteDeviceConfig config = Rig::config(std::chrono::seconds(2));
            config.port = port;
            require_alpaca_error(
                [&] { (void)remote::create_remotealpaca_rotator(0, config, http.client(), {}, clock); },
                AlpacaError::InvalidValue);
        }
        remote::RemoteDeviceConfig config = Rig::config(std::chrono::seconds(2));
        config.upstream_device_number = -1;
        require_alpaca_error([&] { (void)remote::create_remotealpaca_rotator(0, config, http.client(), {}, clock); },
                             AlpacaError::InvalidValue);
        CHECK(http.calls() == 0);
    }
}

TEST_CASE("Remote Alpaca Rotator Driver - Halt is forwarded while the link is faulted, the other commands are not",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    auto& r = *rig.driver;
    r.move_absolute(200.0);
    REQUIRE(r.get_is_moving());
    rig.fault();
    // Faulted: the frame is refused with DriverException, the Connect's reads still answer (static metadata).
    CHECK(alpaca_error_message([&] { (void)r.get_is_moving(); }, AlpacaError::DriverException)
              .find("communications compromised") != std::string::npos);
    require_alpaca_error([&] { (void)r.get_position(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)r.get_mechanical_position(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)r.get_target_position(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)r.get_reverse(); }, AlpacaError::DriverException);
    CHECK(r.get_step_size() == 0.5);
    CHECK(r.get_can_reverse());
    // The safety stop goes out; the commands that need the frame are refused and send nothing.
    const int puts_before = rig.upstream.calls("move") + rig.upstream.calls("moveabsolute") +
                            rig.upstream.calls("movemechanical") + rig.upstream.calls("sync");
    const int reverses = rig.upstream.calls("reverse");  // the polls' GETs so far
    r.halt();
    CHECK(rig.upstream.calls("halt") == 1);
    require_alpaca_error([&] { r.move(10.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { r.move_absolute(10.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { r.move_mechanical(10.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { r.sync(10.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { r.set_reverse(true); }, AlpacaError::DriverException);
    CHECK(rig.upstream.calls("move") + rig.upstream.calls("moveabsolute") + rig.upstream.calls("movemechanical") +
              rig.upstream.calls("sync") ==
          puts_before);
    CHECK(rig.upstream.calls("reverse") == reverses);
    // The next good poll clears the fault: the upstream stopped.
    rig.poll();
    CHECK(r.get_link_fault().empty());
    CHECK_FALSE(r.get_is_moving());
}

// A Halt with no usable reply is sent again, a bounded number of times (put_stop()); an error answer and a refused
// connection are not sent again.
TEST_CASE("Remote Alpaca Rotator Driver - a Halt with no reply is sent again, then raised",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    auto& r = *rig.driver;
    const auto halt_puts = [&] {
        int count = 0;
        for (const auto& request : rig.http.requests()) {
            if (request.method == "PUT" && request.url.find("/halt") != std::string::npos) ++count;
        }
        return count;
    };
    SECTION("the first one is lost: the second one stops the rotator") {
        r.move_absolute(200.0);
        REQUIRE(r.get_is_moving());
        rig.http.fail_next(1);
        r.halt();
        CHECK(halt_puts() == 2);
        CHECK(rig.upstream.calls("halt") == 1);
        CHECK_FALSE(r.get_is_moving());
    }
    SECTION("all are lost: DriverException after three tries") {
        r.move_absolute(200.0);
        REQUIRE(r.get_is_moving());
        rig.http.fail_next(1000);
        require_alpaca_error([&] { r.halt(); }, AlpacaError::DriverException);
        CHECK(halt_puts() == 3);
        CHECK(rig.http.requests().back().timeout == std::chrono::seconds(2));
        CHECK(r.get_connected());
        CHECK(r.get_is_moving());
    }
    SECTION("an error answer is a reply: it is not sent again") {
        rig.upstream.set_put_error("halt", 0x401, "stop refused");
        require_alpaca_error([&] { r.halt(); }, AlpacaError::InvalidValue);
        CHECK(halt_puts() == 1);
        CHECK(r.get_connected());
    }
}

// Commands reach the upstream in caller order (UpstreamProxy's command order mutex): a Halt sent while a move's body
// is held before its PUT waits for that move, so the rotator never moves after the Halt, and IsMoving reads false.
TEST_CASE("Remote Alpaca Rotator Driver - a Halt sent during a move reaches the upstream after the move",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    alpacacore::test::Latch move_body;
    std::atomic<bool> held{false};  // only the first body (the move's) holds
    remote::seams_for_testing(*rig.driver).command.set([&] {
        if (!held.exchange(true)) move_body.block();
    });
    std::thread mover([&] { rig.driver->move_absolute(200.0); });
    REQUIRE(move_body.wait_entered());
    // The Halt's caller finds the move's command running and waits for it: the hook marks the moment.
    alpacacore::test::Latch halt_waits;
    remote::seams_for_testing(*rig.driver).command_waiting.set([&] { halt_waits.block(); });
    std::thread halter([&] { rig.driver->halt(); });
    CHECK(halt_waits.wait_entered());  // CHECK, not REQUIRE: the threads are joined below either way
    CHECK(rig.upstream.calls("halt") == 0);
    halt_waits.release();
    move_body.release();
    mover.join();
    halter.join();
    std::vector<std::string> puts;
    for (const auto& request : rig.http.requests()) {
        if (request.method != "PUT") continue;
        puts.push_back(request.url.substr(request.url.rfind('/') + 1));
    }
    REQUIRE(puts.size() >= 2);
    CHECK(puts[puts.size() - 2] == "moveabsolute");
    CHECK(puts.back() == "halt");
    CHECK_FALSE(rig.driver->get_is_moving());
}

// Falsified by: upstream_proxy.h:333:9 (Disconnect no longer waits for a running command body, so it is forwarded to
// the upstream before the body's PUT).
TEST_CASE("Remote Alpaca Rotator Driver - a Disconnect waits for a running command body before it is forwarded",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    alpacacore::test::Latch halt_body;
    remote::seams_for_testing(*rig.driver).command.set([&] { halt_body.block(); });
    std::thread halter([&] { rig.driver->halt(); });
    REQUIRE(halt_body.wait_entered());
    std::atomic<bool> returned{false};
    std::thread disconnecter([&] {
        rig.driver->set_connected(false);
        returned.store(true);
    });
    const bool early = alpacacore::test::wait_until([&] { return returned.load(); }, std::chrono::milliseconds(200));
    halt_body.release();
    halter.join();
    disconnecter.join();
    CHECK_FALSE(early);
    std::vector<std::string> puts;
    for (const auto& request : rig.http.requests()) {
        if (request.method != "PUT") continue;
        puts.push_back(request.url.substr(request.url.rfind('/') + 1));
    }
    REQUIRE(puts.size() >= 2);
    CHECK(puts[puts.size() - 2] == "halt");
    CHECK(puts.back() == "disconnect");
}

TEST_CASE("Remote Alpaca Rotator Driver - Sync and Reverse are forwarded and written through",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    auto& r = *rig.driver;
    // Sync: the upstream keeps the new offset; Position reads the synced angle before any poll.
    r.sync(-30.0);
    CHECK(rig.upstream.calls("sync") == 1);
    CHECK(r.get_position() == 330.0);
    CHECK(r.get_mechanical_position() == 90.0);
    rig.poll();
    CHECK(r.get_position() == 330.0);  // the upstream holds it
    CHECK(r.get_mechanical_position() == 90.0);
    // Reverse: written through, and the upstream holds it.
    const int before = rig.upstream.calls("reverse");
    r.set_reverse(true);
    CHECK(rig.upstream.calls("reverse") == before + 1);
    CHECK(r.get_reverse());
    rig.poll();
    CHECK(r.get_reverse());
    // An upstream that cannot reverse refuses the write with its own error, unchanged.
    rig.upstream.set_put_error("reverse", 0x400, "Reverse is not implemented");
    CHECK(alpaca_error_message([&] { r.set_reverse(false); }, AlpacaError::NotImplemented) ==
          kPrefix + "Reverse is not implemented");
    CHECK(r.get_reverse());
}

TEST_CASE("Remote Alpaca Rotator Driver - Connect and Disconnect are forwarded to the upstream",
          "[remotealpaca][rotator][unit]") {
    SECTION("Platform 7 upstream (IRotatorV4): Connect and Disconnect") {
        Rig rig;
        rig.connect();
        CHECK(rig.upstream.calls("connect") == 1);
        CHECK(rig.upstream.upstream_connected());
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 1);
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
    SECTION("an IRotatorV3 upstream has no Connect: Connected, and it keeps MechanicalPosition") {
        Rig rig;
        rig.upstream.set("interfaceversion", "3");
        rig.connect();
        CHECK(rig.upstream.calls("connect") == 0);
        CHECK(rig.upstream.upstream_connected());
        CHECK(rig.driver->get_mechanical_position() == 90.0);
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 0);
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
}

TEST_CASE("Remote Alpaca Rotator Driver - State machine contracts", "[remotealpaca][rotator][unit]") {
    Rig rig;
    auto& r = *rig.driver;
    CHECK_FALSE(r.get_connected());
    CHECK(r.get_device_state().empty());
    require_alpaca_error([&] { (void)r.get_is_moving(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)r.get_mechanical_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { r.move_absolute(10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { r.move_mechanical(10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { r.sync(10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { r.halt(); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);

    rig.connect();
    CHECK_FALSE(r.get_is_moving());   // idle after Connect
    rig.driver->set_connected(true);  // idempotent: no second forward
    CHECK(rig.upstream.calls("connect") == 1);

    // A refused move is a lost link at once (decision 0009 point 2(a)): NotConnected, and Halt too.
    rig.http.refuse_next(1);
    require_alpaca_error([&] { r.move_absolute(10.0); }, AlpacaError::NotConnected);
    CHECK_FALSE(r.get_connected());
    CHECK(r.get_device_state().empty());
    require_alpaca_error([&] { r.halt(); }, AlpacaError::NotConnected);
    CHECK(r.get_link_fault().find("connection refused") != std::string::npos);
    // Nothing relinks by itself (decision 0009 rule 4): the poll ended.
    const int calls = rig.http.calls();
    rig.clock.advance(std::chrono::seconds(60));
    CHECK(rig.http.calls() == calls);
    // Only the client's Connect relinks.
    rig.connect();
    CHECK(r.get_link_fault().empty());
    CHECK(r.get_position() == 100.0);

    // Disconnected by the client: NotConnected again, and the poll ended.
    r.set_connected(false);
    require_alpaca_error([&] { (void)r.get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)r.get_step_size(); }, AlpacaError::NotConnected);
    const int after = rig.http.calls();
    rig.clock.advance(std::chrono::seconds(10));
    CHECK(rig.http.calls() == after);
}

TEST_CASE("Remote Alpaca Rotator Driver - members it does not proxy or the upstream lacks are not implemented",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    // An IRotatorV2 upstream has no MechanicalPosition, MoveMechanical or Sync, and this one no StepSize either.
    rig.upstream.set("interfaceversion", "2");
    rig.upstream.set_error("stepsize", 0x400, "StepSize is not implemented");
    rig.connect();  // the errors are the upstream's answers: the Connect stands
    auto& r = *rig.driver;
    CHECK(alpaca_error_message([&] { (void)r.get_step_size(); }, AlpacaError::NotImplemented) ==
          kPrefix + "StepSize is not implemented");
    const std::string lacks = "Upstream 127.0.0.1:11111 device 0 is an IRotatorV2 and has no ";
    CHECK(alpaca_error_message([&] { (void)r.get_mechanical_position(); }, AlpacaError::NotImplemented) ==
          lacks + "MechanicalPosition");
    CHECK(alpaca_error_message([&] { r.move_mechanical(10.0); }, AlpacaError::NotImplemented) ==
          lacks + "MoveMechanical");
    CHECK(alpaca_error_message([&] { r.sync(10.0); }, AlpacaError::NotImplemented) == lacks + "Sync");
    rig.poll();
    // Never asked of the upstream: an older server may answer an unknown member with HTTP 400, a failed poll.
    CHECK(rig.upstream.calls("mechanicalposition") == 0);
    CHECK(rig.upstream.calls("movemechanical") == 0);
    CHECK(rig.upstream.calls("sync") == 0);
    CHECK(r.get_link_fault().empty());
    // DeviceState omits the member that throws.
    const auto state = r.get_device_state();
    REQUIRE(state.size() == 3);
    CHECK(state[0].name == "IsMoving");
    CHECK(state[1].name == "Position");
    // TargetPosition is read-only in IRotatorV4; this server's PUT extension is not forwarded.
    require_alpaca_error([&] { r.set_target_position(10.0); }, AlpacaError::NotImplemented);
    CHECK(rig.upstream.calls("targetposition") > 0);  // the polls' GETs only
    // Actions and Command* are not forwarded.
    CHECK(r.get_supported_actions().empty());
    CHECK_FALSE(r.can_action("anything"));
    require_alpaca_error([&] { (void)r.action("anything", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)r.command_blind("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)r.command_bool("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)r.command_string("x", false); }, AlpacaError::NotImplemented);
    CHECK(rig.upstream.calls("action") == 0);
    CHECK(rig.upstream.calls("commandblind") == 0);
}

TEST_CASE("Remote Alpaca Rotator Driver - an upstream move error passes through unchanged with its host",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    rig.upstream.set_put_error("move", 0x40B, "rotator is already moving");
    CHECK(alpaca_error_message([&] { rig.driver->move(30.0); }, AlpacaError::InvalidOperation) ==
          kPrefix + "rotator is already moving");
    // A refused move wrote nothing through, and an answered error is not a transport failure: the link stays up.
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK(rig.driver->get_target_position() == 100.0);
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
}

TEST_CASE("Remote Alpaca Rotator Driver - Connect refuses an upstream that is this server",
          "[remotealpaca][rotator][unit]") {
    // This server listens on every address (a wildcard bind) on the upstream's port: 127.0.0.1 is one of its own.
    Rig rig(std::chrono::seconds(1), [] { return std::vector<remote::ServerAddress>{{"0.0.0.0", kUpstreamPort}}; });
    const std::string text =
        alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(text.find("is this server") != std::string::npos);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.http.calls() == 0);
}

// Falsified by: remotealpaca_rotator_driver.cpp:119 get_connected() with the loss test replaced by false (a loss a
// getter latched while the poll is parked still reads connected, and the next Connect returns early without relinking).
TEST_CASE("Remote Alpaca Rotator Driver - a loss a getter latched reads Connected false at once",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    remote::set_poll_paused_for_testing(*rig.driver, true);
    rig.clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    remote::set_poll_paused_for_testing(*rig.driver, false);
    rig.connect();
    CHECK(rig.upstream.calls("connect") == 2);
}

// Falsified by: remotealpaca_rotator_driver.cpp:131 the connected flag read as false (a Disconnect of a live link waits
// for the queued connect task) or as true (a Disconnect of a lost link tears the proxy down and clears the loss text).
TEST_CASE("Remote Alpaca Rotator Driver - a Disconnect while a connect task is queued",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    auto& r = *rig.driver;
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    SECTION("a live link is torn down at once") {
        r.connect();
        REQUIRE(held.wait_entered());
        r.set_connected(false);
        const bool connected_on_return = r.get_connected();
        const int disconnects_on_return = rig.upstream.calls("disconnect");
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !r.get_connecting(); }, kRendezvous));
        CHECK_FALSE(connected_on_return);
        CHECK(disconnects_on_return == 1);
        CHECK_FALSE(r.get_connected());
    }
    SECTION("a lost link keeps the reason it was lost") {
        rig.http.refuse_next(1);
        require_alpaca_error([&] { r.move_absolute(200.0); }, AlpacaError::NotConnected);
        REQUIRE_FALSE(r.get_link_fault().empty());
        r.connect();
        REQUIRE(held.wait_entered());
        r.set_connected(false);
        const std::string fault_on_return = r.get_link_fault();
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !r.get_connecting(); }, kRendezvous));
        CHECK(fault_on_return.find("connection refused") != std::string::npos);
        CHECK(rig.upstream.calls("disconnect") == 0);
    }
}

// Falsified by: remotealpaca_rotator_driver.cpp:134 the connected flag read as true (a Connect never consumes the
// Disconnect recorded against the queued connect task, and connects).
TEST_CASE("Remote Alpaca Rotator Driver - a Connect consumes the Disconnect recorded against a queued connect",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    auto& r = *rig.driver;
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    SECTION("a Connect that follows the Disconnect") {
        r.connect();
        REQUIRE(held.wait_entered());
        r.set_connected(false);  // nothing to tear down: recorded against the queued connect
        r.set_connected(true);   // the newer Disconnect wins: this Connect is consumed
        const bool connected_on_return = r.get_connected();
        const int connects_on_return = rig.upstream.calls("connect");
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !r.get_connecting(); }, kRendezvous));
        CHECK_FALSE(connected_on_return);
        CHECK(connects_on_return == 0);
    }
    SECTION("the queued connect task itself") {
        r.connect();
        REQUIRE(held.wait_entered());
        r.set_connected(false);
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !r.get_connecting(); }, kRendezvous));
        CHECK(rig.upstream.calls("connect") == 0);
        CHECK(rig.upstream.calls("disconnect") == 0);
        CHECK_FALSE(r.get_connected());
    }
}

// Falsified by: remotealpaca_rotator_driver.cpp:152 get_can_reverse() forced true, :153 the connected test forced
// false and the disconnected answer forced true, :154 the connected answer forced true.
TEST_CASE("Remote Alpaca Rotator Driver - CanReverse is the upstream's once connected and after a Disconnect",
          "[remotealpaca][rotator][unit]") {
    SECTION("an upstream that answers false") {
        Rig rig;
        rig.upstream.set("canreverse", "false");
        rig.connect();
        CHECK_FALSE(rig.driver->get_can_reverse());
        rig.driver->set_connected(false);
        CHECK_FALSE(rig.driver->get_can_reverse());  // what the last Connect read
    }
    SECTION("an upstream that answers an error") {
        Rig rig;
        rig.upstream.set_error("canreverse", 0x400, "CanReverse is not implemented");
        rig.connect();  // the Connect stands
        require_alpaca_error([&] { (void)rig.driver->get_can_reverse(); }, AlpacaError::NotImplemented);
    }
}

namespace {

// A Halt checked while connected, queued behind a Move, whose body runs during the next Connect: after the Connect read
// StepSize (its last limits read) and before its first frame is published. The body wins the client's call lock only
// between two of the Connect's calls, so `inside` says whether this attempt got there. `frame_reads` is the IsMoving
// GETs of the reconnect: one per frame.
struct HaltRaceOutcome {
    bool inside = false;
    int frame_reads = 0;
};

HaltRaceOutcome write_during_a_connect() {
    alpacacore::test::Latch first_held;
    alpacacore::test::Latch waiting;
    std::atomic<bool> a_held{false};
    std::atomic<bool> armed{false};
    std::atomic<bool> b_body{false};
    std::atomic<bool> b_put{false};
    std::atomic<bool> b_done{false};
    std::atomic<bool> frame_seen{false};
    std::atomic<bool> b_inside{false};
    Rig rig;
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (armed.load()) {
            const bool get = request.method == "GET";
            if (get && request.url.find("/stepsize?") != std::string::npos) {
                waiting.release();  // the Connect's last read of the limits: the write queues its body
                // Its body thread runs; the pause then lets it reach the client's call lock.
                static_cast<void>(alpacacore::test::wait_until([&] { return b_body.load(); }, kRendezvous));
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            } else if (!get && request.url.find("/halt") != std::string::npos) {
                b_put = true;
                std::this_thread::sleep_for(std::chrono::milliseconds(100));  // the Connect stores its limits
            } else if (get && request.url.find("/ismoving?") != std::string::npos && b_put.load() &&
                       !frame_seen.exchange(true)) {
                // The first frame's first call: the write ends before the Connect publishes and reads Connected.
                b_inside = alpacacore::test::wait_until([&] { return b_done.load(); }, kRendezvous);
            }
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& r = *rig.driver;
    remote::seams_for_testing(r).command.set([&] {
        if (!a_held.exchange(true)) {
            first_held.block();
        } else {
            b_body = true;
        }
    });
    remote::seams_for_testing(r).command_waiting.set([&] { waiting.block(); });
    std::thread a([&] { r.move_absolute(50.0); });  // holds the command order
    REQUIRE(first_held.wait_entered());
    std::thread b([&] {
        try {
            r.halt();
        } catch (const std::exception&) {  // the attempt is judged on what the Connect reads
        }
        b_done = true;
    });
    CHECK(waiting.wait_entered());  // checked while connected, waits for the order
    first_held.release();
    a.join();
    r.set_connected(false);
    const int reads = rig.upstream.calls("ismoving");
    armed = true;
    r.set_connected(true);
    b.join();
    armed = false;
    HaltRaceOutcome outcome;
    outcome.inside = b_inside.load();
    outcome.frame_reads = rig.upstream.calls("ismoving") - reads;
    return outcome;
}

}  // namespace

// Falsified by: remotealpaca_rotator_driver.cpp:316 write_through's `get_connected()` replaced with true (a write whose
// caller passed its checks before a Disconnect bumps the snapshot's epoch, drops the Connect's first frame, and the
// Connect samples again).
TEST_CASE("Remote Alpaca Rotator Driver - a write checked before a Disconnect changes nothing of the next Connect",
          "[remotealpaca][rotator][unit]") {
    bool inside = false;
    for (int attempt = 0; attempt < 100 && !inside; ++attempt) {
        const HaltRaceOutcome outcome = write_during_a_connect();
        if (!outcome.inside) continue;
        inside = true;
        CHECK(outcome.frame_reads == 1);  // one frame, not two
    }
    CHECK(inside);
}

namespace {

struct Command {
    const char* name;
    std::function<void(RotatorDriver&)> run;
};

// One command per write-through in the driver.
const std::vector<Command>& commands() {
    static const std::vector<Command> all = {
        {"Move", [](RotatorDriver& d) { d.move(10.0); }},
        {"Sync", [](RotatorDriver& d) { d.sync(30.0); }},
        {"Reverse", [](RotatorDriver& d) { d.set_reverse(true); }},
        {"Halt", [](RotatorDriver& d) { d.halt(); }},
    };
    return all;
}

}  // namespace

// The frame passes the loss bound while the upstream holds a command's PUT, and a getter finds the loss: the command
// the upstream took still succeeds, and the link stays lost. The poll is paused, so only the getter's latch says so.
// Falsified by: remotealpaca_rotator_driver.cpp:119 get_connected()'s `&& !proxy_.link_lost()` removed (the client
// still reads Connected true on the lost link).
TEST_CASE("Remote Alpaca Rotator Driver - a link lost during a command's PUT stays lost after it",
          "[remotealpaca][rotator][unit]") {
    for (const Command& command : commands()) {
        INFO(command.name);
        Rig rig;
        rig.connect();
        remote::set_poll_paused_for_testing(*rig.driver, true);
        std::atomic<bool> armed{true};
        rig.upstream.set_call_hook([&] {
            if (!armed.exchange(false)) return;
            rig.clock.advance(alpacacore::util::kLinkStalenessBound);
            CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_position(); }) ==
                  AlpacaError::NotConnected);
        });
        CHECK(alpacacore::test::error_code_of([&] { command.run(*rig.driver); }) == 0);
        CHECK_FALSE(armed.load());
        CHECK_FALSE(rig.driver->get_connected());
        CHECK(rig.driver->get_link_fault() == "no answer for 30 s");
        require_alpaca_error([&] { (void)rig.driver->get_position(); }, AlpacaError::NotConnected);
    }
}

// Falsified by: remotealpaca_rotator_driver.cpp:248 the synced Position written through before the PUT (the client
// reads a Position the rotator was never synced to).
TEST_CASE("Remote Alpaca Rotator Driver - a command with no reply is a DriverException and writes nothing through",
          "[remotealpaca][rotator][unit]") {
    for (const Command& command : commands()) {
        INFO(command.name);
        if (std::string_view(command.name) == "Move") continue;  // it reads moving: the case below
        Rig rig;
        rig.connect();
        const auto state = [&rig] {
            const auto& d = *rig.driver;
            return std::make_tuple(d.get_is_moving(), d.get_position(), d.get_target_position(), d.get_reverse());
        };
        const auto before = state();
        // Halt is sent again when it gets no reply (put_stop()): lose all three tries so it still fails.
        rig.http.fail_next(std::string(command.name) == "Halt" ? 3 : 1);
        require_alpaca_error([&] { command.run(*rig.driver); }, AlpacaError::DriverException);
        CHECK(rig.driver->get_connected());
        CHECK(rig.driver->get_link_fault().empty());
        CHECK(state() == before);
    }
}

// #3922: the PUT went out and no reply came, so the upstream may run the move. The next poll ends the state.
TEST_CASE("Remote Alpaca Rotator Driver - a move whose reply is lost reads moving until the next poll",
          "[remotealpaca][rotator][unit]") {
    const std::vector<Command> moves = {
        {"Move", [](RotatorDriver& d) { d.move(10.0); }},
        {"MoveAbsolute", [](RotatorDriver& d) { d.move_absolute(200.0); }},
        {"MoveMechanical", [](RotatorDriver& d) { d.move_mechanical(200.0); }},
    };
    for (const Command& command : moves) {
        INFO(command.name);
        Rig rig;
        rig.connect();
        REQUIRE_FALSE(rig.driver->get_is_moving());
        rig.http.fail_next(1);
        require_alpaca_error([&] { command.run(*rig.driver); }, AlpacaError::DriverException);
        CHECK(rig.driver->get_is_moving());  // before any poll ran
        rig.poll();
        CHECK_FALSE(rig.driver->get_is_moving());  // the upstream never saw this one
    }
}

TEST_CASE("Remote Alpaca Rotator Driver - a move that the upstream did not take does not read moving",
          "[remotealpaca][rotator][unit]") {
    Rig rig;
    rig.connect();
    double offset = 10.0;
    SECTION("an HTTP error status") {
        rig.http.set_responder([](const alpacacore::test::FakeHttpClient::Request&) {
            return alpacacore::util::HttpResponse{500, "", {}};
        });
    }
    SECTION("a server that was not found") {
        rig.http.set_responder([](const alpacacore::test::FakeHttpClient::Request&) -> alpacacore::util::HttpResponse {
            throw alpacacore::util::HttpNotSent("no route");
        });
    }
    SECTION("a relative Move of 0 whose reply is lost") {
        offset = 0.0;
        rig.http.fail_next(1);
    }
    require_alpaca_error([&] { rig.driver->move(offset); }, AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_is_moving());
}

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
TEST_CASE("Remote Alpaca Rotator Driver - the test seams refuse another vendor's driver",
          "[remotealpaca][rotator][unit][test-seams]") {
    auto other = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, "/dev/null");
    CHECK_THROWS_AS(alpacacore::vendor::remotealpaca::seams_for_testing(*other), std::bad_cast);
}
#endif
