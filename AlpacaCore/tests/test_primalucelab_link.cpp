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

// The PrimaLuceLab session (PrimaLuceLink) on its own: the handshake's fallbacks, the exchange's reply handling, and
// the status, temperature and command reads with a unit that refuses, garbles, stays silent or answers late.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_primalucelab.h"
#include "fake_pty_write.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakePrimaLuceLab;
using alpacacore::test::require_alpaca_error;
namespace pll = alpacacore::vendor::primalucelab;
using pll::PrimaLuceAck;

std::shared_ptr<pll::PrimaLuceLink> open_link(FakePrimaLuceLab& fake) {
    auto link = pll::PrimaLuceLink::acquire({fake.slave_path()});
    REQUIRE(link);
    return link;
}

struct RegistryReset {
    ~RegistryReset() { pll::reset_primalucelab_link_registry_for_testing(); }
};

}  // namespace

// Falsified by: primalucelab_protocol_wrapper.cpp open() failing on a unit that refuses SN, SWVERS, LEDBLINKSTATUS
// or GET_MODEL_SUBMODEL (each is read for the Name, the firmware check or the calibration check only), connecting a
// unit that never answers MODNAME, giving up after one garbled MODNAME, or acquire() opening an empty port path.
TEST_CASE("PrimaLuceLab link - the handshake connects past optional reads and refuses a mute unit",
          "[primalucelab][link][unit]") {
    RegistryReset reset;
    SECTION("optional reads refused") {
        FakePrimaLuceLab fake;
        fake.refuse_key("SN");
        fake.refuse_key("SWVERS");
        fake.refuse_key("LEDBLINKSTATUS");
        auto link = open_link(fake);
        CHECK(link->info().serial.empty());
        CHECK(link->info().firmware.empty());
    }
    SECTION("a SESTO SENSO 3 that does not answer its submodel") {
        FakePrimaLuceLab fake;
        fake.set_modname("SESTOSENSO3");
        fake.drop_key("GET_MODEL_SUBMODEL");
        auto link = open_link(fake);
        CHECK(link->info().submodel.empty());
    }
    SECTION("a garbled MODNAME is asked again") {
        FakePrimaLuceLab fake;
        fake.garble_next_reply(8);
        fake.drop_next_reply();  // the first MODNAME is lost, the retry inside the exchange comes back garbled
        auto link = open_link(fake);
        CHECK(link->info().modname == "ESATTO2");
    }
    SECTION("a mute unit") {
        FakePrimaLuceLab fake;
        fake.set_silent(true);
        require_alpaca_error([&] { (void)pll::PrimaLuceLink::acquire({fake.slave_path()}); },
                             AlpacaError::NotConnected);
    }
    SECTION("no port") {
        require_alpaca_error([] { (void)pll::PrimaLuceLink::acquire({""}); }, AlpacaError::NotConnected);
    }
}

// Falsified by: primalucelab_protocol_wrapper.cpp get_locked() accepting a reply without the key asked for, losing
// the 12 V hint, or reading an "Error:" line as a value; exchange_or_silence_locked() reading a late reply to an
// earlier request as this one's, or accepting an over-long line.
TEST_CASE("PrimaLuceLab link - a get takes only its own answer", "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    auto link = open_link(fake);
    const std::int32_t max = link->focuser_max_position();
    REQUIRE(max > 0);

    fake.prepend_next_reply(R"({"res":{"get":{"SWVERS":{"SWAPP":"1.0"}}}})");  // a late answer to another get
    CHECK(link->focuser_max_position() == max);

    fake.prepend_next_reply(std::string(5000, 'x'));
    require_alpaca_error([&] { (void)link->focuser_max_position(); }, AlpacaError::DriverException);

    fake.refuse_key("CAL_MAXPOS", "12V_PowerSupply_Error");
    try {
        (void)link->focuser_max_position();
        FAIL("a refused get read as a value");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()).find("12 V supply") != std::string::npos);
    }
    fake.set_text_errors(true);
    require_alpaca_error([&] { (void)link->focuser_max_position(); }, AlpacaError::DriverException);
    CHECK(link->link_alive());
}

// Falsified by: primalucelab_protocol_wrapper.cpp get_pair() keeping the one-request mode after a reply without
// both keys, or not falling back to one key a request when the first two-key get goes unanswered;
// parse_motor_status() or rotator_status() reading a non-number as a position.
TEST_CASE("PrimaLuceLab link - status frames in one request or one a key", "[primalucelab][link][unit]") {
    RegistryReset reset;
    SECTION("combined, then a reply without the position") {
        FakePrimaLuceLab fake;
        fake.set_two_key_gets(true);
        auto link = open_link(fake);
        REQUIRE_NOTHROW(link->focuser_status());
        fake.refuse_key("ABS_POS_STEP");
        require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::DriverException);
    }
    SECTION("the first two-key get unanswered") {
        FakePrimaLuceLab fake;
        auto link = open_link(fake);
        fake.drop_next_reply(2);
        REQUIRE_NOTHROW(link->focuser_status());
        CHECK(fake.count("\"ABS_POS_STEP\":\"\",\"STATUS\"") == 2);
        REQUIRE_NOTHROW(link->focuser_status());
        CHECK(fake.count("\"ABS_POS_STEP\":\"\",\"STATUS\"") == 2);  // one key a request from now on
    }
    SECTION("positions that are not numbers") {
        FakePrimaLuceLab fake;
        fake.set_arco_enabled(true);
        auto link = open_link(fake);
        fake.override_value("ABS_POS_STEP", "\"x\"");
        fake.override_value("POSITION_DEG", "\"x\"");
        require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::DriverException);
        require_alpaca_error([&] { (void)link->rotator_status(); }, AlpacaError::DriverException);
    }
}

// Falsified by: primalucelab_protocol_wrapper.cpp focuser_temperature() or arco_serial() failing on a refused read
// instead of reporting none, or command() reading an "Error:" line or an answer without "done" as accepted.
TEST_CASE("PrimaLuceLab link - refused reads report none, commands report how they were answered",
          "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    fake.set_arco_enabled(true);
    auto link = open_link(fake);
    fake.refuse_key("NTC_T");
    fake.refuse_key("ARCO_SN");
    CHECK_FALSE(link->focuser_temperature().has_value());
    CHECK(link->arco_serial().empty());

    fake.next_command_not_done();
    CHECK(link->focuser_stop() == PrimaLuceAck::Unclear);  // answered, but neither "done" nor a refusal
    fake.refuse_key("MOT_STOP");
    fake.set_text_errors(true);
    CHECK(link->focuser_stop() == PrimaLuceAck::Refused);
}

// The ARCO answers MOVE_ABS {"DEG":d} with {"MOT2":{"DEG":"done"}}, one level short of the request (fork rig,
// 2026-12-12). That is its answer, not a late one to another request: read as late, every move and sync waited out
// the whole reply timeout and came back Silent (#3598). A real late answer to another command is still skipped.
// Falsified by: primalucelab_transport.cpp names_match() matching only along the request's own path, so the reply
// without the MOVE_ABS level reads as another request's (rotator_move() then Silent after kReplyTimeoutMs).
TEST_CASE("PrimaLuceLab link - the ARCO's move answer without the MOVE_ABS level is accepted at once",
          "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    fake.set_arco_enabled(true);
    auto link = open_link(fake);

    const auto t0 = std::chrono::steady_clock::now();
    CHECK(link->rotator_move(12.5) == PrimaLuceAck::Accepted);
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(500));  // half the 1000 ms reply timeout

    fake.prepend_next_reply(R"({"res":{"cmd":{"MOT1":{"GOTO":"done"}}}})");  // a late answer to a focuser move
    CHECK(link->rotator_move(-20.0) == PrimaLuceAck::Accepted);
    fake.prepend_next_reply(R"({"res":{"get":{"MOT2":{"ERROR":"busy"}}}})");  // a late refusal of a get
    CHECK(link->rotator_move(5.0) == PrimaLuceAck::Unclear);                  // not a refusal of the move
    CHECK(link->link_alive());
}

// Falsified by: primalucelab_protocol_wrapper.cpp exchange_or_silence_locked() treating a write the port refused
// with a non-loss errno as a lost link, or ensure_open_locked() letting a call through after the link was lost.
TEST_CASE("PrimaLuceLab link - a failed write, and every call after a loss", "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    auto link = open_link(fake);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // a short write is EINVAL, not a loss errno
    require_alpaca_error([&] { (void)link->focuser_max_position(); }, AlpacaError::DriverException);
    CHECK(link->link_alive());

    CHECK(link->lose_link_if([] { return true; }, "test"));
    CHECK(link->lose_link_if([] { return false; }, "again"));  // already lost
    CHECK_FALSE(link->link_alive());
    require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)link->focuser_stop(); }, AlpacaError::NotConnected);
}

// Falsified by: primalucelab_protocol_wrapper.cpp exchange_or_silence_locked() reading a hangup after the request
// went out as silence instead of a lost link.
TEST_CASE("PrimaLuceLab link - a hangup while the reply is awaited loses the link", "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    auto link = open_link(fake);
    fake.hang_up_on_next_request();
    require_alpaca_error([&] { (void)link->focuser_max_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(link->link_alive());
    CHECK_FALSE(link->link_fault().empty());
}

// Falsified by: primalucelab_transport.cpp release_lost_port() taking the I/O lock without std::try_to_lock (the node
// check waits for the exchange that holds it, and releases the port itself).
TEST_CASE("PrimaLuceLab link - a pull found while a command holds the port reads lost at once, released when free",
          "[primalucelab][link][unit][issue3481]") {
    using alpacacore::logging::LogLevel;
    RegistryReset reset;
    FakePrimaLuceLab fake;
    auto link = open_link(fake);
    const std::string node = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(node));
    alpacacore::test::Latch in_command;
    std::atomic<bool> hold{true};
    std::atomic<int> released_when_free{0};
    alpacacore::test::CaseLogSink sink(LogLevel::Trace, [&](LogLevel, std::string_view m) {
        // The exchange logs its request under the I/O lock before it touches the fd: the command waits there.
        if (m.rfind("Request: ", 0) == 0 && hold.exchange(false)) in_command.block();
        if (m.find("(port released when free)") != std::string_view::npos) ++released_when_free;
    });
    int code = 0;
    std::thread command([&] { code = alpacacore::test::worker_code_of([&] { (void)link->focuser_stop(); }); });
    REQUIRE(in_command.wait_entered());
    fake.unplug();
    // devpts removes the node once the last reference to the master is gone, which can lag the sever a little.
    CHECK(alpacacore::test::wait_until([&] { return !std::filesystem::exists(node); }, std::chrono::seconds(2)));
    bool alive = true;
    const auto took = alpacacore::test::timed([&] { alive = link->link_alive(); });
    const bool held_meanwhile = alpacacore::util::is_serial_port_in_use(node);
    in_command.release();
    command.join();

    CHECK_FALSE(alive);
    CHECK(took < std::chrono::seconds(1));  // the node check never waits on the exchange (decision 0016)
    CHECK(released_when_free.load() == 1);
    CHECK(held_meanwhile);  // the command held the I/O lock, so the node check left the port to it
    CHECK(code == AlpacaError::NotConnected);
    CHECK(link->link_fault() == alpacacore::util::serial_link_unplugged_text());  // the node check latched first
    CHECK_FALSE(link->link_alive());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
}

// Proves the catch's shape only: the loss is latched and the port released before the log line throws, so the stores
// in the catch body repeat what is already set (they serve a throw before the latch, which no test can cause).
// Falsified by: primalucelab_transport.cpp note_unplugged() catching only std::bad_alloc in place of catch (...) (a log
// sink that throws at the loss escapes the noexcept node check and ends the process).
TEST_CASE("PrimaLuceLab link - a log line that throws at an idle pull does not escape the node check",
          "[primalucelab][link][unit][issue3481]") {
    using alpacacore::logging::LogLevel;
    RegistryReset reset;
    FakePrimaLuceLab fake;
    auto link = open_link(fake);
    const std::string node = fake.slave_path();
    std::atomic<int> thrown{0};
    {
        alpacacore::test::CaseLogSink sink(LogLevel::Error, [&](LogLevel, std::string_view m) {
            if (m.find("Link lost") == std::string_view::npos) return;
            ++thrown;
            throw std::runtime_error("log sink failed");
        });
        fake.unplug();
        // devpts removes the node once the last reference to the master is gone, which can lag the sever a little.
        CHECK(alpacacore::test::wait_until([&] { return !link->link_alive(); }, std::chrono::seconds(2)));
    }
    CHECK(thrown.load() == 1);
    CHECK(link->link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));  // released before the log line threw
    require_alpaca_error([&] { (void)link->focuser_stop(); }, AlpacaError::NotConnected);
}

// Falsified by: primalucelab_protocol_wrapper.cpp acquire() holding registry_mutex() across the PrimaLuceLink open
// (a Connect on a second port waits for the first unit's handshake to end).
TEST_CASE("PrimaLuceLab link - a unit in its handshake does not hold up another port", "[primalucelab][link][unit]") {
    RegistryReset reset;
    alpacacore::test::ConnectHoldGate gate;
    FakePrimaLuceLab slow;
    FakePrimaLuceLab other;
    // The first MODNAME answer waits for the gate. The hold outlasts the wrapper's 400 ms first try
    // (kGetFirstTryMs), so the slow handshake asks again (exchange_get_locked) and stays in its attempts,
    // each with a 1500 ms read, while the gate holds. That keeps it busy well past the other port's open
    // below. The case checks only that the other port is not held up, not how the slow open ends (the
    // opener swallows its result).
    slow.hold_next_reply(std::chrono::milliseconds(1000));
    std::atomic<bool> slow_done{false};
    std::thread opener([&] {
        try {
            (void)pll::PrimaLuceLink::acquire({slow.slave_path()});
        } catch (...) {
        }
        slow_done.store(true);
    });
    const bool entered = gate.wait_entered(std::chrono::milliseconds(3000));
    CHECK(entered);
    auto link = pll::PrimaLuceLink::acquire({other.slave_path()});
    CHECK(link->link_alive());
    CHECK_FALSE(slow_done.load());  // the other port opened while the first was still held
    gate.release();
    opener.join();
}
