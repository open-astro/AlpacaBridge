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

// The iOptron iFR focuser half, and the serial session it shares with the rotator half, over FakeIoptronIfr
// (fake_ioptron_ifr.h). Cases 3 and 4 and the disconnected out-of-range probe of case 6 come from the
// contract sweep entry (contract_sweep.h, ifr_focuser).

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/rotator_driver.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_rotator_driver.h>
#include <alpacacore/version.h>
#include <fcntl.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "../src/vendors/ioptron/ioptron_ifr_session.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_ifr.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "foreign_driver_stubs.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakeIoptronIfr;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace ifr = alpacacore::vendor::ioptron;

thread_local alpacacore::test::Latch* ifr_link_loss_pause = nullptr;

// Past the 100 ms status cache, inside the 1 s move hold.
constexpr auto kPastTtl = std::chrono::milliseconds(150);

std::unique_ptr<alpacacore::FocuserDriver> connected_focuser(FakeIoptronIfr& fake, FakeTaskClock& clock,
                                                             const std::string& model = "ifr3") {
    auto driver = ifr::create_ifr_focuser(0, fake.slave_path(), model, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    return driver;
}

// The next read is a fresh :FI#.
void next_poll(FakeTaskClock& clock) { clock.advance(kPastTtl); }

// Installs @p fn as the write() or read() util::tty_write_all()/tty_read() call (serial_link.h) for one case, and
// puts the one before it back.
template <typename Fn>
class ScopedTtySyscall {
public:
    ScopedTtySyscall(std::atomic<Fn>& slot, Fn fn) : slot_(slot), previous_(slot.exchange(fn)) {}
    ~ScopedTtySyscall() { slot_.store(previous_); }
    ScopedTtySyscall(const ScopedTtySyscall&) = delete;
    ScopedTtySyscall& operator=(const ScopedTtySyscall&) = delete;

private:
    std::atomic<Fn>& slot_;
    Fn previous_;
};

// Every write() fails with EIO: the adapter is gone but its node is still there.
ssize_t eio_write(int /*fd*/, const void* /*data*/, std::size_t /*len*/) {
    errno = EIO;
    return -1;
}

// The first read() the exchange makes parks here until the case releases it; then every read() returns the '1' ack
// the unit had sent before the pull, so the exchange completes on bytes it already had.
std::atomic<alpacacore::test::Latch*> ifr_read_pause{nullptr};

ssize_t paused_ack_read(int /*fd*/, void* buf, std::size_t len) {
    if (auto* pause = ifr_read_pause.exchange(nullptr)) pause->block();
    if (len == 0) return 0;
    static_cast<char*>(buf)[0] = '1';
    return 1;
}

}  // namespace

extern "C" bool __real__ZNK10alpacacore6vendor7ioptron7IfrLink10link_aliveEv(const ifr::IfrLink*) noexcept;

extern "C" bool __wrap__ZNK10alpacacore6vendor7ioptron7IfrLink10link_aliveEv(const ifr::IfrLink* link) noexcept {
    const bool alive = __real__ZNK10alpacacore6vendor7ioptron7IfrLink10link_aliveEv(link);
    if (!alive && ifr_link_loss_pause != nullptr) {
        std::exchange(ifr_link_loss_pause, nullptr)->block();
    }
    return alive;
}

TEST_CASE("iOptron iFR session discards a loss from the link it replaced", "[ioptron][ifr][unit][link-lost]") {
    FakeTaskClock clock;
    FakeIoptronIfr original;
    FakeIoptronIfr replacement;
    ifr::detail::IfrSessionHolder session({original.slave_path()}, {}, clock);
    auto old_link = session.open();
    session.publish(old_link);
    auto new_link = ifr::IfrLink::acquire({replacement.slave_path()});
    REQUIRE(old_link->lose_link_if([] { return true; }, "original link gone"));

    alpacacore::test::Latch loss_read;
    std::jthread late_loss([&] {
        ifr_link_loss_pause = &loss_read;
        session.note_if_lost();
    });
    const bool paused = loss_read.wait_entered();
    session.close();
    session.publish(new_link);
    loss_read.release();
    late_loss.join();

    REQUIRE(paused);
    CHECK(session.alive());
    CHECK_FALSE(session.consume_link_lost_at().has_value());
    REQUIRE(new_link->lose_link_if([] { return true; }, "replacement link gone"));
    session.note_if_lost();
    CHECK(session.consume_link_lost_at() == clock.now());
}

TEST_CASE("iOptron iFR session - a cable pull while reading a frame or acknowledgement loses the link",
          "[ioptron][ifr][unit][link-lost]") {
    bool status = true;
    SECTION("reading the focuser status frame") {}
    SECTION("reading the halt acknowledgement") { status = false; }

    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    fake.set_silent(true);
    const std::string command = status ? ":FI#" : ":FQ#";
    const int before = fake.count(command);
    auto exchange = std::async(std::launch::async, [&] {
        if (status) {
            (void)link->focuser_status();
        } else {
            (void)link->focuser_halt();
        }
    });
    const bool command_received = alpacacore::test::wait_until([&] { return fake.count(command) > before; });
    fake.unplug();
    REQUIRE(command_received);
    require_alpaca_error([&] { exchange.get(); }, AlpacaError::NotConnected);
    CHECK_FALSE(link->link_alive());
    CHECK(link->link_fault().find("iFR serial link lost") != std::string::npos);
}

// Falsified by: reporting the second loss instead of retaining the reason that closed the link.
TEST_CASE("iOptron iFR session retains the first loss reason", "[ioptron][ifr][unit][link-lost]") {
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    CHECK_FALSE(link->lose_link_if([] { return false; }, "transient status error"));
    REQUIRE(link->link_alive());
    REQUIRE(link->lose_link_if([] { return true; }, "first status fault"));
    CHECK_FALSE(link->link_alive());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));

    bool checked_again = false;
    CHECK(link->lose_link_if(
        [&] {
            checked_again = true;
            return true;
        },
        "second status fault"));
    CHECK_FALSE(checked_again);
    CHECK(link->link_fault() == "first status fault");
    require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::NotConnected);
}

// Falsified by: treating an unplug during the optional firmware read as a missing firmware value.
TEST_CASE("iOptron iFR session fails to open if the cable is pulled during firmware read",
          "[ioptron][ifr][unit][link-lost]") {
    FakeIoptronIfr fake;
    fake.override_reply(":FW1#", "");
    std::string message;
    const std::string path = fake.slave_path();  // read here: unplug() below changes the fake while the thread runs
    auto connection = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { (void)ifr::IfrLink::acquire({path}); }, &message);
    });
    const bool waiting = alpacacore::test::wait_until([&] { return fake.count(":FW1#") == 1; });
    fake.unplug();
    const int code = connection.get();
    REQUIRE(waiting);
    CHECK(code == static_cast<int>(AlpacaError::NotConnected));
    CHECK(message.find("iFR serial link lost (errno ") != std::string::npos);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("iOptron iFR Focuser Driver - Defaults", "[ioptron][ifr][focuser][unit]") {
    auto driver = ifr::create_ifr_focuser(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "iOptron iFR 3\" Focuser");
    CHECK(driver->get_absolute() == true);
    CHECK(ifr::create_ifr_focuser(0, "/dev/ttyUSB0", "ifr2")->get_name() == "iOptron iFR 2\" Focuser");
    CHECK(ifr::create_ifr_focuser(0, "/dev/ttyUSB0", "ifr4")->get_name() == "iOptron iFR 4\" Focuser");
    // An unknown model reads as the 3", the default.
    CHECK(ifr::create_ifr_focuser(0, "/dev/ttyUSB0", "ifr9")->get_name() == "iOptron iFR 3\" Focuser");
}

TEST_CASE("iOptron iFR Focuser Driver - Device metadata", "[ioptron][ifr][focuser][unit]") {
    auto driver = ifr::create_ifr_focuser(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "iOptron iFR 3\" focuser-rotator, focuser");
    CHECK(driver->get_driver_info() == "AlpacaCore iOptron iFR Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "IOPTRON_IFR_FOCUSER_3");
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("iOptron iFR Focuser Driver - focuser capabilities require a connection", "[ioptron][ifr][focuser][unit]") {
    auto driver = ifr::create_ifr_focuser(0, "/dev/ttyUSB0");

    require_alpaca_error([&] { (void)driver->get_max_step(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_max_increment(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_step_size(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_temp_comp_available(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_temp_comp(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_temp_comp(false); }, AlpacaError::NotConnected);
}

TEST_CASE("iOptron iFR Focuser Driver - an empty firmware reply leaves the version unavailable",
          "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.override_reply(":FW1#", "#");
    auto driver = connected_focuser(fake, clock);

    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK(driver->get_position() == 1000);
}

// Falsified by: accepting a short firmware pair, substituting one axis's build for the other,
// or keeping the configured rotator name after the device reports an unlisted model.
TEST_CASE("iOptron iFR exposes separate firmware builds only for a complete reply",
          "[ioptron][ifr][focuser][rotator][unit]") {
    const bool complete = GENERATE(false, true);
    const bool unlisted = GENERATE(false, true);
    CAPTURE(complete, unlisted);
    FakeIoptronIfr fake;
    fake.set_model(unlisted ? 7 : 5);
    fake.override_reply(":FW1#", complete ? "260324250101#" : "26032425010#");
    FakeTaskClock clock;
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    CHECK(focuser->get_name() == "iOptron iFR 3\" Focuser");
    CHECK(rotator->get_name() == "iOptron iFR 3\" Rotator");
    CHECK_FALSE(focuser->get_device_firmware().has_value());
    CHECK_FALSE(rotator->get_device_firmware().has_value());

    std::vector<std::string> model_warnings;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("iFR reports an unlisted model code")) {
            model_warnings.emplace_back(message);
        }
    });
    focuser->set_connected(true);
    REQUIRE(focuser->get_connected());
    CHECK_FALSE(rotator->get_device_firmware().has_value());
    rotator->set_connected(true);
    REQUIRE(rotator->get_connected());
    CHECK(focuser->get_name() == (unlisted ? "iOptron Focuser" : "iOptron iFR 3\" Focuser"));
    CHECK(rotator->get_name() == (unlisted ? "iOptron Rotator" : "iOptron iFR 3\" Rotator"));
    if (unlisted) {
        REQUIRE(model_warnings.size() == 1);  // the two axes share the same handshake
        CHECK(model_warnings.front().starts_with("iFR reports an unlisted model code 7;"));
    } else {
        CHECK(model_warnings.empty());
    }
    if (complete) {
        CHECK(focuser->get_device_firmware() == std::optional<std::string>{"260324"});
        CHECK(rotator->get_device_firmware() == std::optional<std::string>{"250101"});
    } else {
        CHECK_FALSE(focuser->get_device_firmware().has_value());
        CHECK_FALSE(rotator->get_device_firmware().has_value());
    }
    CHECK(fake.count(":FW1#") == 1);

    rotator->set_connected(false);
    CHECK_FALSE(rotator->get_device_firmware().has_value());
    CHECK(focuser->get_device_firmware().has_value() == complete);
    focuser->set_connected(false);
}

TEST_CASE("iOptron iFR Focuser Driver - Connect keeps a healthy session and its pending move",
          "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_start_delay_polls(1 << 20);
    auto driver = connected_focuser(fake, clock);
    driver->move(4000);
    REQUIRE(driver->get_is_moving());
    const int handshakes = fake.count(":DeviceInfo#");

    driver->set_connected(true);
    CHECK(fake.count(":DeviceInfo#") == handshakes);
    CHECK(driver->get_is_moving());
    CHECK(driver->get_position() == 1000);

    driver->set_connected(false);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_is_moving());
    CHECK(driver->get_position() == 1000);
}

TEST_CASE("iOptron iFR Focuser Driver - Device specifics once connected", "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_focuser(fake, clock);

    CHECK(driver->get_max_step() == 62500);
    CHECK(driver->get_max_increment() == 62500);
    CHECK(driver->get_step_size() == Catch::Approx(0.4));
    CHECK(driver->get_temperature() == Catch::Approx(298.58 - 273.15).epsilon(1e-6));
    CHECK(driver->get_temp_comp_available() == false);
    CHECK(driver->get_temp_comp() == false);
    CHECK(driver->get_position() == 1000);
    CHECK(driver->get_device_firmware() == std::optional<std::string>("260324"));

    // DeviceState: the focuser base class builds it from the getters.
    const auto state = driver->get_device_state();
    bool has_position = false;
    for (const auto& s : state) has_position = has_position || s.name == "Position";
    CHECK(has_position);

    // The 4" travels 26 mm.
    FakeIoptronIfr four;
    FakeTaskClock clock4;
    four.set_rotator_size(40);
    auto big = connected_focuser(four, clock4, "ifr4");
    CHECK(big->get_max_step() == 65000);
    CHECK(big->get_name() == "iOptron iFR 4\" Focuser");
}

// ConformU moves below 0 and above MaxStep and expects the focuser at that limit (issue #2028).
TEST_CASE("iOptron iFR Focuser Driver - A move outside 0..MaxStep goes to that limit",
          "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_focuser_position(1000);
    auto driver = connected_focuser(fake, clock);

    driver->move(-1);
    CHECK(fake.count(":FM0000000#") == 1);  // the limit, not the request
    driver->move(62501);
    CHECK(fake.count(":FM0062500#") == 1);
    CHECK(fake.count(":FM") == 2);

    // A position is never refused: the connection check is the first thing a Move does.
    auto offline = ifr::create_ifr_focuser(0, "/dev/ttyUSB0");
    require_alpaca_error([&] { offline->move(62501); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { offline->move(100); }, AlpacaError::NotConnected);
}

TEST_CASE("iOptron iFR Focuser Driver - State machine", "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_focuser_polls(2);
    auto driver = connected_focuser(fake, clock);

    CHECK(driver->get_is_moving() == false);  // idle after connect

    driver->move(3000);
    CHECK(fake.count(":FM0003000#") == 1);
    // Moving on the first poll after the move, part of the way.
    CHECK(driver->get_is_moving() == true);
    next_poll(clock);
    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_position() == 3000);

    SECTION("the hold keeps IsMoving true until the motor starts") {
        fake.set_start_delay_polls(2);
        driver->move(4000);
        // The frame still reads stopped at 3000: the motor has not started, the hold answers.
        CHECK(driver->get_is_moving() == true);
        CHECK(driver->get_position() == 3000);
        next_poll(clock);  // the delay is over: running, and the frame is the truth from here
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);
        CHECK(driver->get_is_moving() == true);
        next_poll(clock);
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == 4000);
    }

    SECTION("the hold ends at its deadline when nothing ever moves") {
        fake.set_start_delay_polls(1 << 20);
        driver->move(4000);
        CHECK(driver->get_is_moving() == true);
        clock.advance(std::chrono::milliseconds(1100));
        CHECK(driver->get_is_moving() == false);
    }

    SECTION("a frame already at the requested target clears the hold") {
        fake.set_start_delay_polls(1 << 20);
        driver->move(4000);
        fake.set_focuser_position(4000);
        CHECK(driver->get_position() == 4000);
        CHECK_FALSE(driver->get_is_moving());
    }

    SECTION("Halt ends the hold and stops the motor") {
        fake.set_start_delay_polls(1 << 20);
        driver->move(4000);
        driver->halt();
        CHECK(fake.count(":FQ#") == 1);
        CHECK(driver->get_is_moving() == false);
    }

    SECTION("A motor that started can stop short before the startup hold would expire") {
        fake.set_focuser_limits(0, 3500);
        driver->move(4000);
        REQUIRE(driver->get_is_moving());
        next_poll(clock);
        CHECK_FALSE(driver->get_is_moving());
        CHECK(driver->get_position() == 3500);
    }
}

// Falsified by: warning for a matching model size or neglecting to warn for a mismatch.
TEST_CASE("iOptron iFR warns on both axes when the configured size differs from the hardware",
          "[ioptron][ifr][focuser][rotator][unit]") {
    const bool mismatch = GENERATE(false, true);
    CAPTURE(mismatch);
    FakeIoptronIfr fake;
    fake.set_rotator_size(mismatch ? 40 : 30);
    FakeTaskClock clock;
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    std::vector<std::string> warnings;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("iFR configured as the")) {
            warnings.emplace_back(message);
        }
    });
    focuser->set_connected(true);
    REQUIRE(focuser->get_connected());
    CHECK(warnings.size() == (mismatch ? 1 : 0));
    rotator->set_connected(true);
    REQUIRE(rotator->get_connected());
    CHECK(warnings.size() == (mismatch ? 2 : 0));
    for (const auto& warning : warnings) {
        CHECK(warning.find("check the Model setting") != std::string::npos);
    }
    rotator->set_connected(false);
    focuser->set_connected(false);
}

TEST_CASE("iOptron iFR Focuser Driver - Unsupported members", "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_focuser(fake, clock);

    // No temperature compensation in the hardware: a property it lacks, not a failure.
    require_alpaca_error([&] { driver->set_temp_comp(true); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_temp_comp(false); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->action("SetZero", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind(":FZ#", true); }, AlpacaError::MethodNotImplemented);
    CHECK(fake.count(":FZ#") == 0);
}

TEST_CASE("iOptron iFR Focuser Driver - a refused move", "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_focuser_polls(0);
    auto driver = connected_focuser(fake, clock);

    SECTION("to the current position is a Move that has nothing to do") {
        // The firmware answers '0' for the position it is already at (rig, 2026-11-03).
        driver->move(1000);
        CHECK(fake.count(":FM0001000#") == 1);
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == 1000);
    }

    SECTION("toward an end stop it already sits at is an error") {
        fake.set_focuser_limits(1000, 62892);
        require_alpaca_error([&] { driver->move(500); }, AlpacaError::DriverException);
        CHECK(driver->get_is_moving() == false);
        CHECK(driver->get_position() == 1000);
    }
}

TEST_CASE("iOptron iFR Focuser Driver - a unit that is not an iFR is refused", "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    fake.set_model(3);  // an iAFS2/3, which the iEAF driver serves
    auto driver = ifr::create_ifr_focuser(0, fake.slave_path());
    try {
        driver->set_connected(true);
        FAIL("Expected the connect to be refused");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::NotConnected);
        CHECK(std::string(e.what()).find("not an iOptron iFR") != std::string::npos);
    }
    CHECK(driver->get_connected() == false);
}

TEST_CASE("iOptron iFR destruction releases only the last serial session holder",
          "[ioptron][ifr][focuser][rotator][unit][ifr-destruction]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    focuser->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(fake.handshakes() == 1);
    SECTION("the rotator outlives the focuser") {
        focuser.reset();
        REQUIRE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
        CHECK(rotator->get_position() == Catch::Approx(35.0));
        rotator.reset();
    }
    SECTION("the focuser outlives the rotator") {
        rotator.reset();
        REQUIRE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
        CHECK(focuser->get_position() >= 0);
        focuser.reset();
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    auto replacement = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    replacement->set_connected(true);
    CHECK(fake.handshakes() == 2);
}

TEST_CASE("iOptron iFR - the focuser and the rotator share one session", "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);

    focuser->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(focuser->get_connected());
    REQUIRE(rotator->get_connected());
    CHECK(fake.handshakes() == 1);  // the rotator joined the open session

    // One device letting go leaves the other working on the same port.
    focuser->set_connected(false);
    CHECK(rotator->get_connected());
    CHECK(rotator->get_position() == Catch::Approx(35.0));

    // Once both have let go the port is closed: the next connect is a fresh session.
    rotator->set_connected(false);
    focuser->set_connected(true);
    CHECK(fake.handshakes() == 2);
    focuser->set_connected(false);
}

TEST_CASE("iOptron iFR - a pulled cable loses the link for both devices", "[ioptron][ifr][focuser][link-lost]") {
    const bool rotator_detects_loss = GENERATE(false, true);
    CAPTURE(rotator_detects_loss);
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    const int not_connected = static_cast<int>(AlpacaError::NotConnected);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)focuser->get_step_size(); }, &message) == not_connected);
    CHECK(message == "Focuser not connected");
    CHECK(alpacacore::test::error_code_of([&] { (void)rotator->get_step_size(); }, &message) == not_connected);
    CHECK(message == "Rotator not connected");

    focuser->set_connected(true);
    rotator->set_connected(true);
    CHECK(focuser->get_position() == 1000);
    CHECK(rotator->get_position() == Catch::Approx(35.0));

    fake.unplug();
    if (rotator_detects_loss) {
        require_alpaca_error([&] { rotator->move_absolute(90.0); }, AlpacaError::NotConnected);
    } else {
        require_alpaca_error([&] { focuser->move(2000); }, AlpacaError::NotConnected);
    }
    CHECK(focuser->get_connected() == false);
    CHECK(rotator->get_connected() == false);  // the same session
    CHECK_FALSE(focuser->get_link_fault().empty());
    CHECK(focuser->get_link_fault() == rotator->get_link_fault());
    // The other axis still holds its last frame within the cache TTL.
    require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)rotator->get_position(); }, AlpacaError::NotConnected);
    CHECK(alpacacore::test::error_code_of([&] { (void)focuser->get_step_size(); }, &message) == not_connected);
    CHECK(message == "iFR link lost; Connect again once the unit is back");
    CHECK(alpacacore::test::error_code_of([&] { (void)rotator->get_step_size(); }, &message) == not_connected);
    CHECK(message == "iFR link lost; Connect again once the unit is back");
    CHECK(focuser->get_device_state().empty());
    CHECK_FALSE(focuser->get_device_firmware().has_value());
    CHECK_FALSE(rotator->get_device_firmware().has_value());

    // A Disconnect drops the kept reason (decision 0009 rule 5).
    focuser->set_connected(false);
    CHECK(focuser->get_link_fault().empty());
}

// Issue #3481: an idle iFR kept Connected true on both devices until the next command.
// Falsified by: AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp:316 delete the
// link_.note_unplugged() branch from Impl::link_alive() (Connected stays true for the whole wait).
TEST_CASE("iOptron iFR - an idle pull reads Connected false for both devices before any command",
          "[ioptron][ifr][focuser][link-lost][issue3481]") {
    const bool rotator_reads_first = GENERATE(false, true);
    CAPTURE(rotator_reads_first);
    FakeTaskClock clock;
    FakeIoptronIfr fake;
    FakeIoptronIfr replugged;
    alpacacore::test::ReplugPort port(fake);
    auto focuser = ifr::create_ifr_focuser(0, port.path.string(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, port.path.string(), "ifr3", clock);
    focuser->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(focuser->get_connected());
    REQUIRE(rotator->get_connected());
    const std::string old_pts = fake.slave_path();  // the session opens the canonical node behind the link
    REQUIRE(alpacacore::util::is_serial_port_in_use(old_pts));

    // Nothing is on the wire: only the node goes. The kernel removes /dev/pts/N once the last master reference is
    // gone, so the first Connected read waits for it (bounded); without the node check it stays true throughout.
    fake.unplug();
    alpacacore::AlpacaDriver& first = rotator_reads_first ? static_cast<alpacacore::AlpacaDriver&>(*rotator) : *focuser;
    alpacacore::AlpacaDriver& second =
        rotator_reads_first ? static_cast<alpacacore::AlpacaDriver&>(*focuser) : *rotator;
    REQUIRE(alpacacore::test::wait_until([&] { return !first.get_connected(); }, std::chrono::seconds(2)));
    CHECK_FALSE(second.get_connected());  // the same session, already latched
    CHECK(alpacacore::test::wait_until([&] { return !alpacacore::util::is_serial_port_in_use(old_pts); }));
    CHECK(focuser->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK(rotator->get_link_fault() == focuser->get_link_fault());
    // A Connected read stamps nothing (decision 0016 rule 3); the first operation that finds the loss does.
    CHECK_FALSE(ifr::consume_ifr_focuser_link_lost_at_for_testing(*focuser).has_value());
    CHECK(focuser->get_device_state().empty());
    CHECK(rotator->get_device_state().empty());
    require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { focuser->move(2000); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)focuser->get_step_size(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)rotator->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rotator->move_absolute(90.0); }, AlpacaError::NotConnected);
    CHECK(ifr::consume_ifr_focuser_link_lost_at_for_testing(*focuser) == clock.now());

    // Only a client Connect reopens it, with no Disconnect first; the rotator joins the new session.
    port.replug(replugged);
    CHECK_FALSE(focuser->get_connected());
    focuser->set_connected(true);
    REQUIRE(focuser->get_connected());
    CHECK(focuser->get_link_fault().empty());
    CHECK_FALSE(rotator->get_connected());
    rotator->set_connected(true);
    REQUIRE(rotator->get_connected());
    CHECK(replugged.handshakes() == 1);
    CHECK(focuser->get_position() == 1000);
    REQUIRE_NOTHROW(focuser->set_connected(false));
    REQUIRE_NOTHROW(rotator->set_connected(false));
    ifr::reset_ifr_link_registry_for_testing();
}

// Issue #3481: a node check that finds the pull while an exchange holds the I/O lock never waits for it. The exchange
// here has its ack byte and completes; the port is released by the next liveness read that finds the lock free.
// Falsified by: AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp:319 delete the
// release_unplugged_port() call from Impl::link_alive() (the port stays claimed after the exchange ends).
TEST_CASE("iOptron iFR session - a pull found while an exchange holds the port releases it once the exchange ends",
          "[ioptron][ifr][unit][link-lost][issue3481]") {
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    const std::string pts = fake.slave_path();
    std::mutex errors_mutex;
    std::vector<std::string> errors;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 const std::lock_guard<std::mutex> lock(errors_mutex);
                                                 errors.emplace_back(message);
                                             });
    alpacacore::test::Latch read_pause;
    ifr_read_pause.store(&read_pause);
    const ScopedTtySyscall<alpacacore::util::TtyReadFn> seam(alpacacore::util::tty_read_syscall_for_testing(),
                                                             &paused_ack_read);
    // The :FQ# ack is on the wire, so poll() wakes the exchange at once; its read() parks with the I/O lock held.
    auto halt = std::async(std::launch::async, [&] { return link->focuser_halt(); });
    REQUIRE(read_pause.wait_entered());
    fake.unplug();
    // The kernel removes /dev/pts/N once the master is closed; the first read after that latches the loss.
    REQUIRE(alpacacore::test::wait_until([&] { return !link->link_alive(); }, std::chrono::seconds(2)));
    CHECK(alpacacore::util::is_serial_port_in_use(pts));  // the exchange holds the I/O lock: the release is owed
    CHECK_FALSE(link->link_alive());                      // still held: this read neither waits nor releases
    CHECK(alpacacore::util::is_serial_port_in_use(pts));

    read_pause.release();
    CHECK(halt.get() == ifr::IfrAck::Accepted);           // the byte it had read completes the exchange
    CHECK(alpacacore::util::is_serial_port_in_use(pts));  // nothing on the exchange's path released the port
    CHECK_FALSE(link->link_alive());                      // the I/O lock is free now: this read releases it
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(link->link_fault() == alpacacore::util::serial_link_unplugged_text());
    {
        const std::lock_guard<std::mutex> lock(errors_mutex);
        CHECK(errors == std::vector<std::string>{"iFR link lost: " + alpacacore::util::serial_link_unplugged_text() +
                                                 " (port released when free)"});
    }
    require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::NotConnected);
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

// Issue #3481: the node check's loss handler is noexcept. When its log throws, the link still reads lost and the
// release it did not reach is taken by the next liveness read.
// Falsified by: AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp:432 narrow the catch (...) in
// lose_unplugged_link() to catch (const AlpacaException&) (the log's throw ends the run).
TEST_CASE("iOptron iFR session - a pull whose loss log throws reads lost and releases the port on the next read",
          "[ioptron][ifr][unit][link-lost][issue3481]") {
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    const std::string pts = fake.slave_path();
    std::atomic<bool> thrown{false};
    {
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Error, [&](alpacacore::logging::LogLevel, std::string_view message) {
                if (message.rfind("iFR link lost on ", 0) == 0 && !thrown.exchange(true)) {
                    throw std::runtime_error("log sink failed");
                }
            });
        fake.unplug();
        REQUIRE(alpacacore::test::wait_until([&] { return !link->link_alive(); }, std::chrono::seconds(2)));
    }
    CHECK(thrown.load());
    CHECK(alpacacore::util::is_serial_port_in_use(pts));  // the throw came before the release
    CHECK_FALSE(link->link_alive());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(link->link_fault() == alpacacore::util::serial_link_unplugged_text());
    require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::NotConnected);
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

// Issue #3481: the node check that latches an idle pull finds the I/O lock free and releases the port in that same
// read; no second read is needed.
// Falsified by: AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp:360 delete the close_locked() call
// from lose_unplugged_link() (the port stays claimed until the next liveness read).
TEST_CASE("iOptron iFR session - the node check that finds an idle pull releases the port in the same read",
          "[ioptron][ifr][unit][link-lost][issue3481]") {
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    const std::string pts = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(pts));

    fake.unplug();
    // The loop ends on the read that latched the loss: no other read has run since.
    REQUIRE(alpacacore::test::wait_until([&] { return !link->link_alive(); }, std::chrono::seconds(2)));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(link->link_fault() == alpacacore::util::serial_link_unplugged_text());
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

// Issue #3481: a release the node check owed because an exchange held the I/O lock is also taken by the next holder
// of that lock: a command, which then fails with NotConnected, or a stale-fault check, which reports the loss.
// Falsified by: AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp:323 delete the close_locked() call
// from ensure_open_locked() (the command fails but the port stays claimed), and :261 the same in lose_link_if().
TEST_CASE("iOptron iFR session - the next command or stale-fault check takes a release an exchange held off",
          "[ioptron][ifr][unit][link-lost][issue3481]") {
    const bool by_command = GENERATE(false, true);
    CAPTURE(by_command);
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    const std::string pts = fake.slave_path();
    {
        alpacacore::test::Latch read_pause;
        ifr_read_pause.store(&read_pause);
        const ScopedTtySyscall<alpacacore::util::TtyReadFn> seam(alpacacore::util::tty_read_syscall_for_testing(),
                                                                 &paused_ack_read);
        auto halt = std::async(std::launch::async, [&] { return link->focuser_halt(); });
        REQUIRE(read_pause.wait_entered());
        fake.unplug();
        REQUIRE(alpacacore::test::wait_until([&] { return !link->link_alive(); }, std::chrono::seconds(2)));
        read_pause.release();
        CHECK(halt.get() == ifr::IfrAck::Accepted);
    }
    REQUIRE(alpacacore::util::is_serial_port_in_use(pts));  // owed: nothing on the exchange's path released it

    if (by_command) {
        require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::NotConnected);
    } else {
        bool checked = false;
        CHECK(link->lose_link_if(
            [&] {
                checked = true;
                return true;
            },
            "status fault"));
        CHECK_FALSE(checked);  // already lost: the check is not asked again
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(link->link_fault() == alpacacore::util::serial_link_unplugged_text());
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

// Issue #3481, decision 0009 rule 5: the node check finds the pull while a command holds the I/O lock, before its
// write. The write then meets the dead fd; the loss was already latched, so the node check's reason and its one log
// line stand, and the exchange only releases the port and fails with NotConnected.
// Falsified by: AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp:337 latch_lost() latching again when
// lost_ is already set (the fault becomes "iFR serial link lost (errno 5)" and the loss is logged twice).
TEST_CASE("iOptron iFR session - a command that meets a pull the node check latched keeps the node check's reason",
          "[ioptron][ifr][unit][link-lost][issue3481]") {
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    const std::string pts = fake.slave_path();
    std::mutex errors_mutex;
    std::vector<std::string> errors;
    alpacacore::test::Latch command;
    std::atomic<bool> held{false};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                                 // Before the write: hold the command inside the I/O lock.
                                                 if (message.starts_with("iFR command (ack): ") && !held.exchange(true))
                                                     command.block();
                                                 if (level == alpacacore::logging::LogLevel::Error) {
                                                     const std::lock_guard<std::mutex> lock(errors_mutex);
                                                     errors.emplace_back(message);
                                                 }
                                             });
    auto halt = std::async(std::launch::async,
                           [&] { return alpacacore::test::error_code_of([&] { (void)link->focuser_halt(); }); });
    REQUIRE(command.wait_entered());
    fake.unplug();
    REQUIRE(alpacacore::test::wait_until([&] { return !link->link_alive(); }, std::chrono::seconds(2)));
    CHECK(alpacacore::util::is_serial_port_in_use(pts));  // the command holds the I/O lock: the release is owed
    command.release();

    CHECK(halt.get() == static_cast<int>(AlpacaError::NotConnected));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(pts));
    CHECK(link->link_fault() == alpacacore::util::serial_link_unplugged_text());
    {
        const std::lock_guard<std::mutex> lock(errors_mutex);
        CHECK(errors == std::vector<std::string>{"iFR link lost: " + alpacacore::util::serial_link_unplugged_text() +
                                                 " (port released when free)"});
    }
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

// Decision 0009 rule 2: a write that fails with EIO while the device node is still there (the adapter is going and
// udev has not removed its node yet) is a loss the exchange finds, not the node check. Each command rethrows it as
// NotConnected, and both devices read Connected false.
// Falsified by: AlpacaCore/src/vendors/ioptron/ioptron_ifr_rotator_driver.cpp:177 delete the throw; in the
// set_reverse() catch (...) (the Reverse whose write failed reads as done).
TEST_CASE("iOptron iFR - a command whose write fails with EIO before the node goes loses the link for both devices",
          "[ioptron][ifr][link-lost]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    focuser->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(focuser->get_connected());
    REQUIRE(rotator->get_connected());

    std::function<void()> command;
    SECTION("focuser Halt") {
        command = [&] { focuser->halt(); };
    }
    SECTION("rotator Reverse") {
        command = [&] { rotator->set_reverse(true); };
    }
    SECTION("rotator MoveAbsolute") {
        command = [&] { rotator->move_absolute(90.0); };
    }
    SECTION("rotator Halt") {
        command = [&] { rotator->halt(); };
    }
    {
        const ScopedTtySyscall<alpacacore::util::TtyWriteFn> seam(alpacacore::util::tty_write_syscall_for_testing(),
                                                                  &eio_write);
        require_alpaca_error(command, AlpacaError::NotConnected);
    }
    CHECK(std::filesystem::exists(fake.slave_path()));  // the node is still there: the exchange found the loss
    CHECK_FALSE(focuser->get_connected());
    CHECK_FALSE(rotator->get_connected());
    CHECK(focuser->get_link_fault() == "iFR serial link lost (errno " + std::to_string(EIO) + ")");
    CHECK(rotator->get_link_fault() == focuser->get_link_fault());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));

    focuser->set_connected(true);  // the unit answers again: a Connect opens a fresh session
    REQUIRE(focuser->get_connected());
    CHECK(fake.handshakes() == 2);
    REQUIRE_NOTHROW(focuser->set_connected(false));
    REQUIRE_NOTHROW(rotator->set_connected(false));
    ifr::reset_ifr_link_registry_for_testing();
}

// Issue #2262: EBADF on the unit's own fd is a lost link for both devices, as on every serial vendor (the shared
// util::SerialLink verdict). Before #2262 the session's classifier listed EIO, ENXIO and ENODEV only: the write
// failed with DriverException "iFR write failed" and both devices kept reading Connected over a dead fd.
TEST_CASE("iOptron iFR - EBADF on a command write loses the link for both devices",
          "[ioptron][ifr][focuser][link-lost][issue2262]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    focuser->set_connected(true);
    rotator->set_connected(true);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);  // one session, one fd
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&] { focuser->move(2000); }, AlpacaError::NotConnected);
    CHECK_FALSE(focuser->get_connected());
    CHECK_FALSE(rotator->get_connected());
    CHECK(focuser->get_link_fault() == "iFR serial link lost (errno 9)");
    CHECK(rotator->get_link_fault() == focuser->get_link_fault());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    focuser->set_connected(false);
    CHECK(focuser->get_link_fault().empty());  // decision 0009 rule 5
}

TEST_CASE("iOptron iFR - a unit that stops answering faults, then loses the link for both devices",
          "[ioptron][ifr][focuser][link-lost]") {
    const bool discover_stale_fault_on_write = GENERATE(false, true);
    CAPTURE(discover_stale_fault_on_write);
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto focuser = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    focuser->set_connected(true);
    rotator->set_connected(true);

    // The USB node stays up; the firmware stops replying. Decision 0009 rule 1: three failed reads latch the
    // fault, Connected stays true, and get_link_fault() is the fault's text.
    fake.set_silent(!discover_stale_fault_on_write);
    for (int i = 0; i < 3; ++i) {
        if (discover_stale_fault_on_write) {
            fake.override_reply(":FI#", "garbage#");
        }
        next_poll(clock);
        require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::DriverException);
    }
    CHECK(focuser->get_connected());
    CHECK(rotator->get_connected());
    const auto fault = focuser->get_link_fault();
    REQUIRE_FALSE(fault.empty());
    // A latched fault refuses a write as it refuses the read (a silent ack must not read as a move made).
    require_alpaca_error([&] { focuser->move(2000); }, AlpacaError::DriverException);

    // Rule 2: a fault that has stood past the staleness bound loses the link, for both devices of the unit.
    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    if (discover_stale_fault_on_write) {
        require_alpaca_error([&] { focuser->move(2000); }, AlpacaError::NotConnected);
    } else {
        require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::NotConnected);
    }
    CHECK_FALSE(focuser->get_connected());
    CHECK_FALSE(rotator->get_connected());
    CHECK(focuser->get_link_fault() ==
          "iOptron iFR focuser gave no good status reply for 30 s (" + fault + "); Connect again when it answers");
    CHECK(focuser->get_link_fault() == rotator->get_link_fault());  // rule 5: the one kept text

    // Rule 4: only Connect relinks, with a fresh handshake, once the unit answers again.
    fake.set_silent(false);
    focuser->set_connected(true);
    CHECK(focuser->get_connected());
    CHECK(focuser->get_link_fault().empty());
    CHECK(fake.handshakes() == 2);
    focuser->set_connected(false);
    rotator->set_connected(false);
}

// Falsified by: either iFR driver losing a queued Disconnect, deferring an immediate Disconnect, or logging an
// idle Disconnect as a transition.
TEST_CASE("iOptron iFR - both device types honor a Disconnect while an asynchronous Connect is held",
          "[ioptron][ifr][unit]") {
    enum class Request { SyncWhileDown, SyncWhileConnected, AsyncWhileConnected };
    const auto request = GENERATE(Request::SyncWhileDown, Request::SyncWhileConnected, Request::AsyncWhileConnected);
    const bool rotator = GENERATE(false, true);
    const bool initially_connected = request != Request::SyncWhileDown;
    const bool asynchronous = request == Request::AsyncWhileConnected;
    CAPTURE(rotator, initially_connected, asynchronous);
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::AlpacaDriver> driver;
    if (rotator) {
        driver = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    } else {
        driver = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    }
    if (initially_connected) {
        driver->set_connected(true);
    }
    alpacacore::test::Latch held;
    std::atomic<int> disconnects{0};
    const std::string_view message = rotator ? "iFR rotator disconnected" : "iFR focuser disconnected";
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view entry) {
                                                 if (entry == "run_connection_task: entry connect=true") {
                                                     held.block();
                                                 }
                                                 if (entry == message) {
                                                     ++disconnects;
                                                 }
                                             });
    driver->connect();
    REQUIRE(held.wait_entered());
    if (asynchronous) {
        driver->disconnect();
        CHECK(driver->get_connected());
    } else {
        driver->set_connected(false);
        CHECK_FALSE(driver->get_connected());
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    }
    held.release();
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    CHECK(fake.handshakes() == (initially_connected ? 1 : 0));
    CHECK(disconnects.load() == (initially_connected ? 1 : 0));

    driver->set_connected(false);
    CHECK(disconnects.load() == (initially_connected ? 1 : 0));
}

// Falsified by: either iFR axis reporting Connected or firmware after teardown starts but before it drops its session.
TEST_CASE("iOptron iFR - Disconnect hides Connected and firmware before releasing the session",
          "[ioptron][ifr][link-health]") {
    const bool rotator = GENERATE(false, true);
    CAPTURE(rotator);
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto focuser = rotator ? nullptr : ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto rotation = rotator ? ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock) : nullptr;
    alpacacore::AlpacaDriver& driver = rotator ? static_cast<alpacacore::AlpacaDriver&>(*rotation) : *focuser;
    driver.set_connected(true);
    REQUIRE(driver.get_connected());
    REQUIRE(driver.get_device_firmware() == std::optional<std::string>{"260324"});

    // The cache logs a malformed reply with its refill lock held and the session still alive.
    fake.override_reply(rotator ? ":RI#" : ":FI#", "garbage#");
    alpacacore::test::Latch refill;
    const std::string_view warning =
        rotator ? "iOptron iFR rotator status read failed:" : "iOptron iFR focuser status read failed:";
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with(warning)) refill.block();
    });
    auto read = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] {
            if (rotator) {
                (void)rotation->get_position();
            } else {
                (void)focuser->get_position();
            }
        });
    });
    REQUIRE(refill.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { driver.set_connected(false); });
    // Each property can reveal the start of teardown if the other property is broken.
    CHECK(alpacacore::test::wait_until(
        [&] { return !driver.get_connected() || !driver.get_device_firmware().has_value(); }, std::chrono::seconds(1)));
    CHECK(disconnect.wait_for(std::chrono::seconds(0)) == std::future_status::timeout);
    CHECK_FALSE(driver.get_connected());
    CHECK_FALSE(driver.get_device_firmware().has_value());
    refill.release();
    CHECK(read.get() == static_cast<int>(AlpacaError::DriverException));
    disconnect.get();
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: either iFR driver carrying its previous command's motion hold into a fresh session.
TEST_CASE("iOptron iFR - reconnect drops the previous motion hold for either axis", "[ioptron][ifr][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;

    SECTION("Focuser") {
        auto driver = connected_focuser(fake, clock);
        fake.set_start_delay_polls(20);
        driver->move(2000);
        REQUIRE(driver->get_is_moving());
        driver->set_connected(false);
        fake.set_focuser_position(1100);
        driver->set_connected(true);
        CHECK_FALSE(driver->get_is_moving());
        CHECK(driver->get_position() == 1100);
    }
    SECTION("Rotator") {
        auto driver = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
        driver->set_connected(true);
        driver->move_absolute(90.0);
        driver->set_connected(false);  // keep the hold armed by disconnecting before any motion-status read
        fake.set_rotator_mechanical(35.0);
        driver->set_connected(true);
        CHECK_FALSE(driver->get_is_moving());
        CHECK(driver->get_position() == Catch::Approx(35.0));
    }
    CHECK(fake.handshakes() == 2);
}

// Falsified by: either iFR driver keeping its cached communications fault after Disconnect.
TEST_CASE("iOptron iFR - Disconnect clears only the fault of the device being disconnected",
          "[ioptron][ifr][unit][link-lost]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto focuser = connected_focuser(fake, clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    rotator->set_connected(true);

    for (int i = 0; i < 3; ++i) {
        next_poll(clock);
        fake.override_reply(":FI#", "garbage#");
        require_alpaca_error([&] { (void)focuser->get_position(); }, AlpacaError::DriverException);
        fake.override_reply(":RI#", "garbage#");
        require_alpaca_error([&] { (void)rotator->get_position(); }, AlpacaError::DriverException);
    }
    REQUIRE_FALSE(focuser->get_link_fault().empty());
    const auto rotator_fault = rotator->get_link_fault();
    REQUIRE_FALSE(rotator_fault.empty());

    focuser->set_connected(false);
    CHECK(focuser->get_link_fault().empty());
    CHECK(rotator->get_connected());
    CHECK(rotator->get_link_fault() == rotator_fault);
    rotator->set_connected(false);
    CHECK(rotator->get_link_fault().empty());
}

// #2204: an unknown unit keeps the configured travel and reads under a generic name.
// Falsified by: ioptron_ifr_protocol_wrapper.cpp IfrLink open refusing a code is_ifr_model() omits.
TEST_CASE("iOptron iFR Focuser Driver - an unknown model code connects with the configured travel (#2204)",
          "[ioptron][ifr][focuser][unit]") {
    FakeIoptronIfr fake;
    fake.set_model(7);
    auto driver = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr4");
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "iOptron Focuser");
    CHECK(driver->get_max_step() == 65000);
    driver->set_connected(false);
}

// Falsified by: ioptron_ifr_protocol_wrapper.cpp ifr_refuses_model() returning false for a unit with no rotator.
TEST_CASE("iOptron iFR Focuser Driver - a unit with no rotator or another product is refused (#2204)",
          "[ioptron][ifr][focuser][unit]") {
    const int code = GENERATE(2, 3, 4, 98, 99);
    FakeIoptronIfr fake;
    fake.set_model(code);
    auto driver = ifr::create_ifr_focuser(0, fake.slave_path());
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK(driver->get_connected() == false);
}

// The "ifr" catalog descriptors (ioptron_fields.h, ioptron_catalog.cpp): construction is hardware-free.
TEST_CASE("iOptron iFR catalog - an unknown connection type and a negative ifrIndex are refused",
          "[ioptron][ifr][catalog][unit]") {
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    const alpacacore::catalog::DeviceKey key{"ifr", alpacacore::DeviceType::Focuser};
    alpacacore::catalog::DeviceConfig usb;
    usb.set("connectionType", std::string("usb"));
    CHECK(catalog.normalize(key, usb, alpacacore::catalog::Source::Api).rejection ==
          std::optional<std::string>("Invalid connection type. Use 'auto' or 'serial'."));
    alpacacore::catalog::DeviceConfig negative;
    negative.set("connectionType", std::string("auto"));
    negative.set("ifrIndex", std::int64_t{-1});
    CHECK(catalog.normalize(key, negative, alpacacore::catalog::Source::Api).rejection ==
          std::optional<std::string>("ifrIndex must be >= 0."));
}

TEST_CASE("iOptron iFR catalog - auto builds the focuser by index and serial builds the rotator on its port",
          "[ioptron][ifr][catalog][unit]") {
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    alpacacore::catalog::register_builtin_factories(catalog);
    alpacacore::catalog::DeviceConfig by_index;
    by_index.set("connectionType", std::string("auto"));
    by_index.set("model", std::string("ifr2"));
    auto focuser = catalog.create({"ifr", alpacacore::DeviceType::Focuser}, by_index, 4);
    REQUIRE(focuser != nullptr);
    CHECK(focuser->get_name() == "iOptron iFR 2\" Focuser");
    CHECK_FALSE(focuser->get_connected());  // the scan waits for the connect (#659)

    alpacacore::catalog::DeviceConfig serial;
    serial.set("connectionType", std::string("serial"));
    serial.set("portPath", std::string("/dev/ttyUSB7"));
    auto rotator = catalog.create({"ifr", alpacacore::DeviceType::Rotator}, serial, 5);
    REQUIRE(rotator != nullptr);
    CHECK(rotator->get_device_type() == alpacacore::DeviceType::Rotator);
    CHECK(rotator->get_device_number() == 5);
}

// --- Auto-detect scan over a fake /dev tree (enumerate_ifr_ports(roots)) ---

TEST_CASE("iOptron iFR scan - finds units by by-id name and raw node and counts a session's port without a probe",
          "[ioptron][ifr][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    FakeIoptronIfr by_id_unit;
    FakeIoptronIfr raw_unit;
    FakeIoptronIfr focuser_only;  // model 4: an iAFS without the rotator half, refused
    focuser_only.set_model(4);
    FakeIoptronIfr session;  // an open iFR session holds it: counted, never probed
    FakeIoptronIfr held;     // another device's link: never opened
    FakeIoptronIfr other;    // an FTDI adapter: never opened
    const char* by_id = "usb-Prolific_Technology_Inc._ATEN_Serial_Bridge_ABC-if00-port0";
    tree.add_linked_port("ttyUSB4", by_id_unit.slave_path(), "067b", "Prolific Technology Inc.", "ATEN Serial Bridge",
                         by_id);
    tree.add_linked_port("ttyUSB1", raw_unit.slave_path(), "067b", "Prolific Technology Inc.", "ATEN Serial Bridge");
    tree.add_linked_port("ttyUSB2", focuser_only.slave_path(), "067b", "Prolific Technology Inc.",
                         "ATEN Serial Bridge");
    tree.add_linked_port("ttyUSB3", session.slave_path(), "067b", "Prolific Technology Inc.", "ATEN Serial Bridge");
    tree.add_linked_port("ttyUSB5", held.slave_path(), "067b", "Prolific Technology Inc.", "ATEN Serial Bridge");
    tree.add_linked_port("ttyUSB0", other.slave_path(), "0403", "FTDI", "FT232R USB UART",
                         "usb-FTDI_FT232R_UART_A1-if00-port0");  // a by-id name no Prolific token matches
    tree.add_port("ttyUSB7", "067b", "Prolific Technology Inc.", "ATEN Serial Bridge",
                  "usb-Prolific_Technology_Inc._ATEN_Serial_Bridge_F-if00-port0");  // a plain file: open fails

    auto link = ifr::IfrLink::acquire({session.slave_path()});
    REQUIRE(session.handshakes() == 1);
    auto other_claim = alpacacore::util::SerialPortClaim::acquire(
        held.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other device");
    REQUIRE(other_claim.held());

    const auto ports = ifr::enumerate_ifr_ports(tree.roots());

    const auto canonical = [](const std::string& path) { return std::filesystem::canonical(path).string(); };
    REQUIRE(ports.size() == 3);
    CHECK(ports[0].port_path == canonical(by_id_unit.slave_path()));
    CHECK(ports[0].device_id == by_id);
    CHECK(ports[0].info.model == 5);
    CHECK(ports[1].port_path == canonical(raw_unit.slave_path()));
    CHECK(ports[1].device_id.empty());
    CHECK(ports[2].port_path == canonical(session.slave_path()));
    CHECK(ports[2].info.model == 0);  // counted without a probe
    CHECK(session.handshakes() == 1);
    CHECK(focuser_only.handshakes() >= 1);
    CHECK(held.commands().empty());
    CHECK(other.commands().empty());
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

TEST_CASE("iOptron iFR scan - resolve by index picks the port and refuses an index or a tree with none",
          "[ioptron][ifr][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    FakeIoptronIfr unit;
    tree.add_linked_port("ttyUSB0", unit.slave_path(), "067b", "Prolific Technology Inc.", "ATEN Serial Bridge");

    CHECK(ifr::resolve_ifr_by_index(0, tree.roots()).serial_port ==
          std::filesystem::canonical(unit.slave_path()).string());
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)ifr::resolve_ifr_by_index(1, tree.roots()); }, &message) ==
          static_cast<int>(AlpacaError::InvalidValue));
    CHECK(message == "iFR index 1 out of range (detected 1)");
    alpacacore::test::FakeUsbSerialTree empty;
    CHECK(alpacacore::test::error_code_of([&] { (void)ifr::resolve_ifr_by_index(0, empty.roots()); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message == alpacacore::util::serial_auto_detect_failed_message("iOptron iFR"));
}

// Falsified by: dropping high raw ports or probing a node without a USB descriptor.
TEST_CASE("iOptron iFR scan requires raw descriptors on ttyUSB10 and ttyACM0", "[ioptron][ifr][unit][fake]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    FakeIoptronIfr acm;
    FakeIoptronIfr usb;
    FakeIoptronIfr missing_descriptor;
    tree.add_linked_port("ttyACM0", acm.slave_path(), "067b", "Prolific", "USB-Serial");
    tree.add_linked_port("ttyUSB10", usb.slave_path(), "067b", "Prolific", "USB-Serial");
    std::filesystem::create_symlink(missing_descriptor.slave_path(), tree.dev() / "ttyUSB0");

    const auto ports = ifr::enumerate_ifr_ports(tree.roots());
    REQUIRE(ports.size() == 2);
    CHECK(ports.front().port_path == std::filesystem::canonical(usb.slave_path()).string());
    CHECK(ports.back().port_path == std::filesystem::canonical(acm.slave_path()).string());
    CHECK(acm.handshakes() == 1);
    CHECK(usb.handshakes() == 1);
    CHECK(missing_descriptor.commands().empty());
}

// Falsified by: storing probe results in a fixed-size vector instead of one entry per candidate.
TEST_CASE("iOptron iFR scan retains the result after 42 connected siblings", "[ioptron][ifr][unit][fake]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    std::vector<alpacacore::util::SerialPortClaim> claims;
    for (int i = 0; i < 42; ++i) {
        const auto suffix = std::to_string(i);
        const auto path = tree.add_port("held" + suffix, "067b", "Prolific", "USB-Serial", "usb-Prolific-" + suffix);
        claims.push_back(
            alpacacore::util::SerialPortClaim::acquire(path, alpacacore::util::SerialClaimKind::Link, "iOptron iFR"));
        REQUIRE(claims.back().held());
    }
    FakeIoptronIfr last;
    last.override_reply(":DeviceInfo#", "000107052567#");
    tree.add_linked_port("ttyUSB0", last.slave_path(), "067b", "Prolific", "USB-Serial");

    const auto ports = ifr::enumerate_ifr_ports(tree.roots());
    REQUIRE(ports.size() == 43);
    CHECK(ports.back().port_path == std::filesystem::canonical(last.slave_path()).string());
    CHECK(ports.back().info.model == 5);
    CHECK(ports.back().info.build == 2567);
    CHECK(last.handshakes() == 1);
}

// Falsified by: ignoring a canonicalization error and adding the failed path to the probe queue.
TEST_CASE("iOptron iFR skips serial paths that vanish during discovery", "[ioptron][ifr][unit][fake]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const bool by_id = GENERATE(false, true);
    CAPTURE(by_id);
    alpacacore::test::FakeUsbSerialTree tree;
    const auto file = tree.dev() / "removed";
    struct OpenFile {
        int fd;
        ~OpenFile() {
            if (fd >= 0) close(fd);
        }
    } held{open(file.c_str(), O_WRONLY | O_CREAT | O_CLOEXEC, 0600)};
    REQUIRE(held.fd >= 0);
    REQUIRE(std::filesystem::remove(file));

    const auto node = tree.dev() / (by_id ? "unlinked" : "ttyUSB0");
    std::filesystem::create_symlink("/proc/self/fd/" + std::to_string(held.fd), node);
    REQUIRE(std::filesystem::exists(node));
    std::error_code error;
    CHECK(std::filesystem::canonical(node, error).empty());
    REQUIRE(error);
    if (by_id) tree.add_by_id_link("usb-Prolific_unlinked-if00", node.string());
    // This descriptor would match an empty path if the raw scan reached the lookup.
    tree.add_linked_port("unused", "/", "067b", "Prolific", "USB-Serial");

    bool probed = false;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.starts_with("Probing ")) probed = true;
    });
    CHECK(ifr::enumerate_ifr_ports(tree.roots()).empty());
    CHECK_FALSE(probed);
}

TEST_CASE("iOptron iFR session - an empty serial port reports the connection configuration error",
          "[ioptron][ifr][unit]") {
    std::string message;
    CHECK(alpacacore::test::error_code_of([] { (void)ifr::IfrLink::acquire({}); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message == "iOptron iFR: no serial port to open. Set portPath, or use connectionType 'auto' to scan.");
}

// Falsified by: using a symlink as a distinct session key or dropping the path after canonicalization fails.
TEST_CASE("iOptron iFR shares serial aliases and reports the path of a missing endpoint",
          "[ioptron][ifr][unit][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeIoptronIfr fake;
    const auto alias = tree.dev() / "ifr-alias";
    std::filesystem::create_symlink(fake.slave_path(), alias);
    const auto direct = ifr::IfrLink::acquire({fake.slave_path()});
    const auto by_alias = ifr::IfrLink::acquire({alias.string()});
    CHECK(direct == by_alias);
    CHECK(fake.handshakes() == 1);

    const auto missing = (tree.dev() / "removed-ifr-port").string();
    const auto message = alpacacore::test::alpaca_error_message([&] { (void)ifr::IfrLink::acquire({missing}); },
                                                                AlpacaError::NotConnected);
    CHECK(message.find(missing) != std::string::npos);

    ifr::reset_ifr_link_registry_for_testing();
    require_alpaca_error([&] { (void)ifr::IfrLink::acquire({alias.string()}); }, AlpacaError::NotConnected);
    CHECK(direct->link_alive());  // clearing the registry does not release an existing holder's port
}

// Falsified by: sending a nonzero step for a negative angle that clamps to zero.
TEST_CASE("iOptron iFR serial moves clamp negative positions to the zero wire step", "[ioptron][ifr][unit][fake]") {
    FakeIoptronIfr fake;
    const auto link = ifr::IfrLink::acquire({fake.slave_path()});
    (void)link->rotator_move(-0.1);
    (void)link->rotator_move(0.0);
    (void)link->focuser_move(-1);
    (void)link->focuser_move(0);
    CHECK(fake.count(":RM000000000#") == 2);
    CHECK(fake.count(":FM0000000#") == 2);
}

// Falsified by: always or never treating a cached serial endpoint as stale after the open fails.
TEST_CASE("iOptron iFR rescans a vanished serial port and preserves a present port refusal",
          "[ioptron][ifr][focuser][unit]") {
    const bool vanished = GENERATE(false, true);
    CAPTURE(vanished);
    FakeIoptronIfr first;
    FakeIoptronIfr replacement;
    FakeTaskClock clock;
    const auto first_port = first.slave_path();
    int resolutions = 0;
    auto driver = ifr::create_ifr_focuser_deferred(
        0, [&] { return ifr::IfrConnectionConfig{++resolutions == 1 ? first_port : replacement.slave_path()}; }, "ifr3",
        clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(resolutions == 1);
    driver->set_connected(false);

    if (vanished) {
        first.unplug();
        REQUIRE_FALSE(std::filesystem::exists(first_port));
        driver->set_connected(true);
        CHECK(driver->get_connected());
        CHECK(resolutions == 2);
        CHECK(replacement.handshakes() == 1);
    } else {
        first.set_model(2);  // the port is present, but the identity belongs to an iEAF
        require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
        CHECK_FALSE(driver->get_connected());
        CHECK(resolutions == 1);
        CHECK(replacement.handshakes() == 0);
    }
    driver->set_connected(false);
}

TEST_CASE("iOptron iFR session - an unparsable or overlong status and a garbled ack are refused and the link is kept",
          "[ioptron][ifr][unit]") {
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    std::string message;
    const auto driver_error = static_cast<int>(AlpacaError::DriverException);

    fake.override_reply(":FI#", "+0001000X29858#");
    CHECK(alpacacore::test::error_code_of([&] { (void)link->focuser_status(); }, &message) == driver_error);
    CHECK(message == "Failed to parse iFR focuser status: +0001000X29858");
    fake.override_reply(":RI#", "+000000000000350000001#");  // 22 characters: one short of the frame
    CHECK(alpacacore::test::error_code_of([&] { (void)link->rotator_status(); }, &message) == driver_error);
    CHECK(message == "Failed to parse iFR rotator status: +000000000000350000001");
    fake.override_reply(":FI#", std::string(60, '1'));
    CHECK(alpacacore::test::error_code_of([&] { (void)link->focuser_status(); }, &message) == driver_error);
    CHECK(message == "iFR response too long to :FI#");
    fake.override_reply(":FI#", std::string(32, '1') + '#');
    CHECK(alpacacore::test::error_code_of([&] { (void)link->focuser_status(); }, &message) == driver_error);
    CHECK(message == "iFR response too long to :FI#");
    fake.override_reply(":FQ#", "x");
    CHECK(link->focuser_halt() == ifr::IfrAck::Silent);
    CHECK(link->link_alive());
    CHECK(link->focuser_status().position == 1000);  // the next exchange reads cleanly
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

// Falsified by: ioptron_ifr_protocol_wrapper.cpp accepting an invalid numeric field in a complete status frame.
TEST_CASE("iOptron iFR session - a malformed field in either fixed-width status frame is rejected",
          "[ioptron][ifr][unit]") {
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});

    SECTION("Focuser position, movement, temperature, and direction") {
        const auto field = GENERATE(6, 7, 12, 13);
        CAPTURE(field);
        std::string frame =
            "+001000"
            "1"
            "29858"
            "1#";
        frame[static_cast<std::size_t>(field)] = 'x';
        fake.override_reply(":FI#", frame);
        const auto error =
            alpacacore::test::alpaca_error_message([&] { (void)link->focuser_status(); }, AlpacaError::DriverException);
        CHECK(error.starts_with("Failed to parse iFR focuser status"));
        const auto recovered = link->focuser_status();
        CHECK(recovered.position == 1000);
        CHECK(recovered.direction == 0);
    }
    SECTION("A sign takes the entire direction field") {
        fake.override_reply(":FI#",
                            "+001000"
                            "1"
                            "29858"
                            "-#");
        require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::DriverException);
    }
    SECTION("Rotator offset, movement, angle, direction, and size") {
        const auto field = GENERATE(9, 10, 19, 20, 22);
        CAPTURE(field);
        std::string frame =
            "+000000000"
            "0"
            "012600000"
            "1"
            "30#";
        frame[static_cast<std::size_t>(field)] = 'x';
        fake.override_reply(":RI#", frame);
        const auto error =
            alpacacore::test::alpaca_error_message([&] { (void)link->rotator_status(); }, AlpacaError::DriverException);
        CHECK(error.starts_with("Failed to parse iFR rotator status"));
        const auto recovered = link->rotator_status();
        CHECK(recovered.position_deg == Catch::Approx(35.0));
        CHECK(recovered.size_tenths == 30);
    }
    CHECK(link->link_alive());
}

// Falsified by: ioptron_ifr_protocol_wrapper.cpp reusing stale bytes for a query or an acknowledgement.
TEST_CASE("iOptron iFR session - status queries and acknowledgements discard stale serial input",
          "[ioptron][ifr][unit]") {
    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    fake.override_reply(":FQ#", "19#");
    REQUIRE(link->focuser_halt() == ifr::IfrAck::Accepted);

    SECTION("Status query") { CHECK(link->focuser_status().position == 1000); }
    SECTION("Acknowledged write") {
        CHECK(link->focuser_halt() == ifr::IfrAck::Accepted);
        CHECK(fake.count(":FQ#") == 2);
    }
}

// Falsified by: ioptron_ifr_protocol_wrapper.cpp accepting a malformed identity or keeping its trailing reply.
TEST_CASE("iOptron iFR probe - retries an invalid identity field and discards stale reply data",
          "[ioptron][ifr][unit]") {
    const auto field = GENERATE(-1, 5, 7, 11);
    CAPTURE(field);
    FakeIoptronIfr fake;
    std::string malformed = "000000050100#";
    if (field < 0) {
        fake.override_reply(":DeviceInfo#", "");
    } else {
        malformed[static_cast<std::size_t>(field)] = 'x';
        fake.override_reply(":DeviceInfo#", malformed + "000000055678#");
    }

    ifr::IfrDeviceInfo info{};
    REQUIRE(ifr::probe_ifr_port(fake.slave_path(), info));
    CHECK(info.model == 5);
    CHECK(info.build == 100);
    CHECK(fake.handshakes() == 2);
}

// Falsified by: going beyond the probe or live connection's retry budget when identities are malformed.
TEST_CASE("iOptron iFR stops discovery and connection at their identity retry limits", "[ioptron][ifr][unit][fake]") {
    const bool probe = GENERATE(false, true);
    CAPTURE(probe);
    FakeIoptronIfr fake;
    const int attempt_limit = probe ? 2 : 3;
    // Any extra request would get a valid reply, so an unbounded retry fails an assertion instead of hanging.
    fake.override_reply(":DeviceInfo#", "00000005xxxx#", attempt_limit);

    if (probe) {
        ifr::IfrDeviceInfo info{};
        CHECK_FALSE(ifr::probe_ifr_port(fake.slave_path(), info));
        CHECK(info.model == 0);
    } else {
        std::vector<std::chrono::steady_clock::time_point> requests;
        const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view msg) {
            if (msg == "iFR command: :DeviceInfo#") requests.push_back(std::chrono::steady_clock::now());
        });
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)ifr::IfrLink::acquire({fake.slave_path()}); }, &message) ==
              static_cast<int>(AlpacaError::NotConnected));
        CHECK(message.find("no :DeviceInfo# reply after 3 attempts") != std::string::npos);
        REQUIRE(requests.size() == 3);
        CHECK(requests[1] - requests[0] >= std::chrono::milliseconds(750));
    }
    CHECK(fake.handshakes() == attempt_limit);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("iOptron iFR Focuser Driver - a refused Halt is logged and a Halt to a pulled unit is NotConnected",
          "[ioptron][ifr][unit]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto d = connected_focuser(fake, clock);
    std::vector<std::string> warnings;
    {
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn,
            [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
        REQUIRE_NOTHROW(d->halt());
        CHECK(warnings.empty());
        fake.override_reply(":FQ#", "0");
        REQUIRE_NOTHROW(d->halt());
    }
    CHECK(warnings == std::vector<std::string>{"iFR focuser refused :FQ# (Halt)"});
    CHECK(fake.count(":FQ#") == 2);
    fake.unplug();
    require_alpaca_error([&] { d->halt(); }, AlpacaError::NotConnected);
    CHECK_FALSE(d->get_connected());
    d->set_connected(false);
    ifr::reset_ifr_link_registry_for_testing();
}

TEST_CASE(
    "iOptron iFR Focuser Driver - an unreadable first frame fails the Connect and the deferred factory needs a "
    "resolver",
    "[ioptron][ifr][unit]") {
    CHECK(alpacacore::test::error_code_of([] { (void)ifr::create_ifr_focuser_deferred(0, {}); }) ==
          static_cast<int>(AlpacaError::InvalidValue));
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto d = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    fake.override_reply(":FI#", "garbage#");
    CHECK(alpacacore::test::error_code_of([&] { d->set_connected(true); }) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK_FALSE(d->get_connected());
    CHECK(d->get_last_connect_error().empty());  // a sync Connect throws its reason instead of keeping it
    REQUIRE_NOTHROW(d->set_connected(true));     // the failed Connect released its session: a fresh one opens
    CHECK(fake.handshakes() == 2);
    d->set_connected(false);
}

TEST_CASE("iOptron iFR session - a garbled handshake is retried and an unreadable firmware reply is only logged",
          "[ioptron][ifr][unit]") {
    FakeIoptronIfr fake;
    fake.override_reply(":DeviceInfo#", std::string(60, '0'));  // overflows the reply buffer: attempt 1 fails
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    CHECK(fake.handshakes() == 2);
    CHECK(link->info().model == 5);
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();

    FakeIoptronIfr no_firmware;
    no_firmware.override_reply(":FW1#", std::string(60, '0'));
    auto second = ifr::IfrLink::acquire({no_firmware.slave_path()});
    CHECK(second->info().focuser_firmware.empty());
    CHECK(second->link_alive());
    second.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

TEST_CASE("iOptron iFR session - a silent unit fails the open after its retries and an ack it never sends is Silent",
          "[ioptron][ifr][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    FakeIoptronIfr silent;
    silent.set_silent(true);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)ifr::IfrLink::acquire({silent.slave_path()}); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message.find("no :DeviceInfo# reply after 3 attempts") != std::string::npos);
    CHECK(silent.handshakes() == 3);
    ifr::reset_ifr_link_registry_for_testing();

    FakeIoptronIfr fake;
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    fake.set_silent(true);
    CHECK(link->focuser_halt() == ifr::IfrAck::Silent);
    CHECK(link->link_alive());
    fake.set_silent(false);
    fake.unplug();
    CHECK(alpacacore::test::error_code_of([&] { (void)link->focuser_status(); }) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(alpacacore::test::error_code_of([&] { (void)link->focuser_status(); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));  // refused before the wire
    CHECK(message == "iFR link lost; Connect again once the unit is back");
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

TEST_CASE("iOptron iFR session - a write that fails without losing the port throws DriverException",
          "[ioptron][ifr][unit]") {
    FakeIoptronIfr fake;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    auto link = ifr::IfrLink::acquire({fake.slave_path()});
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // a short write is EINVAL, not a loss errno
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)link->focuser_status(); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message == "iFR write failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK(link->link_alive());
    link.reset();
    ifr::reset_ifr_link_registry_for_testing();
}

// Decision 0009 rule 3 (#3251): the stamp is set at the loss, a second failure while lost does not move it, and
// the next Connect clears it. Each Connect here gets a fresh fake behind the same path. The rotator of the same
// unit holds its own stamp: it stamps when it finds the shared session lost.
// Falsified by: ioptron_ifr_session.h:LossStamp::~LossStamp delete the session.note_if_lost() call (no stamp at the
// loss); the (void)session_.consume_link_lost_at() call in ioptron_ifr_focuser_driver.cpp set_connected() (the stamp
// survives the Connect).
TEST_CASE("iOptron iFR focuser - a lost link is stamped once on the task clock and the next Connect clears it",
          "[ioptron][ifr][focuser][link-lost]") {
    const auto one = std::chrono::seconds(1);
    FakeTaskClock clock;
    FakeIoptronIfr first;
    FakeIoptronIfr second;
    FakeIoptronIfr third;
    alpacacore::test::ReplugPort port(first);
    auto driver = ifr::create_ifr_focuser(0, port.path.string(), "ifr3", clock);
    auto rotator = ifr::create_ifr_rotator(0, port.path.string(), "ifr3", clock);
    driver->set_connected(true);
    rotator->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 1000);
    CHECK_FALSE(ifr::consume_ifr_focuser_link_lost_at_for_testing(*driver).has_value());  // a live link has no stamp

    clock.advance(one);
    const auto lost_at = clock.now();
    first.unplug();
    require_alpaca_error([&] { driver->move(2000); }, AlpacaError::NotConnected);
    clock.advance(10 * one);
    require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);  // fails again, lost
    CHECK(ifr::consume_ifr_focuser_link_lost_at_for_testing(*driver) == lost_at);
    // The rotator shares the session but not the stamp: it stamps when one of its operations first finds the session
    // lost. Connected reads the loss without stamping (decision 0016 rule 3).
    CHECK_FALSE(rotator->get_connected());
    CHECK_FALSE(ifr::consume_ifr_rotator_link_lost_at_for_testing(*rotator).has_value());
    require_alpaca_error([&] { (void)rotator->get_step_size(); }, AlpacaError::NotConnected);
    CHECK(ifr::consume_ifr_rotator_link_lost_at_for_testing(*rotator) == clock.now());

    port.replug(second);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    clock.advance(one);
    second.unplug();
    require_alpaca_error([&] { driver->halt(); }, AlpacaError::NotConnected);
    port.replug(third);
    driver->set_connected(true);  // the stamp of the second loss is still held: this Connect consumes it
    REQUIRE(driver->get_connected());
    CHECK_FALSE(ifr::consume_ifr_focuser_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
    rotator->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(ifr::consume_ifr_focuser_link_lost_at_for_testing(*driver).has_value());
    ifr::reset_ifr_link_registry_for_testing();
}

// Issue #3922: the iFR rotator's rule (#3913) for the focuser.
// Falsified by: ioptron_ifr_focuser_driver.cpp move() dropping its motion_generation_ check, reading the generation
// after initiator_mutex_, or halt() or teardown_locked() not counting it up (:FM goes out).
TEST_CASE("iOptron iFR Focuser Driver - a Halt or a Disconnect cancels a move that was not sent yet",
          "[ioptron][ifr][focuser][unit][halt-race]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto driver = connected_focuser(fake, clock);
    auto rotator = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    rotator->set_connected(true);  // keeps the session open, so only the focuser's own check can stop the move
    auto& seams = ifr::seams_for_testing(*driver);
    SECTION("Halt while the move waits for another move") {
        seams.move_before_lock.set([&] { driver->halt(); });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::InvalidOperation);
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("Halt before the move has the wire") {
        seams.move_before_send.set([&] { driver->halt(); });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::InvalidOperation);
        CHECK_FALSE(driver->get_is_moving());
    }
    SECTION("Disconnect") {
        seams.move_before_send.set([&] { driver->set_connected(false); });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::NotConnected);
    }
    SECTION("Disconnect and Connect") {
        seams.move_before_send.set([&] {
            driver->set_connected(false);
            driver->set_connected(true);
        });
        require_alpaca_error([&] { driver->move(5000); }, AlpacaError::InvalidOperation);
    }
    CHECK(fake.count(":FM") == 0);

    seams.move_before_lock.set({});
    seams.move_before_send.set({});
    if (!driver->get_connected()) driver->set_connected(true);
    driver->move(5000);  // the next move is not affected
    CHECK(fake.count(":FM0005000#") == 1);
}

// Falsified by: ioptron_ifr_focuser_driver.cpp move() clearing the hold for a move that never armed it (IsMoving reads
// false before the newer move has started).
TEST_CASE("iOptron iFR Focuser Driver - a cancelled move leaves the hold of a newer move alone",
          "[ioptron][ifr][focuser][unit][halt-race]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    fake.set_start_delay_polls(1 << 20);  // the unit reads stopped, so only the hold answers IsMoving
    auto driver = connected_focuser(fake, clock);
    ifr::seams_for_testing(*driver).move_before_lock.set([&] {
        if (fake.count(":FQ#") != 0) return;  // the newer move, below
        driver->halt();
        driver->move(6000);
    });
    require_alpaca_error([&] { driver->move(5000); }, AlpacaError::InvalidOperation);
    CHECK(fake.count(":FM") == 1);
    CHECK(fake.count(":FM0006000#") == 1);
    CHECK(driver->get_is_moving());
}

// Falsified by: ioptron_ifr_focuser_driver.cpp seams_for_testing() casting without a check.
TEST_CASE("iOptron iFR Focuser Driver - the test seams refuse another vendor's focuser",
          "[ioptron][ifr][focuser][unit]") {
    alpacacore::test::ForeignFocuser other;
    CHECK_THROWS_AS(ifr::seams_for_testing(other), std::bad_cast);
}

// Issue #3922: a Connect that came while the last holder was closing the shared port met this service's own claim on it
// and was refused with "already in use".
// Falsified by: shared_link_registry.h free_locked() not looking at open_id (the Connect is refused).
TEST_CASE("iOptron iFR session - a Connect while the last holder closes the port waits and connects",
          "[ioptron][ifr][unit][close-race]") {
    FakeIoptronIfr fake;
    FakeTaskClock clock;
    auto leaving = ifr::create_ifr_focuser(0, fake.slave_path(), "ifr3", clock);
    auto arriving = ifr::create_ifr_rotator(0, fake.slave_path(), "ifr3", clock);
    leaving->set_connected(true);
    auto& seams = ifr::ifr_link_registry_seams_for_testing();
    std::atomic<bool> waits{false};
    seams.waiting.set([&] { waits.store(true); });
    std::string message;
    std::future<int> code;
    seams.closing.set([&] {
        seams.closing.set({});
        code = std::async(std::launch::async, [&] {
            return alpacacore::test::error_code_of([&] { arriving->set_connected(true); }, &message);
        });
        (void)alpacacore::test::wait_until(
            [&] { return waits.load() || code.wait_for(std::chrono::seconds(0)) == std::future_status::ready; });
    });
    leaving->set_connected(false);
    REQUIRE(code.valid());
    CHECK(code.get() == 0);
    seams.waiting.set({});
    CHECK(message.empty());
    CHECK(arriving->get_connected());
    CHECK(fake.handshakes() == 2);
    arriving->set_connected(false);
}
