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

// Pegasus Astro Falcon Rotator v2. The sweep entry (contract_sweep.h) covers the NotConnected and unsupported
// Action/Command codes (cases 3, 4 and 8: IRotatorV4 has no optional method this driver refuses); this file carries
// cases 1, 2 and 5-7 over FakePegasusFalcon on a FakeTaskClock.

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/pegasusastro/pegasusastro_falcon_protocol_wrapper.h>
#include <alpacacore/vendor/pegasusastro/pegasusastro_rotator_driver.h>
#include <alpacacore/version.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_pegasusastro_falcon.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "rotator_sync_offset_test_dir.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace falcon = alpacacore::vendor::pegasusastro;
using alpacacore::test::FakePegasusFalcon;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using Catch::Approx;

constexpr auto kPeriod = std::chrono::milliseconds(250);
constexpr auto kBound = std::chrono::milliseconds(5000);
constexpr auto kMutedBound = std::chrono::milliseconds(10000);  // a muted poll waits out the 3 s reply timeout

// A fake rotator whose turns end by hand, and a driver on a fake clock with its own sync-offset file.
struct Rig {
    Rig() {
        unit.set_manual_moves(true);
        driver = make();
    }
    ~Rig() {
        try {
            if (driver && driver->get_connected()) driver->set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }
    std::unique_ptr<alpacacore::RotatorDriver> make() {
        return falcon::create_pegasusastro_rotator(0, unit.slave_path(), clock);
    }
    bool connect() { return alpacacore::test::connect_and_park(*driver, clock, kBound); }
    void tick(int n = 1, std::chrono::milliseconds bound = kBound) {
        for (int i = 0; i < n; ++i) alpacacore::test::tick(clock, kPeriod, bound);
    }
    // A whole turn, as the polls see it: running, then at rest where finish_move() leaves it.
    void complete_move(double short_by = 0.0) {
        tick();
        REQUIRE(driver->get_is_moving());
        unit.finish_move(short_by);
        tick();
    }
    alpacacore::test::TempSyncOffsetDir offsets;
    FakeTaskClock clock;
    FakePegasusFalcon unit;
    std::unique_ptr<alpacacore::RotatorDriver> driver;
};

struct ScanHooksReset {
    ~ScanHooksReset() { falcon::set_falcon_scan_hooks_for_testing({}); }
};

falcon::FalconConnectionConfig port_config(const std::string& port) {
    falcon::FalconConnectionConfig cfg;
    cfg.serial_port = port;
    cfg.reply_timeout_ms = 300;
    return cfg;
}

}  // namespace

TEST_CASE("Falcon Rotator v2 Driver - Defaults", "[pegasusastro][rotator][unit]") {
    auto driver = falcon::create_pegasusastro_rotator(0, "/dev/ttyACM0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Rotator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_can_reverse());
    CHECK(driver->get_device_firmware() == std::nullopt);
}

TEST_CASE("Falcon Rotator v2 Driver - Device metadata", "[pegasusastro][rotator][unit]") {
    auto driver = falcon::create_pegasusastro_rotator(3, "/dev/ttyACM0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_name() == "Pegasus Astro Falcon Rotator v2");
    CHECK(driver->get_description() == "Pegasus Astro Falcon Rotator v2 (M68)");
    CHECK(driver->get_driver_info() == "AlpacaCore Pegasus Astro Falcon Rotator v2 Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "PEGASUSASTRO_ROTATOR_3");
}

TEST_CASE("Falcon Rotator v2 Driver - Protocol parsing", "[pegasusastro][rotator][unit]") {
    falcon::FalconStatus status;
    REQUIRE(falcon::parse_falcon_status("F2R:123.45:1:5:16:1", status));
    CHECK(status.position_deg == Approx(123.45));
    CHECK(status.running);
    CHECK(status.reversed);
    REQUIRE(falcon::parse_falcon_status("F2R:0.00:0:5:16:0", status));
    CHECK_FALSE(status.running);
    CHECK_FALSE(status.reversed);
    for (const char* bad : {"", "F2R:12.0:0:5:16", "F2R:nan:0:5:16:0", "F2R:12.0:0:5:16:0:9", "FR:12.0:0:5:16:0"}) {
        INFO(bad);
        CHECK_FALSE(falcon::parse_falcon_status(bad, status));
    }
    CHECK(falcon::is_falcon_v2_id("F2R_00001234_A"));
    CHECK_FALSE(falcon::is_falcon_v2_id("FR_OK"));  // the first Falcon Rotator
    CHECK(falcon::format_falcon_angle(359.996) == "0.00");
    CHECK(falcon::format_falcon_angle(-90.0) == "270.00");
    CHECK(falcon::format_falcon_angle(12.345678) == "12.35");
}

TEST_CASE("Falcon Rotator v2 Driver - Value range validation", "[pegasusastro][rotator][unit]") {
    auto driver = falcon::create_pegasusastro_rotator(0, "/dev/ttyACM0");
    // Checked before the connection: InvalidValue, not NotConnected.
    for (const double bad : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        require_alpaca_error([&] { driver->move(bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->move_absolute(bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->move_mechanical(bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->sync(bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_target_position(bad); }, AlpacaError::InvalidValue);
    }
}

TEST_CASE("Falcon Rotator v2 Driver - TargetPosition keeps the angle a client sets", "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->set_target_position(370.0);
    CHECK(rig.driver->get_target_position() == Approx(10.0));
    CHECK(rig.unit.count("MD:") == 0);  // only a Move turns the motor
}

TEST_CASE("Falcon Rotator v2 Driver - State machine", "[pegasusastro][rotator][fake]") {
    Rig rig;
    rig.unit.set_position(317.5);  // the unit counts the other way round
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_device_firmware() == "1.3");
    CHECK(rig.driver->get_position() == Approx(42.5));
    CHECK(rig.driver->get_mechanical_position() == Approx(42.5));
    CHECK(rig.driver->get_step_size() == Approx(0.01));
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK_FALSE(rig.driver->get_reverse());
    // The connect reads only: nothing turns and no stored setting is written.
    for (const auto& cmd : rig.unit.commands()) {
        INFO(cmd);
        CHECK((cmd == "F#" || cmd == "FV" || cmd == "FLIM" || cmd == "FA"));
    }
    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, AlpacaError::NotConnected);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_position() == Approx(42.5));
}

TEST_CASE("Falcon Rotator v2 Driver - The cable limit is read, never written, and warned about when off",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    alpacacore::test::CaseLog log("PegasusAstro");
    REQUIRE(rig.connect());
    CHECK(log.count("cable limit is off") == 0);
    rig.driver->set_connected(false);
    rig.unit.set_cable_limit(false);
    REQUIRE(rig.connect());
    CHECK(log.count("cable limit is off", alpacacore::logging::LogLevel::Warn) == 1);
    CHECK(rig.unit.count("FLIM:") == 0);
}

// ASCOM: angles grow counterclockwise seen from the camera side. The unit's own angle grows clockwise.
// Falsified by: mechanical_locked() serving the unit's angle as it is (Position falls while the unit turns
// counterclockwise).
TEST_CASE("Falcon Rotator v2 Driver - Angles grow while the unit's own angle falls", "[pegasusastro][rotator][fake]") {
    Rig rig;
    rig.unit.set_position(180.0);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_position() == Approx(180.0));
    rig.driver->move(10.0);
    CHECK(rig.unit.last_move() == "MD:170.00");
    rig.complete_move();
    CHECK(rig.driver->get_position() == Approx(190.0));
    CHECK(rig.driver->get_mechanical_position() == Approx(190.0));
    rig.driver->move_absolute(0.0);
    CHECK(rig.unit.last_move() == "MD:0.00");
    rig.complete_move();
    CHECK(rig.driver->get_position() == 0.0);
    CHECK_FALSE(std::signbit(rig.driver->get_position()));
}

TEST_CASE("Falcon Rotator v2 Driver - A move is under way until a poll finds the motor stopped at the target",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->move_absolute(90.0);
    CHECK(rig.driver->get_is_moving());  // before any poll
    CHECK(rig.driver->get_target_position() == Approx(90.0));
    CHECK(rig.unit.last_move() == "MD:270.00");
    rig.complete_move();
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK(rig.driver->get_position() == Approx(90.0));

    rig.driver->move(-100.0);  // relative, across zero
    CHECK(rig.unit.last_move() == "MD:10.00");
    CHECK(rig.driver->get_target_position() == Approx(350.0));
    rig.complete_move();
    CHECK(rig.driver->get_position() == Approx(350.0));
}

TEST_CASE("Falcon Rotator v2 Driver - Sync moves Position only and is kept in the driver",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    rig.unit.set_position(260.0);
    REQUIRE(rig.connect());
    rig.driver->sync(30.0);
    CHECK(rig.driver->get_position() == Approx(30.0));
    CHECK(rig.driver->get_mechanical_position() == Approx(100.0));
    CHECK(rig.driver->get_target_position() == Approx(30.0));
    CHECK(rig.unit.count("SD") == 0);

    rig.driver->move_absolute(40.0);
    CHECK(rig.unit.last_move() == "MD:250.00");
    rig.complete_move();
    rig.driver->move_mechanical(120.0);
    CHECK(rig.unit.last_move() == "MD:240.00");
    CHECK(rig.driver->get_target_position() == Approx(50.0));
    rig.complete_move();
    CHECK(rig.driver->get_position() == Approx(50.0));

    // A new driver on the same rotator starts from the stored offset.
    rig.driver->set_connected(false);
    rig.driver = rig.make();
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_position() == Approx(50.0));
}

TEST_CASE("Falcon Rotator v2 Driver - Reverse mirrors the angle in the driver and survives a restart",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    rig.unit.set_position(30.0);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_position() == Approx(330.0));
    rig.driver->set_reverse(true);
    CHECK(rig.driver->get_reverse());
    CHECK(rig.driver->get_mechanical_position() == Approx(30.0));
    CHECK(rig.driver->get_position() == Approx(30.0));
    rig.driver->move_absolute(60.0);
    CHECK(rig.unit.last_move() == "MD:60.00");
    rig.complete_move();
    CHECK(rig.driver->get_position() == Approx(60.0));
    CHECK(rig.unit.count("FN") == 0);

    rig.driver->set_connected(false);
    rig.driver = rig.make();
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_reverse());
    CHECK(rig.driver->get_position() == Approx(60.0));
    rig.driver->set_reverse(false);
    CHECK(rig.driver->get_position() == Approx(300.0));
}

TEST_CASE("Falcon Rotator v2 Driver - Reverse is relative to the unit's own direction flag",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    rig.unit.set_reversed(true);
    rig.unit.set_position(30.0);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_reverse());
    CHECK(rig.driver->get_position() == Approx(330.0));  // the unit mirrors already
    rig.driver->set_reverse(false);
    CHECK_FALSE(rig.driver->get_reverse());
    CHECK(rig.driver->get_position() == Approx(30.0));
}

TEST_CASE("Falcon Rotator v2 Driver - A Sync or Reverse that cannot be saved throws and changes nothing",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    rig.unit.set_position(340.0);
    REQUIRE(rig.connect());
    const auto blocker = rig.offsets.file().parent_path().parent_path() / "blocker";
    std::ofstream(blocker) << "a file where a directory is needed";
    const auto previous =
        alpacacore::util::RotatorSyncOffsetStore::set_default_path((blocker / "offsets.json").string());
    require_alpaca_error([&] { rig.driver->sync(90.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { rig.driver->set_reverse(true); }, AlpacaError::DriverException);
    alpacacore::util::RotatorSyncOffsetStore::set_default_path(previous);
    CHECK(rig.driver->get_position() == Approx(20.0));
    CHECK_FALSE(rig.driver->get_reverse());
}

TEST_CASE("Falcon Rotator v2 Driver - A move that stops short fails IsMoving until the next move",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->move_absolute(90.0);
    rig.complete_move(5.0);
    CHECK(rig.driver->get_is_moving());  // the settle time has not passed
    rig.tick(9);
    require_alpaca_error([&] { (void)rig.driver->get_is_moving(); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_position() == Approx(95.0));  // the angle still reads
    rig.driver->move_absolute(90.0);
    CHECK(rig.driver->get_is_moving());
    rig.complete_move();
    CHECK_FALSE(rig.driver->get_is_moving());
}

TEST_CASE("Falcon Rotator v2 Driver - A move the motor never starts fails after the start grace",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.unit.set_stalled(true);
    rig.driver->move_absolute(90.0);
    rig.tick(19);  // 4.75 s
    CHECK(rig.driver->get_is_moving());
    rig.tick(2);
    require_alpaca_error([&] { (void)rig.driver->get_is_moving(); }, AlpacaError::DriverException);
    rig.driver->halt();  // clears the failure
    CHECK_FALSE(rig.driver->get_is_moving());
}

TEST_CASE("Falcon Rotator v2 Driver - Halt stops the motor and the next poll ends the move",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->move_absolute(90.0);
    rig.tick();
    rig.driver->halt();
    CHECK(rig.unit.count("FH") == 1);
    CHECK_FALSE(rig.unit.moving());
    rig.tick();
    CHECK_FALSE(rig.driver->get_is_moving());  // stopped off the target, and not a failed move
}

TEST_CASE("Falcon Rotator v2 Driver - A Halt with an odd or no answer is sent a second time",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.unit.set_raw_reply("FH", "ERR\n");
    require_alpaca_error([&] { rig.driver->halt(); }, AlpacaError::DriverException);
    CHECK(rig.unit.count("FH") == 2);
}

namespace {

std::atomic<int> refused_writes{0};

ssize_t refuse_first_write(int fd, const void* buf, std::size_t len) {
    if (refused_writes.fetch_add(1) > 0) return ::write(fd, buf, len);
    errno = EINVAL;
    return -1;
}

}  // namespace

TEST_CASE("Falcon Rotator v2 wrapper - A Halt whose write is refused is sent a second time",
          "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    falcon::FalconProtocolWrapper wrapper;
    (void)wrapper.connect(port_config(unit.slave_path()));
    {
        refused_writes.store(0);
        const alpacacore::test::WriteSeam refused(&refuse_first_write);
        CHECK_NOTHROW(wrapper.halt());
    }
    CHECK(refused_writes.load() == 2);
    CHECK(unit.count("FH") == 1);
    {
        const alpacacore::test::WriteSeam refused(&alpacacore::test::write_einval);
        require_alpaca_error([&] { wrapper.halt(); }, AlpacaError::DriverException);
    }
    CHECK(unit.count("FH") == 1);
    CHECK(wrapper.link_alive());
}

TEST_CASE("Falcon Rotator v2 wrapper - A Halt on a lost link is not tried again", "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    falcon::FalconProtocolWrapper wrapper;
    (void)wrapper.connect(port_config(unit.slave_path()));
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("(Halt); sent again") != std::string_view::npos) ++warnings;
                                       });
    unit.unplug();
    require_alpaca_error([&] { wrapper.halt(); }, AlpacaError::NotConnected);
    CHECK(warnings == 0);
    CHECK_FALSE(wrapper.link_alive());
}

TEST_CASE("Falcon Rotator v2 Driver - A Halt or a Disconnect cancels a move that is not sent yet",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    const bool by_disconnect = GENERATE(false, true);
    falcon::seams_for_testing(*rig.driver).move_before_lock.set([&] {
        if (by_disconnect) {
            rig.driver->set_connected(false);
        } else {
            rig.driver->halt();
        }
    });
    require_alpaca_error([&] { rig.driver->move_absolute(90.0); },
                         by_disconnect ? AlpacaError::NotConnected : AlpacaError::InvalidOperation);
    CHECK(rig.unit.count("MD:") == 0);
}

TEST_CASE("Falcon Rotator v2 Driver - A Disconnect that lands just before the send cancels the move",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    std::jthread disconnecting;  // closes the port only once the move gives the wire lock back
    falcon::seams_for_testing(*rig.driver).move_before_send.set([&] {
        disconnecting = std::jthread([&] { rig.driver->set_connected(false); });
        CHECK(alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); }));
    });
    require_alpaca_error([&] { rig.driver->move_absolute(90.0); }, AlpacaError::NotConnected);
    disconnecting.join();
    falcon::seams_for_testing(*rig.driver).move_before_send.set({});
    CHECK(rig.unit.count("MD:") == 0);
}

TEST_CASE("Falcon Rotator v2 Driver - A move sent just before a Disconnect is not judged after the reconnect",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.unit.set_stalled(true);  // the unit never reaches the target, so a kept move would fail
    falcon::seams_for_testing(*rig.driver).move_after_send.set([&] {
        rig.driver->set_connected(false);
        CHECK(rig.connect());
    });
    CHECK_NOTHROW(rig.driver->move_absolute(90.0));
    falcon::seams_for_testing(*rig.driver).move_after_send.set({});
    CHECK(rig.unit.count("MD:") == 1);
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK(rig.driver->get_target_position() == Approx(rig.driver->get_position()));
    rig.tick(25);  // past the 5 s start grace
    CHECK_FALSE(rig.driver->get_is_moving());
}

TEST_CASE("Falcon Rotator v2 Driver - A move whose answer is lost throws and reads as moving",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.unit.set_raw_reply("MD:", "ERR\n");  // the unit turns all the same
    require_alpaca_error([&] { rig.driver->move_absolute(90.0); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_is_moving());
    rig.complete_move();
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK(rig.driver->get_position() == Approx(90.0));
}

TEST_CASE("Falcon Rotator v2 Driver - A turn the driver did not start reads as moving",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.unit.set_raw_reply("FA", "F2R:12.00:1:5:16:0\n");
    rig.tick();
    CHECK(rig.driver->get_is_moving());
    rig.unit.set_raw_reply("FA", "F2R:340.00:0:5:16:0\n");
    rig.tick();
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK(rig.driver->get_position() == Approx(20.0));
}

TEST_CASE("Falcon Rotator v2 Driver - A silent rotator faults, Halt is still sent, and it recovers",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.unit.set_muted(true);
    rig.tick(3, kMutedBound);
    CHECK(rig.driver->get_connected());  // a young fault keeps Connected
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)rig.driver->get_is_moving(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { rig.driver->move_absolute(10.0); }, AlpacaError::DriverException);
    CHECK(rig.unit.count("MD:") == 0);
    require_alpaca_error([&] { rig.driver->halt(); }, AlpacaError::DriverException);
    CHECK(rig.unit.count("FH") >= 1);
    rig.unit.set_muted(false);
    rig.tick(1, kMutedBound);
    CHECK(rig.driver->get_position() == Approx(0.0));
}

// Falsified by: pegasusastro_rotator_driver.cpp delete the link_lost_at_.note(clock_.now()) call in the on_lost
// callback, or the link_lost_at_.consume() call in set_connected.
TEST_CASE("Falcon Rotator v2 Driver - An unplugged rotator loses the link, stamped once",
          "[pegasusastro][rotator][fake][link-lost]") {
    Rig rig;
    REQUIRE(rig.connect());
    CHECK_FALSE(falcon::consume_link_lost_at_for_testing(*rig.driver).has_value());
    rig.unit.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->halt(); }, AlpacaError::NotConnected);
    const bool relink = GENERATE(false, true);
    if (relink) {
        // The pulled port refuses the connect, which has cleared the stamp by then.
        require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::NotConnected);
        CHECK_FALSE(falcon::consume_link_lost_at_for_testing(*rig.driver).has_value());
        return;
    }
    // get_connected() drops a beat before the poll thread runs on_lost.
    std::optional<std::chrono::steady_clock::time_point> stamp;
    REQUIRE(alpacacore::test::wait_until(
        [&] { return (stamp = falcon::consume_link_lost_at_for_testing(*rig.driver)).has_value(); }, kBound));
    CHECK(stamp == rig.clock.now());
    CHECK_FALSE(falcon::consume_link_lost_at_for_testing(*rig.driver).has_value());
}

TEST_CASE("Falcon Rotator v2 Driver - A port that is absent, or answers as another device, refuses the connect",
          "[pegasusastro][rotator][fake]") {
    auto absent = falcon::create_pegasusastro_rotator(0, "/dev/alpacacore-falcon-absent");
    require_alpaca_error([&] { absent->set_connected(true); }, AlpacaError::NotConnected);
    FakePegasusFalcon first_falcon;
    first_falcon.set_raw_reply("F#", "FR_OK\n");
    auto driver = falcon::create_pegasusastro_rotator(0, first_falcon.slave_path());
    require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(first_falcon.count("FA") == 0);
}

TEST_CASE("Falcon Rotator v2 Driver - A failed first status poll refuses the connect",
          "[pegasusastro][rotator][fake]") {
    Rig rig;
    rig.unit.set_raw_reply("FA", "garbage\n");
    require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    rig.unit.clear_raw_replies();
    REQUIRE(rig.connect());
}

TEST_CASE("Falcon Rotator v2 Driver - Auto-detect by index refuses an empty scan and an index past it",
          "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    std::vector<falcon::FalconPortInfo> found;
    falcon::FalconScanHooks hooks;
    hooks.enumerate = [&] { return found; };
    falcon::set_falcon_scan_hooks_for_testing(std::move(hooks));
    ScanHooksReset reset;
    auto driver = falcon::create_pegasusastro_rotator_by_index(0, 1);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message == alpacacore::util::serial_auto_detect_failed_message("Pegasus Astro Falcon Rotator v2"));
    found.push_back({unit.slave_path(), "F2R_00001234_A"});
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message == "Rotator index 1 out of range (detected 1)");
    auto first = falcon::create_pegasusastro_rotator_by_index(0, 0);
    first->set_connected(true);
    CHECK(first->get_connected());
    first->set_connected(false);
}

TEST_CASE("Falcon Rotator v2 Driver - A deferred driver needs a resolver and a port", "[pegasusastro][rotator][unit]") {
    require_alpaca_error([] { (void)falcon::create_pegasusastro_rotator_deferred(0, {}); }, AlpacaError::InvalidValue);
    auto driver = falcon::create_pegasusastro_rotator_deferred(0, [] { return falcon::FalconConnectionConfig{}; });
    require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
}

TEST_CASE("Falcon Rotator v2 Driver - A synchronous Disconnect before an in-flight Connect keeps it down",
          "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    auto held = std::make_shared<alpacacore::test::Latch>();
    auto driver = falcon::create_pegasusastro_rotator(0, unit.slave_path());
    falcon::seams_for_testing(*driver).connection_spawn.set([held](std::function<void()> body) {
        return std::thread([held, body = std::move(body)] {
            held->block();
            body();
        });
    });
    driver->connect();
    REQUIRE(held->wait_entered());
    driver->set_connected(false);  // recorded against the held Connect
    held->release();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK(unit.commands().empty());
}

TEST_CASE("Falcon Rotator v2 wrapper - A missing, malformed or overlong answer is a DriverException",
          "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    falcon::FalconProtocolWrapper wrapper;
    require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::NotConnected);
    const auto info = wrapper.connect(port_config(unit.slave_path()));
    CHECK(info.device_id == "F2R_00001234_A");
    CHECK(info.cable_limit == true);
    for (const std::string& bad : {std::string(), std::string("garbage\n"), std::string(200, 'x') + "\n"}) {
        unit.set_raw_reply("FA", bad);
        require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::DriverException);
        CHECK(wrapper.link_alive());
    }
    // What the before_send check throws leaves the move unsent.
    require_alpaca_error(
        [&] {
            wrapper.move_to(10.0,
                            [] { throw alpacacore::AlpacaException("cancelled", AlpacaError::InvalidOperation); });
        },
        AlpacaError::InvalidOperation);
    CHECK(unit.count("MD:") == 0);
}

TEST_CASE("Falcon Rotator v2 wrapper - An overlong answer to F# is asked again, then refused",
          "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    unit.set_raw_reply("F#", std::string(200, 'x') + "\n");
    falcon::FalconProtocolWrapper wrapper;
    require_alpaca_error([&] { (void)wrapper.connect(port_config(unit.slave_path())); }, AlpacaError::NotConnected);
    CHECK(unit.count("F#") == 3);
}

TEST_CASE("Falcon Rotator v2 wrapper - A link lost after F# refuses the connect", "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    falcon::FalconProtocolWrapper wrapper;
    {
        const alpacacore::test::WriteSeam lost([](int fd, const void* data, std::size_t size) -> ssize_t {
            if (std::string_view(static_cast<const char*>(data), size) != "FV\n") return ::write(fd, data, size);
            errno = EIO;
            return -1;
        });
        require_alpaca_error([&] { (void)wrapper.connect(port_config(unit.slave_path())); }, AlpacaError::NotConnected);
    }
    require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::NotConnected);
    CHECK(wrapper.connect(port_config(unit.slave_path())).firmware == "1.3");
}

TEST_CASE("Falcon Rotator v2 wrapper - A refused write is a DriverException and keeps the link",
          "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    falcon::FalconProtocolWrapper wrapper;
    (void)wrapper.connect(port_config(unit.slave_path()));
    {
        const alpacacore::test::WriteSeam refused(&alpacacore::test::write_einval);
        require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::DriverException);
    }
    CHECK(wrapper.link_alive());
    CHECK(wrapper.get_status().position_deg == Approx(0.0));
}

TEST_CASE("Falcon Rotator v2 wrapper - A link lost while an answer is read releases the port",
          "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    falcon::FalconProtocolWrapper wrapper;
    (void)wrapper.connect(port_config(unit.slave_path()));
    struct ReadSeam {
        ~ReadSeam() { alpacacore::util::tty_read_syscall_for_testing().store(nullptr); }
    } restore;
    alpacacore::util::tty_read_syscall_for_testing().store([](int, void*, std::size_t) -> ssize_t {
        errno = EIO;
        return -1;
    });
    require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.link_fault().empty());
    const auto claim = alpacacore::util::SerialPortClaim::acquire(
        unit.slave_path(), alpacacore::util::SerialClaimKind::Link, "Another driver");
    CHECK(claim.held());
}

TEST_CASE("Falcon Rotator v2 wrapper - Firmware and cable limit are optional", "[pegasusastro][rotator][fake]") {
    FakePegasusFalcon unit;
    unit.set_raw_reply("FV", "ERR\n");
    unit.set_raw_reply("FLIM", "");
    falcon::FalconProtocolWrapper wrapper;
    const auto info = wrapper.connect(port_config(unit.slave_path()));
    CHECK(info.firmware.empty());
    CHECK_FALSE(info.cable_limit.has_value());
}

TEST_CASE("Falcon Rotator v2 scan - A port that does not open is no rotator", "[pegasusastro][rotator][unit][scan]") {
    std::string device_id;
    CHECK_FALSE(falcon::probe_falcon_port("/dev/alpacacore-falcon-absent", device_id));
    CHECK(device_id.empty());
}

TEST_CASE("Falcon Rotator v2 scan - Only ports named FalconRotator2 are probed, and a held one is left alone",
          "[pegasusastro][rotator][fake][scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakePegasusFalcon by_id;
    FakePegasusFalcon raw;
    FakePegasusFalcon other_kind;     // the right name, another answer
    FakePegasusFalcon held;           // another device holds it
    FakePegasusFalcon other_pegasus;  // the maker's name alone
    FakePegasusFalcon esp_board;      // the same Espressif vendor id
    other_kind.set_raw_reply("F#", "ERR\n");
    tree.add_by_id_link("usb-PegasusAstro_FalconRotator2_A-if00", by_id.slave_path());
    tree.add_by_id_link("usb-PegasusAstro_FalconRotator2_B-if00", other_kind.slave_path());
    tree.add_by_id_link("usb-PegasusAstro_FalconRotator2_C-if00", held.slave_path());
    tree.add_by_id_link("usb-PegasusAstro_UPBv3_D-if00", other_pegasus.slave_path());
    tree.add_linked_port("ttyACM0", raw.slave_path(), "303a", "PegasusAstro", "FalconRotator2");
    tree.add_linked_port("ttyACM1", esp_board.slave_path(), "303a", "Espressif", "USB JTAG/serial debug unit");
    auto claim = alpacacore::util::SerialPortClaim::acquire(held.slave_path(), alpacacore::util::SerialClaimKind::Link,
                                                            "Other device");
    REQUIRE(claim.held());

    const auto ports = falcon::enumerate_falcon_ports(tree.roots());
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].port_path == by_id.slave_path());
    CHECK(ports[0].device_id == "F2R_00001234_A");
    CHECK(ports[1].port_path == raw.slave_path());
    CHECK(other_kind.count("F#") == 2);
    CHECK(held.commands().empty());
    CHECK(other_pegasus.commands().empty());
    CHECK(esp_board.commands().empty());
}
