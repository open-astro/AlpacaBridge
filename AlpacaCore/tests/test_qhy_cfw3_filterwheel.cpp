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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/qhy/qhy_cfw3_filterwheel_driver.h>
#include <alpacacore/vendor/qhy/qhy_cfw3_protocol_wrapper.h>
#include <alpacacore/vendor/qhy/qhy_filterwheel_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_filterwheel_driver.h>
#endif
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <functional>
#include <future>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_qhy_cfw3.h"
#include "fake_qhy_sdk.h"
#include "fake_task_clock.h"
#include "stalled_outq_probe.h"

namespace {

using alpacacore::test::require_alpaca_error;

using alpacacore::test::FakeQhyCfw3;

// A pty never DTR-resets the fake, so the real 25 s boot wait would only be
// dead time here; a short wait still exercises the "no boot byte" path.
alpacacore::vendor::qhy::Cfw3Settings fast_settings() {
    alpacacore::vendor::qhy::Cfw3Settings s;
    s.boot_timeout_ms = 150;
    s.reply_timeout_ms = 300;
    s.move_timeout_ms = 3000;
    return s;
}

std::unique_ptr<alpacacore::FilterWheelDriver> make_driver(const FakeQhyCfw3& fake, int device_number = 0) {
    return alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(device_number, fake.slave_path(), fast_settings());
}

// The wrapper's connection settings from fast_settings().
alpacacore::vendor::qhy::Cfw3ConnectionConfig wrapper_config(const FakeQhyCfw3& fake) {
    alpacacore::vendor::qhy::Cfw3ConnectionConfig config;
    config.serial_port = fake.slave_path();
    config.boot_timeout_ms = fast_settings().boot_timeout_ms;
    config.reply_timeout_ms = fast_settings().reply_timeout_ms;
    config.move_timeout_ms = fast_settings().move_timeout_ms;
    return config;
}

// Read what the fake sent within @p ms on an fd opened on its slave.
std::string read_for(int fd, int ms) {
    std::string out;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < deadline) {
        struct pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLIN;
        if (::poll(&pfd, 1, 10) <= 0) continue;
        char buf[16];
        const ssize_t n = ::read(fd, buf, sizeof(buf));
        if (n > 0) out.append(buf, static_cast<std::size_t>(n));
    }
    return out;
}

bool wait_for_buffered_byte(int fd) {
    return alpacacore::test::wait_until([&] {
        int pending = 0;
        return ::ioctl(fd, FIONREAD, &pending) == 0 && pending == 1;
    });
}

// Poll Position until it stops reading -1 (the move worker has published).
int settle_position(alpacacore::FilterWheelDriver& driver, std::chrono::milliseconds budget = std::chrono::seconds(3)) {
    const auto deadline = std::chrono::steady_clock::now() + budget;
    int pos = driver.get_position();
    while (pos == -1 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        pos = driver.get_position();
    }
    return pos;
}

}  // namespace

TEST_CASE("QHY CFW3 Filter Wheel Driver - Defaults", "[qhy][filterwheel][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, "/dev/null");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::FilterWheel);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);
    CHECK(driver->get_name() == "QHY CFW3");
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Device metadata", "[qhy][filterwheel][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(3, "/dev/null");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "QHY CFW3 filter wheel driver (USB)");
    CHECK(driver->get_driver_info() == "AlpacaCore QHY CFW3 Filter Wheel Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "QHY_CFW3_3");
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Not connected throws", "[qhy][filterwheel][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, "/dev/null");

    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_position(0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Unsupported actions", "[qhy][filterwheel][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, "/dev/null");

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Names and focus offsets configurable while disconnected",
          "[qhy][filterwheel][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(1, "/dev/null");

    // Slot count is unknown until connect, so no length validation yet.
    REQUIRE(driver->get_focus_offsets().empty());
    REQUIRE(driver->get_names().empty());
    REQUIRE_NOTHROW(driver->set_focus_offsets({0, 10}));
    REQUIRE_NOTHROW(driver->set_names({"L", "R"}));
    REQUIRE(driver->get_focus_offsets() == std::vector<int>{0, 10});
    REQUIRE(driver->get_names() == std::vector<std::string>{"L", "R"});
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Value range validation", "[qhy][filterwheel][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, "/dev/null");

    // ASCOM precedence: range validation before the connection check. A
    // negative slot, or one past the protocol's 16-position ceiling ('F'), is
    // unconditionally invalid; an in-range-but-unverifiable slot needs the
    // hardware slot count and reports NotConnected here (connected coverage
    // below and in ConformU).
    require_alpaca_error([&]() { driver->set_position(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_position(16); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_position(5); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - State machine contracts", "[qhy][filterwheel][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, "/dev/null");

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);

    // Platform 7 DeviceState: Position throws while disconnected and is
    // omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list; no non-compliant "Connected" entry.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") has_timestamp = true;
    }
    REQUIRE_FALSE(has_timestamp);
    // The disconnected list is empty, so the loop above never iterates: the
    // "no Connected entry" claim is only live on a connected driver.
    CHECK(state.empty());

    FakeQhyCfw3 fake(7);
    auto connected = make_driver(fake);
    connected->set_connected(true);
    const auto live = connected->get_device_state();
    REQUIRE_FALSE(live.empty());
    for (const auto& entry : live) CHECK(entry.name != "Connected");
    connected->set_connected(false);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Unsupported methods", "[qhy][filterwheel][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, "/dev/null");

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("QHY CFW3 protocol - slot to command character and back", "[qhy][filterwheel][cfw3][unit]") {
    using alpacacore::vendor::qhy::cfw3_parse_slot;
    using alpacacore::vendor::qhy::cfw3_slot_to_command;

    CHECK(cfw3_slot_to_command(0) == '0');
    CHECK(cfw3_slot_to_command(9) == '9');
    CHECK(cfw3_slot_to_command(10) == 'A');
    CHECK(cfw3_slot_to_command(15) == 'F');
    CHECK_FALSE(cfw3_slot_to_command(16).has_value());
    CHECK_FALSE(cfw3_slot_to_command(-1).has_value());
    for (int slot = 0; slot <= 15; ++slot) {
        CHECK(cfw3_parse_slot(*cfw3_slot_to_command(slot)) == slot);
    }
    CHECK_FALSE(cfw3_parse_slot('G').has_value());
    CHECK_FALSE(cfw3_parse_slot('a').has_value());
    CHECK_FALSE(cfw3_parse_slot('\n').has_value());
}

// ── Connect path over the pty fake ───────────────────────────────────────────

TEST_CASE("QHY CFW3 Filter Wheel Driver - Connects, reads slot count, firmware and position",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    fake.set_position(2);
    auto driver = make_driver(fake);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.count("VRS") == 1);
    CHECK(fake.count("MXP") == 1);
    CHECK(fake.count("NOW") == 1);
    CHECK(driver->get_names().size() == 7);
    CHECK(driver->get_names()[0] == "Filter 1");
    CHECK(driver->get_focus_offsets().size() == 7);
    CHECK(driver->get_device_firmware() == std::string("20181114"));
    // Served from the handshake, no second NOW on the wire.
    CHECK(driver->get_position() == 2);
    CHECK(fake.count("NOW") == 1);

    // A repeated Connect on a healthy wheel keeps its session and cached position.
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 2);
    CHECK(fake.count("VRS") == 1);
    CHECK(fake.count("MXP") == 1);
    CHECK(fake.count("NOW") == 1);

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - The boot byte ends the boot wait early", "[qhy][filterwheel][cfw3][unit]") {
    // The real wheel emits its position ~17 s after the port is opened; the
    // driver must proceed on that byte, not sit out the whole timeout.
    FakeQhyCfw3 fake(7);
    fake.set_position(4);
    alpacacore::vendor::qhy::Cfw3Settings settings;
    settings.boot_timeout_ms = 5000;
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, fake.slave_path(), settings);

    // The open flushes whatever was buffered (a stale arrival reply from the
    // previous session), so the boot byte must land AFTER the open, as it
    // does on hardware: start the async connect, then emit it.
    const auto start = std::chrono::steady_clock::now();
    driver->connect();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    fake.emit_boot_byte();
    while (driver->get_connecting() && std::chrono::steady_clock::now() - start < std::chrono::seconds(8)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    REQUIRE(driver->get_connected());
    CHECK(elapsed < std::chrono::milliseconds(2500));
    CHECK(driver->get_position() == 4);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Boot noise is skipped and the last valid slot is logged",
          "[qhy][filterwheel][cfw3][unit]") {
    std::atomic<bool> saw_boot_slot{false};
    alpacacore::test::CaseLogSink boot_log(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message == "QHYCFW3 finished its post-reset homing at slot 5") saw_boot_slot = true;
    });
    FakeQhyCfw3 fake(7);
    fake.set_position(6);
    auto settings = fast_settings();
    settings.boot_timeout_ms = 3000;
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, fake.slave_path(), settings);

    driver->connect();
    // Send after the initial port flush, as in the normal boot-byte test.
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    // The first eight-byte read is entirely noise. The second has two valid slots
    // separated by a noise byte. The boot report describes slot 4, and NOW returns 6.
    fake.send_raw("!@$%^&*+?2#4?");

    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    REQUIRE(driver->get_connected());
    CHECK(saw_boot_slot.load());
    CHECK(driver->get_position() == 6);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A wheel that answers nothing is refused", "[qhy][filterwheel][cfw3][unit]") {
    // Pre-201409 firmware, or a wheel left in 4-pin mode: MXP/NOW go
    // unanswered and the connect must fail with NotConnected, port released.
    FakeQhyCfw3 fake(7);
    fake.set_old_firmware(true);
    auto driver = make_driver(fake);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    // The port is free again: a second attempt reaches the wire.
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(fake.count("MXP") == 2);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A move reads -1 in transit then the arrived slot",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    fake.set_travel_ms(120);
    auto driver = make_driver(fake);
    driver->set_connected(true);

    driver->set_position(3);
    // The goto returned before the wheel arrived (STANDARD-budget initiator);
    // Position is the moving sentinel until the arrival reply lands.
    CHECK(driver->get_position() == -1);
    CHECK(settle_position(*driver) == 3);
    CHECK(fake.position() == 3);
    CHECK(fake.count("3") == 1);
    // Settled reads come from the cache, never the wire.
    CHECK(fake.count("NOW") == 1);

    driver->set_connected(false);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Slot bounds from the wheel's own count", "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(5);
    auto driver = make_driver(fake);
    driver->set_connected(true);

    require_alpaca_error([&]() { driver->set_position(5); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_position(12); }, alpacacore::AlpacaError::InvalidValue);
    // Nothing was put on the wire for a refused slot.
    CHECK(fake.count("5") == 0);
    CHECK(fake.count("C") == 0);
    // Names/offsets must now match the wheel.
    require_alpaca_error([&]() { driver->set_names({"L", "R"}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_focus_offsets({1, 2, 3}); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE_NOTHROW(driver->set_names({"LRGBH"}));  // shorthand expands to one letter per slot
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R", "G", "B", "H"});
    // Lowercase marks an ordinary name, not a shorthand: it stays one name,
    // which is the wrong length for a 5-slot wheel.
    require_alpaca_error([&]() { driver->set_names({"Clear"}); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R", "G", "B", "H"});
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A same-slot goto never touches the wire", "[qhy][filterwheel][cfw3][unit]") {
    // Pre-201409 firmware is silent on a same-slot goto, so the wait would
    // run to its timeout; skipping the wire is right for every firmware.
    FakeQhyCfw3 fake(7);
    fake.set_position(1);
    auto driver = make_driver(fake);
    driver->set_connected(true);

    driver->set_position(1);
    CHECK(driver->get_position() == 1);
    CHECK(fake.count("1") == 0);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A second goto mid-move is InvalidOperation",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    fake.set_travel_ms(150);
    auto driver = make_driver(fake);
    driver->set_connected(true);

    driver->set_position(4);
    require_alpaca_error([&]() { driver->set_position(2); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(settle_position(*driver) == 4);
    // Once settled the wheel takes the next goto.
    driver->set_position(2);
    CHECK(settle_position(*driver) == 2);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Disconnect during a move cancels the wait and joins",
          "[qhy][filterwheel][cfw3][unit]") {
    // Slot 0 -> 3 is three slots by shortest path: 2400 ms of travel, so an
    // uncancelled wait outlasts the 1000 ms bound below (a one-slot move
    // finished inside the old bound and passed with the cancel deleted).
    std::atomic<int> move_errors{0};
    alpacacore::test::CaseLogSink error_log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
        if (message.find("move to slot 4 failed") != std::string_view::npos) ++move_errors;
    });
    FakeQhyCfw3 fake(7);
    fake.set_travel_ms(800);
    auto driver = make_driver(fake);
    driver->set_connected(true);

    driver->set_position(3);
    REQUIRE(alpacacore::test::wait_until([&] { return fake.count("3") == 1; }, std::chrono::seconds(2)));
    CHECK(driver->get_position() == -1);
    const auto start = std::chrono::steady_clock::now();
    driver->set_connected(false);  // must not wait the full travel, and must not leave the move body running
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(1000));
    CHECK_FALSE(driver->get_connected());
    CHECK(move_errors.load() == 0);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    // The pty carries the arrival reply later; a reconnect handshake must
    // still succeed with that stale byte in the buffer. Wait out the travel
    // (the fake is silent while it turns) before reconnecting.
    const auto settled_by = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    int quiet_polls = 0;
    while (quiet_polls < 10 && std::chrono::steady_clock::now() < settled_by) {
        quiet_polls = fake.quiescent() ? quiet_polls + 1 : 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    REQUIRE(quiet_polls == 10);
    driver->set_connected(true);
    CHECK(driver->get_position() == 3);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - a cancelled move stays cleared after an interrupted Disconnect",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    fake.set_travel_ms(500);
    auto driver = make_driver(fake);
    driver->set_connected(true);
    driver->set_position(3);
    using namespace std::chrono_literals;
    REQUIRE(alpacacore::test::wait_until([&] { return fake.count("3") == 1; }, 2s));
    REQUIRE(driver->get_position() == -1);

    {
        // The protocol has closed the logical connection, but the diagnostic
        // sink interrupts teardown before its final cache clear.
        alpacacore::test::CaseLogSink interrupt(alpacacore::logging::LogLevel::Info,
                                                [](auto, std::string_view message) {
                                                    if (message.starts_with("QHYCFW3 disconnected; "))
                                                        throw std::runtime_error("test disconnect interruption");
                                                });
        REQUIRE_THROWS_WITH(driver->set_connected(false), "test disconnect interruption");
    }
    CHECK_FALSE(driver->get_connected());

    REQUIRE(alpacacore::test::wait_until([&] { return fake.quiescent() && fake.position() == 3; }, 4s));
    driver->set_connected(true);
    CHECK(driver->get_position() == 3);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A failed move makes Position raise until the next Position PUT",
          "[qhy][filterwheel][cfw3][unit]") {
    // The wheel goes silent mid-move (hung MCU): the worker times out. The
    // ASCOM async FAQ makes a failed Position PUT a failed async operation, so
    // Position raises the kept failure (no -1, no live read that invents a
    // slot) until the next Position PUT or a reconnect clears it.
    std::atomic<int> move_errors{0};
    std::atomic<int> move_noise{0};
    alpacacore::test::CaseLogSink error_log(alpacacore::logging::LogLevel::Debug,
                                            [&](auto level, std::string_view message) {
                                                if (level == alpacacore::logging::LogLevel::Error &&
                                                    message.find("move to slot 4 failed") != std::string_view::npos) {
                                                    ++move_errors;
                                                }
                                                if (message.starts_with("QHYCFW3 ignoring non-slot byte during move"))
                                                    ++move_noise;
                                            });
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3Settings settings = fast_settings();
    settings.move_timeout_ms = 300;
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, fake.slave_path(), settings);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 0);

    fake.set_muted(true);
    driver->set_position(3);
    // Wait for the worker to give up: Position stops reading -1.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    bool failed = false;
    std::string message;
    int code = 0;
    while (!failed && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        try {
            failed = driver->get_position() != -1;
            if (failed) FAIL("Position returned a slot after a failed move");
        } catch (const alpacacore::AlpacaException& ex) {
            failed = true;
            message = ex.what();
            code = ex.error_code();
        }
    }
    REQUIRE(failed);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message.find("move to slot 4 failed") != std::string::npos);
    CHECK(message.find("did not report arrival at slot 4 within 300 ms") != std::string::npos);
    CHECK(move_errors.load() == 1);
    CHECK(move_noise.load() == 0);
    // Kept: a second read raises the same failure and puts nothing on the wire.
    const int now_before = fake.count("NOW");
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    CHECK(fake.count("NOW") == now_before);

    // The wheel reached slot 3 but sent no reply. Returning to the last confirmed slot must send
    // a real move because the driver no longer knows where the wheel is.
    REQUIRE(fake.position() == 3);
    fake.set_muted(false);
    driver->set_position(0);
    CHECK(settle_position(*driver) == 0);
    CHECK(fake.count("0") == 1);
    CHECK(fake.position() == 0);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A reconnect clears a failed move", "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3Settings settings = fast_settings();
    settings.move_timeout_ms = 300;
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, fake.slave_path(), settings);
    driver->set_connected(true);

    fake.set_muted(true);
    driver->set_position(3);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    bool failed = false;
    while (!failed && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        try {
            (void)driver->get_position();
        } catch (const alpacacore::AlpacaException&) {
            failed = true;
        }
    }
    REQUIRE(failed);

    fake.set_muted(false);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK_NOTHROW(driver->get_position());
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A disconnect between Position's check and its read is NotConnected",
          "[qhy][filterwheel][cfw3][unit]") {
    // #1699: get_position() checked the connection, then took the state lock,
    // and a teardown in between had cleared the cache, so the read fell
    // through to the "position unknown" DriverException.
    FakeQhyCfw3 fake(7);
    auto driver = make_driver(fake);
    driver->set_connected(true);
    REQUIRE(driver->get_position() >= 0);

    alpacacore::vendor::qhy::seams_for_testing(*driver).position_read_gap.set([&driver] {
        alpacacore::vendor::qhy::seams_for_testing(*driver).position_read_gap.set({});
        driver->set_connected(false);
    });
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());

    bool entered_read_path = false;
    alpacacore::vendor::qhy::seams_for_testing(*driver).position_read_gap.set([&] { entered_read_path = true; });
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(entered_read_path);
    alpacacore::vendor::qhy::seams_for_testing(*driver).position_read_gap.set({});
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - reconnecting a held port logs only real disconnects",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    const auto expected_message = "QHYCFW3 disconnected; " + fake.slave_path();
    std::atomic<int> disconnects{0};
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.find(expected_message) != std::string_view::npos) ++disconnects;
    });
    auto driver = make_driver(fake);
    driver->set_connected(true);

    driver->set_connected(false);
    CHECK(disconnects.load() == 1);
    driver->set_connected(false);
    CHECK(disconnects.load() == 1);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(disconnects.load() == 1);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A severed link reads disconnected and reconnects",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    auto driver = make_driver(fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.sever();
    // The pty's node goes with it, so the Connected getter finds the loss with
    // no transaction (issue #3481). The kernel removes the node once the fake's
    // poller lets go of the master, up to one poll interval later: wait for it.
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(2)));
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    // Static data keeps answering.
    CHECK(driver->get_names().size() == 7);
    // Connected=true over the lost link is a real reconnect attempt, not the
    // idempotent no-op (#527): the port is gone, so it refuses.
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    // Connected=false on the lost link still tears down cleanly.
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A reconnect on the same port skips the boot wait",
          "[qhy][filterwheel][cfw3][unit]") {
    // ConformU's Platform 7 Connect() abandons the device after 5 s of
    // Connecting, and the wheel's post-reset boot is ~17 s, so the port is
    // held open across disconnects: only the first connect waits.
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3Settings settings;
    settings.boot_timeout_ms = 1500;
    settings.reply_timeout_ms = 300;
    std::atomic<bool> drained_old_data{false};
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message.find("; drained stale") != std::string_view::npos) drained_old_data = true;
    });
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, fake.slave_path(), settings);

    auto first = std::chrono::steady_clock::now();
    driver->set_connected(true);
    CHECK(std::chrono::steady_clock::now() - first >= std::chrono::milliseconds(1400));
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    fake.send_raw("stale");
    REQUIRE(alpacacore::test::wait_until([&] {
        int pending = 0;
        return ::ioctl(fake.keepalive_fd(), FIONREAD, &pending) == 0 && pending == 5;
    }));

    const auto again = std::chrono::steady_clock::now();
    driver->set_connected(true);
    CHECK(std::chrono::steady_clock::now() - again < std::chrono::milliseconds(700));
    REQUIRE(driver->get_connected());
    CHECK(fake.count("MXP") == 2);  // the handshake still runs on every connect
    CHECK_FALSE(drained_old_data.load());
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A goto racing a disconnect never outlives the cancel",
          "[qhy][filterwheel][cfw3][unit]") {
    // PR #536 review: cancel_and_join_move() used to store the cancel flag
    // BEFORE taking the handle lock, and set_position() clears that flag
    // under the lock before spawning its worker. A goto that slipped in
    // between wiped the cancel, and the synchronous disconnect then sat out
    // the entire move (40 s by default, against the ~5 s an ASCOM client
    // gives Disconnect). Race the two from separate threads, many times, with
    // a travel time long enough that a lost cancel is unmistakable. Unforced,
    // the main-thread disconnect always won and no goto reached the wire (0 of
    // 25 rounds), so the cancel was never exercised: odd rounds wait for the
    // goto to be on the wire before disconnecting, even rounds stay a raw race.
    FakeQhyCfw3 fake(7);
    fake.set_travel_ms(1500);
    alpacacore::vendor::qhy::Cfw3Settings settings = fast_settings();
    settings.move_timeout_ms = 4000;
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, fake.slave_path(), settings);

    int gotos_seen = 0;
    int rounds_on_wire = 0;
    for (int round = 0; round < 25; ++round) {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        const int target = 1 + (round % 6);
        gotos_seen = fake.count(std::string(1, static_cast<char>('0' + target)));
        std::thread mover([&] {
            try {
                driver->set_position(target);
            } catch (const alpacacore::AlpacaException&) {
                // NotConnected when the disconnect won: the expected outcome.
            }
        });
        if (round % 2 == 1) {
            const std::string goto_char(1, static_cast<char>('0' + target));
            const auto on_wire_by = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (fake.count(goto_char) <= gotos_seen && std::chrono::steady_clock::now() < on_wire_by) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            REQUIRE(fake.count(goto_char) > gotos_seen);
        }
        const auto start = std::chrono::steady_clock::now();
        driver->set_connected(false);
        const auto took = std::chrono::steady_clock::now() - start;
        mover.join();
        CHECK(took < std::chrono::milliseconds(800));
        CHECK_FALSE(driver->get_connected());
        // If the goto reached the wire the fake is mid-travel and, like the
        // real wheel, silent until it arrives; a reconnect handshake during
        // that window would time out. Wait until the fake has read and handled
        // everything the driver wrote. Counting the goto right after the join
        // is not enough: the byte can still be on its way to the fake's
        // reader, and under the -O0 coverage build it often was, so the round
        // skipped the wait and the next handshake met a travelling wheel. The
        // pty hands a write to the master side asynchronously, so quiescent()
        // must hold for a stretch, not once. Worst case is the fake's
        // shortest-path distance times its travel time (3 slots x 1.5 s from
        // slot 0), plus slack.
        const auto settled_by = std::chrono::steady_clock::now() + std::chrono::seconds(7);
        int quiet_polls = 0;
        while (quiet_polls < 10 && std::chrono::steady_clock::now() < settled_by) {
            quiet_polls = fake.quiescent() ? quiet_polls + 1 : 0;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        REQUIRE(quiet_polls == 10);
        const std::string goto_char(1, static_cast<char>('0' + target));
        if (fake.count(goto_char) > gotos_seen) {
            gotos_seen = fake.count(goto_char);
            REQUIRE(fake.position() == target);
            ++rounds_on_wire;
        }
    }
    // The forced rounds reached the wire, so the cancel was really raced.
    REQUIRE(rounds_on_wire >= 12);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - A reconnect mid-move waits out the arrival byte",
          "[qhy][filterwheel][cfw3][unit]") {
    // PR #536 review Note: with the port held open, a reconnect that lands
    // while the wheel is still turning must not read the arrival byte as the
    // MXP or NOW answer. The fake is silent during travel like the real wheel
    // and emits the slot on arrival; the handshake drains until idle first,
    // and a count below the position is refused outright.
    FakeQhyCfw3 fake(7);
    fake.set_travel_ms(120);
    auto driver = make_driver(fake);
    driver->set_connected(true);
    driver->set_position(5);
    CHECK(driver->get_position() == -1);
    // On a pty the bounded drain sees an empty TIOCOUTQ and returns while the
    // goto byte is still unread in the buffer, and the held-port reconnect
    // flushes the line (tcflush); a real UART would have sent it. Wait until the
    // fake has taken the byte so the wheel is really mid-travel when the
    // reconnect lands.
    const auto seen_by = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (fake.count("5") == 0 && std::chrono::steady_clock::now() < seen_by) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    REQUIRE(fake.count("5") > 0);
    driver->set_connected(false);  // cancels the wait; the fake keeps turning
    // Reconnect at once: the arrival '5' is still to come. The first attempt
    // must succeed: a retry loop would swallow a handshake that read the
    // arrival byte as its MXP or NOW answer.
    REQUIRE_NOTHROW(driver->set_connected(true));
    REQUIRE(driver->get_connected());
    // Whatever the timing, the wheel's real geometry survived the reconnect.
    CHECK(driver->get_names().size() == 7);
    // The arrival byte was drained, not swallowed into the VRS answer.
    CHECK(driver->get_device_firmware() == std::string("20181114"));
    CHECK(driver->get_position() == 5);
    REQUIRE_NOTHROW(driver->set_position(6));
    CHECK(settle_position(*driver) == 6);
}

// Issue #528: a synchronous disconnect that lands while a synchronous connect is inside the handshake (the gate holds
// the VRS answer) must not be dropped. Without transition_mutex_ thread B saw "not connected" and returned as a no-op
// while A stored true.
TEST_CASE("QHY CFW3 Filter Wheel Driver - sync disconnect during sync connect is not dropped",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    auto driver = make_driver(fake);
    alpacacore::test::ConnectHoldGate gate;
    fake.hold_next_reply(std::chrono::milliseconds(1));  // held until the gate opens, not for this time
    std::thread a([&] {
        try {
            driver->set_connected(true);
        } catch (const std::exception&) {
        }
    });
    const bool held = gate.wait_entered(std::chrono::seconds(4));
    std::atomic<bool> b_returned{false};
    int disconnect_code = 0;
    std::thread b([&] {
        disconnect_code = alpacacore::test::worker_code_of([&] { driver->set_connected(false); });
        b_returned.store(true);
    });
    // Only a dropped disconnect returns while the connect is held: give it the time to do so.
    const bool dropped =
        alpacacore::test::wait_until([&] { return b_returned.load(); }, std::chrono::milliseconds(200));
    gate.release();
    a.join();
    b.join();

    CHECK(held);
    CHECK_FALSE(dropped);
    CHECK(disconnect_code == 0);
    CHECK(driver->get_connected() == false);
    CHECK(fake.connects() == 1);
    driver->set_connected(false);
}

// #508 item 1: a saved serial entry with an empty portPath is registered so it stays listed; its
// connect refuses in words the operator can act on instead of opening "" or auto-detecting.
TEST_CASE("QHY CFW3 Filter Wheel Driver - Connect with empty serial port names portPath", "[qhy][cfw3][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, "");
    std::string message;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
    }
    CHECK(message.find("portPath") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// #2038: a goto on a wheel that is not taking data fails inside the drain bound and Position raises the kept
// failure naming the replug, instead of the exchange parking in tcdrain() forever with the port held.
TEST_CASE("QHY CFW3 Filter Wheel Driver - A wheel not taking data fails the move inside the drain bound",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    auto driver = make_driver(fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    alpacacore::test::StalledOutqGuard stalled;
    const auto started = std::chrono::steady_clock::now();
    driver->set_position(3);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    std::string message;
    int code = 0;
    bool failed = false;
    while (!failed && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        try {
            if (driver->get_position() != -1) FAIL("Position returned a slot after a move the wheel never took");
        } catch (const alpacacore::AlpacaException& ex) {
            failed = true;
            message = ex.what();
            code = ex.error_code();
        }
    }
    const auto elapsed = std::chrono::steady_clock::now() - started;
    REQUIRE(failed);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(message.find("not taking data") != std::string::npos);
    CHECK(message.find("unplug and replug") != std::string::npos);
    CHECK(elapsed < std::chrono::milliseconds(2500));  // the 500 ms drain bound, not the 3 s move timeout
    CHECK(driver->get_connected());                    // the node is still there: not a lost link
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - Link loss follows decision 0009 (#2065)",
          "[qhy][filterwheel][cfw3][unit][link_loss]") {
    FakeQhyCfw3 fake(7);
    auto driver = make_driver(fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    // A clean Disconnect is not a loss: no stamp.
    driver->set_connected(false);
    CHECK_FALSE(alpacacore::vendor::qhy::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(true);

    // Pull it during a move: the goto's read meets the dead port, or the
    // Connected getter the removed node (issue #3481), whichever runs first.
    fake.set_travel_ms(1000);
    driver->set_position(2);
    REQUIRE(alpacacore::test::wait_until([&] { return fake.count("2") == 1; }));
    fake.sever();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (driver->get_connected() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    // One fault text, kept until the next Connect or Disconnect.
    CHECK(driver->get_link_fault().find("link lost") != std::string::npos);
    // Stamped once, and consume clears it.
    CHECK(alpacacore::vendor::qhy::consume_link_lost_at_for_testing(*driver).has_value());
    CHECK_FALSE(alpacacore::vendor::qhy::consume_link_lost_at_for_testing(*driver).has_value());
    CHECK_FALSE(driver->get_link_fault().empty());
    // A client Disconnect clears it.
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("QHY CFW3 protocol - link loss is stamped on the task clock (#2065)",
          "[qhy][filterwheel][cfw3][unit][link_loss]") {
    FakeQhyCfw3 fake(7);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper(clock);
    alpacacore::vendor::qhy::Cfw3ConnectionConfig config;
    config.serial_port = fake.slave_path();
    config.boot_timeout_ms = fast_settings().boot_timeout_ms;
    config.reply_timeout_ms = fast_settings().reply_timeout_ms;
    config.move_timeout_ms = fast_settings().move_timeout_ms;
    wrapper.connect(config);

    fake.sever();
    require_alpaca_error([&]() { wrapper.get_position(); }, alpacacore::AlpacaError::NotConnected);
    const auto lost = wrapper.consume_link_lost_at();
    REQUIRE(lost.has_value());
    CHECK(*lost == clock.now());
}

// Issue #2262: the CFW3's errno verdict is now the shared util::SerialLink one. EBADF on the wheel's own fd stays a
// lost link (this wrapper already counted it in its own list, now gone), with the vendor text, the stamp and the
// port release it had, and a disconnect() clears the loss, the link's verdict included.
TEST_CASE("QHY CFW3 protocol - EBADF on a command write is a lost link (#2262)",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue2262]") {
    FakeQhyCfw3 fake(7);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper(clock);
    alpacacore::vendor::qhy::Cfw3ConnectionConfig config;
    config.serial_port = fake.slave_path();
    config.boot_timeout_ms = fast_settings().boot_timeout_ms;
    config.reply_timeout_ms = fast_settings().reply_timeout_ms;
    config.move_timeout_ms = fast_settings().move_timeout_ms;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    (void)wrapper.connect(config);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(wrapper.link_alive());
    REQUIRE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));  // the NOW write meets EBADF

    require_alpaca_error([&]() { (void)wrapper.get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_fault() == "QHYCFW3 link lost on " + fake.slave_path());
    CHECK(alpacacore::test::fds_open_on(fake.slave_path()) == before);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    const auto lost = wrapper.consume_link_lost_at();
    REQUIRE(lost.has_value());
    CHECK(*lost == clock.now());
    require_alpaca_error([&]() { (void)wrapper.get_position(); }, alpacacore::AlpacaError::NotConnected);

    wrapper.disconnect();
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
}

// Falsified by: qhy_cfw3_protocol_wrapper.cpp Impl::link_alive() returning !link_lost_ without
// link_.note_unplugged() (an idle wheel keeps Connected true until the next Position PUT, issue #3481)
TEST_CASE("QHY CFW3 Filter Wheel Driver - an idle pull reads Connected false before any command",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    FakeQhyCfw3 fake(7);
    FakeQhyCfw3 replugged(7);
    alpacacore::test::ReplugPort port(fake);
    std::atomic<int> losses{0};
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Info, [&](auto level, std::string_view m) {
        if (level == alpacacore::logging::LogLevel::Error && m.find("link lost") != std::string_view::npos) ++losses;
    });
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, port.path.string(), fast_settings());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string old_pts = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(old_pts));

    fake.sever();  // nothing is on the wire: no exchange meets the dead fd
    // The kernel removes the node once the fake's poller lets go of the master: wait for that, not for I/O.
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(2)));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(old_pts));  // the getter released it
    // Only the node check sets this text; a failed exchange would publish "QHYCFW3 link lost on <port>".
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK(alpacacore::vendor::qhy::consume_link_lost_at_for_testing(*driver).has_value());
    CHECK(losses.load() == 1);  // logged once, however many getters ran

    // Only a client Connect reopens it, with no Disconnect first.
    port.replug(replugged);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(replugged.connects() == 1);
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// Falsified by: qhy_cfw3_protocol_wrapper.cpp Impl::connect() taking the held-port path without
// link_.note_unplugged() (the first Connect after a pull while disconnected handshakes on the dead held fd and
// fails, issue #3481)
TEST_CASE("QHY CFW3 Filter Wheel Driver - a wheel pulled and replugged while disconnected is reopened by Connect",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    FakeQhyCfw3 fake(7);
    FakeQhyCfw3 replugged(7);
    alpacacore::test::ReplugPort port(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, port.path.string(), fast_settings());
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int held = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(held >= 0);
    driver->set_connected(false);
    const std::string old_pts = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(old_pts));  // held across the Disconnect

    fake.sever();
    // The node goes once the fake's poller lets go of the master; the held fd sees it as no links left.
    REQUIRE(alpacacore::test::wait_until(
        [&] {
            struct stat node {};
            return ::fstat(held, &node) == 0 && node.st_nlink == 0;
        },
        std::chrono::seconds(2)));
    port.replug(replugged);
    REQUIRE_NOTHROW(driver->set_connected(true));  // the first Connect, not a retry
    REQUIRE(driver->get_connected());
    CHECK(replugged.connects() == 1);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(old_pts));
    REQUIRE_NOTHROW(driver->set_connected(false));
}

// A Connected check while disconnected latches the pull on the held port first, so the Connect's own node check finds
// nothing new: the latch alone must send it to reopen the port.
// Falsified by: qhy_cfw3_protocol_wrapper.cpp connect() reading link_.lost() as false in its held-port check (the
// Connect runs its handshake on the dead fd and fails)
TEST_CASE("QHY CFW3 protocol - a pull a Connected check latched while disconnected is reopened by Connect",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    FakeQhyCfw3 fake(7);
    FakeQhyCfw3 replugged(7);
    alpacacore::test::ReplugPort port(fake);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    auto config = wrapper_config(fake);
    config.serial_port = port.path.string();
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    (void)wrapper.connect(config);
    const int held = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(held >= 0);
    wrapper.disconnect();

    fake.sever();
    REQUIRE(alpacacore::test::wait_until(
        [&] {
            struct stat node {};
            return ::fstat(held, &node) == 0 && node.st_nlink == 0;
        },
        std::chrono::seconds(2)));
    (void)wrapper.link_alive();  // latches the pull; a logically disconnected wheel keeps the port
    port.replug(replugged);
    REQUIRE_NOTHROW((void)wrapper.connect(config));
    CHECK(wrapper.is_connected());
    CHECK(replugged.connects() == 1);
    wrapper.disconnect();
}

namespace {

// A goto that holds the wrapper's I/O lock, parked at its "ignoring non-slot byte" log line (no fd access while
// parked), so a pull is found by the Connected check while the move owns the port (issue #3481). start_and_pull() parks
// it; let_go() lets it go on, after the case set cancel or not.
struct MoveParkedOnLog {
    FakeQhyCfw3 fake{7};
    alpacacore::test::FakeTaskClock clock;
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper{clock};
    std::string port;
    alpacacore::test::Latch parked;
    std::atomic<bool> park_once{true};
    std::atomic<int> losses{0};    // ERROR "link lost" lines
    std::atomic<int> releases{0};  // DEBUG "released after the link loss" lines
    alpacacore::test::CaseLogSink log{
        alpacacore::logging::LogLevel::Debug, [this](alpacacore::logging::LogLevel level, std::string_view m) {
            if (level == alpacacore::logging::LogLevel::Error && m.find("link lost") != std::string_view::npos)
                ++losses;
            if (m.find("released after the link loss") != std::string_view::npos) ++releases;
            if (m.find("ignoring non-slot byte") != std::string_view::npos && park_once.exchange(false)) parked.block();
        }};
    std::atomic<bool> cancel{false};
    std::atomic<int> move_code{-2};
    std::thread mover;

    MoveParkedOnLog() = default;
    MoveParkedOnLog(const MoveParkedOnLog&) = delete;
    MoveParkedOnLog& operator=(const MoveParkedOnLog&) = delete;
    ~MoveParkedOnLog() { let_go(); }

    // Connect, start a goto that never arrives, park it, pull the wheel and wait for the Connected check to see it.
    void start_and_pull() {
        auto config = wrapper_config(fake);
        config.move_timeout_ms = 20000;  // the move ends only when the case lets it go
        (void)wrapper.connect(config);
        port = fake.slave_path();
        fake.set_travel_ms(20000);  // no arrival byte before the pull
        mover = std::thread([this] {
            move_code.store(alpacacore::test::worker_code_of([this] { (void)wrapper.goto_slot(2, cancel); }));
        });
        REQUIRE(alpacacore::test::wait_until([&] { return fake.count("2") == 1; }));
        fake.send_raw("x");
        REQUIRE(parked.wait_entered());
        fake.sever();
        // The kernel removes the node once the fake lets go of the master; the move holds the I/O lock meanwhile.
        REQUIRE(alpacacore::test::wait_until([&] { return !wrapper.link_alive(); }, std::chrono::seconds(2)));
    }

    void let_go() {
        parked.release();
        if (mover.joinable()) mover.join();
    }
};

}  // namespace

// Falsified by: qhy_cfw3_protocol_wrapper.cpp Impl::publish_link_loss() dropping the link_lost_.load() test (the
// move's own fail_link_locked() publishes the loss a second time over the getter's text, issue #3481)
TEST_CASE("QHY CFW3 protocol - a pull found while a move holds the port is released by that move at the dead fd",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    MoveParkedOnLog rig;
    rig.start_and_pull();
    CHECK_FALSE(rig.wrapper.link_alive());  // a later check leaves the port alone too
    // Found and published while the move held the port: the port is the move's to release.
    CHECK(rig.losses.load() == 1);
    CHECK(alpacacore::util::is_serial_port_in_use(rig.port));
    CHECK(rig.wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());

    rig.let_go();  // the move reads the dead fd next
    CHECK(rig.move_code.load() == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.port));
    CHECK_FALSE(rig.wrapper.is_connected());
    CHECK(rig.releases.load() == 1);
    // The getter's text, stamp and ERROR line stand; the move only released the port.
    CHECK(rig.losses.load() == 1);
    CHECK(rig.wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK(rig.wrapper.consume_link_lost_at().has_value());
    CHECK_FALSE(rig.wrapper.link_alive());
}

// Falsified by: qhy_cfw3_protocol_wrapper.cpp Impl::link_alive() dropping its else-if release_lost_port() call (a
// move whose wait was cancelled after the pull leaves the dead port held until the next Connect, issue #3481)
TEST_CASE(
    "QHY CFW3 protocol - a pull found while a move holds the port is released by the next check after a "
    "cancelled wait",
    "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    MoveParkedOnLog rig;
    rig.start_and_pull();
    CHECK(rig.losses.load() == 1);

    rig.cancel.store(true);
    rig.let_go();  // the wait ends on the cancel flag without touching the fd
    CHECK(rig.move_code.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK(alpacacore::util::is_serial_port_in_use(rig.port));  // nothing has released it yet
    CHECK(rig.releases.load() == 0);

    CHECK_FALSE(rig.wrapper.link_alive());  // finds the I/O lock free: releases the port
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.port));
    CHECK_FALSE(rig.wrapper.is_connected());
    CHECK(rig.releases.load() == 1);
    CHECK(rig.losses.load() == 1);  // published once, by the check that found the pull
    CHECK(rig.wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    require_alpaca_error([&] { (void)rig.wrapper.get_position(); }, alpacacore::AlpacaError::NotConnected);
}

// Falsified by: qhy_cfw3_protocol_wrapper.cpp Impl::release_lost_port() returning unless link_lost_ is set (a
// latched pull whose publish threw is never published: Connected stays true on a dead port, issue #3481)
TEST_CASE("QHY CFW3 protocol - a pull whose loss stamp throws is published by a later Connected check",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    FakeQhyCfw3 fake(7);
    alpacacore::test::TaskClockWithReadHook clock;  // on_now runs on this thread only, the one that checks
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper(clock);
    std::atomic<int> losses{0};
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view m) {
        if (m.find("link lost") != std::string_view::npos) ++losses;
    });
    const std::string port = fake.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    (void)wrapper.connect(wrapper_config(fake));
    const int held = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(held >= 0);
    int stamp_failures = 0;
    clock.on_now = [&] {
        if (stamp_failures < 2) {
            ++stamp_failures;
            throw std::runtime_error("loss stamp failed");
        }
    };

    fake.sever();
    REQUIRE(alpacacore::test::wait_until(
        [&] {
            struct stat node {};
            return ::fstat(held, &node) == 0 && node.st_nlink == 0;
        },
        std::chrono::seconds(2)));
    // The check that latches the pull fails to stamp it, and so does the next one that retries the publish: neither
    // escapes the noexcept check, and neither publishes or releases.
    (void)wrapper.link_alive();
    CHECK(stamp_failures == 1);
    (void)wrapper.link_alive();
    CHECK(stamp_failures == 2);
    CHECK(wrapper.link_fault().empty());
    CHECK(alpacacore::util::is_serial_port_in_use(port));

    CHECK_FALSE(wrapper.link_alive());  // the stamp works now: published once and released
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK(wrapper.consume_link_lost_at().has_value());
    CHECK(losses.load() == 1);
}

// Falsified by: qhy_cfw3_protocol_wrapper.cpp:526 lose_unplugged_link() taking the busy path with the I/O lock free
// (the port stays claimed until another check), and :540 leaving connected_ set (is_connected() stays true)
TEST_CASE("QHY CFW3 protocol - the check that finds an idle pull releases the port itself",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));
    const std::string port = fake.slave_path();
    REQUIRE(alpacacore::util::is_serial_port_in_use(port));

    fake.sever();
    // wait_until() stops at the first check that reads false: no later check has run.
    REQUIRE(alpacacore::test::wait_until([&] { return !wrapper.link_alive(); }, std::chrono::seconds(2)));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK_FALSE(wrapper.is_connected());
}

// The check latches the pull while a move holds the I/O lock. Before it publishes, the move ends and the client
// disconnects and connects another wheel: the loss belongs to the old session.
// Falsified by: qhy_cfw3_protocol_wrapper.cpp:610 clear_link_loss() without session_.fetch_add(1) (the old pull is
// published on the new wheel: Connected reads false)
TEST_CASE("QHY CFW3 protocol - a pull found before a reconnect is not published on the new session",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    FakeQhyCfw3 pulled(7);
    FakeQhyCfw3 next(7);
    alpacacore::test::TaskClockWithReadHook clock;  // on_now runs on this thread only, the one that checks
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper(clock);
    alpacacore::test::Latch parked;
    std::atomic<bool> park_once{true};
    std::atomic<int> losses{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Debug, [&](auto level, std::string_view m) {
        if (level == alpacacore::logging::LogLevel::Error && m.find("link lost") != std::string_view::npos) ++losses;
        if (m.find("ignoring non-slot byte") != std::string_view::npos && park_once.exchange(false)) parked.block();
    });
    auto config = wrapper_config(pulled);
    config.move_timeout_ms = 20000;
    (void)wrapper.connect(config);
    pulled.set_travel_ms(20000);
    std::atomic<bool> cancel{false};
    auto move = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { (void)wrapper.goto_slot(2, cancel); });
    });
    const bool sent = alpacacore::test::wait_until([&] { return pulled.count("2") == 1; });
    pulled.send_raw("x");
    const bool held = parked.wait_entered();
    int move_code = -1;
    bool reconnected = false;
    clock.on_now = [&] {
        if (reconnected) return;
        reconnected = true;
        cancel.store(true);
        parked.release();
        move_code = move.get();
        wrapper.disconnect();
        (void)wrapper.connect(wrapper_config(next));
    };

    pulled.sever();
    const bool found = alpacacore::test::wait_until(
        [&] {
            (void)wrapper.link_alive();
            return reconnected;
        },
        std::chrono::seconds(5));
    cancel.store(true);
    parked.release();  // a case that failed above must not leave the move parked
    REQUIRE(sent);
    REQUIRE(held);
    REQUIRE(found);
    CHECK(move_code == alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.link_alive());
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_fault().empty());
    CHECK(losses.load() == 0);
}

// A Connect that is still in its handshake has no session to lose: the handshake itself fails on the dead port.
// Falsified by: qhy_cfw3_protocol_wrapper.cpp:611 clear_link_loss() setting session_live_ whatever @p live says (the
// check publishes the pull as a lost link of a wheel that never connected)
TEST_CASE("QHY CFW3 protocol - a pull found during the handshake fails the Connect and is not a lost link",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3481]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    alpacacore::test::Latch handshake;
    std::atomic<bool> hold_once{true};
    std::atomic<int> losses{0};
    std::atomic<int> releases{0};  // DEBUG "released after the link loss": a session's release, never a handshake's
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Trace, [&](auto level, std::string_view m) {
        if (level == alpacacore::logging::LogLevel::Error && m.find("link lost") != std::string_view::npos) ++losses;
        if (m.find("released after the link loss") != std::string_view::npos) ++releases;
        if (m.starts_with("QHYCFW3 reply: ") && hold_once.exchange(false)) handshake.block();
    });
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    auto connecting = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { (void)wrapper.connect(wrapper_config(fake)); });
    });
    REQUIRE(handshake.wait_entered());
    const int held = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(held >= 0);

    fake.sever();
    REQUIRE(alpacacore::test::wait_until(
        [&] {
            struct stat node {};
            return ::fstat(held, &node) == 0 && node.st_nlink == 0;
        },
        std::chrono::seconds(2)));
    (void)wrapper.link_alive();  // finds the node gone
    CHECK(wrapper.link_fault().empty());
    CHECK(losses.load() == 0);
    handshake.release();
    CHECK(connecting.get() == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.consume_link_lost_at().has_value());
    // Falsified by: qhy_cfw3_protocol_wrapper.cpp:268 connect() setting `in_connect_ = false` (the handshake's dead
    // fd goes through a session's loss path and logs a release)
    CHECK(releases.load() == 0);
}

namespace {

// The wheel a Disconnect and a Connect moved to while a getter sat between its read of the old pull and the lock is
// up: its port is open, nothing was published and Connected reads true.
void require_new_wheel_up(alpacacore::vendor::qhy::Cfw3ProtocolWrapper& wrapper, const FakeQhyCfw3& next,
                          const std::atomic<int>& losses) {
    CHECK(alpacacore::util::is_serial_port_in_use(next.slave_path()));
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
    CHECK(losses.load() == 0);
}

}  // namespace

// The check that latches a pull is held before it tries the I/O lock; a Disconnect and a Connect to another wheel run
// meanwhile (#3808).
// Falsified by: qhy_cfw3_protocol_wrapper.cpp:536 lose_unplugged_link() re-checking `!connected_` without
// `!link_.lost()` (the old pull is published on the new wheel and its port closed)
TEST_CASE("QHY CFW3 protocol - a pull latched before a reconnect never closes the new wheel's port",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3808]") {
    FakeQhyCfw3 pulled(7);
    FakeQhyCfw3 next(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    std::atomic<int> losses{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view m) {
        if (m.find("link lost") != std::string_view::npos) ++losses;
    });
    (void)wrapper.connect(wrapper_config(pulled));

    pulled.sever();
    REQUIRE(alpacacore::test::hold_in_link_loss_gap([&] { (void)wrapper.link_alive(); },
                                                    [&] {
                                                        wrapper.disconnect();
                                                        (void)wrapper.connect(wrapper_config(next));
                                                    }));
    require_new_wheel_up(wrapper, next, losses);
}

// A loss already published and released: the next check goes to release it and is held before it tries the I/O
// lock, while a Disconnect and a Connect to another wheel run (#3808).
// Falsified by: qhy_cfw3_protocol_wrapper.cpp:557 release_lost_port() re-checking `link_lost_.load()` as true, or
// `link_.lost()` as true (either way the old loss is published on the new wheel and its port closed)
TEST_CASE("QHY CFW3 protocol - a lost link released before a reconnect never closes the new wheel's port",
          "[qhy][filterwheel][cfw3][unit][link-lost][issue3808]") {
    FakeQhyCfw3 pulled(7);
    FakeQhyCfw3 next(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(pulled));
    pulled.sever();
    REQUIRE(alpacacore::test::wait_until([&] { return !wrapper.link_alive(); }, std::chrono::seconds(2)));
    REQUIRE_FALSE(wrapper.is_connected());  // published and released by that check
    std::atomic<int> losses{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view m) {
        if (m.find("link lost") != std::string_view::npos) ++losses;
    });

    REQUIRE(alpacacore::test::hold_in_link_loss_gap([&] { (void)wrapper.link_alive(); },
                                                    [&] {
                                                        wrapper.disconnect();
                                                        (void)wrapper.connect(wrapper_config(next));
                                                    }));
    require_new_wheel_up(wrapper, next, losses);
}

TEST_CASE("FakeQhyCfw3 - set_reply answers a query with the given bytes and send_raw writes unasked",
          "[qhy][filterwheel][cfw3][unit][fake]") {
    FakeQhyCfw3 fake(7);
    const int fd = ::open(fake.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    REQUIRE(fd >= 0);
    struct termios tty {};
    REQUIRE(::tcgetattr(fd, &tty) == 0);
    ::cfmakeraw(&tty);
    REQUIRE(::tcsetattr(fd, TCSANOW, &tty) == 0);

    REQUIRE(::write(fd, "MXP", 3) == 3);
    CHECK(read_for(fd, 200) == "7");
    fake.set_reply("MXP", "77");
    REQUIRE(::write(fd, "MXP", 3) == 3);
    CHECK(read_for(fd, 200) == "77");
    REQUIRE(::write(fd, "NOW", 3) == 3);  // only the query it names changes
    CHECK(read_for(fd, 200) == "0");
    fake.send_raw("x5");
    CHECK(read_for(fd, 200) == "x5");
    ::close(fd);
}

TEST_CASE("QHY CFW3 protocol - a second connect while connected is InvalidOperation",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));
    const int handshakes = fake.connects();

    require_alpaca_error([&]() { (void)wrapper.connect(wrapper_config(fake)); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.is_connected());
    CHECK(fake.connects() == handshakes);  // refused before the wire
}

TEST_CASE("QHY CFW3 protocol - reconnecting to a different port releases the previous wheel",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 first(7);
    FakeQhyCfw3 second(5);
    first.set_position(2);
    second.set_position(4);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    const auto initial = wrapper.connect(wrapper_config(first));
    REQUIRE(initial.position == 2);
    wrapper.disconnect();
    REQUIRE(alpacacore::util::is_serial_port_in_use(first.slave_path()));

    const auto replacement = wrapper.connect(wrapper_config(second));
    CHECK(replacement.slot_count == 5);
    CHECK(replacement.position == 4);
    CHECK(first.connects() == 1);
    CHECK(second.connects() == 1);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(first.slave_path()));
    CHECK(alpacacore::util::is_serial_port_in_use(second.slave_path()));
}

TEST_CASE("QHY CFW3 protocol - an empty port never enters the held-port reconnect path",
          "[qhy][filterwheel][cfw3][unit]") {
    bool reported_held_port = false;
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message.find("held open since the last session") != std::string_view::npos) reported_held_port = true;
    });
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    alpacacore::vendor::qhy::Cfw3ConnectionConfig config;
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.connect(config); }, &message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(message.starts_with("Serial port "));
    CHECK_FALSE(reported_held_port);
    CHECK_FALSE(wrapper.is_connected());
}

TEST_CASE("QHY CFW3 protocol - an interrupted boot read does not consume the queued slot",
          "[qhy][filterwheel][cfw3][unit]") {
    struct FailBootRead {
        alpacacore::util::TtyReadFn previous;

        FailBootRead() : previous(alpacacore::util::tty_read_syscall_for_testing().exchange(read)) { pending() = true; }
        ~FailBootRead() { alpacacore::util::tty_read_syscall_for_testing().store(previous); }
        static bool& pending() {
            static thread_local bool fail = false;
            return fail;
        }
        static ssize_t read(int fd, void* data, std::size_t len) {
            if (std::exchange(pending(), false)) {
                errno = EINVAL;
                return -1;
            }
            return ::read(fd, data, len);
        }
    };
    FakeQhyCfw3 fake(7);
    std::atomic<bool> reported_boot{false};
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.starts_with("QHYCFW3 finished its post-reset homing")) reported_boot = true;
    });
    auto config = wrapper_config(fake);
    config.boot_timeout_ms = 3000;
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    auto connection = std::async(std::launch::async, [&] {
        FailBootRead read_error;
        auto info = wrapper.connect(config);
        return std::pair{std::move(info), !FailBootRead::pending()};
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    REQUIRE(fake.count("VRS") == 0);
    fake.send_raw("4");

    const auto [info, read_failed] = connection.get();
    CHECK(read_failed);
    CHECK(info.position == 0);
    CHECK_FALSE(reported_boot.load());
}

TEST_CASE("QHY CFW3 protocol - a VRS reply of the wrong shape leaves the firmware unknown and connects",
          "[qhy][filterwheel][cfw3][unit]") {
    const std::string reply = GENERATE("2018", "");
    CAPTURE(reply);
    std::atomic<bool> warned{false};
    std::atomic<bool> reported_no_boot_byte{false};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Debug, [&](auto level, std::string_view message) {
        if (level == alpacacore::logging::LogLevel::Warn &&
            message.starts_with("QHYCFW3 VRS reply has an unexpected shape")) {
            warned = true;
        }
        if (message == "QHYCFW3 sent no boot byte within 0 ms; assuming the port did not reset it") {
            reported_no_boot_byte = true;
        }
    });
    FakeQhyCfw3 fake(7);
    fake.set_reply("VRS", reply);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    auto config = wrapper_config(fake);
    config.boot_timeout_ms = 0;  // This link is configured to skip the boot-byte wait.
    const auto info = wrapper.connect(config);

    CHECK(info.firmware.empty());
    CHECK(info.slot_count == 7);
    CHECK(wrapper.is_connected());
    CHECK(warned.load() == !reply.empty());
    CHECK(reported_no_boot_byte.load());
}

TEST_CASE("QHY CFW3 protocol - opening the port discards a buffered slot before waiting for boot",
          "[qhy][filterwheel][cfw3][unit]") {
    std::atomic<bool> reported_boot_slot{false};
    alpacacore::test::CaseLogSink boot_log(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.starts_with("QHYCFW3 finished its post-reset homing at slot ")) reported_boot_slot = true;
    });
    FakeQhyCfw3 fake(7);
    fake.set_position(4);
    fake.send_raw("2");
    REQUIRE(wait_for_buffered_byte(fake.keepalive_fd()));

    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    const auto info = wrapper.connect(wrapper_config(fake));
    CHECK(info.position == 4);
    CHECK_FALSE(reported_boot_slot.load());
}

TEST_CASE("QHY CFW3 protocol - a valid serial descriptor numbered zero supports queries and moves",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    const int stdin_flags = ::fcntl(STDIN_FILENO, F_GETFD);
    const int saved_stdin = stdin_flags >= 0 ? ::fcntl(STDIN_FILENO, F_DUPFD_CLOEXEC, 1) : -1;
    REQUIRE((stdin_flags >= 0 ? saved_stdin >= 0 : errno == EBADF));
    struct RestoreStdin {
        int saved;
        int flags;
        ~RestoreStdin() {
            if (saved < 0) return;
            (void)::dup2(saved, STDIN_FILENO);
            (void)::fcntl(STDIN_FILENO, F_SETFD, flags);
            (void)::close(saved);
        }
    } restore{saved_stdin, stdin_flags};
    if (saved_stdin >= 0) {
        REQUIRE(::close(STDIN_FILENO) == 0);
    }

    int disconnect_messages = 0;
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Info, [&](auto, std::string_view message) {
        if (message.starts_with("QHYCFW3 disconnected;")) ++disconnect_messages;
    });
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    wrapper.disconnect();
    CHECK(disconnect_messages == 0);  // no descriptor was ever opened
    const auto info = wrapper.connect(wrapper_config(fake));
    CHECK(alpacacore::test::fds_open_on(fake.slave_path()).contains(STDIN_FILENO));
    CHECK(info.position == 0);
    const std::atomic<bool> cancel{false};
    CHECK(wrapper.goto_slot(2, cancel) == 2);
    CHECK(wrapper.get_position() == 2);
    wrapper.disconnect();
    CHECK(disconnect_messages == 1);  // descriptor zero stays held for reconnect
}

TEST_CASE("QHY CFW3 protocol - malformed MXP or NOW refuses the handshake and releases the port",
          "[qhy][filterwheel][cfw3][unit]") {
    const std::string command = GENERATE("MXP", "NOW");
    CAPTURE(command);
    FakeQhyCfw3 fake(7);
    fake.set_reply(command, "?");
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    const auto config = wrapper_config(fake);

    require_alpaca_error([&] { (void)wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.is_connected());

    fake.set_reply(command, command == "MXP" ? "7" : "0");
    const auto info = wrapper.connect(config);
    CHECK(info.slot_count == 7);
    CHECK(info.position == 0);
}

TEST_CASE("QHY CFW3 protocol - a failed handshake does not publish loss of a connected wheel",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    fake.set_muted(true);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    auto config = wrapper_config(fake);
    config.boot_timeout_ms = 0;
    config.reply_timeout_ms = 1000;
    auto result = std::async(std::launch::async,
                             [&] { return alpacacore::test::error_code_of([&] { (void)wrapper.connect(config); }); });

    const bool requested_firmware = alpacacore::test::wait_until([&] { return fake.count("VRS") == 1; });
    fake.sever();
    REQUIRE(requested_firmware);
    CHECK(result.get() == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.is_connected());
    CHECK(wrapper.link_fault().empty());
    CHECK_FALSE(wrapper.consume_link_lost_at().has_value());
}

TEST_CASE("QHY CFW3 protocol - a position the slot count does not hold refuses the handshake as out of step",
          "[qhy][filterwheel][cfw3][unit]") {
    // An arrival byte read as the MXP answer looks like this: a count at or below the position.
    const int reported_count = GENERATE(3, 5);
    CAPTURE(reported_count);
    FakeQhyCfw3 fake(7);
    fake.set_reply("MXP", std::to_string(reported_count));
    fake.set_position(5);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;

    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { (void)wrapper.connect(wrapper_config(fake)); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("out of step (slot count " + std::to_string(reported_count) + ", position 6)") !=
          std::string::npos);
    CHECK_FALSE(wrapper.is_connected());
}

TEST_CASE("QHY CFW3 protocol - Position discards a stale arrival byte before sending NOW",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    (void)wrapper.connect(wrapper_config(fake));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);

    fake.set_position(4);
    fake.send_raw("2");
    REQUIRE(wait_for_buffered_byte(fd));
    CHECK(wrapper.get_position() == 4);
}

TEST_CASE("QHY CFW3 protocol - Position reads NOW from the wire; a reply that is no slot is a DriverException",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));

    fake.set_position(4);
    CHECK(wrapper.get_position() == 4);

    struct NowReply {
        const char* bytes;
        const char* detail;
    };
    // A CFW3 reply has no terminator. A leading carriage return is the
    // invalid first byte, even when a valid slot follows it.
    const auto reply = GENERATE(NowReply{"x", " (x)"}, NowReply{"\r4", " (.)"}, NowReply{"", ""});
    CAPTURE(reply.bytes);
    fake.set_reply("NOW", reply.bytes);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { (void)wrapper.get_position(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == std::string("QHYCFW3 did not answer NOW") + reply.detail);
    CHECK(wrapper.link_alive());
}

TEST_CASE("QHY CFW3 protocol - a goto past the 16-slot ceiling is InvalidValue and sends nothing",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));
    const std::size_t sent = fake.commands().size();

    std::atomic<bool> cancel{false};
    require_alpaca_error([&]() { (void)wrapper.goto_slot(16, cancel); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)wrapper.goto_slot(-1, cancel); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(fake.commands().size() == sent);
}

TEST_CASE("QHY CFW3 protocol - a goto skips line noise and another slot's arrival byte until its own",
          "[qhy][filterwheel][cfw3][unit]") {
    // The wheel only ever reports the slot it was sent to; a late arrival byte from a move a previous session
    // cancelled its wait on, or a noise byte, must not end this goto (PR #536 review).
    FakeQhyCfw3 fake(7);
    std::atomic<bool> logged_noise{false};
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message == "QHYCFW3 ignoring non-slot byte during move: x") logged_noise = true;
    });
    fake.set_travel_ms(200);  // slot 1 -> 3 travels two slots: 400 ms with nothing on the line
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));

    std::atomic<bool> cancel{false};
    int arrived = -1;
    int code = 0;
    std::thread mover([&] {
        try {
            arrived = wrapper.goto_slot(2, cancel);
        } catch (const alpacacore::AlpacaException& e) {
            code = e.error_code();
        }
    });
    const bool sent = alpacacore::test::wait_until([&] { return fake.count("2") == 1; });
    fake.send_raw("x5");  // a noise byte, then slot 6's arrival
    mover.join();

    REQUIRE(sent);
    CHECK(code == 0);
    CHECK(arrived == 2);
    CHECK(logged_noise.load());
}

TEST_CASE("QHY CFW3 protocol - a buffered matching slot cannot confirm a new goto", "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    auto config = wrapper_config(fake);
    config.move_timeout_ms = 300;
    (void)wrapper.connect(config);
    fake.set_muted(true);
    fake.send_raw("3");
    REQUIRE(wait_for_buffered_byte(fake.keepalive_fd()));

    const std::atomic<bool> cancel{false};
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.goto_slot(3, cancel); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("did not report arrival at slot 4") != std::string::npos);
    CHECK(fake.count("3") == 1);
    CHECK(wrapper.link_alive());
}

TEST_CASE("QHY CFW3 protocol - a write that fails without a loss is a DriverException and keeps the link",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    (void)wrapper.connect(wrapper_config(fake));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_full(fd));  // the NOW write meets ENOSPC

    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { (void)wrapper.get_position(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("QHYCFW3 write failed") != std::string::npos);
    CHECK(wrapper.link_alive());
    CHECK(wrapper.is_connected());
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - a refused move thread keeps Position at the slot it was",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    auto driver = make_driver(fake);
    alpacacore::vendor::qhy::seams_for_testing(*driver).move_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 0);

    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { driver->set_position(3); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("could not start a background thread") != std::string::npos);
    CHECK(driver->get_position() == 0);  // not -1: no body runs
    CHECK(fake.count("3") == 0);
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - a disconnected move refuses before waiting for an older move",
          "[qhy][filterwheel][cfw3][unit]") {
    alpacacore::test::Latch starting_move;
    FakeQhyCfw3 fake(7);
    auto driver = make_driver(fake);
    alpacacore::vendor::qhy::seams_for_testing(*driver).move_spawn.set([&](std::function<void()>) -> std::thread {
        starting_move.block();
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    driver->set_connected(true);
    auto first_move = std::async(std::launch::async,
                                 [&] { return alpacacore::test::worker_code_of([&] { driver->set_position(3); }); });
    REQUIRE(starting_move.wait_entered());

    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const bool disconnected =
        alpacacore::test::wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(1));
    auto next_move = std::async(std::launch::async,
                                [&] { return alpacacore::test::worker_code_of([&] { driver->set_position(4); }); });
    const bool refused_while_held = next_move.wait_for(std::chrono::milliseconds(500)) == std::future_status::ready;
    starting_move.release();

    CHECK(disconnected);
    CHECK(refused_while_held);
    CHECK(next_move.get() == alpacacore::AlpacaError::NotConnected);
    CHECK(first_move.get() == alpacacore::AlpacaError::DriverException);
    disconnect.get();
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - destruction joins a completed Connect and releases the serial port",
          "[qhy][filterwheel][cfw3][unit]") {
    FakeQhyCfw3 fake(7);
    const auto port = fake.slave_path();
    {
        auto driver = make_driver(fake);
        driver->connect();
        REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
        REQUIRE(driver->get_connected());
        REQUIRE(alpacacore::util::is_serial_port_in_use(port));
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - destroying a connected driver whose disconnect throws does not throw",
          "[qhy][filterwheel][cfw3][unit]") {
    // The destructor's teardown runs no SDK call that can throw; the log line it ends with can, through the sink.
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
        ~SinkGuard() {
            alpacacore::logging::set_log_sink(previous);
            alpacacore::logging::set_log_level(level);
        }
    } sink_guard;
    FakeQhyCfw3 fake(7);
    auto driver = make_driver(fake);
    driver->set_connected(true);

    std::vector<std::string> warnings;
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (message == "QHYCFW3 disconnected") throw std::runtime_error("the sink refused the line");
            if (level == alpacacore::logging::LogLevel::Warn) warnings.emplace_back(message);
        });
    REQUIRE_NOTHROW(driver.reset());
    CHECK(std::find(warnings.begin(), warnings.end(), "Error during QHYCFW3 destruction: the sink refused the line") !=
          warnings.end());
}

TEST_CASE("QHY CFW3 Filter Wheel Driver - the test seams leave a driver of another kind alone",
          "[qhy][filterwheel][cfw3][unit]") {
    auto sdk = alpacacore::test::FakeQHYSDK::with_one_camera();
    auto integrated = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    CHECK_THROWS_AS(alpacacore::vendor::qhy::seams_for_testing(*integrated), std::bad_cast);

    CHECK_FALSE(alpacacore::vendor::qhy::consume_link_lost_at_for_testing(*integrated).has_value());
    require_alpaca_error([&]() { integrated->get_position(); }, alpacacore::AlpacaError::NotConnected);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("QHY CFW3 Filter Wheel Driver - the test seams refuse another vendor's driver",
          "[qhy][filterwheel][cfw3][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_filterwheel(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::qhy::seams_for_testing(*other), std::bad_cast);
}
#endif
