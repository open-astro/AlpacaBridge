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
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/unique_id.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_protocol_wrapper.h>
#include <alpacacore/version.h>
#include <poll.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_pty_write.h"
#include "fake_serial_streamer.h"
#include "fake_task_clock.h"
#include "fake_wandererastro_rotator.h"
#include "pty_responder.h"
#include "rotator_sync_offset_test_dir.h"

namespace {

using alpacacore::test::require_alpaca_error;

// Plays a WandererRotator Mini with no DC power: it answers the "1500001"
// handshake and then stays silent for every move (MCU alive, motor dead). With
// @p move_reply it answers a move with those bytes instead (firmware 20261025's
// "NP\n" and "LIMIT\n" lines, as INDI's wanderer_rotator_base.cpp reads them).
class SilentMotorRotator {
public:
    explicit SilentMotorRotator(std::string move_reply = {})
        : pty_("SilentMotorRotator"), move_reply_(std::move(move_reply)) {
        th_ = std::thread([this] { run(); });
    }
    ~SilentMotorRotator() { sever_link(); }
    std::string slave_path() const { return pty_.slave_path(); }
    int keepalive_fd() const { return pty_.keepalive_fd(); }
    /// Pull the cable (idempotent): stop the worker, then close the pty master, so the driver's writes fail with
    /// EIO and its reads return 0 at once from here on. slave_path() is empty afterwards.
    void sever_link() {
        stop_ = true;
        if (th_.joinable()) {
            th_.join();
        }
        pty_.sever();
    }
    /// Hold each handshake reply this long (a connect still in flight, issue #1757). Set before the connect.
    void hold_handshake(std::chrono::milliseconds hold) { handshake_hold_ms_.store(static_cast<int>(hold.count())); }
    /// Write raw bytes to the driver (a test that must unpark a reader).
    void send(const std::string& bytes) {
        alpacacore::test::pty_write_bounded(pty_.master_fd(), bytes.data(), bytes.size(), stop_);
    }

private:
    void run() {
        std::string acc;
        while (!stop_) {
            pollfd p{pty_.master_fd(), POLLIN, 0};
            if (::poll(&p, 1, 20) <= 0) {
                continue;
            }
            char buf[64];
            const ssize_t n = ::read(pty_.master_fd(), buf, sizeof(buf));
            for (ssize_t i = 0; i < n; ++i) {
                acc += buf[i];
            }
            while (acc.size() >= 7) {
                const std::string cmd = acc.substr(0, 7);
                acc.erase(0, 7);
                if (!acc.empty() && acc[0] == '\n') {
                    acc.erase(0, 1);
                }
                if (cmd == "1500001") {
                    // The held reply: until the test's ConnectHoldGate is released, else this long (real time).
                    alpacacore::test::connect_hold(std::chrono::milliseconds(handshake_hold_ms_.load()));
                    const std::string reply = "WandererRotatorMiniA20250101A0A0A0A";
                    alpacacore::test::pty_write_bounded(pty_.master_fd(), reply.data(), reply.size(), stop_);
                } else if (!move_reply_.empty()) {
                    alpacacore::test::pty_write_bounded(pty_.master_fd(), move_reply_.data(), move_reply_.size(),
                                                        stop_);
                }  // otherwise any move command: no reply
            }
        }
    }
    alpacacore::test::PtyPair pty_;
    std::string move_reply_;
    std::thread th_;
    std::atomic<bool> stop_{false};
    std::atomic<int> handshake_hold_ms_{0};
};

}  // namespace

TEST_CASE("WandererAstro Rotator Driver - Defaults", "[wandererastro][rotator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Rotator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "WandererAstro WandererRotator Mini");
    CHECK(driver->get_can_reverse() == true);
    // One full step of the 1142 steps/degree worm drive; static, no hardware.
    CHECK(driver->get_step_size() == 1.0 / alpacacore::vendor::wandererastro::kRotatorMiniStepsPerDegree);
}

TEST_CASE("WandererAstro Rotator Driver - Device metadata", "[wandererastro][rotator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator_by_index(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "WandererAstro WandererRotator Mini Rotator Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore WandererAstro Rotator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "WANDERERASTRO_ROTATOR_3");
    // No firmware known before a connection handshake.
    CHECK(!driver->get_device_firmware().has_value());
}

TEST_CASE("WandererAstro Rotator Driver - Not connected throws", "[wandererastro][rotator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(1, "/dev/null");

    REQUIRE(driver->get_connected() == false);
    require_alpaca_error([&]() { driver->get_reverse(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(alpacacore::test::alpaca_error_message([&] { driver->set_reverse(true); },
                                                 alpacacore::AlpacaError::NotConnected) == "Rotator not connected");
    require_alpaca_error([&]() { driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_mechanical_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_target_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_target_position(10.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK(alpacacore::test::alpaca_error_message([&] { driver->halt(); }, alpacacore::AlpacaError::NotConnected) ==
          "Rotator not connected");
    require_alpaca_error([&]() { driver->move(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move_mechanical(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->sync(10.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("WandererAstro Rotator Driver - Unsupported actions", "[wandererastro][rotator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator_by_index(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("WandererAstro Rotator Driver - Device Number Assignment", "[wandererastro][rotator][unit]") {
    auto driver0 = alpacacore::vendor::wandererastro::create_wandererastro_rotator_by_index(0, 0);
    auto driver1 = alpacacore::vendor::wandererastro::create_wandererastro_rotator_by_index(1, 0);
    auto driver5 = alpacacore::vendor::wandererastro::create_wandererastro_rotator_by_index(5, 0);

    CHECK(driver0->get_device_number() == 0);
    CHECK(driver1->get_device_number() == 1);
    CHECK(driver5->get_device_number() == 5);
    CHECK(driver0->get_unique_id() != driver1->get_unique_id());
}

TEST_CASE("WandererAstro Rotator Driver - State machine", "[wandererastro][rotator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator_by_index(0, 0);

    REQUIRE(driver->get_connecting() == false);

    // Platform 7 DeviceState: while disconnected the operational getters throw
    // and are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list; there must be no non-compliant
    // "Connected" entry.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        REQUIRE(entry.name != "IsMoving");  // omitted, not fabricated, when unknown
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - Value range validation", "[wandererastro][rotator][unit]") {
    alpacacore::vendor::wandererastro::WandererRotatorProtocolWrapper wrapper;

    // Backlash range is validated BEFORE the connection check so the [0, 3]
    // boundary is testable without hardware (equivalent when connected).
    require_alpaca_error([&]() { wrapper.set_backlash(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_backlash(3.1); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - Disconnected behavior", "[wandererastro][rotator][unit]") {
    alpacacore::vendor::wandererastro::WandererRotatorProtocolWrapper wrapper;

    REQUIRE(wrapper.is_connected() == false);
    CHECK(!wrapper.get_firmware_date().has_value());

    const auto state = wrapper.get_state();
    CHECK(state.valid == false);
    CHECK(state.moving == false);

    require_alpaca_error([&]() { wrapper.move_to(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.halt(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_backlash(1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_zero(); }, alpacacore::AlpacaError::NotConnected);

    // Connecting to a missing port must fail with NotConnected and leave the
    // wrapper disconnected.
    alpacacore::vendor::wandererastro::RotatorConnectionConfig config;
    config.serial_port = "/nonexistent/wanderer-rotator-test-port";
    config.serial_timeout_s = 1;
    require_alpaca_error([&]() { wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(wrapper.is_connected() == false);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp no-report branch
// setting mechanical_angle = move_start_angle_ + move_delta_ and clearing
// completion_missing (the old behaviour) makes Position read the target.
TEST_CASE("WandererAstro Rotator Driver - No completion report keeps Position and faults IsMoving",
          "[wandererastro][rotator][unit]") {
    SilentMotorRotator fake;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const double start = driver->get_position();

    // One step: the monitor budget is the 5 s floor, the shortest the driver allows.
    driver->move_absolute(0.001);
    REQUIRE(driver->get_is_moving());
    // Poll rather than sleep: the monitor exits between 5 s and about 6 s
    // depending on read-window rounding, so wait up to 10 s for the fault.
    bool faulted = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
        try {
            (void)driver->get_is_moving();
        } catch (const alpacacore::AlpacaException& e) {
            REQUIRE(e.error_code() == alpacacore::AlpacaError::DriverException);
            faulted = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    // No report: IsMoving names the fault instead of claiming an arrival.
    REQUIRE(faulted);
    require_alpaca_error([&]() { (void)driver->get_is_moving(); }, alpacacore::AlpacaError::DriverException);
    // Position stays at the last confirmed angle (the move start).
    CHECK(std::abs(driver->get_position() - start) < 1e-9);

    // Halt acknowledges the fault.
    driver->halt();
    CHECK_FALSE(driver->get_is_moving());
    driver->set_connected(false);
}

// A LIMIT refusal is logged below WARNING because a client's move can cause it (decision 0007
// rule 9); NP is a hardware fault and stays a warning.
// Falsified by: monitor_move ignoring the NP/LIMIT check leaves the bytes in
// carry until the 5 s budget ends, and IsMoving reports the check-DC-power text.
TEST_CASE("WandererAstro Rotator Driver - NP and LIMIT replies end the move with a named fault",
          "[wandererastro][rotator][unit]") {
    const auto [reply, cause, warns] = GENERATE(table<std::string, std::string, bool>(
        {{"NP\n", "motor power", true}, {"LIMIT\n", "limit", false}, {"NPA", "motor power", true}}));
    alpacacore::test::TempSyncOffsetDir dir;
    std::atomic<bool> warned{false};
    const auto previous_sink = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink([&warned, cause = cause](auto level, auto, auto message) {
        if (level >= alpacacore::logging::LogLevel::Warn && message.find(cause) != std::string_view::npos) {
            warned = true;
        }
    });
    const std::shared_ptr<void> restore_sink(nullptr, [&](void*) { alpacacore::logging::set_log_sink(previous_sink); });
    SilentMotorRotator fake(reply);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, fake.slave_path());
    driver->set_connected(true);
    const double start = driver->get_position();

    const auto began = std::chrono::steady_clock::now();
    driver->move_absolute(0.001);
    std::string fault;
    while (fault.empty() && std::chrono::steady_clock::now() - began < std::chrono::seconds(4)) {
        try {
            (void)driver->get_is_moving();
        } catch (const alpacacore::AlpacaException& e) {
            REQUIRE(e.error_code() == alpacacore::AlpacaError::DriverException);
            fault = e.what();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    // Inside 4 s, so before the 5 s no-report budget could have run out.
    INFO(fault);
    REQUIRE(fault.find(cause) != std::string::npos);
    CHECK(std::abs(driver->get_position() - start) < 1e-9);
    CHECK(warned.load() == warns);

    // The fault stays on the operation until it is acknowledged.
    require_alpaca_error([&]() { (void)driver->get_is_moving(); }, alpacacore::AlpacaError::DriverException);
    if (warns) {
        driver->halt();
    } else {
        driver->sync(10.0);
    }
    CHECK_FALSE(driver->get_is_moving());
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - Sync offset persists", "[wandererastro][rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());

    driver->set_connected(true);
    REQUIRE(driver->get_position() == 0.0);
    driver->sync(30.0);
    CHECK(driver->get_position() == 30.0);

    // Disconnect + reconnect keeps the offset.
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_position() == 30.0);
    driver->set_connected(false);

    // A new driver instance (service restart) reads the same state file.
    auto restarted = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    restarted->set_connected(true);
    CHECK(restarted->get_position() == 30.0);
    CHECK(restarted->get_mechanical_position() == 0.0);
    restarted->set_connected(false);
}

// ASCOM Rotator: Position and MechanicalPosition are 0 <= x < 360. A target a
// hair below zero must not round up to exactly 360.
TEST_CASE("WandererAstro Rotator Driver - A tiny negative target stays below 360", "[wandererastro][rotator][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);

    driver->set_target_position(-1e-15);
    CHECK(driver->get_target_position() < 360.0);
    CHECK(driver->get_target_position() >= 0.0);
    driver->set_connected(false);
}

// A client may connect before the router's upgrade-start adopt runs; the adopt
// then refreshes Position, not only the file (review of #1493).
TEST_CASE("WandererAstro Rotator Driver - adopt_legacy_state while connected refreshes Position",
          "[wandererastro][rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save("WANDERERASTRO_ROTATOR_0", 30.0));
    SilentMotorRotator rotator;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    driver->assign_unique_id(alpacacore::util::generate_unique_id());
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 0.0);
    driver->adopt_legacy_state();
    CHECK(driver->get_position() == 30.0);
    driver->set_connected(false);
}

// Two Syncs at once must leave the stored offset and Position agreeing: one
// Sync's save and in-memory write may not straddle the other's, or a restart
// moves Position to the offset the file kept (review of #1493). The first Sync
// is held between its save and its in-memory write while the second runs.
TEST_CASE("WandererAstro Rotator Driver - Concurrent Syncs leave the file and Position agreeing",
          "[wandererastro][rotator][sync-offset][unit]") {
    using alpacacore::util::RotatorSyncOffsetStore;
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    std::atomic<bool> first_saved{false};
    std::atomic<bool> release{false};
    std::atomic<int> saves{0};
    RotatorSyncOffsetStore::set_after_save_hook_for_testing([&] {
        if (saves.fetch_add(1) == 0) {
            first_saved.store(true);
            while (!release.load()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
    });
    std::thread first([&] { driver->sync(10.0); });
    while (!first_saved.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::thread second([&] { driver->sync(20.0); });
    // Without serialisation the second Sync saves and publishes in this window.
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    release.store(true);
    first.join();
    second.join();
    RotatorSyncOffsetStore::set_after_save_hook_for_testing({});
    CHECK(RotatorSyncOffsetStore::load(driver->get_unique_id()) == driver->get_position());
    driver->set_connected(false);
}

// Decision 0008 (#1473): IRotatorV4 requires the offset to persist, so a Sync
// that cannot store it fails and the previous offset stays.
TEST_CASE("WandererAstro Rotator Driver - Sync that cannot save throws and keeps the offset",
          "[wandererastro][rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    driver->sync(30.0);
    REQUIRE(driver->get_position() == 30.0);

    // A regular file where the store's directory should be: every save fails.
    const auto blocker = dir.file().parent_path().parent_path() / "blocker";
    { std::ofstream(blocker) << "x"; }
    alpacacore::util::RotatorSyncOffsetStore::set_default_path((blocker / "offsets.json").string());
    require_alpaca_error([&] { driver->sync(50.0); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_position() == 30.0);
    driver->set_connected(false);
}

// Decision 0018 (#1471): keyed by the assigned GUID. The offset saved under the
// device-number ID moves only when the router asks, at the start that gives the
// stored entry its first GUID; a connect never moves it, so a rotator added later
// on the same device number cannot inherit it.
TEST_CASE("WandererAstro Rotator Driver - Connect does not adopt the offset saved under the old ID",
          "[wandererastro][rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save("WANDERERASTRO_ROTATOR_0", 30.0));
    SilentMotorRotator rotator;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    const std::string guid = alpacacore::util::generate_unique_id();
    driver->assign_unique_id(guid);
    driver->set_connected(true);
    CHECK(driver->get_position() == 0.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(guid) == 0.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load("WANDERERASTRO_ROTATOR_0") == 30.0);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - adopt_legacy_state moves the offset saved under the old ID",
          "[wandererastro][rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save("WANDERERASTRO_ROTATOR_0", 30.0));
    SilentMotorRotator rotator;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    const std::string guid = alpacacore::util::generate_unique_id();
    driver->assign_unique_id(guid);
    driver->adopt_legacy_state();
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(guid) == 30.0);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load("WANDERERASTRO_ROTATOR_0") == 0.0);
    driver->set_connected(true);
    CHECK(driver->get_position() == 30.0);
    driver->set_connected(false);
}

// #508 item 1: a saved serial entry with an empty portPath is registered so it stays listed; its
// connect refuses in words the operator can act on instead of opening "" or auto-detecting.
TEST_CASE("WandererAstro Rotator Driver - Connect with empty serial port names portPath",
          "[wandererastro][rotator][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, "");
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

// ---------------------------------------------------------------------------
// Issue #1202: the rotator opens its port through util::SerialLink, so a port
// another device holds is refused untouched, its own claim is released on
// disconnect, and a retuned port cannot park the move monitor in read() and
// hang Disconnect (the WandererRotator hang reported in #1202).
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_port_registry.h>

#include "fake_usb_serial_tree.h"
#include "wandererastro_serial_ownership_helpers.h"

TEST_CASE("WandererAstro Rotator Driver - Refuses a port another device holds (issue #1202)",
          "[wandererastro][rotator][serial][issue1202]") {
    namespace util = alpacacore::util;
    SilentMotorRotator rotator;
    const speed_t before = alpacacore::test::wanderer::line_speed(rotator.keepalive_fd());
    auto claim = util::SerialPortClaim::acquire(rotator.slave_path(), util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim);

    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    const std::string error = alpacacore::test::wanderer::connect_error([&] { driver->set_connected(true); });
    CHECK(error.find("Other device") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    // Refused before the open: the holder's line settings are untouched.
    CHECK(alpacacore::test::wanderer::line_speed(rotator.keepalive_fd()) == before);
}

// Issue #1757 slice 2a: this driver has no tier-2 contract sweep host, so the sweep's "Disconnect during a connect
// returns at once" case is repeated here. Before, disconnect() joined the connect thread and tore down before it
// returned (commit 3ded11bd), so it blocked for the rest of the held handshake and Connecting read false on return.
// Falsified by: wandererastro_rotator_driver.cpp disconnect() going back to stop_connection_thread() plus
// set_connected(false).
TEST_CASE("WandererAstro Rotator Driver - a Disconnect during a connect returns at once (#1757)",
          "[wandererastro][rotator][unit][issue1757]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    // The held handshake ends at gate.release(), not after a fixed time (connect_hold_gate.h): a timed hold could
    // end in a scheduler pause before disconnect() ran. The handshake read waits serial_timeout_s (3 s).
    alpacacore::test::ConnectHoldGate gate;
    rotator.hold_handshake(std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    driver->connect();
    REQUIRE(driver->get_connecting());
    REQUIRE(gate.wait_entered(std::chrono::seconds(10)));  // inside the held handshake, past every cancel point
    const auto t0 = std::chrono::steady_clock::now();
    driver->disconnect();
    const auto call = std::chrono::steady_clock::now() - t0;
    const bool connecting_on_return = driver->get_connecting();
    gate.release();
    CHECK(call < std::chrono::milliseconds(100));
    CHECK(connecting_on_return);  // the disconnect is queued behind the held connect
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (driver->get_connecting() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK_FALSE(driver->get_connecting());
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("WandererAstro Rotator Driver - Holds its port while connected and releases it (issue #1202)",
          "[wandererastro][rotator][serial][issue1202]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(rotator.slave_path()));
    driver->set_connected(false);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rotator.slave_path()));
    // TIOCEXCL and the claim are both gone: the same port connects again.
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE(
    "WandererAstro Rotator Protocol Wrapper - Disconnect returns after the port is retuned to VMIN=1 mid-move "
    "(issue #1202)",
    "[wandererastro][rotator][serial][issue1202]") {
    SilentMotorRotator rotator;
    alpacacore::vendor::wandererastro::WandererRotatorProtocolWrapper wrapper;
    alpacacore::vendor::wandererastro::RotatorConnectionConfig config;
    config.serial_port = rotator.slave_path();
    REQUIRE(wrapper.connect(config) == "WandererRotatorMini");

    // 30 degrees: the monitor's own budget is about 19 s, so only its stop
    // flag can end it inside the bound below. The fake never reports.
    wrapper.move_to(30.0);
    REQUIRE(wrapper.get_state().moving);
    alpacacore::test::wanderer::retune_to_blocking_read(rotator.keepalive_fd());
    // Outlast one read window so the monitor's next read runs under VMIN=1.
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));

    // The wrapper's disconnect() is synchronous: it joins the monitor.
    CHECK(alpacacore::test::wanderer::returns_within([&] { wrapper.disconnect(); }, std::chrono::seconds(3),
                                                     [&] { rotator.send("A"); }));
    CHECK_FALSE(wrapper.is_connected());
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp read_handshake_section retries a LinkDead read
TEST_CASE("WandererAstro Rotator Protocol Wrapper - Connect fails at once when the port hangs up mid-handshake",
          "[wandererastro][rotator][serial][unit]") {
    // A rotator that never answers; the pty is severed 300 ms into connect().
    // Each handshake section waits serial_timeout_s (3 s) and the handshake
    // retries once, so a connect that returns well before 3 s saw the hangup.
    alpacacore::test::PtyPair pty("HangupRotator");
    std::thread severer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        pty.sever();
    });
    alpacacore::vendor::wandererastro::WandererRotatorProtocolWrapper wrapper;
    alpacacore::vendor::wandererastro::RotatorConnectionConfig config;
    config.serial_port = pty.slave_path();
    config.serial_timeout_s = 3;
    const auto started = std::chrono::steady_clock::now();
    require_alpaca_error([&]() { wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    severer.join();
    CHECK(elapsed < std::chrono::milliseconds(2500));
    CHECK_FALSE(wrapper.is_connected());
}

// #2203: opening a CH340 resets the MCU, so the handshake written during its boot is lost and only the retry lands.
// Falsified by: probe_rotator_port() handshaking with a shorter window than connect()'s serial_timeout_s.
TEST_CASE("WandererRotator auto-detect finds a rotator that is silent through its boot after open (#2203)",
          "[wandererastro][rotator][autodetect]") {
    const auto opened = std::chrono::steady_clock::now();
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") == std::string::npos) return "";
        if (std::chrono::steady_clock::now() - opened < std::chrono::seconds(2)) return "";  // still booting
        return "WandererRotatorMiniA20250101A0A0A0A";
    });
    alpacacore::test::FakeUsbSerialTree tree;
    tree.add_linked_port("ttyUSB0", tty.slave_path(), "1a86", "", "USB Serial");
    const auto found = alpacacore::vendor::wandererastro::enumerate_wanderer_rotator_ports(tree.roots());
    REQUIRE(found.size() == 1);
    CHECK(found.front().model == "WandererRotatorMini");
}

// #2203: the longer window must not turn a dead port into more traffic than the handshake and its one retry.
// Falsified by: do_handshake() sending a third "1500001" after the retry window.
TEST_CASE("WandererRotator auto-detect skips a port that never answers after only the handshake (#2203)",
          "[wandererastro][rotator][autodetect]") {
    std::mutex mutex;
    std::string received;
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        std::lock_guard<std::mutex> lock(mutex);
        received += chunk;
        return "";
    });
    alpacacore::test::FakeUsbSerialTree tree;
    tree.add_linked_port("ttyUSB0", tty.slave_path(), "1a86", "", "USB Serial");
    CHECK(alpacacore::vendor::wandererastro::enumerate_wanderer_rotator_ports(tree.roots()).empty());
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(received == "15000011500001");
}

// #2204: Falsified by: wandererastro_rotator_protocol_wrapper.cpp kRotatorModelPrefix naming only the Mini.
TEST_CASE("WandererRotator - another rotator version connects under a generic name (#2204)",
          "[wandererastro][rotator][unit]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? "WandererRotatorProA20250101A0A0A0A" : "";
    });
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, tty.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "WandererAstro Rotator");
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - Connection diagnostics reflect the model and state",
          "[wandererastro][rotator][unit]") {
    const bool unlisted = GENERATE(false, true);
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") == std::string::npos) {
            return {};
        }
        return unlisted ? "WandererRotatorLiteA20250101A0A0A0A" : "WandererRotatorMiniA20250101A0A0A0A";
    });
    std::atomic<int> warnings{0};
    std::atomic<int> disconnects{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("Rotator reports an unlisted model") != std::string_view::npos) {
                ++warnings;
            }
            if (level == alpacacore::logging::LogLevel::Info &&
                message.find("Rotator disconnected") != std::string_view::npos) {
                ++disconnects;
            }
        });
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, tty.slave_path());
    driver->set_connected(false);
    CHECK(disconnects == 0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(warnings == (unlisted ? 1 : 0));
    driver->set_connected(false);
    driver->set_connected(false);
    CHECK(disconnects == 1);
}

// #2204: the step scale differs by version (the first Lite is not the Lite V2), so an unlisted one is added but never
// moved.
// Falsified by: wandererastro_rotator_driver.cpp require_known_model() not refusing an unlisted model.
TEST_CASE("WandererRotator - another rotator version refuses every move (#2204)", "[wandererastro][rotator][unit]") {
    std::mutex mutex;
    std::vector<std::string> received;
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        std::lock_guard<std::mutex> lock(mutex);
        received.push_back(chunk);
        return chunk.find("1500001") != std::string::npos ? "WandererRotatorLiteA20250101A0A0A0A" : "";
    });
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, tty.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    std::size_t before = 0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        before = received.size();
    }
    namespace AlpacaError = alpacacore::AlpacaError;
    require_alpaca_error([&] { driver->move(10.0); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->move_absolute(10.0); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->move_mechanical(10.0); }, AlpacaError::InvalidOperation);
    CHECK_NOTHROW(driver->halt());  // a stop needs no step scale
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    {
        std::lock_guard<std::mutex> lock(mutex);
        for (std::size_t i = before; i < received.size(); ++i) {
            CHECK(received[i].find("Stop") != std::string::npos);
        }
    }
    driver->set_connected(false);
    require_alpaca_error([&] { driver->move(10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->move_absolute(10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->move_mechanical(10.0); }, AlpacaError::NotConnected);
}

// #2204: Falsified by: wandererastro_rotator_protocol_wrapper.cpp connect() dropping the family prefix check.
TEST_CASE("WandererRotator - a handshake from another product is refused (#2204)", "[wandererastro][rotator][unit]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? "OtherDeviceA20250101A0A0A0A" : "";
    });
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, tty.slave_path());
    CHECK(alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); },
                                                 alpacacore::AlpacaError::NotConnected) ==
          "No WandererRotator detected on " + tty.slave_path() + " (device reported 'OtherDevice')");
    CHECK_FALSE(driver->get_connected());
}

// ---------------------------------------------------------------------------
// Decision 0009 (issue #1989): the rotator is request/response and silent
// between moves, so it has no silence latch and no staleness bound; EIO, ENXIO
// or ENODEV on a command write or a move monitor read is a lost link at once.
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_port_registry.h>

namespace {

template <typename Pred>
bool wait_until_rotator(Pred pred, std::chrono::milliseconds limit) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return pred();
}

// Every operational member answers NotConnected over a lost link; the static
// capabilities keep answering, and DeviceState is the empty list.
void require_rotator_lost(alpacacore::RotatorDriver& driver) {
    CHECK_FALSE(driver.get_connected());
    require_alpaca_error([&]() { (void)driver.get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_mechanical_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_reverse(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver.halt(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver.move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver.sync(10.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver.get_can_reverse());
    CHECK(driver.get_device_state().empty());
}

// A pulled adapter's EIO on the driver's own fd, with the device node left in place: the node check (issue #3481)
// then finds nothing, so only the write or read path under test can lose the link. Plain function pointers for the
// util::SerialLink syscall seams; the RAII guard clears them, and the fd, before the test ends.
std::atomic<int> rotator_eio_fd{-1};
ssize_t rotator_eio_write(int fd, const void* buffer, std::size_t size) {
    if (rotator_eio_fd.load() == fd) {
        errno = EIO;
        return -1;
    }
    return ::write(fd, buffer, size);
}
ssize_t rotator_eio_read(int fd, void* buffer, std::size_t size) {
    if (rotator_eio_fd.load() == fd) {
        errno = EIO;  // the byte stays queued, so poll() reports the fd ready again
        return -1;
    }
    return ::read(fd, buffer, size);
}
struct RotatorEioSeams {
    ~RotatorEioSeams() { clear(); }
    void clear() {
        alpacacore::util::tty_write_syscall_for_testing().store(nullptr);
        alpacacore::util::tty_read_syscall_for_testing().store(nullptr);
        rotator_eio_fd.store(-1);
    }
};

// True once the device node behind the wrapper's fd is gone: the test util::SerialLink::note_unplugged() makes (the
// held inode unlinked, or the path no longer there), read without latching anything (issue #3481).
bool rotator_node_gone(int fd, const std::string& path) {
    struct stat held {};
    if (::fstat(fd, &held) == 0 && held.st_nlink == 0) {
        return true;
    }
    struct stat now {};
    return ::stat(path.c_str(), &now) != 0 && errno == ENOENT;
}

}  // namespace

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:751
// write_command_locked throwing DriverException "Serial write failed" for every errno (dropping the serial_link_.lost()
// branch).
TEST_CASE("WandererAstro Rotator Driver - a write to a pulled adapter loses the link at once (#1989)",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::TempSyncOffsetDir dir;
    RotatorEioSeams seams;
    SilentMotorRotator rotator;
    const std::string port = rotator.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, port);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);

    // Real time: an idle rotator says nothing between moves, and that is not a fault or a loss.
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());

    // The pull's EIO on the driver's fd; the node stays, so the getters' node check finds nothing (issue #3481).
    rotator_eio_fd.store(fd);
    alpacacore::util::tty_write_syscall_for_testing().store(rotator_eio_write);
    CHECK(driver->get_connected());
    // Idle: nothing reads the port, so the next command's write is the one that finds the pull.
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));  // no monitor runs: released by the write itself
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == "Serial link lost (errno 5)");  // the write's errno, not the node check's text
    CHECK_FALSE(driver->get_device_firmware().has_value());
    require_rotator_lost(*driver);
    seams.clear();  // the closed fd's number may be reused
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:481 skip the
// serial_link_.note_unplugged() call in link_alive() (an idle rotator keeps Connected true until the next command,
// issue #3481).
TEST_CASE("WandererAstro Rotator Driver - an idle pull reads Connected false before any command",
          "[wandererastro][rotator][serial][unit][link-lost][issue3481]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    SilentMotorRotator rotator;
    SilentMotorRotator replugged;
    alpacacore::test::ReplugPort path(rotator);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, path.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string port = rotator.slave_path();  // emptied by the cut

    const auto lost_at = clock.now();  // the fake clock stands still: any stamp equals this
    rotator.sever_link();              // the pty node goes; idle, so no command or monitor reads the port
    // Bounded: devpts removes the node once the last reference to the master is gone.
    REQUIRE(wait_until_rotator([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    CHECK(driver->get_link_fault() == alpacacore::util::serial_link_unplugged_text());  // only the node check sets it
    CHECK(wait_until_rotator([&] { return !alpacacore::util::is_serial_port_in_use(port); },
                             std::chrono::milliseconds(2000)));
    CHECK_FALSE(driver->get_device_firmware().has_value());
    require_rotator_lost(*driver);
    clock.advance(std::chrono::minutes(5));
    CHECK_FALSE(driver->get_connected());  // a later read stamps nothing
    CHECK(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver) == lost_at);

    // Only a client Connect reopens it, with no Disconnect first.
    path.replug(replugged);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->move_absolute(10.0));  // the replugged rotator takes commands
    driver->set_connected(false);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:437 delete connect()'s
// serial_link_.lost() check (a pull the node check saw before the session opened is never latched).
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a pull seen before the session opens is lost when Connect ends",
          "[wandererastro][rotator][serial][unit][link-lost][issue3481]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the wrapper
    SilentMotorRotator rotator;             // firmware 20250101: connect() logs the upgrade hint before the session
    const std::string port = rotator.slave_path();
    alpacacore::test::Latch hint;
    std::atomic<int> losses{0};
    const alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.find("older than the latest release") != std::string_view::npos) {
                hint.block();  // the Connect's thread, io_mutex_ held
            }
            if (message.find("link lost") != std::string_view::npos) {
                ++losses;
            }
        });
    alpacacore::vendor::wandererastro::WandererRotatorProtocolWrapper wrapper(clock);
    alpacacore::vendor::wandererastro::RotatorConnectionConfig config;
    config.serial_port = port;
    const auto before = alpacacore::test::fds_open_on(port);
    std::string model;
    std::atomic<int> code{-2};
    std::thread connector([&] { code = alpacacore::test::worker_code_of([&] { model = wrapper.connect(config); }); });

    const bool held = hint.wait_entered();  // handshake done, session not yet open
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    rotator.sever_link();
    const bool gone =
        fd >= 0 && alpacacore::test::wait_until([&] { return rotator_node_gone(fd, port); }, std::chrono::seconds(2));
    // The node check latches the link only: no session to lose yet, so no stamp, no log and Connected stays.
    const bool alive_before_session = wrapper.link_alive();
    const int losses_before_session = losses.load();
    hint.release();
    connector.join();

    REQUIRE(held);
    REQUIRE(gone);
    CHECK(alive_before_session);
    CHECK(losses_before_session == 0);
    REQUIRE(code.load() == 0);
    CHECK(model == "WandererRotatorMini");
    // connect()'s own check latches the session it opened and releases the port before it returns.
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK_FALSE(wrapper.get_firmware_date().has_value());
    CHECK(losses.load() == 1);
    CHECK(wrapper.consume_link_lost_at() == clock.now());
    wrapper.disconnect();
    CHECK(wrapper.link_fault().empty());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:683 drop
// lock.owns_lock() from lose_unplugged_link()'s release test (the getter closes the port under the Connect's lock).
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a pull seen while Connect holds the port is released when it ends",
          "[wandererastro][rotator][serial][unit][link-lost][issue3481]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the wrapper
    SilentMotorRotator rotator;
    const std::string port = rotator.slave_path();
    alpacacore::test::Latch connected;
    std::atomic<int> losses{0};
    std::atomic<int> released_when_free{0};
    const alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.find("Connected to WandererRotatorMini") != std::string_view::npos) {
                connected.block();  // the Connect's thread: session open, io_mutex_ held
            }
            if (message.find("link lost") != std::string_view::npos) {
                ++losses;
                if (message.find("(port released when free)") != std::string_view::npos) {
                    ++released_when_free;
                }
            }
        });
    alpacacore::vendor::wandererastro::WandererRotatorProtocolWrapper wrapper(clock);
    alpacacore::vendor::wandererastro::RotatorConnectionConfig config;
    config.serial_port = port;
    const auto before = alpacacore::test::fds_open_on(port);
    std::string model;
    std::atomic<int> code{-2};
    std::thread connector([&] { code = alpacacore::test::worker_code_of([&] { model = wrapper.connect(config); }); });

    const bool held = connected.wait_entered();
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    rotator.sever_link();
    const bool gone =
        fd >= 0 && alpacacore::test::wait_until([&] { return rotator_node_gone(fd, port); }, std::chrono::seconds(2));
    // The getter latches the session at once, but the Connect holds io_mutex_: the port stays held until it ends.
    const bool alive_during_connect = wrapper.link_alive();
    // A second read finds the loss latched and io_mutex_ still busy: it neither waits nor logs again.
    const bool alive_again = wrapper.link_alive();
    const bool port_held_during_connect = alpacacore::util::is_serial_port_in_use(port);
    connected.release();
    connector.join();

    REQUIRE(held);
    REQUIRE(gone);
    CHECK_FALSE(alive_during_connect);
    CHECK_FALSE(alive_again);
    CHECK(port_held_during_connect);
    CHECK(released_when_free.load() == 1);
    REQUIRE(code.load() == 0);
    CHECK(model == "WandererRotatorMini");
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));  // connect()'s own check released it
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK(losses.load() == 1);  // the Connect's latch found it latched: one log and one stamp
    CHECK(wrapper.consume_link_lost_at() == clock.now());
    wrapper.disconnect();
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:703 delete
// release_lost_port()'s release_port_locked() call (the port stays held after the getter's failed release).
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a loss log that throws reads lost and the next read frees the port",
          "[wandererastro][rotator][serial][unit][link-lost][issue3481]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the wrapper
    SilentMotorRotator rotator;
    const std::string port = rotator.slave_path();
    std::atomic<int> throws{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.find("link lost") != std::string_view::npos) {
                                                     ++throws;
                                                     throw std::runtime_error("log sink failed");
                                                 }
                                             });
    alpacacore::vendor::wandererastro::WandererRotatorProtocolWrapper wrapper(clock);
    alpacacore::vendor::wandererastro::RotatorConnectionConfig config;
    config.serial_port = port;
    const auto before = alpacacore::test::fds_open_on(port);
    REQUIRE(wrapper.connect(config) == "WandererRotatorMini");
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);

    rotator.sever_link();
    REQUIRE(alpacacore::test::wait_until([&] { return rotator_node_gone(fd, port); }, std::chrono::seconds(2)));
    // The latching read's log throws before its release: the getter swallows it and still reads the loss.
    CHECK_FALSE(wrapper.link_alive());
    CHECK(throws.load() == 1);
    CHECK(alpacacore::util::is_serial_port_in_use(port));
    CHECK(wrapper.link_fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK(wrapper.consume_link_lost_at() == clock.now());
    // The next read finds io_mutex_ free and releases the port, logging nothing more.
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK(throws.load() == 1);
    wrapper.disconnect();
}

// Issue #3808: a loss already released, and the next read goes to release it again: it is held before it tries
// io_mutex_, while a Disconnect and a Connect to another rotator run. Its re-check under the lock finds the new
// session's latch clear.
// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:618
// release_lost_port() re-checking `link_lost_.load()` as true (the old loss closes the new rotator's port)
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a lost link released before a reconnect never closes the new port",
          "[wandererastro][rotator][serial][unit][link-lost][issue3808]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the wrapper
    SilentMotorRotator pulled;
    SilentMotorRotator next;
    alpacacore::vendor::wandererastro::WandererRotatorProtocolWrapper wrapper(clock);
    alpacacore::vendor::wandererastro::RotatorConnectionConfig config;
    config.serial_port = pulled.slave_path();
    REQUIRE(wrapper.connect(config) == "WandererRotatorMini");
    const std::string pulled_port = pulled.slave_path();  // emptied by the cut
    pulled.sever_link();
    REQUIRE(alpacacore::test::wait_until([&] { return !wrapper.link_alive(); }, std::chrono::seconds(2)));
    REQUIRE_FALSE(alpacacore::util::is_serial_port_in_use(pulled_port));  // released by that read

    config.serial_port = next.slave_path();
    REQUIRE(alpacacore::test::hold_in_link_loss_gap([&] { (void)wrapper.link_alive(); },
                                                    [&] {
                                                        wrapper.disconnect();
                                                        (void)wrapper.connect(config);
                                                    }));
    CHECK(alpacacore::util::is_serial_port_in_use(next.slave_path()));
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    wrapper.disconnect();
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:110 read_section not
// reporting the errno of a failing read (the old back-off), so monitor_move waits out its budget.
TEST_CASE("WandererAstro Rotator Driver - a cable pulled during a move loses the link at once (#1989)",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::TempSyncOffsetDir dir;
    RotatorEioSeams seams;
    SilentMotorRotator rotator;
    const std::string port = rotator.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, port);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);

    // 90 degrees: the monitor's own budget is about 48 s and the fake never reports, so only the hangup can end it.
    driver->move_absolute(90.0);
    REQUIRE(driver->get_is_moving());
    // The pull's EIO on the monitor's read; the node stays, so the getters' node check finds nothing (issue #3481).
    rotator_eio_fd.store(fd);
    alpacacore::util::tty_read_syscall_for_testing().store(rotator_eio_read);
    rotator.send("x");  // wakes the monitor's poll(); its read() then fails
    CHECK(wait_until_rotator([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    require_rotator_lost(*driver);  // its move_absolute: a Move right after the loss neither waits nor deadlocks
    CHECK(driver->get_link_fault() == "Serial link lost (errno 5)");  // the read's errno, not the node check's text
    CHECK(wait_until_rotator([&] { return !alpacacore::util::is_serial_port_in_use(port); },
                             std::chrono::milliseconds(2000)));

    // A loss is not the missing-report fault: after a reconnect IsMoving answers.
    seams.clear();  // the closed fd's number may be reused by the reconnect
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_is_moving());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp disconnect not
// clearing loss_reason_, so the reason outlives the Disconnect.
TEST_CASE("WandererAstro Rotator Driver - the loss reason stays until the next Disconnect or Connect (#1989)",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    SilentMotorRotator replugged;
    alpacacore::test::ReplugPort path(rotator);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, path.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_link_fault().empty());

    rotator.sever_link();
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("Serial link lost") != std::string::npos);
    require_alpaca_error([&]() { driver->halt(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_link_fault() == reason);  // a later call does not replace or clear it

    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());

    path.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_driver.cpp set_connected keeping the
// idempotency check `connected == connected_.load()`, so a Connect over a lost link returns as already connected.
TEST_CASE("WandererAstro Rotator Driver - a Connect over a lost link reopens without a Disconnect (#1989)",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    SilentMotorRotator replugged;
    alpacacore::test::ReplugPort path(rotator);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, path.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    rotator.sever_link();
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());

    // No Disconnect: a Connect while the raw flag is still set must not be taken as already connected.
    path.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_NOTHROW(driver->move_absolute(10.0));  // the replugged rotator takes commands
    CHECK(driver->get_link_fault().empty());

    // A Disconnect over a lost link completes and clears the reason.
    const std::string replugged_port = replugged.slave_path();
    replugged.sever_link();
    // The move above still runs. Until its monitor has read the hangup, a second move is refused as already moving.
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connected(); }));
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(replugged_port));
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp read_handshake_section
// retrying a LinkDead read, so the Connect waits out its handshake windows.
TEST_CASE("WandererAstro Rotator Driver - a Connect that fails by hangup keeps no loss reason (#1989)",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    // A rotator that never answers; the pty is severed 300 ms into the Connect.
    alpacacore::test::PtyPair pty("HangupRotator");
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, pty.slave_path());
    std::thread severer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));  // real time: the cut lands mid-handshake
        pty.sever();
    });
    const auto started = std::chrono::steady_clock::now();
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    severer.join();
    CHECK(elapsed < std::chrono::milliseconds(2500));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a connect that never completed is not a lost session
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp raw_rotator_skip_reason
// returning std::nullopt for an unreadable descriptor, so the scan would probe the node.
TEST_CASE("WandererRotator auto-detect names why it skips a raw node (#2212)", "[wandererastro][rotator][autodetect]") {
    using alpacacore::util::UsbTtyDescriptor;
    using alpacacore::vendor::wandererastro::detail::raw_rotator_skip_reason;

    // No descriptor in sysfs: skipped, and the log says so.
    const auto unreadable = raw_rotator_skip_reason(std::nullopt);
    REQUIRE(unreadable.has_value());
    CHECK(*unreadable == "USB descriptor unreadable");

    // Another adapter class: skipped, naming its vendor and product.
    const auto ftdi = raw_rotator_skip_reason(UsbTtyDescriptor{"0403", "FTDI", "FT232R USB UART"});
    REQUIRE(ftdi.has_value());
    CHECK(*ftdi == "not a CH340/CH341 device (vendor 0403, product \"FT232R USB UART\")");

    // The rotator's CH340 (raw sysfs spelling, with its space): probed, so no reason.
    CHECK_FALSE(raw_rotator_skip_reason(UsbTtyDescriptor{"1a86", "", "USB Serial"}).has_value());
    CHECK_FALSE(raw_rotator_skip_reason(UsbTtyDescriptor{"0000", "", "USB2.0-Serial CH340"}).has_value());
}

// Issue #2262: EBADF on the rotator's own fd is a lost link, as on every serial vendor (the shared util::SerialLink
// verdict). Before #2262 the wrapper said "EBADF is not one": the command failed with DriverException "Serial write
// failed" and Connected kept reading true over a dead fd.
TEST_CASE("WandererAstro Rotator Driver - EBADF on a command write loses the link at once",
          "[wandererastro][rotator][serial][unit][link-lost][issue2262]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    const std::string port = rotator.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, port);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unusable(fd));

    // Idle: nothing reads the port, so the next command is the one that meets the dead fd.
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == "Serial link lost (errno 9)");
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());  // decision 0009 rule 5
}

// The ConformU host's timed fake (#2697), through the driver: the rotator is silent while it turns and reports its
// angle only on arrival, so IsMoving stays true for the travel time and Position lands on the target. The driver is
// not on the task clock, so the waits are real time: they wait for the fake's steady_clock travel.
TEST_CASE("FakeWandererRotator - a timed move reports its angle only after the travel time",
          "[wandererastro][rotator][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeWandererRotator fake(240.0);  // 10 degrees: 2.4 s
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(std::abs(driver->get_position()) < 1e-9);

    const auto start = std::chrono::steady_clock::now();
    driver->move_absolute(10.0);
    // An instant reply ends the move after the monitor's 600 ms quiet window; this one is still under way.
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    CHECK(driver->get_is_moving());
    bool arrived = false;
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
        if (!driver->get_is_moving()) {
            arrived = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto took = std::chrono::steady_clock::now() - start;
    REQUIRE(arrived);
    CHECK(took >= std::chrono::milliseconds(2400));
    CHECK(std::abs(driver->get_position() - 10.0) < 1e-6);
    CHECK(fake.moves() == 1);
    driver->set_connected(false);
}

// Halt sends "Stop": the timed fake stops where the motor stands and reports that angle at once, so the move ends
// long before its travel time and Position is part way. Real-time waits, as above.
TEST_CASE("FakeWandererRotator - Stop ends a timed move where it stands", "[wandererastro][rotator][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeWandererRotator fake(240.0);  // 90 degrees: 21.6 s
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->move_absolute(90.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));  // about 5 degrees of travel
    REQUIRE(driver->get_is_moving());
    const auto halted = std::chrono::steady_clock::now();
    driver->halt();
    bool stopped = false;
    while (std::chrono::steady_clock::now() - halted < std::chrono::seconds(5)) {
        if (!driver->get_is_moving()) {
            stopped = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    REQUIRE(stopped);
    CHECK(fake.count("Stop") == 1);
    const double at = driver->get_position();
    INFO("Position after the Stop: " << at);
    CHECK(at > 2.0);
    CHECK(at < 20.0);
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// Issue #2893: every line of the WandererRotator wrapper and driver, through
// fakes: the auto-detect scan over a fake /dev and sysfs tree, the handshake's
// recovery and refusals, the move monitor's parsing, and writes and reads
// that fail without losing the port. A tty whose output is stopped (TCOOFF)
// takes no write: a write to it waits for room until its deadline.
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_io.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>

#include <cstdint>
#include <set>

#include "deferred_connect_cases.h"

namespace {

namespace wanderer = alpacacore::vendor::wandererastro;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::wait_until;

std::string handshake_reply(const std::string& firmware = "20250101", const std::string& angle = "0") {
    return "WandererRotatorMiniA" + firmware + "A" + angle + "A0A0A";
}

wanderer::RotatorConnectionConfig rotator_config(const std::string& port, int timeout_s = 3) {
    wanderer::RotatorConnectionConfig config;
    config.serial_port = port;
    config.serial_timeout_s = timeout_s;
    return config;
}

// A move command is 6 or 7 digits; the config codes are all >= 1500000.
bool is_move_command(const std::string& chunk) {
    return !chunk.empty() && chunk[0] >= '0' && chunk[0] <= '9' && std::atol(chunk.c_str()) < 1500000;
}

std::chrono::milliseconds since(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
}

// Bytes waiting in the tty's input queue, read through a fake's keep-alive fd.
int queued_input(int keepalive_fd) {
    int queued = 0;
    return ::ioctl(keepalive_fd, FIONREAD, &queued) == 0 ? queued : -1;
}

}  // namespace

// Falsified by: serial_scan.h ignoring raw ttyUSB nodes above 9 or probing a by-id port again as a raw node.
TEST_CASE("WandererRotator scan - lists rotators by-id and by raw node and skips what it must not open",
          "[wandererastro][rotator][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    const auto answer = [](const std::string& firmware) {
        return [firmware](const std::string& chunk) -> std::string {
            return chunk.find("1500001") != std::string::npos ? handshake_reply(firmware) : "";
        };
    };
    alpacacore::test::PtyResponder by_id(answer("20250101"));
    alpacacore::test::PtyResponder raw(answer("20250222"));
    alpacacore::test::PtyResponder unnamed(answer("20250101"));
    alpacacore::test::PtyResponder other_held(answer("20250101"));
    alpacacore::test::FakeWandererRotator sibling;

    tree.add_linked_port("ttyUSB0", by_id.slave_path(), "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
    const std::string not_a_tty = tree.add_port("ttyUSB2", "1a86", "", "USB Serial", "usb-1a86_CH340_file-if00");
    tree.add_by_id_link("usb-1a86_USB_Serial_gone-if00", (tree.dev() / "ttyUSB_gone").string());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00", unnamed.slave_path());
    tree.add_linked_port("ttyUSB1", raw.slave_path(), "1a86", "", "USB2.0-Serial");
    alpacacore::test::PtyResponder high_number(answer("20250101"));
    tree.add_linked_port("ttyUSB10", high_number.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB3", unnamed.slave_path(), "0403", "FTDI", "FT232R USB UART");
    tree.add_linked_port("ttyUSB5", other_held.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB6", sibling.slave_path(), "1a86", "", "USB Serial");
    auto claim = util::SerialPortClaim::acquire(other_held.slave_path(), util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim);
    alpacacore::test::TempSyncOffsetDir dir;
    auto connected = wanderer::create_wandererastro_rotator(1, sibling.slave_path());
    connected->set_connected(true);
    REQUIRE(connected->get_connected());

    std::atomic<bool> tried_dangling_link{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Info &&
                message.find("(usb-1a86_USB_Serial_gone-if00)") != std::string_view::npos) {
                tried_dangling_link.store(true);
            }
        });
    const auto found = wanderer::enumerate_wanderer_rotator_ports(tree.roots());
    CHECK_FALSE(tried_dangling_link.load());
    REQUIRE(found.size() == 4);
    CHECK(found[3].port_path == high_number.slave_path());
    CHECK(found[0].port_path == by_id.slave_path());
    CHECK(found[0].device_id == "usb-1a86_USB_Serial-if00-port0");
    CHECK(found[0].model == "WandererRotatorMini");
    CHECK(found[0].firmware_version == 20250101);
    CHECK(found[1].port_path == raw.slave_path());
    CHECK(found[1].device_id.empty());
    CHECK(found[1].firmware_version == 20250222);
    CHECK(found[2].port_path == sibling.slave_path());
    CHECK(found[2].model.empty());
    CHECK(unnamed.received().empty());     // neither a non-CH340 by-id name nor an FTDI raw node is probed
    CHECK(other_held.received().empty());  // nor a port another kind of device holds
    CHECK_FALSE(util::is_serial_port_in_use(not_a_tty));
    CHECK(sibling.handshakes() == 1);  // the connected rotator's own handshake only
    connected->set_connected(false);
}

// Falsified by: continuing into USB descriptor lookup after raw node canonicalization fails.
TEST_CASE("WandererAstro scan - skips raw nodes that no longer resolve", "[wandererastro][autodetect]") {
    namespace fs = std::filesystem;
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    const auto node = tree.dev() / "ttyUSB0";
    const auto removed = tree.dev() / "unplugged";
    const auto close_file = [](std::FILE* file) { std::fclose(file); };
    const std::unique_ptr<std::FILE, decltype(close_file)> port(std::fopen(removed.c_str(), "w"), close_file);
    REQUIRE(port);
    REQUIRE(fs::remove(removed));
    // An open, unlinked file gives Linux the same exists/canonical split as a node lost during enumeration.
    fs::create_symlink("/proc/self/fd/" + std::to_string(::fileno(port.get())), node);
    REQUIRE(util::path_exists(node));
    std::error_code ec;
    REQUIRE(fs::canonical(node, ec).empty());
    REQUIRE(ec);

    // Guard against probing an empty node path even if the sysfs root has a matching descriptor.
    const auto empty_node = tree.roots().tty_class / "device";
    fs::create_directory(empty_node);
    std::ofstream(empty_node / "idVendor") << "1a86\n";
    std::ofstream(empty_node / "product") << "USB Serial\n";
    std::vector<std::string> probes;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.starts_with("Probing ")) probes.emplace_back(message);
                                       });
    CHECK(wanderer::enumerate_wandererbox_ports(tree.roots()).empty());
    CHECK(wanderer::enumerate_wanderer_ports(tree.roots()).empty());
    CHECK(wanderer::enumerate_wanderer_rotator_ports(tree.roots()).empty());
    CHECK(probes.empty());
}

TEST_CASE("WandererRotator scan - skips a handshake with malformed firmware", "[wandererastro][rotator][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::PtyResponder malformed([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply("invalid") : "";
    });
    tree.add_linked_port("ttyUSB0", malformed.slave_path(), "1a86", "", "USB Serial");

    CHECK(wanderer::enumerate_wanderer_rotator_ports(tree.roots()).empty());
    CHECK(malformed.received().find("1500001") != std::string::npos);
}

// Falsified by: treating overflow as a terminal handshake read outcome.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - handshake resumes after an overlong field",
          "[wandererastro][rotator][unit][fake]") {
    const std::string reply = "WandererRotatorMiniA" + std::string(65, 'x') + "20250101A18000A0A0A";
    alpacacore::test::PtyResponder rotator([&](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? reply : "";
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;

    REQUIRE(wrapper.connect(rotator_config(rotator.slave_path(), 1)) == "WandererRotatorMini");
    CHECK(wrapper.get_state().firmware_version == 20250101);
    CHECK(wrapper.get_state().mechanical_angle == 18.0);
}

// Endless overlong input: every read overflows and the line never goes quiet, so only the deadline ends the
// handshake read.
TEST_CASE(
    "WandererAstro Rotator Protocol Wrapper - an overlong field that never ends stops the handshake at its deadline",
    "[wandererastro][rotator][unit][fake]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSerialStreamer rotator(std::string(256 * 1024, 'x'), 0ms);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    auto connect = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of(
            [&] { (void)wrapper.connect(rotator_config(rotator.slave_path(), 1)); });
    });
    const bool ended = connect.wait_for(20s) == std::future_status::ready;
    if (!ended) rotator.sever_link();  // unblock the hung connect so the case can fail instead of hanging
    CHECK(ended);
    CHECK(connect.get() == static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK_FALSE(wrapper.is_connected());
}

// A scan-only reconnect picks the second rotator even when the first still answers. Without stale endpoint
// handling the held and missing cases fail to reach the second rotator (decision 0017 rule 7).
TEST_CASE("WandererRotator auto-detect reuses its port and rescans when it is held or gone",
          "[wandererastro][rotator][autodetect][replug]") {
    namespace util = alpacacore::util;
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeUsbSerialTree tree;
    std::atomic<const char*> reply{"WandererRotatorMiniA20250101A0A0A0A"};
    alpacacore::test::PtyResponder first([&](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? reply.load() : "";
    });
    const auto port = first.slave_path();
    tree.add_linked_port("ttyUSB0", port, "1a86", "", "USB Serial");
    auto driver = wanderer::create_wandererastro_rotator_by_index(0, 0, tree.roots());
    driver->set_connected(true);
    REQUIRE(util::is_serial_port_in_use(port));
    driver->set_connected(false);

    alpacacore::test::FakeWandererRotator second;
    tree.add_linked_port("ttyUSB1", second.slave_path(), "1a86", "", "USB Serial");
    SECTION("the cached port answers without discovery") {
        REQUIRE(std::filesystem::remove(tree.dev() / "ttyUSB0"));
        driver->set_connected(true);
        CHECK(util::is_serial_port_in_use(port));
        CHECK(second.handshakes() == 0);
    }
    SECTION("another connected device holds the cached port") {
        auto held = util::SerialPortClaim::acquire(port, util::SerialClaimKind::Link, "Other device");
        REQUIRE(held);
        driver->set_connected(true);
        CHECK(util::is_serial_port_in_use(second.slave_path()));
    }
    SECTION("a refused sibling placeholder is never cached as an identified rotator") {
        driver->set_connected(true);
        auto retry = wanderer::create_wandererastro_rotator_by_index(1, 0, tree.roots());
        require_alpaca_error([&] { retry->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
        CHECK_FALSE(retry->get_connected());
        driver->set_connected(false);
        REQUIRE(std::filesystem::remove(tree.dev() / "ttyUSB0"));
        retry->set_connected(true);
        CHECK(util::is_serial_port_in_use(second.slave_path()));
        retry->set_connected(false);
    }
    SECTION("a different product answers on the cached port") {
        reply.store("OtherDeviceA20250101A0A0A0A");
        driver->set_connected(true);
        CHECK(util::is_serial_port_in_use(second.slave_path()));
    }
    SECTION("a malformed handshake alone does not reset other adapters") {
        reply.store("WandererRotatorMiniAinvalidA0A0A0A");
        CHECK(alpaca_error_message([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
              "No WandererRotator detected on " + port);
        CHECK(second.handshakes() == 0);
    }
    SECTION("the cached port disappeared") {
        first.unplug();
        REQUIRE_FALSE(std::filesystem::exists(port));
        driver->set_connected(true);
        CHECK(util::is_serial_port_in_use(second.slave_path()));
    }
    driver->set_connected(false);
}

// Falsified by: dropping ttyACM nodes in serial_scan.h or ignoring the requested index in select_port().
TEST_CASE("WandererAstro Rotator Driver - auto-detect picks the indexed rotator and names what it found",
          "[wandererastro][rotator][autodetect]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeUsbSerialTree tree;
    auto none = wanderer::create_wandererastro_rotator_by_index(0, 0, tree.roots());
    none->connect();
    REQUIRE(alpacacore::test::wait_connect_task_done(*none));
    CHECK(none->get_last_connect_error().find("No WandererRotator found on any serial port.") != std::string::npos);
    CHECK_FALSE(none->get_connected());

    alpacacore::test::FakeWandererRotator rotator;
    tree.add_linked_port("ttyACM12", rotator.slave_path(), "1a86", "", "USB Serial");
    auto second = wanderer::create_wandererastro_rotator_by_index(0, 1, tree.roots());
    CHECK(alpaca_error_message([&] { second->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
          "Rotator index 1 out of range (detected 1)");
    auto first = wanderer::create_wandererastro_rotator_by_index(0, 0, tree.roots());
    first->set_connected(true);
    CHECK(first->get_connected());
    CHECK_FALSE(first->get_reverse());
    first->set_connected(false);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp do_handshake reading for a reply after its handshake
// write failed, so a port that takes no writes costs the reply windows too.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a port that takes no handshake write fails the connect",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply() : "";
    });
    REQUIRE(::tcflow(tty.keepalive_fd(), TCOOFF) == 0);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    const auto started = std::chrono::steady_clock::now();
    CHECK(alpaca_error_message([&] { wrapper.connect(rotator_config(tty.slave_path(), 5)); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No WandererRotator detected on " + tty.slave_path());
    // The write's own 2 s deadline, not the two 5 s reply windows a read would add.
    CHECK(since(started) < std::chrono::milliseconds(6000));
    REQUIRE(::tcflow(tty.keepalive_fd(), TCOON) == 0);
    CHECK(tty.received().empty());
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp do_handshake reading for a reply after its retry write
// failed.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a retry handshake that cannot be written fails the connect",
          "[wandererastro][rotator][serial][unit]") {
    std::atomic<int> keepalive{-1};
    // The first handshake reaches the device, which stops the line's output and does not answer.
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") != std::string::npos) (void)::tcflow(keepalive.load(), TCOOFF);
        return "";
    });
    keepalive.store(tty.keepalive_fd());
    wanderer::WandererRotatorProtocolWrapper wrapper;
    const auto started = std::chrono::steady_clock::now();
    CHECK(alpaca_error_message([&] { wrapper.connect(rotator_config(tty.slave_path(), 4)); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No WandererRotator detected on " + tty.slave_path());
    // One 4 s reply window and the retry write's 2 s deadline, not a second reply window.
    CHECK(since(started) < std::chrono::milliseconds(8500));
    REQUIRE(::tcflow(tty.keepalive_fd(), TCOON) == 0);
    CHECK(tty.received() == "1500001");
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - a handshake angle that is no number fails the connect",
          "[wandererastro][rotator][serial][unit][issue3912]") {
    const std::string angle = GENERATE("nan", "inf", "-inf");
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply("20250101", angle) : "";
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    CHECK(alpaca_error_message([&] { wrapper.connect(rotator_config(tty.slave_path())); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No WandererRotator detected on " + tty.slave_path());
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp connect() taking any firmware as supported.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - malformed fields and old firmware refuse the connect",
          "[wandererastro][rotator][serial][unit]") {
    std::string reply;
    std::mutex mutex;
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        std::lock_guard<std::mutex> lock(mutex);
        return chunk.find("1500001") != std::string::npos ? reply : "";
    });
    const auto set_reply = [&](const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex);
        reply = text;
    };
    wanderer::WandererRotatorProtocolWrapper wrapper;
    set_reply("A20250101A0A0A0A");  // Both names are explicitly empty, even though the remaining fields parse.
    CHECK(alpaca_error_message([&] { wrapper.connect(rotator_config(tty.slave_path())); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No WandererRotator detected on " + tty.slave_path());
    set_reply("WandererRotatorMiniAabcA0A0A0A");
    CHECK(alpaca_error_message([&] { wrapper.connect(rotator_config(tty.slave_path())); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No WandererRotator detected on " + tty.slave_path());
    set_reply("WandererRotatorMiniA20250101A");  // the angle, backlash and reverse fields never come
    CHECK(alpaca_error_message([&] { wrapper.connect(rotator_config(tty.slave_path(), 1)); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No WandererRotator detected on " + tty.slave_path());
    set_reply(handshake_reply("20240101"));
    CHECK(
        alpaca_error_message([&] { wrapper.connect(rotator_config(tty.slave_path())); },
                             alpacacore::AlpacaError::NotConnected) ==
        "WandererRotator firmware 20240101 is older than the minimum supported 20240226; please upgrade the firmware");
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(tty.slave_path()));
}

namespace {

// One scripted read failure accounts for a missing field while leaving the later fields queued.
thread_local std::optional<std::size_t> rotator_handshake_bytes_before_error;

ssize_t rotator_handshake_read(int fd, void* buffer, std::size_t size) {
    if (rotator_handshake_bytes_before_error == 0) {
        rotator_handshake_bytes_before_error.reset();
        errno = EINVAL;
        return -1;
    }
    const auto n = ::read(fd, buffer, size);
    if (n > 0 && rotator_handshake_bytes_before_error) {
        *rotator_handshake_bytes_before_error -= static_cast<std::size_t>(n);
    }
    return n;
}

}  // namespace

TEST_CASE("WandererAstro Rotator Protocol Wrapper - A failed handshake field refuses the connection",
          "[wandererastro][rotator][serial][unit]") {
    const std::size_t missing = GENERATE(0, 1, 2, 3);
    CAPTURE(missing);
    const std::array<std::string_view, 4> fields{"20250101A", "0A", "0A", "0A"};
    std::string reply = "WandererRotatorMiniA";
    std::size_t fail_after = reply.size();
    for (std::size_t field = 0; field < fields.size(); ++field) {
        if (field == missing) continue;
        reply += fields[field];
        if (field < missing) fail_after += fields[field].size();
    }
    if (missing == fields.size() - 1) reply += 'x';  // make poll readable before the injected failure
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? reply : "";
    });
    auto& read_syscall = alpacacore::util::tty_read_syscall_for_testing();
    struct RestoreRead {
        std::atomic<alpacacore::util::TtyReadFn>& syscall;
        alpacacore::util::TtyReadFn previous;
        ~RestoreRead() {
            syscall.store(previous);
            rotator_handshake_bytes_before_error.reset();
        }
    } restore{read_syscall, read_syscall.exchange(rotator_handshake_read)};
    rotator_handshake_bytes_before_error = fail_after;

    wanderer::WandererRotatorProtocolWrapper wrapper;
    CHECK(alpaca_error_message([&] { wrapper.connect(rotator_config(tty.slave_path())); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No WandererRotator detected on " + tty.slave_path());
    CHECK_FALSE(rotator_handshake_bytes_before_error.has_value());
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(tty.slave_path()));
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - Upgrade advice applies only below the latest firmware",
          "[wandererastro][rotator][serial][unit]") {
    const bool latest = GENERATE(false, true);
    const auto firmware = std::to_string(latest ? wanderer::kRotatorMiniLatestFirmware : 20250101);
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply(firmware) : "";
    });
    int advice_count = 0;
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Info &&
                message.find("is older than the latest release") != std::string_view::npos) {
                ++advice_count;
            }
        });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(rotator_config(tty.slave_path())) == "WandererRotatorMini");
    CHECK(advice_count == (latest ? 0 : 1));
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp format_firmware_date formatting an implausible firmware
// date as YYYY-MM-DD.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a second connect is refused and the firmware date is read",
          "[wandererastro][rotator][serial][unit]") {
    std::atomic<bool> odd{false};
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") == std::string::npos) return "";
        return handshake_reply(odd.load() ? "20251399" : "20250101");
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(tty.slave_path()));
    CHECK(wrapper.get_firmware_date() == "2025-01-01");
    require_alpaca_error([&] { wrapper.connect(rotator_config(tty.slave_path())); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
    CHECK_FALSE(wrapper.get_firmware_date().has_value());
    odd.store(true);
    wrapper.connect(rotator_config(tty.slave_path()));
    CHECK(wrapper.get_firmware_date() == "20251399");
    wrapper.disconnect();
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp set_backlash writing the degrees without the x10 scale.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - backlash, zero and a sub-step move on the wire",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::FakeWandererRotator rotator;
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(rotator.slave_path()));
    wrapper.set_backlash(1.5);
    CHECK(wrapper.get_state().backlash == 1.5);
    wrapper.set_zero();
    CHECK(wrapper.get_state().mechanical_angle == 0.0);
    wrapper.move_to(0.0004);  // under one step: nothing to send
    CHECK_FALSE(wrapper.get_state().moving);
    REQUIRE(wait_until([&] { return rotator.count("1500002") == 1; }, std::chrono::seconds(5)));
    CHECK(rotator.count("1600015") == 1);
    CHECK(rotator.moves() == 0);
    wrapper.disconnect();
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - handshake retains boundary angles and configuration",
          "[wandererastro][rotator][serial][unit]") {
    const std::string angle = GENERATE("-400000", "-400.00");
    std::atomic<int> resets{0};
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        if (chunk.find("1500002") != std::string::npos) ++resets;
        return chunk.find("1500001") != std::string::npos ? "WandererRotatorMiniA20251231A" + angle + "A1.5A1A" : "";
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    CHECK(wrapper.connect(rotator_config(tty.slave_path())) == "WandererRotatorMini");
    CHECK(wrapper.get_firmware_date() == "2025-12-31");
    const auto state = wrapper.get_state();
    CHECK(state.valid);
    CHECK(state.model == "WandererRotatorMini");
    CHECK(state.firmware_version == 20251231);
    CHECK(state.mechanical_angle == -400.0);
    CHECK(state.backlash == 1.5);
    CHECK(state.reverse);
    CHECK(resets == 0);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - retries an empty model before accepting boundary firmware",
          "[wandererastro][rotator][serial][unit]") {
    std::string model = "WandererRotatorMini";
    model.resize(64, 'x');
    std::atomic<int> handshakes{0};
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") == std::string::npos) return "";
        return ++handshakes == 1 ? "A20250101A0A0A0A" : model + "A20240226A0A0A0A";
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    CHECK(wrapper.connect(rotator_config(tty.slave_path())) == model);
    CHECK(wrapper.get_firmware_date() == "2024-02-26");
    CHECK(handshakes == 2);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - backlash boundaries update the wire and snapshot",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::FakeWandererRotator rotator;
    wanderer::WandererRotatorProtocolWrapper wrapper;
    for (const double degrees : {0.0, 3.0}) {
        require_alpaca_error([&] { wrapper.set_backlash(degrees); }, alpacacore::AlpacaError::NotConnected);
    }

    wrapper.connect(rotator_config(rotator.slave_path()));
    wrapper.set_backlash(3.0);
    CHECK(wrapper.get_state().backlash == 3.0);
    REQUIRE(wait_until([&] { return rotator.count("1600030") == 1; }, std::chrono::seconds(5)));
    wrapper.set_backlash(0.0);
    CHECK(wrapper.get_state().backlash == 0.0);
    REQUIRE(wait_until([&] { return rotator.count("1600000") == 1; }, std::chrono::seconds(5)));
}

TEST_CASE("WandererAstro Rotator Driver - commanded target and sync offset retain their own coordinates",
          "[wandererastro][rotator][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeWandererRotator rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_target_position() == 0.0);
    driver->set_target_position(90.0);
    CHECK(driver->get_target_position() == 90.0);

    driver->move_mechanical(10.0);
    REQUIRE(wait_until([&] { return !driver->get_is_moving(); }, std::chrono::seconds(5)));
    REQUIRE(driver->get_mechanical_position() == 10.0);
    driver->sync(30.0);
    CHECK(driver->get_position() == 30.0);
    CHECK(driver->get_target_position() == 30.0);
    CHECK(driver->get_mechanical_position() == 10.0);

    driver->move_absolute(90.0);
    CHECK(driver->get_target_position() == 90.0);
    REQUIRE(wait_until([&] { return !driver->get_is_moving(); }, std::chrono::seconds(5)));
    driver->move(10.0);
    CHECK(driver->get_target_position() == 100.0);
    REQUIRE(wait_until([&] { return !driver->get_is_moving(); }, std::chrono::seconds(5)));
    driver->move_mechanical(100.0);
    CHECK(driver->get_target_position() == 120.0);
    REQUIRE(wait_until([&] { return !driver->get_is_moving(); }, std::chrono::seconds(5)));
    CHECK(driver->get_position() == 120.0);
    CHECK(driver->get_mechanical_position() == 100.0);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp monitor_move breaking out on a non-numeric token instead of
// skipping it.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - garbage before the completion report is skipped",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") != std::string::npos) return handshake_reply();
        // A non-numeric token, then a run longer than any token, then the report, then a token that only parses.
        return is_move_command(chunk) ? "xyzA" + std::string(65, 'B') + "12000AnanA" : "";
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(tty.slave_path()));
    wrapper.move_to(12.0);
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(10)));
    CHECK(wrapper.get_state().mechanical_angle == 12.0);
    CHECK_FALSE(wrapper.get_state().completion_missing);
    wrapper.disconnect();
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - Connect leaves an unrelated tty queue intact",
          "[wandererastro][rotator][serial][unit]") {
    const int fd = GENERATE(0, 42);
    alpacacore::test::PtyPair unrelated("WandererRotator unrelated tty");
    const alpacacore::test::ScopedTestFdAlias alias(fd, unrelated.keepalive_fd());

    const std::string queued = "a reply on the unrelated port";
    const std::atomic<bool> stop{false};
    REQUIRE(alpacacore::test::pty_write_bounded(unrelated.master_fd(), queued, stop) == queued.size());
    REQUIRE(wait_until([&] { return queued_input(fd) == static_cast<int>(queued.size()); }, std::chrono::seconds(5)));

    alpacacore::test::FakeWandererRotator rotator;
    wanderer::WandererRotatorProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(rotator_config(rotator.slave_path())) == "WandererRotatorMini");
    CHECK(queued_input(fd) == static_cast<int>(queued.size()));
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - a new move discards an unread old completion",
          "[wandererastro][rotator][serial][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply() : "";
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(tty.slave_path()));
    tty.push("47100A");
    pollfd queued{tty.keepalive_fd(), POLLIN, 0};
    REQUIRE(::poll(&queued, 1, 1000) == 1);
    REQUIRE((queued.revents & POLLIN) != 0);

    wrapper.move_to(12.0);
    REQUIRE(wait_until([&] { return tty.received().find("1013704") != std::string::npos; }, 2s));
    // A stale report would make the monitor finish when its 600 ms wire read expires.
    CHECK_FALSE(wait_until([&] { return !wrapper.get_state().moving; }, 1200ms));
    tty.push("12000A");
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, 3s));
    CHECK(wrapper.get_state().mechanical_angle == 12.0);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - a new move clears a previous limit fault",
          "[wandererastro][rotator][serial][unit]") {
    std::atomic<int> moves{0};
    alpacacore::test::PtyResponder tty([&](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") != std::string::npos) return handshake_reply();
        if (!is_move_command(chunk)) return "";
        return ++moves == 1 ? "LIMITA" : "12000A";
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(tty.slave_path()));
    wrapper.move_to(12.0);
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(3)));
    CHECK(wrapper.get_state().move_fault.find("limit") != std::string::npos);
    wrapper.move_to(12.0);
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(3)));
    CHECK(wrapper.get_state().move_fault.empty());
    CHECK(wrapper.get_state().mechanical_angle == 12.0);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp monitor_move reading a decimal completion report as V1
// milli-degrees.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - Estimated position advances from start toward target",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply("20250101", "20000") : "";
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(tty.slave_path()));
    REQUIRE(wrapper.get_state().mechanical_angle == 20.0);
    wrapper.move_to(30.0);

    // Wait for observed progress rather than sampling at a fixed wall time.
    // The fake withholds the completion report until the estimate reaches its target.
    CHECK(wait_until(
        [&] {
            const auto state = wrapper.get_state();
            return state.moving && state.mechanical_angle > 21.0 && state.mechanical_angle < 29.0;
        },
        std::chrono::seconds(2)));
    CHECK(wait_until(
        [&] {
            const auto state = wrapper.get_state();
            return state.moving && state.mechanical_angle == 30.0;
        },
        std::chrono::seconds(4)));

    tty.push("30000A");
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(3)));
    CHECK_FALSE(wrapper.get_state().completion_missing);
    CHECK(wrapper.get_state().mechanical_angle == 30.0);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - Completion budget covers a full slow sweep",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::FakeWandererRotator rotator(240.0);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(rotator.slave_path()));
    // The fake takes ~11 s to report arrival. Reducing the budget to about 5 s
    // or to half the sweep plus 5 s would give up before the real report.
    wrapper.move_to(46.0);
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(16)));
    CHECK_FALSE(wrapper.get_state().completion_missing);
    CHECK(wrapper.get_state().mechanical_angle == 46.0);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - a V2 report is the distance travelled from the move start",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") != std::string::npos) return handshake_reply("20250222", "100.00");
        return is_move_command(chunk) ? "-20.00A" : "";  // V2: a signed relative distance in degrees
    });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(tty.slave_path()));
    REQUIRE(wrapper.get_state().mechanical_angle == 100.0);
    wrapper.move_to(80.0);
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(10)));
    CHECK(std::fabs(wrapper.get_state().mechanical_angle - 80.0) < 0.01);
    wrapper.disconnect();
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp read_section clearing the partial token on a read error
// that is no loss, so the report's leading digits are lost.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a read error mid-report keeps the bytes read before it",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply() : "";  // the case sends the report
    });
    const std::string port = tty.slave_path();
    alpacacore::test::ConnectHoldGate reader_gate;
    std::atomic<bool> retried{false};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "Rotator move report token: ready") {
                                               alpacacore::test::connect_hold(std::chrono::seconds(1));
                                           }
                                           if (message.rfind("WandererRotator read failed", 0) == 0) {
                                               retried.store(true);
                                           }
                                       });
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(port));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    wrapper.move_to(12.0);
    REQUIRE(wait_until([&] { return tty.received().size() > 7; }, std::chrono::seconds(5)));
    tty.push("readyA");
    REQUIRE(reader_gate.wait_entered(std::chrono::seconds(5)));
    tty.push("12");
    // The tty can initially report zero while the kernel delivers the bytes.
    // Confirm they are queued with the monitor held before waiting for it to read them.
    REQUIRE(wait_until([&] { return queued_input(tty.keepalive_fd()) == 2; }, std::chrono::seconds(5)));
    reader_gate.release();
    REQUIRE(wait_until([&] { return queued_input(tty.keepalive_fd()) == 0; }, std::chrono::seconds(5)));

    // A read that fails with EINVAL: an eventfd with a count stands in for the port until the monitor has met it.
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));
    const std::uint64_t one = 1;
    REQUIRE(::write(fd, &one, sizeof(one)) == static_cast<ssize_t>(sizeof(one)));
    REQUIRE(wait_until([&] { return retried.load(); }, std::chrono::seconds(5)));
    REQUIRE(alpacacore::test::replace_fd_on_tty(fd, port, O_RDWR));
    tty.push("000A");
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(10)));
    CHECK(wrapper.get_state().mechanical_angle == 12.0);
    CHECK(wrapper.link_alive());
    wrapper.disconnect();
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp write_command_locked closing the port under a move monitor
// that still reads it, instead of stopping the monitor.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a Halt that meets a loss mid-move leaves the close to the monitor",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") != std::string::npos) return handshake_reply();
        return is_move_command(chunk) ? "1.0A" : "";  // one token, no end of move
    });
    alpacacore::test::Latch monitor;  // before the wrapper: its monitor thread blocks on it
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "Rotator move report token: 1.0") monitor.block();
                                             });
    const std::string port = tty.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(port));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    wrapper.move_to(30.0);
    REQUIRE(wrapper.get_state().moving);
    REQUIRE(monitor.wait_entered());  // the monitor holds the fd until released
    CHECK(alpaca_error_message([&] { wrapper.move_to(1.0); }, alpacacore::AlpacaError::InvalidOperation) ==
          "WandererRotator is already moving; halt first");
    CHECK(alpaca_error_message([&] { wrapper.set_backlash(1.0); }, alpacacore::AlpacaError::InvalidOperation) ==
          "Cannot set backlash while the rotator is moving");

    REQUIRE(alpacacore::test::replace_fd_on_tty(fd, port, O_RDONLY));  // the monitor reads on, a write meets EBADF
    CHECK(alpaca_error_message([&] { wrapper.halt(); }, alpacacore::AlpacaError::NotConnected) ==
          "WandererRotator Serial link lost (errno 9)");
    CHECK(alpacacore::util::is_serial_port_in_use(port));  // not closed under the monitor
    monitor.release();
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(5)));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK_FALSE(wrapper.get_state().completion_missing);  // a loss, not a missing report
    CHECK(alpaca_error_message([&] { wrapper.set_zero(); }, alpacacore::AlpacaError::NotConnected) ==
          "WandererRotator link lost; Connect again once the rotator is back");
    wrapper.disconnect();
}

namespace {

std::atomic<int> rotator_fault_read_fd{-1};
ssize_t rotator_hangup_after_hold(int fd, void* buffer, std::size_t size) {
    if (rotator_fault_read_fd.load() == fd) {
        alpacacore::test::connect_hold(std::chrono::seconds(1));
        errno = EIO;
        return -1;
    }
    return ::read(fd, buffer, size);
}

}  // namespace

TEST_CASE("WandererAstro Rotator Protocol Wrapper - Monitor loss keeps the first serial errno",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    const bool write_first = GENERATE(false, true);
    SilentMotorRotator rotator;
    const auto port = rotator.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    alpacacore::test::ConnectHoldGate read_gate;
    auto& read_syscall = alpacacore::util::tty_read_syscall_for_testing();
    struct RestoreRead {
        std::atomic<alpacacore::util::TtyReadFn>& syscall;
        alpacacore::util::TtyReadFn previous;
        ~RestoreRead() {
            syscall.store(previous);
            rotator_fault_read_fd.store(-1);
        }
    } restore{read_syscall, read_syscall.load()};

    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(port));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    // The move must be sent before making its writer's descriptor read-only.
    wrapper.move_to(30.0);
    if (write_first) {
        REQUIRE(alpacacore::test::replace_fd_on_tty(fd, port, O_RDONLY));
    }
    rotator_fault_read_fd.store(fd);
    read_syscall.store(rotator_hangup_after_hold);
    rotator.send("x");
    REQUIRE(read_gate.wait_entered(std::chrono::seconds(3)));

    if (write_first) {
        REQUIRE(alpaca_error_message([&] { wrapper.halt(); }, alpacacore::AlpacaError::NotConnected) ==
                "WandererRotator Serial link lost (errno 9)");
    }
    read_gate.release();
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(3)));
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == (write_first ? "Serial link lost (errno 9)" : "Serial link lost (errno 5)"));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - A loss after arrival closes the port and disconnect clears it",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::FakeWandererRotator rotator;
    const auto port = rotator.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(port));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    wrapper.move_to(10.0);
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(5)));
    REQUIRE(wrapper.get_state().mechanical_angle == 10.0);

    REQUIRE(alpacacore::test::replace_fd_on_tty(fd, port, O_RDONLY));
    require_alpaca_error([&] { wrapper.set_backlash(1.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
    CHECK_FALSE(wrapper.get_state().moving);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    wrapper.disconnect();
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - Cancelling a move never warns of a missing report",
          "[wandererastro][rotator][serial][unit]") {
    SilentMotorRotator rotator;
    const auto port = rotator.slave_path();
    std::atomic<int> missing_warnings{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("completion report not received") != std::string_view::npos) {
                ++missing_warnings;
            }
        });
    const bool destroy = GENERATE(false, true);
    {
        wanderer::WandererRotatorProtocolWrapper wrapper;
        wrapper.connect(rotator_config(port));
        wrapper.move_to(30.0);
        REQUIRE(wrapper.get_state().moving);
        if (!destroy) wrapper.disconnect();
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK(missing_warnings.load() == 0);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp write_command_locked throwing NotConnected for a write
// failure that is no loss.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a move that cannot be written fails and starts nothing",
          "[wandererastro][rotator][serial][unit]") {
    alpacacore::test::FakeWandererRotator rotator;
    const std::string port = rotator.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(port));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // the 7-byte move fails with EINVAL, no loss
    CHECK(alpaca_error_message([&] { wrapper.move_to(10.0); }, alpacacore::AlpacaError::DriverException) ==
          "Serial write failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK_FALSE(wrapper.get_state().moving);
    CHECK(wrapper.link_alive());
    wrapper.disconnect();
}

TEST_CASE("WandererAstro Rotator Driver - a mechanical move takes the short way round and refuses a non-finite angle",
          "[wandererastro][rotator][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeWandererRotator rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    require_alpaca_error([&] { driver->move_mechanical(std::nan("")); }, alpacacore::AlpacaError::InvalidValue);
    driver->move_mechanical(270.0);  // from 0: -90, not +270
    REQUIRE(wait_until([&] { return !driver->get_is_moving(); }, std::chrono::seconds(10)));
    CHECK(rotator.count(std::to_string(1000000 - 90 * wanderer::kRotatorMiniStepsPerDegree)) == 1);
    driver->move(10.0);  // a relative Move from Position 90
    REQUIRE(wait_until([&] { return !driver->get_is_moving(); }, std::chrono::seconds(10)));
    CHECK(rotator.count(std::to_string(1000000 + 10 * wanderer::kRotatorMiniStepsPerDegree)) == 1);
    driver->set_connected(false);

    // The other way round: from 350 to 10 is +20, not -340.
    alpacacore::test::FakeWandererRotator other;
    auto second = wanderer::create_wandererastro_rotator(1, other.slave_path());
    second->set_connected(true);
    for (const double target : {180.0, 0.0, 180.0, 350.0, 10.0}) {
        second->move_mechanical(target);
        REQUIRE(wait_until([&] { return !second->get_is_moving(); }, std::chrono::seconds(10)));
    }
    // A half-turn is undone by the next one: 0 to 180, back to 0 and to 180 again never adds up to a full turn.
    CHECK(other.count(std::to_string(1000000 - 180 * wanderer::kRotatorMiniStepsPerDegree)) == 2);
    CHECK(other.count(std::to_string(1000000 + 180 * wanderer::kRotatorMiniStepsPerDegree)) == 1);
    CHECK(other.count(std::to_string(1000000 + 20 * wanderer::kRotatorMiniStepsPerDegree)) == 1);
    second->set_connected(false);
}

// Falsified by: wandererastro_rotator_driver.cpp set_connected not returning when the connect task consumes a pending
// disconnect.
TEST_CASE("WandererAstro Rotator Driver - a Disconnect recorded before the connect task runs keeps it down",
          "[wandererastro][rotator][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeWandererRotator rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    const bool already_connected = GENERATE(false, true);
    CAPTURE(already_connected);
    if (already_connected) {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }
    const auto handshakes_before_reconnect = rotator.handshakes();
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    driver->connect();
    REQUIRE(held.wait_entered());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rotator.slave_path()));
    held.release();
    CHECK(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK(rotator.handshakes() == handshakes_before_reconnect);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - An empty section ends the completion report",
          "[wandererastro][rotator][serial][unit]") {
    SilentMotorRotator rotator;
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(rotator.slave_path()));
    wrapper.move_to(12.0);
    rotator.send("12000AA24000A");
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(5)));
    CHECK(wrapper.get_state().mechanical_angle == 12.0);
}

namespace {

std::atomic<bool> rotator_read_with_stale_errno{false};
ssize_t rotator_seed_stale_errno(int fd, void* buffer, std::size_t size) {
    const auto bytes = ::read(fd, buffer, size);
    if (bytes == 1 && *static_cast<char*>(buffer) == 'x') {
        errno = EIO;
        rotator_read_with_stale_errno.store(true);
    }
    return bytes;
}

}  // namespace

TEST_CASE("WandererAstro Rotator Protocol Wrapper - A quiet read does not reuse stale errno",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    SilentMotorRotator rotator;
    auto& read_syscall = alpacacore::util::tty_read_syscall_for_testing();
    struct RestoreRead {
        std::atomic<alpacacore::util::TtyReadFn>& syscall;
        alpacacore::util::TtyReadFn previous;
        ~RestoreRead() { syscall.store(previous); }
    } restore{read_syscall, read_syscall.load()};

    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(rotator.slave_path()));
    rotator_read_with_stale_errno.store(false);
    read_syscall.store(rotator_seed_stale_errno);
    wrapper.move_to(12.0);
    rotator.send("x");
    REQUIRE(wait_until([] { return rotator_read_with_stale_errno.load(); }, std::chrono::seconds(3)));
    CHECK_FALSE(wait_until([&] { return !wrapper.link_alive(); }, std::chrono::milliseconds(1000)));
    rotator.send("A12000A");
    REQUIRE(wait_until([&] { return !wrapper.get_state().moving; }, std::chrono::seconds(5)));
    CHECK(wrapper.get_state().mechanical_angle == 12.0);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp:646 delete the link_lost_at_.note(clock_.now()) call (no
// stamp at the loss); wandererastro_rotator_protocol_wrapper.cpp:417 delete the link_lost_at_.consume() call (the
// relink keeps the stamp).
TEST_CASE("WandererAstro Rotator Driver - a lost link is stamped once on the task clock and the next Connect clears it",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    SilentMotorRotator rotator;
    SilentMotorRotator replugged;
    SilentMotorRotator replugged_again;
    alpacacore::test::ReplugPort path(rotator);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, path.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver).has_value());

    const auto lost_at = clock.now();
    rotator.sever_link();
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());
    clock.advance(std::chrono::minutes(5));
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);  // again
    CHECK(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver) == lost_at);

    // A loss that stands unconsumed is cleared by the relink's Connect.
    path.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    replugged.sever_link();
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    path.replug(replugged_again);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

// Decision 0009 rule 5: after a loss, a Disconnect that meets a held reconnect is recorded against it and still tears
// down, because the raw connected_ stays true over a lost link; the reconnect then finds it at entry and stays down.
// Falsified by: wandererastro_rotator_driver.cpp set_connected passing `false` instead of `connected_.load()` to
// record_disconnect_if_connect_in_flight, so the recorded Disconnect returns before the teardown.
TEST_CASE("WandererAstro Rotator Driver - a Disconnect recorded against a reconnect ends the kept fault",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    alpacacore::test::Latch held;  // before the driver: its task blocks on it
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    rotator.sever_link();
    require_alpaca_error([&]() { driver->move_absolute(10.0); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE_FALSE(driver->get_link_fault().empty());

    alpacacore::vendor::wandererastro::seams_for_testing(*driver).connection_spawn.set(
        [&held](std::function<void()> body) {
            return std::thread([&held, body = std::move(body)] {
                held.block();
                body();
            });
        });
    driver->connect();
    REQUIRE(held.wait_entered());  // the connect task runs through the hook
    REQUIRE(driver->get_connecting());
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
}

// The remaining cases act while the rotator's port lock is busy or while a thread of the driver is held. The pull is a
// stat() of the node that says ENOENT, so the fd itself stays usable.
namespace {
struct NodeReportedGone {
    NodeReportedGone() {
        alpacacore::util::node_stat_syscall_for_testing().store([](const char*, struct stat*) -> int {
            errno = ENOENT;
            return -1;
        });
    }
    ~NodeReportedGone() { alpacacore::util::node_stat_syscall_for_testing().store(nullptr); }
};
}  // namespace

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:373 setting
// session_open_ true in disconnect(), so a getter's node check during the monitor's join latches, stamps and logs a
// loss of a session being closed.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a pull seen while Disconnect joins the monitor latches nothing",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        if (chunk.find("1500001") != std::string::npos) return handshake_reply();
        return is_move_command(chunk) ? "1.0A" : "";
    });
    alpacacore::test::Latch monitor;  // before the wrapper: its monitor thread blocks on it
    std::atomic<int> losses{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "Rotator move report token: 1.0") monitor.block();
                                                 if (message.find("link lost") != std::string_view::npos) ++losses;
                                             });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(tty.slave_path()));
    wrapper.move_to(30.0);
    REQUIRE(monitor.wait_entered());

    std::thread disconnector([&] { wrapper.disconnect(); });
    // The session is closed and the Disconnect waits in the monitor's join.
    const bool closing = alpacacore::test::wait_until([&] { return !wrapper.is_connected(); });
    bool alive = false;
    {
        const NodeReportedGone gone;
        alive = wrapper.link_alive();
    }
    monitor.release();
    disconnector.join();

    REQUIRE(closing);
    CHECK(alive);
    CHECK(losses.load() == 0);
    CHECK_FALSE(wrapper.consume_link_lost_at().has_value());
}

namespace {
std::atomic<alpacacore::test::Latch*> rotator_read_latch{nullptr};
// Holds the read of the pulled fd, then fails it as rotator_eio_read() does.
ssize_t rotator_held_eio_read(int fd, void* buffer, std::size_t size) {
    if (rotator_eio_fd.load() == fd) {
        if (alpacacore::test::Latch* latch = rotator_read_latch.load()) latch->block();
    }
    return rotator_eio_read(fd, buffer, size);
}
}  // namespace

// The pull reaches the monitor's read while a Disconnect waits for that monitor: the session is over, so this is no
// lost link.
// Falsified by: wandererastro_rotator_protocol_wrapper.cpp disconnect() clearing connected_ and session_open_ after
// stop_monitor() instead of before it (the monitor latches, stamps and logs a loss of a session being closed).
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a read that fails while Disconnect joins the monitor is no loss",
          "[wandererastro][rotator][serial][unit][link-lost][issue3371]") {
    std::atomic<int> losses{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Error,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.find("link lost") != std::string_view::npos) ++losses;
                                             });
    alpacacore::test::Latch reading;
    RotatorEioSeams seams;
    SilentMotorRotator rotator;
    const std::string port = rotator.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(port));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    wrapper.move_to(90.0);  // the fake never reports, so the monitor reads until the hangup

    rotator_read_latch.store(&reading);
    rotator_eio_fd.store(fd);
    alpacacore::util::tty_read_syscall_for_testing().store(rotator_held_eio_read);
    rotator.send("x");  // wakes the monitor's poll()
    const bool held = reading.wait_entered();
    std::jthread disconnector([&] { wrapper.disconnect(); });
    // The session is closed and the Disconnect waits in the monitor's join.
    const bool closing = held && alpacacore::test::wait_until([&] { return !wrapper.is_connected(); });
    reading.release();
    disconnector.join();
    rotator_read_latch.store(nullptr);

    REQUIRE(held);
    CHECK(closing);
    CHECK(losses.load() == 0);
    CHECK_FALSE(wrapper.consume_link_lost_at().has_value());
    CHECK(wrapper.link_fault().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:531 deleting
// release_port_locked() from ensure_connected_locked().
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a pull seen during a command is released by the next command",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply() : "";
    });
    const std::string port = tty.slave_path();
    alpacacore::test::Latch writing;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "Rotator command: 1600010") writing.block();
                                             });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(port));
    std::atomic<int> code{-2};
    std::thread command([&] { code = alpacacore::test::worker_code_of([&] { wrapper.set_backlash(1.0); }); });
    const bool held = writing.wait_entered();  // io_mutex_ held
    bool alive = true;
    {
        const NodeReportedGone gone;
        alive = wrapper.link_alive();
    }
    writing.release();
    command.join();

    REQUIRE(held);
    CHECK_FALSE(alive);
    CHECK(code.load() == 0);
    CHECK(alpacacore::util::is_serial_port_in_use(port));  // nothing has released it yet
    require_alpaca_error([&] { wrapper.set_zero(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    wrapper.disconnect();
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:693 dropping
// !link_lost_.load() from the monitor loop's condition.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a move's monitor releases a port lost while a command held it",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply() : "";  // a move never reports
    });
    const std::string port = tty.slave_path();
    alpacacore::test::Latch writing;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "Rotator command: Stop") writing.block();
                                             });
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wrapper.connect(rotator_config(port));
    wrapper.move_to(180.0);  // a report deadline of about 90 s
    std::atomic<int> code{-2};
    std::thread command([&] { code = alpacacore::test::worker_code_of([&] { wrapper.halt(); }); });
    const bool held = writing.wait_entered();  // io_mutex_ held
    {
        const NodeReportedGone gone;
        (void)wrapper.link_alive();
    }
    writing.release();
    command.join();

    REQUIRE(held);
    CHECK(code.load() == 0);
    // No getter and no command from here on: the monitor alone has to see the loss and close the port.
    CHECK(alpacacore::test::wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); },
                                       std::chrono::seconds(5)));
    wrapper.disconnect();
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp:598 making
// lose_unplugged_link()'s link_lost_.load() test read true, so a reconnect that lands between the latch and the port
// lock has its new port closed.
TEST_CASE("WandererAstro Rotator Protocol Wrapper - a reconnect during a loss latch keeps the new session's port",
          "[wandererastro][rotator][serial][unit][link-lost]") {
    alpacacore::test::TaskClockWithReadHook clock;  // outlives the wrapper
    alpacacore::test::PtyResponder tty([](const std::string& chunk) -> std::string {
        return chunk.find("1500001") != std::string::npos ? handshake_reply() : "";
    });
    const std::string port = tty.slave_path();
    wanderer::WandererRotatorProtocolWrapper wrapper(clock);
    wrapper.connect(rotator_config(port));

    bool reconnected = false;
    {
        const NodeReportedGone gone;
        // The latch reads the clock after it marks the loss and before it takes the port lock.
        clock.on_now = [&] {
            clock.on_now = nullptr;
            alpacacore::util::node_stat_syscall_for_testing().store(nullptr);
            wrapper.disconnect();
            wrapper.connect(rotator_config(port));
            reconnected = true;
        };
        CHECK(wrapper.link_alive());
    }
    REQUIRE(reconnected);
    CHECK(alpacacore::util::is_serial_port_in_use(port));
    CHECK_NOTHROW(wrapper.set_backlash(1.0));
    wrapper.disconnect();
}

// ---------------------------------------------------------------------------
// Issue #3912: the unit's angle is signed and adds up over every turn, and that count is the only record of how far
// the cables are twisted. The driver keeps the sign, never resets the count, and keeps every move inside the travel.
// ---------------------------------------------------------------------------

namespace {

using WandererFake = alpacacore::test::FakeWandererRotator;

void wait_rotator_idle(alpacacore::RotatorDriver& driver) {
    REQUIRE(wait_until([&] { return !driver.get_is_moving(); }, std::chrono::seconds(10)));
}

// Degrees between two angles on the circle, so 359.999 and 0 agree.
double angle_gap(double a, double b) { return std::fabs(std::remainder(a - b, 360.0)); }

// The V2 report has two decimals, and a move is cut to whole steps.
constexpr double kAngleTolerance = 0.02;

}  // namespace

TEST_CASE("WandererAstro Rotator Driver - an angle below zero keeps its sign after a move and after a reconnect",
          "[wandererastro][rotator][unit][issue3912]") {
    const bool v2 = GENERATE(false, true);
    CAPTURE(v2);
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.v2 = v2});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);

    driver->move_absolute(350.0);  // from 0: -10 degrees
    wait_rotator_idle(*driver);
    CHECK(angle_gap(driver->get_position(), 350.0) < kAngleTolerance);
    CHECK(angle_gap(driver->get_mechanical_position(), 350.0) < kAngleTolerance);

    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(angle_gap(driver->get_position(), 350.0) < kAngleTolerance);

    driver->move_absolute(0.0);
    wait_rotator_idle(*driver);
    CHECK(std::fabs(rotator.twist()) < kAngleTolerance);  // back where it started, not at -20
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - a Connect past 400 degrees keeps Position and the unit's count",
          "[wandererastro][rotator][sync-offset][unit][issue3912]") {
    const bool v2 = GENERATE(false, true);
    CAPTURE(v2);
    alpacacore::test::TempSyncOffsetDir dir;
    REQUIRE(alpacacore::util::RotatorSyncOffsetStore::save("WANDERERASTRO_ROTATOR_0", 30.0));
    WandererFake rotator(0.0, {.v2 = v2, .start_degrees = 420.0});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    int wound_warnings = 0;
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.find("turned 420.0 degrees from its zero") != std::string_view::npos) ++wound_warnings;
        });
    driver->set_connected(true);
    CHECK(driver->get_mechanical_position() == 60.0);
    CHECK(driver->get_position() == 90.0);
    CHECK(wound_warnings == 1);
    CHECK(rotator.count("1500002") == 0);  // a reset would lose the angle and the twist

    // The angle it is at needs no turn, wound or not.
    driver->move(0.0);
    CHECK_FALSE(driver->get_is_moving());
    // The next real move is never refused, and it takes the turn back out.
    driver->move_absolute(100.0);
    wait_rotator_idle(*driver);
    CHECK(angle_gap(driver->get_position(), 100.0) < kAngleTolerance);
    CHECK(std::fabs(rotator.twist() - 70.0) < kAngleTolerance);
    CHECK(rotator.moves() == 1);
    driver->set_connected(false);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp connect() keeping the Mini's steps_per_degree_ for a Lite
// V2.
TEST_CASE("WandererAstro Rotator Driver - a Lite V2 is named and moved with its own step scale",
          "[wandererastro][rotator][unit]") {
    const bool v2 = GENERATE(false, true);  // older firmware has not been seen on a Lite V2, so both formats must work
    CAPTURE(v2);
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.v2 = v2, .model = wanderer::kRotatorLiteV2});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    std::atomic<int> unlisted_warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("unlisted model") != std::string_view::npos)
                                               ++unlisted_warnings;
                                       });
    driver->set_connected(true);
    CHECK(unlisted_warnings == 0);
    CHECK(driver->get_name() == "WandererAstro WandererRotator Lite V2");
    CHECK(driver->get_description() == "WandererAstro WandererRotator Lite V2 Rotator Driver");
    CHECK(driver->get_step_size() == 1.0 / 1199);

    driver->move_absolute(90.0);
    wait_rotator_idle(*driver);
    CHECK(rotator.count("1107910") == 1);  // 90 * 1199 + 1000000, spelled out: the fake shares the driver's constant
    CHECK(angle_gap(driver->get_position(), 90.0) < kAngleTolerance);
    driver->move(-100.0);
    wait_rotator_idle(*driver);
    CHECK(rotator.count("880100") == 1);
    CHECK(angle_gap(driver->get_position(), 350.0) < kAngleTolerance);
    driver->move_mechanical(180.0);
    wait_rotator_idle(*driver);
    CHECK(angle_gap(driver->get_mechanical_position(), 180.0) < kAngleTolerance);
    CHECK(std::fabs(rotator.twist()) < 185.0);
    driver->set_connected(false);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp steps_to() cutting a wound-up unit's move to more than a
// turn.
TEST_CASE("WandererAstro Rotator Driver - a wound-up Lite V2 never gets a configuration code as a move",
          "[wandererastro][rotator][unit]") {
    const double sign = GENERATE(1.0, -1.0);
    CAPTURE(sign);
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.start_degrees = sign * 1000.0, .model = wanderer::kRotatorLiteV2});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    for (int step = 1; step <= 3; ++step) {
        driver->move_absolute(180.0 + sign * (100.0 + 10.0 * step));
        wait_rotator_idle(*driver);
    }
    CHECK(rotator.moves() == 3);
    for (const double degrees : rotator.sent_moves()) CHECK(std::fabs(degrees) <= 360.0);
    CHECK(std::fabs(rotator.twist()) < 185.0);
    driver->set_connected(false);
}

// Falsified by: wandererastro_rotator_protocol_wrapper.cpp rotator_travel() giving firmware 20261025 the older travel
// (356 is sent as -4 and refused), or steps_to() without the inset (a move onto a limit is refused).
TEST_CASE("WandererAstro Rotator Driver - firmware 20261025 is never sent past its 0..360 travel",
          "[wandererastro][rotator][unit]") {
    const double start = GENERATE(0.0, 96.002, 270.0, 360.0);
    CAPTURE(start);
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.limited = true, .start_degrees = start, .model = wanderer::kRotatorLiteV2});
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("degrees from its zero") != std::string_view::npos)
                                               ++warnings;
                                       });
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    CHECK(warnings == 0);  // 270 is inside this travel
    CHECK(angle_gap(driver->get_position(), start) < 0.001);
    for (const double target : {86.002, 356.0, 0.0, 1.0, 359.0, 33.333, 0.0, 180.0, 359.999, 0.0, 200.0, 66.667, 0.0}) {
        CAPTURE(target);
        driver->move_absolute(target);
        wait_rotator_idle(*driver);  // throws when the unit refused the move
        CHECK(angle_gap(driver->get_position(), target) < 0.005);
        CHECK(rotator.twist() >= 0.0);
        CHECK(rotator.twist() <= 360.0);
        // The driver's angle is the unit's, not only near it: the report's rounding does not add up.
        CHECK(angle_gap(driver->get_mechanical_position(), rotator.twist()) < 0.003);
    }
    const int moves = rotator.moves();
    driver->move_absolute(0.0);  // there already
    CHECK_FALSE(driver->get_is_moving());
    CHECK(rotator.moves() == moves);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - a unit found outside its travel is only told to turn back where it can",
          "[wandererastro][rotator][unit]") {
    struct Row {
        bool limited;
        double start;
        bool refused;  // the first move
    };
    const Row row = GENERATE(Row{false, 1000.0, false}, Row{true, 400.0, false}, Row{true, 1000.0, true});
    CAPTURE(row.limited, row.start);
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.limited = row.limited, .start_degrees = row.start, .model = wanderer::kRotatorLiteV2});
    std::atomic<int> turns_back{0};
    std::atomic<int> refuses{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.find("degrees from its zero") == std::string_view::npos) return;
            if (message.find("the next moves turn it back") != std::string_view::npos) ++turns_back;
            if (message.find("refuses a move that ends outside 0 to 360") != std::string_view::npos) ++refuses;
        });
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    CHECK(turns_back == (row.limited ? 0 : 1));
    CHECK(refuses == (row.limited ? 1 : 0));
    driver->move_absolute(90.0);
    if (row.refused) {
        CHECK_THROWS_AS(wait_until([&] { return !driver->get_is_moving(); }, std::chrono::seconds(10)),
                        alpacacore::AlpacaException);
        CHECK(rotator.twist() == row.start);
    } else {
        wait_rotator_idle(*driver);
        CHECK(std::fabs(rotator.twist()) < row.start);
    }
    driver->set_connected(false);
}

// The driver counts whole steps and the unit reports hundredths, so the two counts drift apart by thousandths. The last
// move of each sequence would end one thousandth past the limit without the inset.
TEST_CASE("WandererAstro Rotator Driver - a move onto a limit stays inside the travel when the counts have drifted",
          "[wandererastro][rotator][unit][issue3912]") {
    const bool low = GENERATE(true, false);
    CAPTURE(low);
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0,
                         {.limited = true, .start_degrees = low ? 131.0 : 340.0, .model = wanderer::kRotatorLiteV2});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    for (const double target : low ? std::vector<double>{132.2, 105.6, 0.0} : std::vector<double>{205.7, 204.4, 0.0}) {
        CAPTURE(target);
        driver->move_absolute(target);
        wait_rotator_idle(*driver);  // throws when the unit refused the move
        CHECK(angle_gap(driver->get_position(), target) < 0.005);
    }
    CHECK(rotator.moves() == 3);
    CHECK(angle_gap(rotator.twist(), 0.0) < 0.005);
    CHECK((rotator.twist() > 180.0) == !low);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - a rotator that stands on a limit gets no move to it and no twist warning",
          "[wandererastro][rotator][unit][issue3912]") {
    const double start = GENERATE(0.0, 360.0, -0.002, 360.002);  // the last two: as far past as a move may end
    CAPTURE(start);
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.limited = true, .start_degrees = start, .model = wanderer::kRotatorLiteV2});
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("degrees from its zero") != std::string_view::npos)
                                               ++warnings;
                                       });
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    CHECK(warnings == 0);
    if (start == 0.0 || start == 360.0) {
        driver->move_absolute(0.0);
        wait_rotator_idle(*driver);  // a move that was sent has reached the fake when it ends
        CHECK(rotator.moves() == 0);
    }
    driver->set_connected(false);
}

TEST_CASE("WandererRotator - only the Mini and the Lite V2 have a known step scale", "[wandererastro][rotator][unit]") {
    CHECK(wanderer::find_rotator_model("WandererRotatorMini") == &wanderer::kRotatorMini);
    CHECK(wanderer::find_rotator_model("WandererRotatorMiniV2") == &wanderer::kRotatorMini);
    CHECK(wanderer::find_rotator_model("WandererRotatorLiteV2") == &wanderer::kRotatorLiteV2);
    for (const char* token :
         {"WandererRotatorLite", "WandererRotatorProV2", "WandererRotator", "WandererCoverV4", ""}) {
        CAPTURE(token);
        CHECK(wanderer::find_rotator_model(token) == nullptr);
    }
}

TEST_CASE("WandererAstro Rotator Driver - a count of several turns unwinds one turn a move",
          "[wandererastro][rotator][unit][issue3912]") {
    const double sign = GENERATE(1.0, -1.0);
    CAPTURE(sign);
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.start_degrees = sign * 1000.0});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 180.0 + sign * 100.0);

    double twist = 1000.0;
    for (int step = 1; step <= 3; ++step) {
        const double target = 180.0 + sign * (100.0 + 10.0 * step);
        driver->move_absolute(target);
        wait_rotator_idle(*driver);
        CHECK(angle_gap(driver->get_position(), target) < kAngleTolerance);
        CHECK(std::fabs(rotator.twist()) < twist);
        twist = std::fabs(rotator.twist());
    }
    CHECK(twist < 185.0);
    // A turn is the most one command asks for: a longer one could spell a configuration code on the wire.
    for (const double degrees : rotator.sent_moves()) CHECK(std::fabs(degrees) <= 360.0);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - a long sequence of moves stays inside the travel",
          "[wandererastro][rotator][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    // Each lap of the first three is one full turn the short way round.
    for (const double target : {120.0, 240.0, 0.0, 120.0, 240.0, 0.0, 240.0, 120.0, 0.0, 240.0, 120.0, 0.0}) {
        CAPTURE(target);
        driver->move_absolute(target);
        wait_rotator_idle(*driver);
        CHECK(angle_gap(driver->get_position(), target) < kAngleTolerance);
        CHECK(std::fabs(rotator.twist()) <= 185.0);
    }
    driver->move(170.0);
    wait_rotator_idle(*driver);
    driver->move(170.0);  // 340 the short way: past the travel
    wait_rotator_idle(*driver);
    CHECK(angle_gap(driver->get_position(), 340.0) < kAngleTolerance);
    CHECK(std::fabs(rotator.twist() + 20.0) < kAngleTolerance);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - Reverse mirrors the angle and cannot add twist",
          "[wandererastro][rotator][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    driver->move_mechanical(170.0);
    wait_rotator_idle(*driver);
    CHECK_FALSE(driver->get_reverse());

    driver->set_reverse(true);
    CHECK(driver->get_reverse());
    CHECK(angle_gap(driver->get_mechanical_position(), 190.0) < kAngleTolerance);
    driver->move_mechanical(10.0);  // mirrored: the unit's -10
    wait_rotator_idle(*driver);
    CHECK(angle_gap(driver->get_mechanical_position(), 10.0) < kAngleTolerance);
    CHECK(std::fabs(rotator.twist() + 10.0) < kAngleTolerance);

    // A restart keeps the client's setting and the angle.
    driver->set_connected(false);
    driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_reverse());
    CHECK(angle_gap(driver->get_mechanical_position(), 10.0) < kAngleTolerance);

    // Laps with a Reverse between them: the unit's own flag is never sent, so its count stays the twist.
    for (const bool reverse : {false, true, false, true}) {
        driver->set_reverse(reverse);
        CHECK(driver->get_reverse() == reverse);
        for (const double target : {120.0, 240.0, 0.0}) {
            driver->move_mechanical(target);
            wait_rotator_idle(*driver);
            CHECK(angle_gap(driver->get_mechanical_position(), target) < kAngleTolerance);
            CHECK(std::fabs(rotator.twist()) <= 185.0);
        }
    }
    CHECK(rotator.count("1700001") == 0);
    CHECK(rotator.count("1700000") == 0);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - Sync during a move is refused and keeps the offset",
          "[wandererastro][rotator][sync-offset][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    driver->sync(30.0);
    driver->move_absolute(90.0);  // never reported: Position is an estimate from here on
    require_alpaca_error([&] { driver->sync(200.0); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(driver->get_unique_id()) == 30.0);
    CHECK(driver->get_target_position() == 90.0);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - a unit whose own reverse flag is on keeps its angle",
          "[wandererastro][rotator][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.start_degrees = 30.0, .reversed = true});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_reverse());
    CHECK(driver->get_mechanical_position() == 30.0);
    driver->set_reverse(true);  // as it is: nothing changes and nothing is saved
    CHECK(driver->get_mechanical_position() == 30.0);
    CHECK_FALSE(std::filesystem::exists(dir.file()));

    // The travel is the same either way of the zero, so it holds whichever way the flag makes the motor turn.
    for (const double target : {120.0, 240.0, 0.0, 120.0, 240.0, 0.0}) {
        driver->move_mechanical(target);
        wait_rotator_idle(*driver);
        CHECK(angle_gap(driver->get_mechanical_position(), target) < kAngleTolerance);
        CHECK(std::fabs(rotator.twist()) <= 185.0);
    }
    driver->move_mechanical(40.0);
    wait_rotator_idle(*driver);
    driver->set_reverse(false);
    CHECK_FALSE(driver->get_reverse());
    CHECK(angle_gap(driver->get_mechanical_position(), 320.0) < kAngleTolerance);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - Reverse that cannot be saved throws and keeps the setting",
          "[wandererastro][rotator][sync-offset][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.start_degrees = 30.0});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    {
        // A regular file where the state directory should be, so the store cannot write.
        std::ofstream(dir.file().parent_path().string()) << "x";
        CHECK(alpaca_error_message([&] { driver->set_reverse(true); }, alpacacore::AlpacaError::DriverException)
                  .find("Reverse could not be saved") != std::string::npos);
        std::filesystem::remove(dir.file().parent_path());
    }
    CHECK_FALSE(driver->get_reverse());
    CHECK(driver->get_mechanical_position() == 30.0);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - Reverse and Move are refused during a move",
          "[wandererastro][rotator][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    SilentMotorRotator rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    driver->move_absolute(90.0);
    CHECK(alpaca_error_message([&] { driver->set_reverse(true); }, alpacacore::AlpacaError::InvalidOperation) ==
          "Cannot set reverse while the rotator is moving");
    CHECK(alpaca_error_message([&] { driver->move(1.0); }, alpacacore::AlpacaError::InvalidOperation) ==
          "Cannot move while the rotator is moving");
    CHECK_FALSE(driver->get_reverse());
    CHECK(driver->get_target_position() == 90.0);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - a state cleared by a Disconnect is never read as an angle",
          "[wandererastro][rotator][sync-offset][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator(0.0, {.start_degrees = 40.0});
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    driver->sync(100.0);  // an offset of 60
    const auto call = GENERATE(0, 1, 2, 3, 4, 5, 6);
    CAPTURE(call);
    // The Disconnect lands after the member's own check that it is connected.
    wanderer::seams_for_testing(*driver).link_checked.set([&driver] { driver->set_connected(false); });
    require_alpaca_error(
        [&] {
            switch (call) {
                case 0:
                    return driver->sync(200.0);
                case 1:
                    return driver->set_reverse(true);
                case 2:
                    return driver->move(5.0);
                case 3:
                    return static_cast<void>(driver->get_position());
                case 4:
                    return static_cast<void>(driver->get_mechanical_position());
                case 5:
                    return static_cast<void>(driver->get_reverse());
                default:
                    return static_cast<void>(driver->get_is_moving());
            }
        },
        alpacacore::AlpacaError::NotConnected);
    wanderer::seams_for_testing(*driver).link_checked.set({});
    CHECK(alpacacore::util::RotatorSyncOffsetStore::load(driver->get_unique_id()) == 60.0);
    driver->set_connected(true);
    CHECK(driver->get_position() == 100.0);
    CHECK_FALSE(driver->get_reverse());
    CHECK(rotator.moves() == 0);
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - a refused monitor thread fails the move with the motor still",
          "[wandererastro][rotator][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    auto& spawn = wanderer::seams_for_testing(*driver).monitor_spawn;
    spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    driver->set_connected(true);
    CHECK(alpaca_error_message([&] { driver->move_absolute(20.0); }, alpacacore::AlpacaError::DriverException)
              .find("no move was sent") != std::string::npos);
    CHECK_FALSE(driver->get_is_moving());
    CHECK(driver->get_target_position() == 0.0);

    spawn.set([](std::function<void()> body) { return std::thread(std::move(body)); });
    driver->move_absolute(20.0);
    wait_rotator_idle(*driver);
    CHECK(angle_gap(driver->get_position(), 20.0) < kAngleTolerance);
    CHECK(rotator.moves() == 1);  // the refused one never reached the wire
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Rotator Driver - small moves about 180 degrees do not go all the way round",
          "[wandererastro][rotator][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    WandererFake rotator;
    auto driver = wanderer::create_wandererastro_rotator(0, rotator.slave_path());
    driver->set_connected(true);
    driver->move_mechanical(179.0);
    wait_rotator_idle(*driver);
    for (const double target : {182.0, 179.0, 184.0}) {
        driver->move_mechanical(target);
        wait_rotator_idle(*driver);
    }
    const auto small = rotator.sent_moves();
    REQUIRE(small.size() == 4);
    for (std::size_t i = 1; i < small.size(); ++i) CHECK(std::fabs(small[i]) <= 5.0);
    // Past the end of the travel it comes back the long way.
    driver->move_mechanical(186.0);
    wait_rotator_idle(*driver);
    CHECK(angle_gap(driver->get_mechanical_position(), 186.0) < kAngleTolerance);
    CHECK(std::fabs(rotator.twist() + 174.0) < kAngleTolerance);
    driver->set_connected(false);
}
