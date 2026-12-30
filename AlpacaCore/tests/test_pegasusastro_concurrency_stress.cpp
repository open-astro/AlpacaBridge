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

// Connect/disconnect/operate concurrency stress for the Pegasus Astro Falcon Rotator v2 (issue #101), over
// FakePegasusFalcon on a pty, so the storm reaches the handshake, the state poll and the motion commands.

#include <alpacacore/rotator_driver.h>
#include <alpacacore/vendor/pegasusastro/pegasusastro_rotator_driver.h>

#include <memory>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "fake_pegasusastro_falcon.h"
#include "rotator_sync_offset_test_dir.h"

using alpacacore::AlpacaDriver;

TEST_CASE("Falcon Rotator v2 - concurrent connect/disconnect/operate stress", "[pegasusastro][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;  // sync() and set_reverse() write their values
    alpacacore::test::FakePegasusFalcon unit;
    auto driver = alpacacore::vendor::pegasusastro::create_pegasusastro_rotator(0, unit.slave_path());

    // NotConnected while a lifecycle thread has the driver down; DriverException for a reply cut off by a disconnect;
    // InvalidOperation for a move that a racing Halt cancelled.
    alpacacore::test::StressCallGuard guard({alpacacore::AlpacaError::NotConnected,
                                             alpacacore::AlpacaError::DriverException,
                                             alpacacore::AlpacaError::InvalidOperation});
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) {
        auto& rotator = static_cast<alpacacore::RotatorDriver&>(d);
        guard([&] { static_cast<void>(rotator.get_position()); });
        guard([&] { static_cast<void>(rotator.get_mechanical_position()); });
        guard([&] { static_cast<void>(rotator.get_is_moving()); });
        guard([&] { static_cast<void>(rotator.get_reverse()); });
        guard([&] { static_cast<void>(rotator.get_target_position()); });
        guard([&] { static_cast<void>(rotator.get_device_firmware()); });
        guard([&] { static_cast<void>(rotator.get_device_state()); });
        guard([&] { rotator.move_absolute(90.0); });
        guard([&] { rotator.move(-10.0); });
        guard([&] { rotator.halt(); });
        guard([&] { rotator.sync(45.0); });
        guard([&] { rotator.set_reverse(true); });
        guard([&] { rotator.move_mechanical(10.0); });
        guard([&] { rotator.set_reverse(false); });
    });

    CHECK(alpacacore::test::settle_connected(*driver, false));
    CHECK(unit.count("F#") > 0);  // the storm reached the handshake, not only the failure path
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("Falcon Rotator v2 - destruction races an in-flight connect", "[pegasusastro][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    // A fresh fake per iteration: a shared pty would hand the next driver the replies queued for the last one.
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<alpacacore::test::FakePegasusFalcon>(); },
        [](alpacacore::test::FakePegasusFalcon& unit) {
            return alpacacore::vendor::pegasusastro::create_pegasusastro_rotator(0, unit.slave_path());
        },
        25);
}

TEST_CASE("Falcon Rotator v2 - racing disconnect is never dropped", "[pegasusastro][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::FakePegasusFalcon unit;
    auto driver = alpacacore::vendor::pegasusastro::create_pegasusastro_rotator(0, unit.slave_path());
    CHECK(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver) == false);
}
