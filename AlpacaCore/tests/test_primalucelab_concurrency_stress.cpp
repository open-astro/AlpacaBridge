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

// Connect/disconnect/operate concurrency stress for the PrimaLuceLab focuser and ARCO rotator, both CONNECTED over
// FakePrimaLuceLab (a pty fake answering the PrimaLuceLab JSON protocol), so the storm reaches the post-connect paths
// and the shared serial session (PrimaLuceLink). The case that only this unit has: one device's connect/disconnect
// storm while the other device keeps using the same session, which is where a session closed under a live holder, or an
// acquire that opens the port twice, would show. Run under TSan (sanitizers-tsan, RUN_TSAN=1 pre-flight). The
// explicit-port factories: the by-index ones scan real /dev/ttyUSB* adapters at connect and never find a pty. The ALTO
// cover motor and the GIOTTO flat panel each have their own port, their own fake (FakePrimaLuceAlto,
// FakePrimaLuceGiotto) and their own storm.

#ifndef _WIN32

#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/rotator_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_rotator_driver.h>

#include <initializer_list>
#include <memory>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "fake_primalucelab.h"
#include "fake_primalucelab_alto.h"
#include "fake_primalucelab_ecco.h"
#include "fake_primalucelab_giotto.h"
#include "rotator_sync_offset_test_dir.h"

using alpacacore::AlpacaDriver;

namespace {

void focuser_operate(alpacacore::test::StressCallGuard& guard, alpacacore::FocuserDriver& focuser) {
    guard([&] { static_cast<void>(focuser.get_position()); });
    guard([&] { static_cast<void>(focuser.get_is_moving()); });
    guard([&] { static_cast<void>(focuser.get_temperature()); });
    guard([&] { static_cast<void>(focuser.get_device_state()); });
    guard([&] { focuser.move(2000); });
    guard([&] { focuser.halt(); });
}

void rotator_operate(alpacacore::test::StressCallGuard& guard, alpacacore::RotatorDriver& rotator) {
    guard([&] { static_cast<void>(rotator.get_position()); });
    guard([&] { static_cast<void>(rotator.get_mechanical_position()); });
    guard([&] { static_cast<void>(rotator.get_is_moving()); });
    guard([&] { static_cast<void>(rotator.get_reverse()); });
    guard([&] { static_cast<void>(rotator.get_device_state()); });
    guard([&] { rotator.move_absolute(40.0); });
    guard([&] { rotator.halt(); });
    guard([&] { rotator.sync(40.0); });
}

void ecco_operate(alpacacore::test::StressCallGuard& guard, alpacacore::ObservingConditionsDriver& ecco) {
    guard([&] { static_cast<void>(ecco.get_temperature()); });
    guard([&] { static_cast<void>(ecco.get_humidity()); });
    guard([&] { static_cast<void>(ecco.get_pressure()); });
    guard([&] { static_cast<void>(ecco.get_dew_point()); });
    guard([&] { static_cast<void>(ecco.get_time_since_last_update("")); });
    guard([&] { static_cast<void>(ecco.action("eccoprobes", "")); });
    guard([&] { ecco.refresh(); });
}

// The calibrator members are left out: they answer PropertyNotImplemented / MethodNotImplemented once connected.
void alto_operate(alpacacore::test::StressCallGuard& guard, alpacacore::CoverCalibratorDriver& alto) {
    guard([&] { static_cast<void>(alto.get_cover_state()); });
    guard([&] { static_cast<void>(alto.get_cover_moving()); });
    guard([&] { static_cast<void>(alto.get_calibrator_state()); });
    guard([&] { static_cast<void>(alto.get_device_state()); });
    guard([&] { alto.open_cover(); });
    guard([&] { alto.halt_cover(); });
    guard([&] { alto.close_cover(); });
}

// The cover members are left out: they answer MethodNotImplemented once connected.
void giotto_operate(alpacacore::test::StressCallGuard& guard, alpacacore::CoverCalibratorDriver& giotto) {
    guard([&] { static_cast<void>(giotto.get_calibrator_state()); });
    guard([&] { static_cast<void>(giotto.get_brightness()); });
    guard([&] { static_cast<void>(giotto.get_max_brightness()); });
    guard([&] { static_cast<void>(giotto.get_cover_state()); });
    guard([&] { static_cast<void>(giotto.get_device_state()); });
    guard([&] { giotto.calibrator_on(100); });
    guard([&] { giotto.calibrator_off(); });
}

}  // namespace

TEST_CASE("PrimaLuceLab focuser - concurrent connect/disconnect/operate stress", "[primalucelab][focuser][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::FakePrimaLuceLab fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true));
    REQUIRE(fake.handshakes() >= 1);

    // Every GOTO is inside the fake's travel, so no move is refused for its target.
    // A Halt of one thread cancels another thread's move that was not sent yet (InvalidOperation).
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected,
                                            alpacacore::AlpacaError::InvalidOperation};
    alpacacore::test::run_lifecycle_stress(
        *driver, [&guard](AlpacaDriver& d) { focuser_operate(guard, static_cast<alpacacore::FocuserDriver&>(d)); });
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("PrimaLuceLab ARCO - concurrent connect/disconnect/operate stress", "[primalucelab][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::FakePrimaLuceLab fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_rotator(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true));

    // A Halt of one thread cancels another thread's move that was not sent yet (InvalidOperation).
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected,
                                            alpacacore::AlpacaError::InvalidOperation};
    alpacacore::test::run_lifecycle_stress(
        *driver, [&guard](AlpacaDriver& d) { rotator_operate(guard, static_cast<alpacacore::RotatorDriver&>(d)); });
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("PrimaLuceLab - the focuser's lifecycle storm while the rotator uses the same session",
          "[primalucelab][focuser][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::FakePrimaLuceLab fake;
    auto focuser = alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, fake.slave_path());
    auto rotator = alpacacore::vendor::primalucelab::create_primalucelab_rotator(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*rotator, true));
    REQUIRE(alpacacore::test::settle_connected(*focuser, true));

    // The rotator never disconnects here: every rotator call must succeed while the focuser comes and goes on
    // the session it shares, so NotConnected from the rotator would be a dropped holder and is counted.
    // A Halt of one thread cancels another thread's move that was not sent yet (InvalidOperation).
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected,
                                            alpacacore::AlpacaError::InvalidOperation};
    alpacacore::test::StressCallGuard rotator_guard{std::initializer_list<int>{}};
    alpacacore::test::run_lifecycle_stress(*focuser, [&](AlpacaDriver& d) {
        focuser_operate(guard, static_cast<alpacacore::FocuserDriver&>(d));
        rotator_guard([&] { static_cast<void>(rotator->get_position()); });
        rotator_guard([&] { static_cast<void>(rotator->get_is_moving()); });
    });
    CHECK(alpacacore::test::settle_connected(*focuser, false));
    CHECK(rotator->get_connected());
    CHECK(alpacacore::test::settle_connected(*rotator, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    INFO(rotator_guard.report());
    CHECK(rotator_guard.unexpected_count() == 0);
    CHECK(rotator_guard.total_calls() > 0);
}

TEST_CASE("PrimaLuceLab - the rotator's lifecycle storm while the focuser uses the same session",
          "[primalucelab][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::FakePrimaLuceLab fake;
    auto focuser = alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, fake.slave_path());
    auto rotator = alpacacore::vendor::primalucelab::create_primalucelab_rotator(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*focuser, true));
    REQUIRE(alpacacore::test::settle_connected(*rotator, true));

    // A Halt of one thread cancels another thread's move that was not sent yet (InvalidOperation).
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected,
                                            alpacacore::AlpacaError::InvalidOperation};
    alpacacore::test::StressCallGuard focuser_guard{std::initializer_list<int>{}};
    alpacacore::test::run_lifecycle_stress(*rotator, [&](AlpacaDriver& d) {
        rotator_operate(guard, static_cast<alpacacore::RotatorDriver&>(d));
        focuser_guard([&] { static_cast<void>(focuser->get_position()); });
        focuser_guard([&] { static_cast<void>(focuser->get_temperature()); });
    });
    CHECK(alpacacore::test::settle_connected(*rotator, false));
    CHECK(focuser->get_connected());
    CHECK(alpacacore::test::settle_connected(*focuser, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    INFO(focuser_guard.report());
    CHECK(focuser_guard.unexpected_count() == 0);
    CHECK(focuser_guard.total_calls() > 0);
}

TEST_CASE("PrimaLuceLab focuser - a racing disconnect is never dropped", "[primalucelab][focuser][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::FakePrimaLuceLab fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, fake.slave_path());
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}

TEST_CASE("PrimaLuceLab ARCO - a racing disconnect is never dropped", "[primalucelab][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::FakePrimaLuceLab fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_rotator(0, fake.slave_path());
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}

TEST_CASE("PrimaLuceLab focuser - destruction races an in-flight connect", "[primalucelab][focuser][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<alpacacore::test::FakePrimaLuceLab>(); },
        [](alpacacore::test::FakePrimaLuceLab& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, fake.slave_path());
        },
        25);
}

TEST_CASE("PrimaLuceLab ARCO - destruction races an in-flight connect", "[primalucelab][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir offsets;
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<alpacacore::test::FakePrimaLuceLab>(); },
        [](alpacacore::test::FakePrimaLuceLab& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_rotator(0, fake.slave_path());
        },
        25);
}

TEST_CASE("PrimaLuceLab ECCO - concurrent connect/disconnect/operate stress",
          "[primalucelab][ecco][observingconditions][stress]") {
    alpacacore::test::FakePrimaLuceLabEcco fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_ecco(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true));

    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) {
        ecco_operate(guard, static_cast<alpacacore::ObservingConditionsDriver&>(d));
    });
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    CHECK(fake.other_requests() == 0);  // only #GW! went on the wire
}

TEST_CASE("PrimaLuceLab ECCO - a racing disconnect is never dropped",
          "[primalucelab][ecco][observingconditions][stress]") {
    alpacacore::test::FakePrimaLuceLabEcco fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_ecco(0, fake.slave_path());
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}

TEST_CASE("PrimaLuceLab ECCO - destruction races an in-flight connect",
          "[primalucelab][ecco][observingconditions][stress]") {
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<alpacacore::test::FakePrimaLuceLabEcco>(); },
        [](alpacacore::test::FakePrimaLuceLabEcco& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_ecco(0, fake.slave_path());
        },
        25);
}

TEST_CASE("PrimaLuceLab ALTO - concurrent connect/disconnect/operate stress",
          "[primalucelab][covercalibrator][stress]") {
    alpacacore::test::FakePrimaLuceAlto fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_alto(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true));

    // Every move is to 0 or 100, inside the fake's travel, so only a racing disconnect is expected.
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) {
        alto_operate(guard, static_cast<alpacacore::CoverCalibratorDriver&>(d));
    });
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("PrimaLuceLab ALTO - a racing disconnect is never dropped", "[primalucelab][covercalibrator][stress]") {
    alpacacore::test::FakePrimaLuceAlto fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_alto(0, fake.slave_path());
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}

TEST_CASE("PrimaLuceLab ALTO - destruction races an in-flight connect", "[primalucelab][covercalibrator][stress]") {
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<alpacacore::test::FakePrimaLuceAlto>(); },
        [](alpacacore::test::FakePrimaLuceAlto& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_alto(0, fake.slave_path());
        },
        25);
}

TEST_CASE("PrimaLuceLab GIOTTO - concurrent connect/disconnect/operate stress",
          "[primalucelab][covercalibrator][stress]") {
    alpacacore::test::FakePrimaLuceGiotto fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_giotto(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true));

    // Every level is inside the fake's 0..255, so only a racing disconnect is expected.
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) {
        giotto_operate(guard, static_cast<alpacacore::CoverCalibratorDriver&>(d));
    });
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("PrimaLuceLab GIOTTO - a racing disconnect is never dropped", "[primalucelab][covercalibrator][stress]") {
    alpacacore::test::FakePrimaLuceGiotto fake;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_giotto(0, fake.slave_path());
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}

TEST_CASE("PrimaLuceLab GIOTTO - destruction races an in-flight connect", "[primalucelab][covercalibrator][stress]") {
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<alpacacore::test::FakePrimaLuceGiotto>(); },
        [](alpacacore::test::FakePrimaLuceGiotto& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_giotto(0, fake.slave_path());
        },
        25);
}

#endif  // !_WIN32
