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

// Connect/disconnect/operate concurrency stress for the SVBONY SV241 Switch, CONNECTED over FakeSvbonySv241 (a pty
// fake answering the binary protocol), so the storm reaches the poll, the write read-back and the lost-link paths.
// Run under TSan (sanitizers-tsan, RUN_TSAN=1 pre-flight). The explicit-port factory: the by-index one scans real
// /dev/ttyUSB* adapters at connect and never finds a pty.

#ifndef _WIN32

#include <alpacacore/switch_driver.h>
#include <alpacacore/vendor/svbony/svbony_sv241_switch_driver.h>

#include <memory>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "fake_svbony_sv241.h"

using alpacacore::AlpacaDriver;

namespace {

void sv241_operate(alpacacore::test::StressCallGuard& guard, alpacacore::SwitchDriver& sw) {
    guard([&] { static_cast<void>(sw.get_switch(0)); });
    guard([&] { static_cast<void>(sw.get_switch_value(10)); });
    guard([&] { static_cast<void>(sw.get_switch_value(14)); });
    guard([&] { static_cast<void>(sw.get_switch_name(5)); });
    guard([&] { sw.set_switch(1, true); });
    guard([&] { sw.set_switch_value(9, 50.0); });  // PWM2: PWM1 (8) is read-only
    guard([&] { sw.set_switch(1, false); });
    guard([&] { static_cast<void>(sw.get_device_state()); });
}

}  // namespace

TEST_CASE("SVBONY SV241 - concurrent connect/disconnect/operate stress", "[svbony][sv241][switch][stress]") {
    alpacacore::test::FakeSvbonySv241 fake;
    auto driver = alpacacore::vendor::svbony::create_svbony_sv241_switch(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true));

    // DriverException is expected too: a write whose read-back races a Disconnect finds the box answering nothing.
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected,
                                            alpacacore::AlpacaError::DriverException};
    alpacacore::test::run_lifecycle_stress(
        *driver, [&guard](AlpacaDriver& d) { sv241_operate(guard, static_cast<alpacacore::SwitchDriver&>(d)); });
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    CHECK(fake.bad_checksums() == 0);
}

TEST_CASE("SVBONY SV241 - a racing disconnect is never dropped", "[svbony][sv241][switch][stress]") {
    alpacacore::test::FakeSvbonySv241 fake;
    auto driver = alpacacore::vendor::svbony::create_svbony_sv241_switch(0, fake.slave_path());
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}

TEST_CASE("SVBONY SV241 - destruction races an in-flight connect", "[svbony][sv241][switch][stress]") {
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<alpacacore::test::FakeSvbonySv241>(); },
        [](alpacacore::test::FakeSvbonySv241& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::svbony::create_svbony_sv241_switch(0, fake.slave_path());
        },
        25);
}

#endif  // !_WIN32
