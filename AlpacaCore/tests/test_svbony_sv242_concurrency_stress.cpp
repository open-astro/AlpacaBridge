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

// Lifecycle storms for the SVBONY SV242 focuser over its pty fake (sanitizers-tsan CI job).

#include <alpacacore/focuser_driver.h>
#include <alpacacore/vendor/svbony/svbony_sv242_focuser_driver.h>

#include <chrono>
#include <memory>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "fake_svbony_sv242.h"

using alpacacore::AlpacaDriver;
using alpacacore::test::FakeSvbonySv242;
using alpacacore::vendor::svbony::create_svbony_sv242_focuser;

namespace {

void focuser_operate(alpacacore::test::StressCallGuard& guard, AlpacaDriver& d) {
    auto& focuser = static_cast<alpacacore::FocuserDriver&>(d);
    guard([&] { static_cast<void>(focuser.get_is_moving()); });
    guard([&] { static_cast<void>(focuser.get_position()); });
    guard([&] { static_cast<void>(focuser.get_max_step()); });
    guard([&] { static_cast<void>(focuser.get_temperature()); });
    guard([&] { static_cast<void>(focuser.get_device_firmware()); });
    guard([&] { focuser.move(1234); });
    guard([&] { focuser.halt(); });
    guard([&] { static_cast<void>(focuser.get_device_state()); });
}

}  // namespace

TEST_CASE("SVBONY SV242 - concurrent connect/disconnect/operate stress", "[svbony][focuser][stress]") {
    FakeSvbonySv242 fake;
    auto driver = create_svbony_sv242_focuser(0, fake.slave_path());
    // The storm must reach the wire: the fake connects before it and after it.
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(15)));
    CHECK_NOTHROW(driver->set_connected(false));

    alpacacore::test::StressCallGuard guard({alpacacore::AlpacaError::NotConnected});
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) { focuser_operate(guard, d); });

    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(15)));
    REQUIRE(alpacacore::test::settle_connected(*driver, false, std::chrono::seconds(10)));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("SVBONY SV242 - destruction races an in-flight connect", "[svbony][focuser][stress]") {
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<FakeSvbonySv242>(); },
        [](FakeSvbonySv242& fake) { return create_svbony_sv242_focuser(0, fake.slave_path()); }, 25);
}

TEST_CASE("SVBONY SV242 - racing disconnect is never dropped", "[svbony][focuser][stress]") {
    FakeSvbonySv242 fake;
    auto driver = create_svbony_sv242_focuser(0, fake.slave_path());
    CHECK(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver) == false);
}
