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

// [stress] coverage for the Celestron Smart DewHeater Controller 2x switch, the shape of the Celestron focuser
// cases, over fake_celestron_dew_heater.h.

#include <alpacacore/switch_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_switch_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "fake_celestron_dew_heater.h"

using alpacacore::AlpacaDriver;
using alpacacore::test::FakeCelestronDewHeater;

namespace {

void dew_heater_operate(alpacacore::test::StressCallGuard& guard, AlpacaDriver& d) {
    auto& sw = static_cast<alpacacore::SwitchDriver&>(d);
    guard([&] { static_cast<void>(sw.get_switch_value(0)); });
    guard([&] { static_cast<void>(sw.get_switch_value(1)); });
    guard([&] { static_cast<void>(sw.get_switch_value(10)); });
    guard([&] { static_cast<void>(sw.get_switch_value(11)); });
    guard([&] { sw.set_switch_value(0, 40); });
    guard([&] { sw.set_switch_value(1, 5); });
    guard([&] { sw.set_switch_value(10, 1); });
    guard([&] { sw.set_switch_value(16, 1); });
    guard([&] { sw.set_switch_value(17, 4.5); });
    guard([&] { sw.set_switch_value(16, 0); });
    guard([&] { static_cast<void>(sw.get_switch_value(16)); });
    guard([&] { static_cast<void>(sw.get_switch_value(17)); });
    guard([&] { static_cast<void>(sw.get_device_state()); });
}

}  // namespace

TEST_CASE("Celestron dew heater - concurrent connect/disconnect/operate stress",
          "[celestron][dewheater][switch][stress]") {
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_dew_heater_switch(0, fake.slave_path());

    // Prove the fake connects before storming it.
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK_NOTHROW(driver->set_connected(false));

    // A connected controller's only legitimate throw here is NotConnected from a racing disconnect. The writes
    // are in range and the fake answers every frame, so any other error would be a real regression.
    alpacacore::test::StressCallGuard guard({alpacacore::AlpacaError::NotConnected});
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) { dew_heater_operate(guard, d); });

    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(alpacacore::test::settle_connected(*driver, false, std::chrono::seconds(10)));
    CHECK(driver->get_connected() == false);

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("Celestron dew heater - getters across reconnects never serve a prior session's frame",
          "[celestron][dewheater][switch][stress]") {
    // A getter that passed its connected check can still be running while set_connected(false) then
    // set_connected(true) runs. Each session has its own ambient answer (a reading on even cycles, no sensor
    // and so a DriverException on odd ones); a getter that sees the session current before and after its call must
    // get that session's answer.
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_dew_heater_switch(0, fake.slave_path());

    std::atomic<int> epoch{-1};
    std::atomic<bool> done{false};
    std::atomic<int> stale{0};
    std::atomic<int> unexpected{0};
    std::atomic<int> served{0};
    std::mutex first_mutex;
    std::string first_unexpected;
    std::vector<std::thread> readers;
    for (int t = 0; t < 8; ++t) {
        readers.emplace_back([&, kind = t % 4] {
            auto& sw = static_cast<alpacacore::SwitchDriver&>(*driver);
            while (!done.load()) {
                const int before = epoch.load();
                try {
                    if (kind == 0) {
                        std::optional<double> ambient;
                        try {
                            ambient = sw.get_switch_value(11);
                        } catch (const alpacacore::AlpacaException& ex) {
                            if (ex.error_code() != alpacacore::AlpacaError::DriverException) throw;
                        }
                        if (before >= 0 && epoch.load() == before) {
                            ++served;
                            const bool present = before % 2 == 0;
                            if (ambient.has_value() != present || (ambient && std::fabs(*ambient - 23.123) > 1e-6)) {
                                ++stale;
                            }
                        }
                    } else if (kind == 1) {
                        static_cast<void>(sw.get_switch_value(0));
                        static_cast<void>(sw.get_switch_value(10));
                    } else if (kind == 2) {
                        static_cast<void>(sw.get_device_state());
                    } else {
                        static_cast<void>(sw.get_switch_value(1));
                    }
                } catch (const alpacacore::AlpacaException& ex) {
                    // Connected true means a frame is held, so a reader that overlaps a reconnect is answered
                    // NotConnected. Any other error is a regression.
                    if (ex.error_code() != alpacacore::AlpacaError::NotConnected) {
                        if (unexpected.fetch_add(1) == 0) {
                            std::lock_guard<std::mutex> lock(first_mutex);
                            first_unexpected = ex.what();
                        }
                    }
                }
            }
        });
    }
    for (int cycle = 0; cycle < 150; ++cycle) {
        fake.set_ambient_absent(cycle % 2 != 0);
        driver->set_connected(true);
        epoch.store(cycle);
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
        epoch.store(-1);
        driver->set_connected(false);
    }
    done.store(true);
    for (auto& reader : readers) reader.join();

    INFO(first_unexpected);
    CHECK(stale.load() == 0);
    CHECK(unexpected.load() == 0);
    CHECK(served.load() > 0);
}

TEST_CASE("Celestron dew heater - destruction races an in-flight connect", "[celestron][dewheater][switch][stress]") {
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<FakeCelestronDewHeater>(); },
        [](FakeCelestronDewHeater& fake) {
            return alpacacore::vendor::celestron::create_celestron_dew_heater_switch(0, fake.slave_path());
        },
        25);
}

TEST_CASE("Celestron dew heater - racing disconnect is never dropped", "[celestron][dewheater][switch][stress]") {
    FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    auto driver = alpacacore::vendor::celestron::create_celestron_dew_heater_switch(0, fake.slave_path());
    CHECK(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver) == false);
}
