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

// Connect/disconnect/operate concurrency stress for the conditions safety monitor (issue #101). Its
// two sources are scripted ObservingConditions devices, so connects succeed (and reconnect a dropped
// one) and the poll slot reads them through the storm, one round a second on the real task clock: the
// storm waits for no driver timer, it races the poll's start, reads and join.

#include <alpacacore/vendor/conditions/conditions_safetymonitor_driver.h>

#include <chrono>
#include <memory>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "fake_observingconditions_source.h"

using alpacacore::AlpacaDriver;
namespace cs = alpacacore::vendor::conditions;
using alpacacore::test::FakeObservingConditionsSource;

namespace {

struct Sources {
    std::shared_ptr<FakeObservingConditionsSource> weather = std::make_shared<FakeObservingConditionsSource>(0);
    std::shared_ptr<FakeObservingConditionsSource> camera = std::make_shared<FakeObservingConditionsSource>(1);
    Sources() {
        weather->set("windspeed", 2.0);
        weather->set("humidity", 70.0);
        weather->set("cloudcover", 20.0);
        camera->set("cloudcover", 10.0);
    }
    cs::ConditionsSource source() {
        return [this](int n) -> std::shared_ptr<alpacacore::ObservingConditionsDriver> {
            if (n == 0) return weather;
            if (n == 1) return camera;
            return nullptr;
        };
    }
};

cs::ConditionsSafetyConfig fast_config() {
    cs::ConditionsSafetyConfig c;
    c.weather_device = 0;
    c.cloud_device = 1;
    c.poll_interval = std::chrono::seconds(1);
    return c;
}

}  // namespace

TEST_CASE("Conditions safety monitor - concurrent connect/disconnect/operate stress",
          "[conditions][safetymonitor][stress]") {
    Sources sources;
    auto driver = cs::create_conditions_safetymonitor(0, fast_config(), sources.source());
    alpacacore::test::StressCallGuard guard({alpacacore::AlpacaError::NotConnected});
    alpacacore::test::run_lifecycle_stress(*driver, [&guard, &sources](AlpacaDriver& d) {
        auto& sm = static_cast<alpacacore::SafetyMonitorDriver&>(d);
        guard([&] { static_cast<void>(sm.get_is_safe()); });
        guard([&] { static_cast<void>(sm.get_device_state()); });
        guard([&] { static_cast<void>(sm.action("status", "")); });
        sources.camera->drop();  // the storm's next Connect of the monitor connects it again
    });
    CHECK(alpacacore::test::settle_connected(*driver, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("Conditions safety monitor - destruction races an in-flight connect", "[conditions][safetymonitor][stress]") {
    Sources sources;
    alpacacore::test::run_destruction_during_connect_stress(
        [&sources]() { return cs::create_conditions_safetymonitor(0, fast_config(), sources.source()); });
}

TEST_CASE("Conditions safety monitor - racing disconnect is never dropped", "[conditions][safetymonitor][stress]") {
    Sources sources;
    auto driver = cs::create_conditions_safetymonitor(0, fast_config(), sources.source());
    CHECK(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver) == false);
}
