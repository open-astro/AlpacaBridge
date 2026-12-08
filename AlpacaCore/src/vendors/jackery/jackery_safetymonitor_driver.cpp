// STUB: replaced by drivers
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

// The Jackery Explorer SafetyMonitor driver (jackery_safetymonitor_driver.h).
//
// Foundation stub: the factories check the configuration, then throw DriverException "not implemented"; the test
// seams do nothing.

#include <alpacacore/vendor/jackery/jackery_safetymonitor_driver.h>

#include <utility>

namespace alpacacore::vendor::jackery {

std::unique_ptr<SafetyMonitorDriver> create_jackery_safetymonitor(int device_number, const JackeryConfig& config) {
    return create_jackery_safetymonitor(
        device_number, config, [] { return make_bluez_jackery_ble(); }, util::default_task_clock());
}

std::unique_ptr<SafetyMonitorDriver> create_jackery_safetymonitor(int, const JackeryConfig& config, JackeryBleFactory,
                                                                  util::TaskClock&, JackeryLinkTiming) {
    if (const auto refusal = jackery_config_refusal(config)) throw AlpacaException(*refusal, AlpacaError::InvalidValue);
    throw AlpacaException("Jackery SafetyMonitor driver not implemented", AlpacaError::DriverException);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SafetyMonitorDriver&) {
    return std::nullopt;
}

void set_poll_paused_for_testing(SafetyMonitorDriver&, bool) {}

}  // namespace alpacacore::vendor::jackery
