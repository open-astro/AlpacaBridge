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

#pragma once

// The Jackery Explorer power gauges as a read-only Switch (decision 0028): battery %, input and output watts, battery
// temperature and the hours to empty and to full, read over the power station's Bluetooth LE session (JackeryLink,
// shared with the unit's SafetyMonitor). No class here: the driver lives in jackery_switch_driver.cpp.

#include <alpacacore/switch_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/jackery/jackery_ble.h>
#include <alpacacore/vendor/jackery/jackery_config.h>
#include <alpacacore/vendor/jackery/jackery_protocol_wrapper.h>

#include <memory>
#include <optional>

namespace alpacacore::vendor::jackery {

/// Production: BlueZ through make_bluez_jackery_ble() and the real task clock. Throws AlpacaException(InvalidValue)
/// with jackery_config_refusal()'s text (the thresholds are checked too, though the Switch does not use them);
/// touches no bus.
std::unique_ptr<SwitchDriver> create_jackery_switch(int device_number, const JackeryConfig& config);

/// As above over `make_ble` and `clock` (test seams, decisions 0015 and 0005). The clock must outlive the driver.
std::unique_ptr<SwitchDriver> create_jackery_switch(int device_number, const JackeryConfig& config,
                                                    JackeryBleFactory make_ble, util::TaskClock& clock,
                                                    JackeryLinkTiming timing = {});

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when none was stamped. `driver` must
/// come from the factories above (std::bad_cast otherwise).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SwitchDriver& driver);

/// Test seam: while paused the poll keeps its period and samples nothing, so the frame ages without a failed poll
/// (the contract sweep's stale-frame case). `driver` must come from the factories above (std::bad_cast otherwise).
void set_poll_paused_for_testing(SwitchDriver& driver, bool paused);

/// Test seams of the Jackery switch (issue #3888).
struct JackerySwitchSeams {
    /// The thread a connect or disconnect task runs on. A spawn that holds the task before it runs lets a case queue a
    /// Disconnect against a Connect still in flight. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
JackerySwitchSeams& seams_for_testing(SwitchDriver& driver);

}  // namespace alpacacore::vendor::jackery
