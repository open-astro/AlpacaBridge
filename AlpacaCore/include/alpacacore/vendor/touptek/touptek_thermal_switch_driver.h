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

#include <alpacacore/switch_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/util/thermal_camera_choice.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::touptek {

class ToupTekSDK;  // fault-injection seam (touptek_sdk_wrapper.h, issue #104)

/**
 * @brief Create a ToupTek thermal switch device (dew heater + cooling fan).
 *
 * Exposes a cooled ToupTek camera's anti-fog dew heater (TOUPCAM_OPTION_HEAT)
 * and radiator fan (TOUPCAM_OPTION_FAN) as multi-value switch elements. Elements
 * are capability-probed per model at connect (TOUPCAM_FLAG_HEAT / _FAN) — an
 * uncooled camera with neither fails to connect with NotImplemented. The switch
 * shares the camera's Toupcam handle via the reference-counted ToupTekSDKWrapper,
 * so it can be connected alongside the camera device or on its own.
 *
 * The cooler itself is intentionally NOT a switch element — it lives on the
 * Camera interface (CoolerOn / SetCCDTemperature / CoolerPower), matching ASCOM
 * and the Player One thermal switch.
 *
 * @param device_number Alpaca device number
 * @param camera_index ToupTek SDK camera index (0-based, enumeration order), or
 *        util::kAutoThermalCamera for the one attached camera with a heater or fan
 */
std::unique_ptr<SwitchDriver> create_touptek_thermal_switch(int device_number, int camera_index);

// Test seam: identical driver wired to an injected SDK implementation and task clock (decision 0005). `sdk` and
// `clock` must outlive the driver.
std::unique_ptr<SwitchDriver> create_touptek_thermal_switch(int device_number, int camera_index, ToupTekSDK& sdk,
                                                            util::TaskClock& clock = util::default_task_clock());

/// The camera a thermal switch's config entry means (issue #4124).
struct ToupThermalBinding {
    int camera_index{0};  // as above; used while no serial is known
    std::string serial;   // the one camera to open, wherever it is listed; empty until learned
    /// Called after a connect by a pinned index (never Auto), with no state or I/O lock held, to store the serial.
    std::function<void(const std::string& serial)> on_serial_learned;
};
std::unique_ptr<SwitchDriver> create_touptek_thermal_switch(int device_number, ToupThermalBinding binding,
                                                            ToupTekSDK& sdk,
                                                            util::TaskClock& clock = util::default_task_clock());

/// Test seam (#3253): reads and clears the switch's loss stamp (decision 0009 rule 3); a driver that is not a ToupTek
/// thermal switch is a bad_cast.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SwitchDriver& driver);

/// Test seams of the ToupTek thermal switch (issue #3888). Empty in production.
struct ToupTekThermalSwitchSeams {
    /// In a switch write after the element and value are resolved and before the I/O lock, with no driver lock held,
    /// so a case can reconnect the switch there (#3502).
    util::TestHook<void()> write_gap;
    /// In a status read whose refill failed, before the staleness check, with no driver lock held, so a case can
    /// reconnect there (#3253).
    util::TestHook<void()> read_gap;
    /// In a write after its connected/handle check and before the element check, with only the I/O lock held, so a
    /// case can land a Disconnect in that gap.
    util::TestHook<void()> after_connected_check;
};

/// The seams of a switch from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
ToupTekThermalSwitchSeams& seams_for_testing(SwitchDriver& driver);

/**
 * @brief Every attached ToupTek camera for a thermal switch's camera picker:
 * enumeration index, display name, and whether its flags show a dew heater or
 * fan. Reads the enumeration only (no camera is opened), so no serial.
 */
std::vector<util::ThermalCameraCandidate> list_touptek_thermal_cameras();
std::vector<util::ThermalCameraCandidate> list_touptek_thermal_cameras(ToupTekSDK& sdk);

}  // namespace alpacacore::vendor::touptek
