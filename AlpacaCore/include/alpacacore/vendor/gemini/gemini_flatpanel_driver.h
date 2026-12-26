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

#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace alpacacore::vendor::gemini {

/**
 * @brief Create a Gemini Astro Flat Panel Cover Lite (V2, USB) CoverCalibrator driver.
 *
 * This is a light-only flat panel (no motorized cover) -- CoverState always
 * reports NotPresent and OpenCover/CloseCover/HaltCover throw NotImplemented
 * per the ASCOM contract for a calibrator-only device.
 *
 * @param device_number Alpaca device number
 * @param serial_port Serial port path (e.g., "/dev/ttyUSB0")
 * @param baud_rate Serial baud rate (default 9600)
 * @return Unique pointer to CoverCalibrator driver
 */
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel(int device_number, const std::string& serial_port,
                                                               int baud_rate = 9600);

/**
 * @brief Create a Gemini Flat Panel driver by auto-detecting the serial port.
 *
 * Scans Espressif native USB-serial/JTAG devices (the panel's actual tested
 * controller) plus CH340/CH341/generic USB-serial adapters (in case a
 * different panel revision uses an external USB-serial chip instead), and
 * probes each candidate with the identity handshake. panel_index selects
 * which detected panel to use (0-based).
 *
 * @param device_number Alpaca device number
 * @param panel_index 0-based index into the list of detected panels
 * @return Unique pointer to CoverCalibrator driver
 */
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel_by_index(int device_number, int panel_index = 0);

/**
 * @brief Create a Gemini Astro Automatic FlatPanel v2 (Rev2, USB) CoverCalibrator driver.
 *
 * Unlike the Cover Lite, this model has a motorized cover: CoverState
 * reports Open/Closed/Moving/Error from live hardware status rather than
 * always NotPresent, and OpenCover/CloseCover are functional. Rev2 has no stop
 * command, so HaltCover throws MethodNotImplemented (decision 0030).
 *
 * @param device_number Alpaca device number
 * @param serial_port Serial port path (e.g., "/dev/ttyUSB0")
 * @param baud_rate Serial baud rate (default 9600)
 * @return Unique pointer to CoverCalibrator driver
 */
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel_v2(int device_number, const std::string& serial_port,
                                                                  int baud_rate = 9600);

/**
 * @brief Create a Gemini Astro Automatic FlatPanel v2 driver by auto-detecting the serial port.
 *
 * Shares port enumeration with the Cover Lite (enumerate_gemini_flatpanel_ports()
 * is model-agnostic -- both models answer the same >H# handshake family).
 * panel_index selects which detected panel to use (0-based).
 *
 * @param device_number Alpaca device number
 * @param panel_index 0-based index into the list of detected panels
 * @return Unique pointer to CoverCalibrator driver
 */
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel_v2_by_index(int device_number, int panel_index = 0);

/**
 * @brief Create a Gemini Motorized Flat Panel V3 (INDI "Pro" revision, USB) CoverCalibrator driver.
 *
 * Same motorized-cover behavior as the v2 driver (shared driver class), but
 * the Pro firmware identifies as "*HGeminiFlatPanelPro#", uses a different
 * >S# status layout and acks open/close with a bare "*O"/"*C" prefix. Confirmed
 * on hardware (firmware 107). Like Rev2, there is no wire-level abort: INDI's
 * AbortCap() for Pro merely returns success, so HaltCover throws as on the v2.
 *
 * @param device_number Alpaca device number
 * @param serial_port Serial port path (e.g., "/dev/ttyUSB0")
 * @param baud_rate Serial baud rate (default 9600)
 * @return Unique pointer to CoverCalibrator driver
 */
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel_pro(int device_number, const std::string& serial_port,
                                                                   int baud_rate = 9600);

/**
 * @brief Create a Gemini Motorized Flat Panel V3 (Pro) driver by auto-detecting the serial port.
 *
 * Shares port enumeration with the other Gemini flat panels.
 *
 * @param device_number Alpaca device number
 * @param panel_index 0-based index into the list of detected panels
 * @return Unique pointer to CoverCalibrator driver
 */
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel_pro_by_index(int device_number, int panel_index = 0);

/// The Rev2 and Pro drivers with the clock their idle CoverState cache and
/// calibrator-idle wait read (tests pass a FakeTaskClock).
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel_v2(int device_number, const std::string& serial_port,
                                                                  int baud_rate, util::TaskClock& clock);
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel_pro(int device_number, const std::string& serial_port,
                                                                   int baud_rate, util::TaskClock& clock);

/// The Cover Lite driver with the clock its loss stamp reads (tests pass a FakeTaskClock).
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel(int device_number, const std::string& serial_port,
                                                               int baud_rate, util::TaskClock& clock);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the Gemini flat panel factories (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CoverCalibratorDriver& driver);

/// Test seams of the Cover Lite driver (issue #3888).
struct GeminiFlatPanelLiteSeams {
    /// The thread a connect or disconnect task runs on. A spawn that holds the task before it runs lets a case queue a
    /// Disconnect against a Connect still in flight. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
};

/// Test seams of the Rev2 and Pro driver (issue #3888): each field is one hook point or one thread factory. Empty in
/// production.
struct GeminiFlatPanelMotorizedSeams {
    /// In a CalibratorOn/Off that takes the background path, on the calling thread after its command is queued and
    /// before the slot start, holding only that call's calibrator task lock (a running drain takes neither it nor the
    /// slot's own mutex there).
    util::TestHook<void()> calibrator_queued;
    /// The thread a connect or disconnect task runs on. A spawn that holds the task before it runs lets a case queue a
    /// Disconnect against a Connect still in flight. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
    /// In OpenCover and CloseCover, after the connection check and before the cover body starts; no lock held. A
    /// Disconnect made here overtakes the command.
    util::TestHook<void()> cover_checked;
    /// The cover body's slot, so a case can make a start refuse its thread as the OS would. Set it while no cover move
    /// is running.
    util::TestSpawn cover_spawn;
    /// The calibrator drain's slot. Set it while no calibrator command is running.
    util::TestSpawn calibrator_spawn;
    /// In a CoverState or CoverMoving read that found no move under way, before it takes the status read lock; no lock
    /// held.
    util::TestHook<void()> cover_read_started;
    /// In a CalibratorState or CalibratorChanging read, after the connection check and before the read of the pending
    /// count; no lock held. A link that ends here keeps no body failure (body_failure), so the read must check the
    /// connection again before it answers from the state it read (#4098).
    util::TestHook<void()> calibrator_read_started;
    /// In the same read once it holds the status read lock and is about to ask the panel, unless the cached reading is
    /// fresh. Only that lock is held.
    util::TestHook<void()> cover_read_claimed;
};

/// The seams of a Cover Lite driver, or of a Rev2 or Pro driver, from the factories above, valid for its lifetime. Two
/// names, because both take the same interface. Each throws std::bad_cast on any other driver, the other Gemini panel
/// included.
GeminiFlatPanelLiteSeams& flatpanel_lite_seams_for_testing(CoverCalibratorDriver& driver);
GeminiFlatPanelMotorizedSeams& flatpanel_motorized_seams_for_testing(CoverCalibratorDriver& driver);

}  // namespace alpacacore::vendor::gemini
