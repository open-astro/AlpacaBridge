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

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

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
 * always NotPresent, and OpenCover/CloseCover are functional. HaltCover has
 * no native hardware equivalent on Rev2 (only the separate "Pro" hardware
 * revision supports abort) -- see the driver's HaltCover doc comment for how
 * it's handled instead of throwing.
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
 * AbortCap() for Pro merely returns success, so HaltCover keeps the v2
 * "stop reporting movement" behavior.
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

/// Test seam: the Rev2/Pro drivers built from now on start their cover and calibrator bodies through @p spawn
/// (@p slot is "cover" or "calibrator"), so a case can make a start refuse its thread as the OS would. An empty
/// function restores std::thread.
void set_gemini_flatpanel_slot_spawn_for_testing(
    std::function<std::thread(std::string_view slot, std::function<void()> body)> spawn);

/// Test seam: @p hook runs in a Rev2/Pro CalibratorOn/Off that takes the background path, after its command is
/// queued and before the slot start, holding only that call's calibrator task lock (a running drain takes neither
/// it nor the slot's own mutex there). An empty function removes it.
void set_gemini_flatpanel_calibrator_queued_hook_for_testing(std::function<void()> hook);

/// The Cover Lite driver with the clock its loss stamp reads (tests pass a FakeTaskClock).
std::unique_ptr<CoverCalibratorDriver> create_gemini_flatpanel(int device_number, const std::string& serial_port,
                                                               int baud_rate, util::TaskClock& clock);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the Gemini flat panel factories (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CoverCalibratorDriver& driver);

/// Test seam: the thread the connection task runs on (AsyncConnectable::set_connection_spawn_for_testing). A spawn
/// that holds the task before it runs lets a case queue a Disconnect against a Connect still in flight. Set it before
/// the first connect or disconnect. `driver` must come from the factories above (std::bad_cast otherwise).
void set_connection_spawn_for_testing(CoverCalibratorDriver& driver,
                                      std::function<std::thread(std::function<void()>)> spawn);

}  // namespace alpacacore::vendor::gemini
