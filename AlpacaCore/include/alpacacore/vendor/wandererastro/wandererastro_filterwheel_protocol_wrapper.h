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

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/task_clock.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::wandererastro {

/// Slot count for the entire Wanderer filter wheel lineup (SFW50 / SFW50S /
/// SFW36S all report as 8-slot WSFW508 / WSFW368 devices).
inline constexpr int kFilterWheelSlotCount = 8;

/// Minimum firmware (YYYYMMDD) the streamed-status protocol implemented here
/// requires (older firmware predates the status stream; update via the vendor's
/// WandererEmpire application).
inline constexpr int kFilterWheelMinFirmware = 20260124;

/**
 * @brief Latest decoded status streamed by the Wanderer filter wheel.
 *
 * The device continuously transmits an 'A'-delimited status frame:
 *   <model>A<firmware>A<position>A<letters>A<8 per-filter fields>A<deviceID>A
 * where <model> is WSFW508 or WSFW368, <position> is the current slot (1-8)
 * and <letters> holds the on-device single-letter slot names. Line terminators
 * may be omitted while the wheel is moving, so the wrapper's background reader
 * parses the 'A'-delimited token stream anchored on the model token rather
 * than reading line-by-line.
 */
struct FilterWheelStatus {
    bool valid = false;        // true once model + firmware + position parsed
    std::string model;         // status model token, e.g. "WSFW368"
    int firmware_version = 0;  // YYYYMMDD
    int position = 0;          // current slot, 1-based (1-8)
    std::string letters;       // on-device single-letter slot names (best effort)
    int device_id = 0;         // on-device ID (0-10, best effort)
    // The frame began after the last move command. The wheel sends nothing while it moves, so until then `position` is
    // the slot the wheel left, not where it is (issue #3912).
    bool since_move = true;
};

/**
 * @brief Connection configuration for the Wanderer filter wheels.
 *
 * The wheels are USB-serial only (CH340 adapter, fixed 19200 8N1). 12 V DC
 * power is separate from USB: the serial link and status stream work with DC
 * absent, but moves do nothing.
 */
struct FilterWheelConnectionConfig {
    std::string serial_port;  // e.g., "/dev/ttyUSB0"; empty + auto_detect_index>=0 => enumerate at connect
    int baud_rate = 19200;    // Wanderer filter wheel fixed protocol baud
    int serial_timeout_s = 5;
    int auto_detect_index = -1;  // >=0: enumerate ports at connect time and use this 0-based match
    // The frame the auto-detect scan read on serial_port, and when: it seeds the Connect while it is fresh
    // (detail::kScanFrameMaxAge), so the Connect does not wait for a second frame. Empty on a fixed port.
    std::optional<FilterWheelStatus> scan_frame;
    std::chrono::steady_clock::time_point scan_frame_at{};
};

/**
 * @brief Information about a detected serial port that may host a Wanderer filter wheel.
 */
struct FilterWheelPortInfo {
    std::string port_path;     // e.g., "/dev/ttyUSB0"
    std::string device_id;     // e.g., "usb-1a86_USB_Serial-if00-port0"
    std::string model;         // status model token, e.g. "WSFW368"
    int firmware_version = 0;  // YYYYMMDD, populated after a successful probe
    // The frame the probe identified the port by, and when it was read; empty for a port the scan listed
    // without probing (one a sibling driver holds).
    std::optional<FilterWheelStatus> scan_frame;
    std::chrono::steady_clock::time_point scan_frame_at{};
};

/**
 * @brief Enumerate serial ports that could be a Wanderer filter wheel.
 *
 * Scans /dev/serial/by-id/ for CH340/CH341 USB-serial adapters (vendor 1a86),
 * then listens passively on each for the continuously-streamed status frame,
 * accepting a port whose model token starts with "WSFW". Falls back to
 * /dev/ttyUSB0..9 if /dev/serial/by-id is absent.
 *
 * @return Vector of detected Wanderer filter wheel ports
 *
 * @param max_results Stop once this many entries are listed (a Connect for match n passes n + 1): a port
 *        probed after the match only delays the Connect, and ages the frame it seeds the Connect with.
 */
std::vector<FilterWheelPortInfo> enumerate_wanderer_filterwheel_ports(
    std::size_t max_results = std::numeric_limits<std::size_t>::max());

/// Test seam for enumerate_wanderer_filterwheel_ports(): @p roots is where the scan looks. A default-constructed
/// value restores the real paths.
void set_wanderer_filterwheel_scan_roots_for_testing(catalog::AttachedDeviceRoots roots);

/// The USB descriptor tokens of a Wanderer filter wheel adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& wanderer_filterwheel_usb_tokens();

/**
 * @brief Protocol wrapper for the Wanderer filter wheels (SFW50 / SFW50S / SFW36S).
 *
 * Isolates all serial I/O from the Alpaca driver. The device streams status
 * continuously and accepts fire-and-forget ASCII numeric commands terminated
 * with '\r':
 *   - move to slot N (1-8): "200N" (2000 + N)
 *   - automatic calibration: "1500002" (sent at connect, per the vendor's
 *     INDI reference driver)
 * A background reader thread keeps the most recent status frame so property
 * reads never block on the serial port; move completion is detected by the
 * caller polling get_status() until a frame begun after the command reports
 * the target.
 */
class WandererFilterWheelProtocolWrapper {
public:
    /// Link-health timing (issue #730) reads @p clock; tests pass a FakeTaskClock.
    /// Read timeouts and the connect wait stay on steady_clock.
    explicit WandererFilterWheelProtocolWrapper(util::TaskClock& clock = util::default_task_clock());
    ~WandererFilterWheelProtocolWrapper();

    WandererFilterWheelProtocolWrapper(const WandererFilterWheelProtocolWrapper&) = delete;
    WandererFilterWheelProtocolWrapper& operator=(const WandererFilterWheelProtocolWrapper&) = delete;

    /**
     * @brief Connect, wait for the first identifying status frame, and enforce
     * the minimum firmware. The caller decides whether to calibrate() after
     * a successful connect (the vendor's INDI reference does).
     * @param config Connection configuration
     * @return The detected model token (e.g. "WSFW368")
     */
    std::string connect(const FilterWheelConnectionConfig& config);

    /**
     * @brief Disconnect: stop the reader thread and close the serial port.
     */
    void disconnect();

    /** @brief Check if connected. */
    bool is_connected() const;

    /** @brief Get the most recent decoded status frame (never blocks on serial I/O). */
    FilterWheelStatus get_status() const;

    /**
     * @brief Why the serial link is faulted or lost, if it is.
     *
     * The wheel streams its status frame unprompted, so silence is the
     * fault signal: after 10 s without a frame (issue #237 -- USB
     * re-enumeration, unplugged cable, port stolen), or 30 s while a
     * commanded move has not reported its slot (the wheel sends nothing
     * while it moves, up to 19.1 s on the first move after a connect;
     * #2145), the link is latched
     * faulted, the cache is invalidated (`valid` cleared) and this returns
     * the reason; the driver turns that into a DriverException on Position
     * reads and moves rather than reporting a slot the wheel may no longer
     * be at. Clears on its own when frames resume. Once the link is lost
     * (link_alive() false) this returns the loss reason and keeps it until
     * the next connect() or disconnect() (decision 0009 point 5).
     */
    std::optional<std::string> link_fault() const;

    /**
     * @brief False once the link is lost (decision 0009, issue #1988).
     *
     * A hangup (EIO, ENXIO or ENODEV on a read or a write) loses the link at
     * once, and so does a silence fault that has stood for
     * util::kLinkStalenessBound. The wrapper then clears its cached status
     * and firmware date, releases the port and stops reading. Lock-free.
     * Cleared by the next connect() or disconnect().
     */
    bool link_alive() const;

    /// Reads and clears the loss stamp (decision 0009 rule 3): when the link was lost, on the task clock; nullopt when
    /// none was stamped. A Disconnect keeps it; the next connect() clears it.
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at();

    /**
     * @brief Get the device firmware date (YYYY-MM-DD), if known.
     *
     * Captured once from the first valid status frame and cleared on
     * disconnect. Returns std::nullopt before the first frame or after
     * disconnect.
     */
    std::optional<std::string> get_firmware_date() const;

    /**
     * @brief Move to a filter slot (fire-and-forget on the wire).
     * @param slot Target slot, 1-based (1-8)
     */
    void select_filter(int slot);

    /**
     * @brief Drop the longer move silence limit for a move the driver has given up on (issue #3469).
     *
     * The wheel keeps streaming its old slot when its 12 V is off, so the move never reports its slot; once the
     * driver fails it, silence is held to the idle limit again. Logically const: it only ends a pending allowance.
     * The driver calls it with its state_mutex_ held, so it must stay I/O-free: it takes only the session's leaf
     * state lock and sends nothing.
     */
    void end_pending_move() const;

    /**
     * @brief Send the automatic calibration command ("1500002"). The wheel
     * homes itself; progress is visible via the streamed position.
     */
    void calibrate();

    /// Test seam: @p hook runs with each byte read, on the handshake's thread and then on the reader thread, before the
    /// link checks and the cache, with no lock held, so a test can latch a loss in that window. Set it before
    /// connect(); null clears it.
    void set_byte_hook_for_testing(std::function<void(char)> hook);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::wandererastro
