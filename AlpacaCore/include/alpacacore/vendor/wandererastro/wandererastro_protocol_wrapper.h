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
#include <cstdint>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::wandererastro {

/**
 * @brief Connection type for the WandererCover.
 *
 * The WandererCover V4 family is USB-serial only (CH340 adapter); there is no
 * network/Wi-Fi transport. The enum is kept as a single-value type to mirror
 * the other serial protocol wrappers in this project.
 */
enum class ConnectionType : std::uint8_t {
    Serial  // USB serial port
};

/**
 * @brief Latest decoded status frame streamed by the WandererCover.
 *
 * The device continuously transmits a single '\n'-terminated, 'A'-delimited
 * status line (~1 Hz):
 *   <model>A<firmware>A<closePos>A<openPos>A<curPos>A<voltage>A<brightness>A<dewHeater>A<asiair>
 * The protocol wrapper's background reader thread keeps the most recent frame.
 */
struct WandererStatus {
    bool valid = false;             // true once at least one valid frame parsed
    std::string model;              // device identifier, e.g. "WandererCoverV4Pro"
    int firmware_version = 0;       // YYYYMMDD
    double close_position = 0.0;    // configured closed angle (degrees)
    double open_position = 0.0;     // configured open angle (degrees)
    double current_position = 0.0;  // current cover angle (degrees)
    double voltage = 0.0;           // input voltage (V)
    int brightness = 0;             // flat panel PWM (0-255)
    bool has_brightness = false;    // the frame carried the brightness field
    int dew_heater = 0;             // dew heater power (0/50/100/150)
    bool asiair_control = false;    // ASIAIR control enabled flag

    // Set by the protocol wrapper as a frame lands, counted from 1 at each connect. A client that waits for the
    // cover to arrive compares closed_frame or open_frame with the frame its command went out at.
    std::uint64_t frame = 0;         // this frame's number
    std::uint64_t closed_frame = 0;  // the last frame that found the cover at its closed angle; 0 for none
    std::uint64_t open_frame = 0;    // the last frame that found the cover at its open angle; 0 for none
};

/// How far from a configured end the cover still counts as there. The cover reports no "motion complete" signal; the
/// INDI driver uses the same tolerance.
inline constexpr double kCoverEndToleranceDeg = 10.0;

/// True when @p s shows the cover at its closed angle.
inline bool cover_at_closed_end(const WandererStatus& s) {
    return std::fabs(s.current_position - s.close_position) <= kCoverEndToleranceDeg;
}

/// True when @p s shows the cover at its open angle.
inline bool cover_at_open_end(const WandererStatus& s) {
    return std::fabs(s.current_position - s.open_position) <= kCoverEndToleranceDeg;
}

/**
 * @brief Connection configuration for the WandererCover.
 */
struct ConnectionConfig {
    ConnectionType type = ConnectionType::Serial;
    std::string serial_port;  // e.g., "/dev/ttyUSB0"
    int baud_rate = 19200;    // WandererCover V4 fixed protocol baud
    int serial_timeout_s = 3;
    // The frame the auto-detect scan read on serial_port, and when: it seeds the Connect while it is fresh
    // (detail::kScanFrameMaxAge), so the Connect does not wait for a second frame. Empty on a fixed port.
    std::optional<WandererStatus> scan_frame;
    std::chrono::steady_clock::time_point scan_frame_at{};
};

/**
 * @brief Information about a detected serial port that may host a WandererCover.
 */
struct WandererPortInfo {
    std::string port_path;     // e.g., "/dev/ttyUSB0"
    std::string device_id;     // e.g., "usb-1a86_USB_Serial-if00-port0"
    std::string model;         // e.g., "WandererCoverV4Pro"
    int firmware_version = 0;  // YYYYMMDD, populated after a successful probe
    // The frame the probe identified the port by, and when it was read; empty for a port the scan listed
    // without probing (one a sibling driver holds).
    std::optional<WandererStatus> scan_frame;
    std::chrono::steady_clock::time_point scan_frame_at{};
};

/**
 * @brief Enumerate serial ports that could be a WandererCover V4.
 *
 * Scans /dev/serial/by-id/ for CH340/CH341 USB-serial adapters (vendor 1a86),
 * then listens on each for the continuously-streamed status frame, accepting a
 * port whose status line reports a "WandererCover" model.
 * Also checks matching raw ttyUSB and ttyACM nodes.
 *
 * @return Vector of detected WandererCover ports
 */
std::vector<WandererPortInfo> enumerate_wanderer_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The USB descriptor tokens of a WandererCover adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& wanderer_cover_usb_tokens();

/**
 * @brief Protocol wrapper for the WandererCover V4 (Pro / EC / EC-IR).
 *
 * Isolates all serial I/O from the Alpaca driver. The device streams status
 * continuously and accepts fire-and-forget ASCII numeric commands terminated
 * with '\n'. A background reader thread keeps the most recent status frame so
 * property reads never block on the serial port.
 */
class WandererProtocolWrapper {
public:
    /// Link-health timing (issue #730) reads @p clock; tests pass a FakeTaskClock.
    /// Read timeouts and the connect wait stay on steady_clock.
    explicit WandererProtocolWrapper(util::TaskClock& clock = util::default_task_clock());
    ~WandererProtocolWrapper();

    WandererProtocolWrapper(const WandererProtocolWrapper&) = delete;
    WandererProtocolWrapper& operator=(const WandererProtocolWrapper&) = delete;

    /**
     * @brief Connect to the cover and wait for the first valid status frame.
     * @param config Connection configuration
     * @return The detected model identifier (e.g. "WandererCoverV4Pro")
     */
    std::string connect(const ConnectionConfig& config);

    /**
     * @brief Disconnect: stop the reader thread and close the serial port.
     */
    void disconnect();

    /**
     * @brief Check if connected.
     */
    bool is_connected() const;

    /**
     * @brief Get the most recent decoded status frame.
     *
     * `valid` is cleared while the link is faulted (see link_fault()), so
     * the driver's CoverState derivation reads Unknown instead of the last
     * position the cover reported before the link died.
     */
    WandererStatus get_status() const;

    /**
     * @brief Why the serial link is faulted or lost, if it is.
     *
     * The cover streams its status line unprompted (~1 Hz), so silence is
     * the fault signal: after 10 s without a frame (issue #237 -- USB
     * re-enumeration, unplugged cable, port stolen) the link is latched
     * faulted, the cache is invalidated and this returns the reason. Clears
     * on its own when frames resume. Once the link is lost (link_alive()
     * false) this returns the loss reason and keeps it until the next
     * connect() or disconnect() (decision 0009 point 5).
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
     * Captured once from the first valid status frame and cleared on disconnect,
     * so the caller gets a cached value without re-reading or re-formatting the
     * status stream on every poll. Returns std::nullopt before the first frame or
     * after disconnect.
     */
    std::optional<std::string> get_firmware_date() const;

    // --- Commands (fire-and-forget; the device streams status, not replies) ---

    /** @brief Open the cover. Command "1001". */
    void open_cover();

    /** @brief Close the cover. Command "1000". */
    void close_cover();

    /**
     * @brief Set flat panel brightness (0-255).
     *
     * A brightness of 0 turns the panel off (command "9999"); 1-255 sends the
     * raw PWM level.
     */
    void set_brightness(int brightness);

    /** @brief Turn the flat panel off. Command "9999". */
    void turn_off_light();

    /// Test seam: @p hook runs with each byte read, on the handshake's thread and then on the reader thread, before the
    /// link checks and the cache, with no lock held, so a test can latch a loss in that window. Set it before
    /// connect(); null clears it.
    void set_byte_hook_for_testing(std::function<void(char)> hook);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::wandererastro
