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

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace alpacacore::vendor::gemini {

/**
 * @brief Connection type for the Gemini focuser.
 */
enum class ConnectionType {
    Serial   // USB serial port
};

/**
 * @brief Connection configuration for the Gemini focuser.
 */
struct ConnectionConfig {
    ConnectionType type = ConnectionType::Serial;
    std::string serial_port;                // e.g., "/dev/ttyUSB0"
    int baud_rate = 9600;
    int serial_timeout_s = 5;
};

/**
 * @brief Information about a detected serial port that may host a Gemini focuser.
 */
struct GeminiPortInfo {
    std::string port_path;      // e.g., "/dev/ttyUSB0"
    std::string device_id;      // e.g., "usb-1a86_USB_Serial-if00-port0"
    int firmware_version = 0;   // Populated after successful probe
};

/**
 * @brief Enumerate serial ports that could be Gemini/MyFocuserPro2 focusers.
 *
 * Scans /dev/serial/by-id/ for CH340/CH341 USB-serial adapters (vendor 1a86),
 * then probes each with the firmware version handshake (:03#).
 * Only ports that respond with a valid firmware version are returned.
 *
 * @return Vector of detected focuser ports
 */
std::vector<GeminiPortInfo> enumerate_gemini_ports();

/// Test seam for enumerate_gemini_ports(): @p roots is where the scan looks. A default-constructed
/// value restores the real paths.
struct GeminiFocuserScanHooks {
    catalog::AttachedDeviceRoots roots;
};
void set_gemini_focuser_scan_hooks_for_testing(GeminiFocuserScanHooks hooks);

/// The USB descriptor tokens of a Gemini focuser adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& gemini_focuser_usb_tokens();

/**
 * @brief Protocol wrapper for the Gemini Automatic Astro Focuser Pro.
 *
 * Implements the MyFocuserPro2 serial command protocol.
 * Commands are sent as ":XX#" and responses end with '#'.
 *
 * Supports USB serial connections.
 */
class GeminiProtocolWrapper {
public:
    GeminiProtocolWrapper();
    ~GeminiProtocolWrapper();

    GeminiProtocolWrapper(const GeminiProtocolWrapper&) = delete;
    GeminiProtocolWrapper& operator=(const GeminiProtocolWrapper&) = delete;

    /**
     * @brief Connect to the focuser.
     *
     * Refuses with InvalidOperation when the wrapper already holds a live
     * connection (open-astro#333): a second connect would open a second
     * descriptor and leak the first. This makes "connect on a live wrapper"
     * an error rather than a re-handshake, so a caller that wants reconnect
     * semantics has to disconnect() first.
     *
     * @param config Connection configuration
     * @return Firmware version on success
     */
    int connect(const ConnectionConfig& config);

    /**
     * @brief Disconnect from the focuser.
     */
    void disconnect();

    /**
     * @brief Check if connected.
     */
    bool is_connected() const;

    /**
     * @brief False once an exchange has seen the port gone (a hangup, or
     * EIO/ENXIO/ENODEV/EBADF on the fd: the util::SerialLink verdict, #2262); the
     * port is then already released (decision 0009 rule 2). Cleared by the next
     * connect() and by disconnect(). Lock-free.
     */
    bool link_alive() const noexcept;

    /**
     * @brief Why the link was lost ("Serial link lost (errno N)"), or empty. Kept after
     * the loss for the driver's get_link_fault() (decision 0009 rule 5); cleared by the
     * next connect() and by disconnect(). Takes only the link's small text mutex, which
     * no serial exchange holds, so it never waits on the wire.
     */
    std::string link_fault() const;

    // --- Query commands ---

    /**
     * @brief Cap the per-exchange reply timeout (seconds) for later exchanges; 0 restores
     * GeminiConfig::serial_timeout_s. The driver bounds its connect-time first poll with it (issue #2064).
     * Lock-free, safe from any thread.
     */
    void set_exchange_timeout_s(int seconds) noexcept;

    /** @brief Get current position. Command :00# → P<pos># */
    int get_position();

    /** @brief Get whether focuser is moving. Command :01# → I<0|1># */
    bool is_moving();

    /** @brief Get firmware version. Command :03# → F<ver># */
    int get_firmware_version();

    /** @brief Get temperature in Celsius. Command :06# → Z<temp># */
    double get_temperature();

    /** @brief Get maximum position. Command :08# → M<maxpos># */
    int get_max_position();

    /** @brief Get coil power state. Command :11# → O<0|1># */
    bool get_coil_power();

    /** @brief Get reverse direction state. Command :13# → R<0|1># */
    bool get_reverse_direction();

    /** @brief Get temperature compensation enabled. Command :24# → 1<0|1># */
    bool get_temp_comp_enabled();

    /** @brief Get temperature coefficient. Command :26# → B<coeff># */
    int get_temp_coefficient();

    /** @brief Get step mode. Command :29# → S<mode># */
    int get_step_mode();

    /** @brief Get motor speed (0-2). Command :43# → C<speed># */
    int get_speed();

    // --- Set commands ---

    /** @brief Move to absolute position. Command :05<pos># */
    void move_to(int position);

    /** @brief Set maximum position. Command :07<maxpos># */
    void set_max_position(int max_pos);

    /** @brief Set coil power state. Command :12<0|1># */
    void set_coil_power(bool enabled);

    /** @brief Set reverse direction. Command :14<0|1># */
    void set_reverse_direction(bool enabled);

    /** @brief Set temperature reporting to Celsius. Command :16# */
    void set_temperature_celsius();

    /** @brief Set temperature coefficient. Command :22<coeff># */
    void set_temp_coefficient(int coefficient);

    /** @brief Set temperature compensation. Command :23<0|1># */
    void set_temp_comp_enabled(bool enabled);

    /** @brief Halt focuser movement. Command :27# */
    void halt();

    /** @brief Move to home position. Command :28# */
    void goto_home();

    /** @brief Set step mode. Command :30<mode># */
    void set_step_mode(int mode);

    /** @brief Sync position. Command :31<pos># */
    void sync_position(int position);

    /** @brief Set motor speed (0-2). Command :150<speed># */
    void set_speed(int speed);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace alpacacore::vendor::gemini
