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

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace alpacacore::vendor::ioptron {

// Distinct from the mount's ConnectionType/ConnectionConfig in
// ioptron_protocol_wrapper.h — the iEAF is USB-serial only.
struct IeafConnectionConfig {
    std::string serial_port;   // e.g., "/dev/ttyUSB0"
    int baud_rate = 115200;    // iEAF fixed rate
    int serial_timeout_s = 4;  // matches INDI iEAFFOCUS_TIMEOUT
    // User-selected model for Name/Description: "ieaf" (default) or "iafs2".
    // Identical protocol either way; the handshake accepts both model codes.
    std::string model = "ieaf";
};

/**
 * @brief Identity returned by the :DeviceInfo# handshake.
 *
 * Response is "%6d%2d%4d#": position snapshot, model code (2 = iEAF,
 * 3 = iAFS2/3; both speak the identical protocol), and a 4-digit
 * firmware/build number.
 */
struct IeafDeviceInfo {
    std::int32_t position = 0;
    std::int32_t model = 0;
    std::int32_t firmware = 0;
};

/**
 * @brief True when a :DeviceInfo# model code belongs to this driver (2 or 3).
 */
bool is_ieaf_model(std::int32_t model);

/// True when the code names another iOptron product. An unlisted code is not refused (#2204).
bool ieaf_refuses_model(std::int32_t model);

/**
 * @brief One :FI# status snapshot.
 *
 * Response is "%7d%1d%5d%1d#": absolute position, moving flag,
 * temperature (Kelvin x 100), direction flag (0 = reversed).
 */
struct IeafStatus {
    std::int32_t position = 0;
    bool moving = false;
    double temperature_c = 0.0;
    bool reversed = false;
};

/**
 * @brief Information about a detected serial port that may host an iEAF.
 */
struct IeafPortInfo {
    std::string port_path;  // e.g., "/dev/ttyUSB0"
    std::string device_id;  // by-id symlink name, empty for raw nodes
    IeafDeviceInfo info;    // populated after successful probe
};

/**
 * @brief Enumerate serial ports that could be iOptron iEAF focusers.
 *
 * Scans /dev/serial/by-id/ for USB-serial adapters, then falls back to raw
 * /dev/ttyUSB0..9 nodes, probing each candidate with the :DeviceInfo#
 * handshake. Only ports whose reply parses and whose code names no other
 * iOptron product (ieaf_refuses_model()) are returned.
 */
std::vector<IeafPortInfo> enumerate_ieaf_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The USB descriptor tokens of a iEAF/iAFS focuser adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& ieaf_usb_tokens();

/**
 * @brief The auto-detect probe of one port: :DeviceInfo# handshake under a
 *        serial-port probe claim (waits out another scan's probe of the same
 *        port). True, with @p info filled, unless ieaf_refuses_model() refuses the code.
 */
bool probe_ieaf_port(const std::string& port_path, IeafDeviceInfo& info);

/**
 * @brief Protocol wrapper for the iOptron iEAF electronic focuser.
 *
 * Serial protocol at 115200 8N1. Commands are ":XX#"; query responses end
 * with '#'. Move/abort/zero commands are blind (no reply) — completion is
 * observed by polling :FI#.
 */
class IeafProtocolWrapper {
public:
    IeafProtocolWrapper();
    ~IeafProtocolWrapper();

    IeafProtocolWrapper(const IeafProtocolWrapper&) = delete;
    IeafProtocolWrapper& operator=(const IeafProtocolWrapper&) = delete;

    /**
     * @brief Connect and handshake with :DeviceInfo#.
     * @return Device identity (model must be 2 or 3, else this throws)
     */
    IeafDeviceInfo connect(const IeafConnectionConfig& config);

    void disconnect();

    bool is_connected() const;

    /**
     * @brief False once an exchange has seen the port gone (a hangup, or
     * EIO/ENXIO/ENODEV/EBADF on a write); the port is then already released
     * (decision 0009 rule 2). Also false once the device node the link opened
     * (its canonical path: a by-id link moving is not a loss) is gone or names
     * another device, found here with no I/O (issue #3481, decision 0009 point
     * 2a); that call releases the port unless an exchange holds it, and never
     * waits for one (a later call that finds it free releases it). Cleared by
     * the next successful connect().
     */
    bool link_alive() const noexcept;

    /**
     * @brief True once a loss is latched, by an exchange or by an earlier
     * link_alive(). No node check, no lock and no port release: a driver calls
     * link_alive() before its own state lock and re-checks this under it
     * (issue #3481, lock order I/O lock before the driver's state lock).
     */
    bool link_loss_latched() const noexcept;

    /**
     * @brief Why the link was lost ("iEAF serial link lost (errno N)", or
     * "Serial link lost (device node gone)" after the node check), or empty. Kept after
     * the loss for the driver's get_link_fault() (decision 0009 rule 5); cleared by the
     * next successful connect() and by disconnect(). Takes only a small text mutex that
     * no serial exchange holds, so it never waits on the wire.
     */
    std::string link_fault() const;

    /** @brief Query status. Command :FI# → position/moving/temperature/direction. */
    IeafStatus get_status();

    /**
     * @brief Move to absolute position. Command :FM%7u# (blind; poll :FI#).
     *
     * @p before_send runs under the exchange lock right before the command goes out, with no wait after it, so what it
     * checks still holds when the focuser gets the move; when it throws nothing is sent. It must not call back into
     * this class.
     */
    void move_to(std::int32_t position, const std::function<void()>& before_send = {});

    /** @brief Abort movement. Command :FQ# (blind). */
    void halt();

    /**
     * @brief Set the current position as zero. Command :FZ# (blind). Refused with InvalidOperation while
     * :FI# reports the motor running; the :FI# check and :FZ# run in one hold of the exchange lock.
     */
    void set_zero();

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::ioptron
