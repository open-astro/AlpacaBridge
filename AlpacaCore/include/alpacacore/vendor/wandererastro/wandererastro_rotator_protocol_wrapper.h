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
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::wandererastro {

/// Steps per degree for the WandererRotator Mini (V1/V2) worm drive.
inline constexpr int kRotatorMiniStepsPerDegree = 1142;

/// Steps per degree for the WandererRotator Lite V2, from INDI's wanderer_rotator_lite_v2.cpp; a quarter turn on a unit
/// agreed.
inline constexpr int kRotatorLiteV2StepsPerDegree = 1199;

/// Below kRotatorLimitFirmware, every move ends within this many degrees of the unit's zero, either way, so the cables
/// never twist by more (issue #3912). A full turn in all, so every angle can be reached, plus 5 degrees at each end, so
/// small corrections about 180 degrees do not turn the camera all the way round each time.
inline constexpr double kRotatorMiniTravelDegrees = 185.0;

/// Minimum firmware (YYYYMMDD) the rotator protocol implemented here requires, the same for the Mini and the Lite V2.
inline constexpr int kRotatorMiniMinFirmware = 20240226;

/// Newest firmware (YYYYMMDD) INDI knows of; older firmware still works and only draws a warning.
inline constexpr int kRotatorMiniLatestFirmware = 20261025;

/// From this firmware (YYYYMMDD) on the unit itself answers LIMIT to a move that would end below 0 or above 360 degrees
/// of its zero (measured on a Lite V2).
inline constexpr int kRotatorLimitFirmware = 20261025;

/// The unit's own angles a move may end at, in degrees.
struct RotatorTravel {
    double min;
    double max;
};

/// The travel for a unit's firmware: 0..360 where the unit enforces it, else kRotatorMiniTravelDegrees either way.
constexpr RotatorTravel rotator_travel(int firmware) {
    return firmware >= kRotatorLimitFirmware ? RotatorTravel{0.0, 360.0}
                                             : RotatorTravel{-kRotatorMiniTravelDegrees, kRotatorMiniTravelDegrees};
}

/// A rotator version whose step scale is known, so the driver may move it.
struct RotatorModel {
    const char* token;        // what the handshake's model field starts with
    const char* name;         // the Alpaca Name
    const char* description;  // the Alpaca Description
    int steps_per_degree;
};

/// The WandererRotator Mini (V1/V2): what the driver reports before its first connect.
inline constexpr RotatorModel kRotatorMini{"WandererRotatorMini", "WandererAstro WandererRotator Mini",
                                           "WandererAstro WandererRotator Mini Rotator Driver",
                                           kRotatorMiniStepsPerDegree};

inline constexpr RotatorModel kRotatorLiteV2{"WandererRotatorLiteV2", "WandererAstro WandererRotator Lite V2",
                                             "WandererAstro WandererRotator Lite V2 Rotator Driver",
                                             kRotatorLiteV2StepsPerDegree};

/// The known version a handshake token names, or nullptr. The first Lite ("WandererRotatorLite") and the Pro are not
/// known here: their scales differ.
const RotatorModel* find_rotator_model(const std::string& token);

/**
 * @brief Connection configuration for a WandererRotator.
 *
 * The rotator is USB-serial only (CH340 adapter, fixed 19200 8N1); DC power
 * is separate and the serial link stays up even when motor power is absent.
 */
struct RotatorConnectionConfig {
    std::string serial_port;  // e.g., "/dev/ttyUSB0"
    int baud_rate = 19200;    // WandererRotator fixed protocol baud
    int serial_timeout_s = 3;
};

/**
 * @brief Information about a detected serial port that may host a WandererRotator.
 */
struct RotatorPortInfo {
    std::string port_path;     // e.g., "/dev/ttyUSB0"
    std::string device_id;     // e.g., "usb-1a86_USB_Serial-if00-port0"
    std::string model;         // handshake token, e.g. "WandererRotatorMini"
    int firmware_version = 0;  // YYYYMMDD, populated after a successful probe
};

/**
 * @brief Latest known rotator state.
 *
 * Unlike the WandererCover, the rotator is request/response: it answers the
 * handshake command and then reports its mechanical angle only when a move
 * completes (or is halted). During motion the wrapper extrapolates the angle
 * from the commanded rate (~1 degree / 240 ms, matching the INDI reference),
 * so position reads never block on serial I/O.
 */
struct RotatorState {
    bool valid = false;        // true once the handshake has been parsed
    std::string model;         // handshake token, e.g. "WandererRotatorMini"
    int firmware_version = 0;  // YYYYMMDD
    // Degrees from the unit's zero (device-reported or extrapolated), signed and adding up over every turn: how far
    // the cables are twisted, not an angle in 0-360.
    double mechanical_angle = 0.0;
    double backlash = 0.0;  // on-device backlash compensation (degrees, 0-3)
    bool reverse = false;   // the unit's own reverse flag, read at connect and never written
    bool moving = false;    // a move is in flight
    // The last move's completion report never arrived inside the budget (the
    // classic cause is missing DC power). mechanical_angle then stays at the
    // move start. Cleared by the next move, Halt, Sync or reconnect.
    bool completion_missing = false;
    // The firmware refused the last move (NP or LIMIT reply): the text IsMoving
    // throws, empty when none. mechanical_angle stays at the move start. Cleared
    // like completion_missing.
    std::string move_fault;
};

/**
 * @brief Enumerate serial ports that could be a WandererRotator.
 *
 * Scans /dev/serial/by-id/ for CH340/CH341 USB-serial adapters (vendor 1a86),
 * probes each with the handshake command ("1500001") and accepts ports whose
 * reply token starts with "WandererRotator" (any version of the product).
 * Also checks matching raw ttyUSB and ttyACM nodes.
 *
 * @return Vector of detected WandererRotator ports
 */
std::vector<RotatorPortInfo> enumerate_wanderer_rotator_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The USB descriptor tokens of a Wanderer rotator adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& wanderer_rotator_usb_tokens();

namespace detail {
/**
 * @brief Why the raw ttyUSB and ttyACM pass of enumerate_wanderer_rotator_ports()
 *        skips a node whose USB descriptor read gave @p descriptor, or
 *        std::nullopt to probe it (issue #2212).
 *
 * "USB descriptor unreadable" when sysfs gave none, else "not a CH340/CH341
 * device (vendor <id>, product "<product>")" for an adapter of another
 * class. The scan logs the reason at DEBUG, so a log shows whether a node
 * existed and why it was not probed.
 */
std::optional<std::string> raw_rotator_skip_reason(const std::optional<util::UsbTtyDescriptor>& descriptor);
}  // namespace detail

/**
 * @brief Protocol wrapper for the WandererRotator Mini (V1/V2) and Lite V2.
 *
 * Isolates all serial I/O from the Alpaca driver. ASCII protocol at 19200 8N1:
 *   - handshake "1500001" -> "<name>A<firmware>A<angle*1000>A<backlash>A<reverse>A"
 *   - relative move: "(deltaDegrees * steps per degree) + 1000000", the scale
 *     from RotatorModel (device replies with the final mechanical angle only
 *     when the move finishes)
 *   - halt "Stop"; reverse "1700001"/"1700000"; set-zero "1500002";
 *     backlash "(degrees * 10) + 1600000"
 *
 * A per-move monitor thread waits for the completion reply and keeps the
 * extrapolated angle fresh while the motor runs.
 */
class WandererRotatorProtocolWrapper {
public:
    /// The loss stamp (decision 0009 rule 3) reads @p clock; tests pass a FakeTaskClock.
    explicit WandererRotatorProtocolWrapper(util::TaskClock& clock = util::default_task_clock());
    ~WandererRotatorProtocolWrapper();

    WandererRotatorProtocolWrapper(const WandererRotatorProtocolWrapper&) = delete;
    WandererRotatorProtocolWrapper& operator=(const WandererRotatorProtocolWrapper&) = delete;

    /**
     * @brief Connect and perform the identity handshake.
     * @param config Connection configuration
     * @return The detected model token (e.g. "WandererRotatorMini")
     */
    std::string connect(const RotatorConnectionConfig& config);

    /**
     * @brief Disconnect: stop any move monitor and close the serial port.
     */
    void disconnect();

    /** @brief Check if connected. */
    bool is_connected() const;

    /**
     * @brief False once the link is lost (decision 0009, issue #1989).
     *
     * EIO, ENXIO or ENODEV on a command write, or on a read of the move
     * monitor, loses the link at once: the wrapper resets its cached state
     * and firmware date, keeps the reason and releases the port. There is no
     * silence latch and no staleness bound (request/response, silent between
     * moves). An idle pull fails no I/O, so each call also checks that the
     * device node the port opened is still there (issue #3481, decision 0009
     * point 2a; the canonical node, so a by-id link that moves is not a
     * loss); a node that is gone loses the link the same way,
     * releasing the port unless the I/O lock is busy (then the next call that
     * finds it free, or the next command, releases it). Never waits on device
     * I/O or the I/O lock. Cleared by the next connect() or disconnect().
     */
    bool link_alive() const;

    /// Reads and clears the loss stamp (decision 0009 rule 3): when the link was lost, on the task clock; nullopt when
    /// none was stamped. A Disconnect keeps it; the next connect() clears it.
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at();

    /// The loss reason ("Serial link lost (errno N)") after a loss, empty on a
    /// healthy link; kept until the next connect() or disconnect().
    std::string link_fault() const;

    /** @brief Get the most recent rotator state (never blocks on serial I/O). */
    RotatorState get_state() const;

    /**
     * @brief Get the device firmware date (YYYY-MM-DD), if known.
     *
     * Captured from the handshake and cleared on disconnect. Returns
     * std::nullopt before connect or after disconnect.
     */
    std::optional<std::string> get_firmware_date() const;

    /**
     * @brief Turn to an angle (fire-and-forget on the wire).
     *
     * Takes the way round that ends inside rotator_travel() for the unit's
     * firmware, sends "(delta * steps per degree) + 1000000" and starts the
     * completion monitor. The scale is the connected model's, and the Mini's for
     * a version find_rotator_model() does not know: the driver refuses to move one. A unit already at that angle gets
     * no command, however far it is wound. A unit wound past the travel comes back by a turn at most a move. Throws
     * InvalidOperation if a move is already in flight, and DriverException with nothing sent if the monitor thread
     * cannot start.
     *
     * @param angle_degrees Target in the unit's own coordinate; whole turns do not matter
     */
    void move_to(double angle_degrees);

    /** @brief Halt an in-flight move. Command "Stop". No-op when idle. */
    void halt();

    /// Clear the completion_missing and move_fault faults (the driver's Sync does this).
    void clear_completion_missing();

    /**
     * @brief Set on-device backlash compensation.
     * @param degrees Backlash in degrees, [0, 3] in 0.1 steps
     */
    void set_backlash(double degrees);

    /** @brief Declare the current position as mechanical zero. Command "1500002". */
    void set_zero();

    /// Test seam: the thread a move's monitor runs on. Set it before the first move.
    void set_monitor_spawn_for_testing(util::TestSpawn::Spawn spawn);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::wandererastro
