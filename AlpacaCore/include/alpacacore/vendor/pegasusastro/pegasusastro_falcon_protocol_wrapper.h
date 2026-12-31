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

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::pegasusastro {

/// Connection settings for a Pegasus Astro Falcon Rotator v2 (native USB CDC port, 115200 8N1).
struct FalconConnectionConfig {
    std::string serial_port;  // e.g. "/dev/ttyACM0"; empty with auto_detect_index >= 0 scans at connect
    int auto_detect_index = -1;
    int reply_timeout_ms = 3000;  // INDI DRIVER_TIMEOUT (3 s)
};

/// The aggregate report [FA]: "F2R:position:is_running:speed:microsteps:direction".
struct FalconStatus {
    double position_deg = 0.0;  // the unit's own angle, as reported
    bool running = false;       // the motor turns
    bool reversed = false;      // the unit's stored direction flag (FN)
};

/// What the connect handshake read.
struct FalconInfo {
    std::string device_id;            // the F# answer, "F2R_<serial>_<board revision>"
    std::string firmware;             // FV; empty when it did not answer
    std::optional<bool> cable_limit;  // FLIM; empty when it did not answer
};

/// The step of the angle a move is sent with: MD carries two decimals (INDI).
constexpr double kFalconAngleStepDegrees = 0.01;

/// Parse an FA reply. False when it is not a whole, finite Falcon v2 report.
bool parse_falcon_status(const std::string& reply, FalconStatus& status);

/// True when an F# answer names a Falcon Rotator v2 ("F2R_...").
bool is_falcon_v2_id(const std::string& reply);

/// The MD argument for an angle: wrapped into 0..360 and rounded to two decimals, never "360.00".
std::string format_falcon_angle(double degrees);

/// USB descriptor tokens of the rotator's port, shared by the scan and the catalog's attached-device identity.
const std::vector<std::string>& falcon_usb_tokens();

struct FalconPortInfo {
    std::string port_path;
    std::string device_id;  // empty when a connected sibling holds the port (not probed)
};

/// Ports that answer F# as a Falcon Rotator v2, in scan order.
std::vector<FalconPortInfo> enumerate_falcon_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The F# handshake on one port under a probe claim.
bool probe_falcon_port(const std::string& port_path, std::string& device_id);

/// Test seam for the port search: @p enumerate, when set, replaces enumerate_falcon_ports().
struct FalconScanHooks {
    std::function<std::vector<FalconPortInfo>()> enumerate;
};
void set_falcon_scan_hooks_for_testing(FalconScanHooks hooks);

/**
 * @brief Serial protocol wrapper for the Pegasus Astro Falcon Rotator v2.
 *
 * Commands and replies are lines ending in "\n" (AlpacaCore/external/PegasusAstro/FalconRotator2-protocol.md). It
 * sends F#, FV, FLIM (read only), FA, MD and FH, and nothing that changes a setting stored in the unit.
 *
 * One mutex serialises the wire; the loss verdict is the util::SerialLink's (lock-free).
 */
class FalconProtocolWrapper {
public:
    FalconProtocolWrapper();
    ~FalconProtocolWrapper();

    FalconProtocolWrapper(const FalconProtocolWrapper&) = delete;
    FalconProtocolWrapper& operator=(const FalconProtocolWrapper&) = delete;

    /// Open the port, run the F# handshake and read the firmware version and the cable limit.
    FalconInfo connect(const FalconConnectionConfig& config);
    void disconnect();

    /// False once an exchange saw the port gone (decision 0009 rule 2). Lock-free.
    bool link_alive() const noexcept;
    /// The loss reason, kept until the next connect or disconnect; empty when none.
    std::string link_fault() const;

    FalconStatus get_status();

    /**
     * @brief Turn to @p degrees, the unit's own angle (MD).
     *
     * @p before_send runs under the wire lock right before the command; what it throws cancels the move unsent.
     * Throws UnconfirmedCommand when the command went out and no usable answer came: the motor may be turning.
     */
    void move_to(double degrees, const std::function<void()>& before_send);

    /// Stop the motor (FH). Sent a second time when the first is not answered as documented.
    void halt();

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::pegasusastro
