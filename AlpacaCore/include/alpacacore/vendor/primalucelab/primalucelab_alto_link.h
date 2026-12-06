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
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::vendor::primalucelab {

// The PrimaLuceLab ALTO telescope cover motor on its own USB port. A GIOTTO panel plugged through the ALTO's
// passthrough ports is a second USB serial device with its own port (ALTO manual: "recognized by the control computer
// as separate devices"); this link never talks to it. Same JSON protocol as the focuser, 115200 8N1, on the shared
// request handling (detail::Transport) under its own owner name. Commands and sources:
// AlpacaCore/external/PrimaLuceLab/ALTO-protocol.md.

/// The cover positions the ALTO's calibration stores: 0 closed, 100 open (INDI alto.cpp parks at 0, unparks at 100).
inline constexpr int kAltoClosedPosition = 0;
inline constexpr int kAltoOpenPosition = 100;

/// True for a MODNAME this driver takes as an ALTO.
bool primalucelab_is_alto(std::string_view modname);

/// The USB descriptor tokens of the ALTO's USB-UART bridge (a Silicon Labs CP210x, the vendor package ships its
/// driver) and brand names: the scan's filter and the catalog's attached-device identity (#2312).
const std::vector<std::string>& primalucelab_alto_usb_tokens();

/// One port's probe: MODNAME under a probe claim. True, with @p modname set, for an ALTO.
bool probe_primalucelab_alto_port(const std::string& port_path, std::string& modname);

/// Auto-detect: ALTO units in scan order. A port a connected ALTO link holds keeps its place without a probe
/// (decision 0017 rule 3); a port a focuser or any other device holds is skipped.
std::vector<PrimaLucePortInfo> enumerate_primalucelab_alto_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The unit's identity, read once at connect.
struct AltoInfo {
    std::string modname;   // as reported
    std::string serial;    // SN, empty when the unit does not answer it
    std::string firmware;  // SWVERS.SWAPP, empty when the unit does not answer it
};

/// One status frame: MOT1 POSITION and STATUS.
struct AltoStatus {
    int position = kAltoClosedPosition;  // 0..100 between the calibrated closed and open positions
    bool moving = false;                 // STATUS: BUSY == 1 or MST != "stop"
};

/**
 * @brief The serial link of one ALTO.
 *
 * connect() opens the port (owner "PrimaLuceLab ALTO") and refuses a unit whose MODNAME is not an ALTO. Nothing is
 * written to the unit at connect, and calibration (CAL_ALTO) is never sent. A lost link keeps its reason until the
 * next connect() or disconnect() (decision 0009 rule 5).
 */
class AltoLink {
public:
    AltoLink();
    ~AltoLink();
    AltoLink(const AltoLink&) = delete;
    AltoLink& operator=(const AltoLink&) = delete;

    /// Drops any link held, then opens @p config's port and identifies the unit. Throws NotConnected with the
    /// operator-facing reason.
    AltoInfo connect(const PrimaLuceConnectionConfig& config);
    void disconnect();

    /// False once an exchange saw the port gone, or lose_link_if() lost it. True while nothing is held.
    bool link_alive() const noexcept;
    std::string link_fault() const;
    /// Decision 0009 rule 2 for a unit that stays plugged in but stops answering. True when the link is lost.
    bool lose_link_if(const std::function<bool()>& stale, const std::string& reason);

    AltoStatus status();
    /// set MOT1 POSITION, clamped to 0..100.
    PrimaLuceAck move_to(int position);
    /// cmd MOT1 MOT_STOP.
    PrimaLuceAck stop();

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::primalucelab
