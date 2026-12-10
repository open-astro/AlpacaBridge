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

#include <chrono>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::vendor::primalucelab {

// The PrimaLuceLab GIOTTO flat field panel on its own USB port. Plugged through an ALTO's passthrough ports it is
// still a USB serial device of its own (the ALTO link never talks to it). Same JSON protocol as the focuser and the
// ALTO, 115200 8N1, on the shared request handling (detail::Transport) under its own owner name. Its keys are
// unit-wide, under no node. Commands and sources: AlpacaCore/external/PrimaLuceLab/GIOTTO-protocol.md.

/// True for a MODNAME this driver takes as a GIOTTO.
bool primalucelab_is_giotto(std::string_view modname);

/// One port's probe: MODNAME under a probe claim. True, with @p modname set, for a GIOTTO.
bool probe_primalucelab_giotto_port(const std::string& port_path, std::string& modname);

/// Auto-detect: GIOTTO units in scan order. A port a connected GIOTTO link holds keeps its place without a probe
/// (decision 0017 rule 3); a port an ALTO, a focuser or any other device holds is skipped.
std::vector<PrimaLucePortInfo> enumerate_primalucelab_giotto_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The unit's identity and range, read once at connect.
struct GiottoInfo {
    std::string modname;     // as reported
    std::string serial;      // SN, empty when the unit does not answer it
    std::string firmware;    // SWVERS.SWAPP, empty when the unit does not answer it
    int max_brightness = 0;  // MAX_BRIGHTNESS, always above 0 on a connected link
};

/// One status frame: LIGHT, BRIGHTNESS and LIGHT_STATUS.
struct GiottoStatus {
    bool light = false;   // LIGHT == 1
    int brightness = 0;   // the level the panel holds, lit or not (the new level at once, during a fade too)
    bool fading = false;  // LIGHT_STATUS "fading"; false on a unit that does not report LIGHT_STATUS
    // Set by the driver, not the link: when the current fade was first seen (a command's write or a poll).
    std::chrono::steady_clock::time_point fading_since{};
};

/**
 * @brief The serial link of one GIOTTO.
 *
 * connect() opens the port (owner "PrimaLuceLab GIOTTO"), refuses a unit whose MODNAME is not a GIOTTO, and reads
 * MAX_BRIGHTNESS (a unit that does not report a positive one is refused, as INDI's handshake does). Nothing is
 * written to the unit at connect. A lost link keeps its reason until the next connect() or disconnect() (decision
 * 0009 rule 5).
 */
class GiottoLink {
public:
    GiottoLink();
    ~GiottoLink();
    GiottoLink(const GiottoLink&) = delete;
    GiottoLink& operator=(const GiottoLink&) = delete;

    /// Drops any link held, then opens @p config's port and identifies the unit. Throws NotConnected with the
    /// operator-facing reason.
    GiottoInfo connect(const PrimaLuceConnectionConfig& config);
    void disconnect();

    /// False once an exchange saw the port gone. True while nothing is held. A unit that stays plugged in but stops
    /// answering is lost by the driver's PolledState (decision 0009 rule 2), not here.
    bool link_alive() const noexcept;
    std::string link_fault() const;

    /// LIGHT and BRIGHTNESS in one request where the unit answers it (the rig's GIOTTO does), then LIGHT_STATUS.
    /// A unit that refuses LIGHT_STATUS, or answers it with no text, at its first frame is read without it from then
    /// on (fading false). One that does not answer it is asked again on the next frame, and is read without it after
    /// kLightStatusSilentFrames first frames with no reply (primalucelab_giotto_link.cpp). One that stops answering it
    /// after it has answered faults the frame.
    GiottoStatus status();
    /// True once a frame has read LIGHT_STATUS on this link: a command can expect a fade.
    bool reports_fading() const noexcept;
    /// set BRIGHTNESS. The caller checks the range against GiottoInfo::max_brightness.
    PrimaLuceAck set_brightness(int brightness);
    /// set LIGHT 1 or 0.
    PrimaLuceAck set_light(bool on);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::primalucelab
