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

// The ECCO2's wire: one #GW! exchange on its USB serial port (9600 8N1), and the read spacing between links. The reply
// deadline and the spacing wait are wire time and stay on the steady clock (decision 0005 rule 6); the driver keeps
// its own timers on the task clock. Protocol: AlpacaCore/external/PrimaLuceLab/ECCO-protocol.md.

#include <chrono>
#include <optional>
#include <string>

#ifndef _WIN32
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#endif

namespace alpacacore::vendor::primalucelab {

/// One owner name for the probe and the link (decision 0017 rule 4). Not the focuser's "PrimaLuceLab": the ECCO is
/// its own USB device, so a scan for one skips a port the other holds.
inline constexpr const char* kEccoSerialOwner = "PrimaLuceLab ECCO";

/// The module answers a #GW! sent within about 1 s of the previous one with Ta 1.23 degC low, a step that adds up over
/// back-to-back reads (rig, 2026-12-07: 23.68, then 22.45 at 0.1-0.5 s, 21.22 at a second 0.1 s; correct again at 1 s
/// and longer; Ha unaffected). No read is sent closer than this to the last one on the port.
inline constexpr std::chrono::milliseconds kEccoMinReadSpacing{1500};

/// What one #GW! exchange got.
struct EccoExchange {
    std::optional<std::string> reply;  ///< the reply line, trimmed; nullopt on silence or a failed write
    bool dead = false;                 ///< the link reported a hangup or a loss errno
    int err = 0;                       ///< the errno behind `dead`, or of a failed write
};

#ifndef _WIN32
/// Opens @p port_path at 9600 8N1 under kEccoSerialOwner and flushes both directions. A closed link (and @p error
/// set) when the open fails.
util::SerialLink open_ecco_link(const std::string& port_path, util::SerialClaimKind kind, std::string* error);

/// Sends #GW! on @p link and reads one reply line within the vendor driver's 1000 ms. The send is noted against
/// @p port_path for ecco_wait_read_spacing().
EccoExchange ecco_read_all(util::SerialLink& link, const std::string& port_path);
#endif

/// Sleeps, on the steady clock, until kEccoMinReadSpacing has passed since the last #GW! on @p port_path by any ECCO
/// link or probe in the process (at most kEccoMinReadSpacing). A new link calls it before each handshake read: the
/// port may have been read moments ago by an auto-detect probe, by the link a Disconnect closed, or by a handshake
/// try whose reply was lost.
void ecco_wait_read_spacing(const std::string& port_path);

}  // namespace alpacacore::vendor::primalucelab
