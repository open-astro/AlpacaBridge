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
#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace alpacacore::vendor::primalucelab {

// The PrimaLuceLab ECCO2 environmental module on its own USB port (FTDI FT-X, 9600 8N1): one read-all request,
// "#GW!" and CR, answered by one "#ECCO2;FW 2.0;...;T3 2203; ER ...!" line. Protocol, sources and what is
// unconfirmed: AlpacaCore/external/PrimaLuceLab/ECCO-protocol.md. The driver only reads: it never sends the
// calibrate (#CA!) or LED (#SL) commands.

struct EccoConnectionConfig {
    std::string serial_port;  // e.g. "/dev/ttyUSB0"
};

/// A probe port's state from the St bits: missing wins over uncalibrated (the vendor driver's order).
enum class EccoProbeState : std::uint8_t { Missing, Ok, Uncalibrated };

struct EccoProbe {
    int port = 0;  // 5, 6 or 7, as labelled on the module
    EccoProbeState state = EccoProbeState::Missing;
    std::optional<double> temperature_c;  // as sent; a probe that is not Ok still sends a number
};

/// One #GW! reply. Values the module sent as "N.A.", "--" or "---", or did not send, are nullopt.
struct EccoReading {
    std::string model;                    // the first field without its '#': "ECCO2"
    std::string firmware;                 // FW: "2.0"
    std::string serial;                   // Sn
    std::optional<double> temperature_c;  // Ta
    std::optional<double> humidity;       // Ha, percent
    std::optional<double> pressure_hpa;   // Pa, station pressure
    std::optional<int> status;            // St, the 12-bit probe status field
    std::array<EccoProbe, 3> probes{};    // ports 5, 6 and 7, in that order
};

/// Parse one reply line (its "!" and line end may be present). nullopt when the line is not an ECCO packet.
std::optional<EccoReading> parse_ecco_reply(std::string_view line);

/// Dew point in degC from temperature (degC) and relative humidity (percent), Magnus formula. nullopt when the
/// humidity is not above 0 or either input is not finite.
std::optional<double> ecco_dew_point_c(double temperature_c, double humidity);

/// The USB descriptor tokens of the ECCO2's USB-UART bridge (FTDI FT-X, 0403:6015 on the rig): the raw-node filter
/// of the scan matches them, and the catalog registers them as the device's USB identity (#2312).
const std::vector<std::string>& ecco_usb_tokens();

/// One port's probe: #GW! under a probe claim. True, with @p model set, when the reply is an ECCO packet.
bool probe_ecco_port(const std::string& port_path, std::string& model);

struct EccoPortInfo {
    std::string port_path;
    std::string device_id;  // by-id symlink name, empty for raw nodes
    std::string model;      // empty when the port was counted without a probe (held by a connected ECCO)
};

/// Auto-detect: FTDI and PrimaLuceLab-named candidates from /dev/serial/by-id and raw /dev/ttyUSB*/ttyACM*, each
/// probed with #GW!. A port a connected ECCO holds keeps its place without a probe (decision 0017 rule 3).
std::vector<EccoPortInfo> enumerate_ecco_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The scan behind the by-index factory: the @p index-th port answering as an ECCO. Throws the operator-facing
/// refusal when none does.
EccoConnectionConfig resolve_ecco_by_index(int index, const catalog::AttachedDeviceRoots& roots = {});

/**
 * @brief The ECCO2 as an ObservingConditions device on an explicit serial port.
 *
 * Temperature, Humidity and Pressure are the module's readings, DewPoint is computed from the first two. A poll
 * reads the module every 2 s and every getter serves its last reading (decision 0016). The Action "eccoprobes"
 * returns the three probe ports as JSON.
 *
 * @param clock TaskClock the poll, the fault stamp and TimeSinceLastUpdate run on (decision 0005)
 */
std::unique_ptr<ObservingConditionsDriver> create_primalucelab_ecco(
    int device_number, const std::string& serial_port, util::TaskClock& clock = util::default_task_clock());

/// Port resolved at connect by @p resolver (#659); the by-index factory wraps it, tests inject a fake's pty.
std::unique_ptr<ObservingConditionsDriver> create_primalucelab_ecco_deferred(
    int device_number, util::ConnectionResolver<EccoConnectionConfig> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// Auto-detect by enumeration index; the scan runs at connect, so construction succeeds with the module absent.
std::unique_ptr<ObservingConditionsDriver> create_primalucelab_ecco_by_index(
    int device_number, int index = 0, util::TaskClock& clock = util::default_task_clock());

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver`
/// must come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_ecco_link_lost_at_for_testing(
    ObservingConditionsDriver& driver);

/// Test seam: replaces the thread factory of the driver's poll slot, so a case can make the poll's start at the end
/// of a Connect fail. Call only while no Connect is in flight. `driver` must come from the factories above (anything
/// else throws std::bad_cast).
void set_ecco_poll_spawn_for_testing(ObservingConditionsDriver& driver,
                                     std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: @p hook runs in Refresh between the read and its commit, so a case can reconnect there. Call only while
/// no Refresh is in flight. `driver` must come from the factories above (anything else throws std::bad_cast).
void set_ecco_after_refresh_read_for_testing(ObservingConditionsDriver& driver, std::function<void()> hook);

}  // namespace alpacacore::vendor::primalucelab
