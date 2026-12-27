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
#include <alpacacore/switch_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::svbony {

struct Sv241ConnectionConfig {
    std::string serial_port;  // e.g. "/dev/ttyUSB0"
};

/// The USB descriptor tokens the SV241 scan filters on; the catalog registers the same list as the device's USB
/// identity for the attacheddevices listing.
const std::vector<std::string>& sv241_usb_tokens();

/// Opens @p port_path as a probe and asks it for the input voltage: true when an SV241 answers. Sends only that read.
/// Its boot retries sleep on @p clock: the driver's own when a Connect scans (decision 0005), the default otherwise.
bool probe_sv241_port(const std::string& port_path, util::TaskClock& clock = util::default_task_clock());

struct Sv241PortInfo {
    std::string port_path;
    std::string device_id;  // by-id symlink name, empty for a raw node
    bool held = false;      // a connected SV241 holds it: counted, never opened
};

/// The ports an SV241 answers on, in by-id order then /dev/ttyUSB* and /dev/ttyACM*. A port a connected SV241 holds
/// is counted without being opened, so an index stays stable while another SV241 is connected.
std::vector<Sv241PortInfo> enumerate_sv241_ports(const catalog::AttachedDeviceRoots& roots = {},
                                                 util::TaskClock& clock = util::default_task_clock());

/// The @p index-th SV241 the scan finds; throws NotConnected when there is none.
Sv241ConnectionConfig resolve_sv241_by_index(int index, const catalog::AttachedDeviceRoots& roots = {},
                                             util::TaskClock& clock = util::default_task_clock());

/**
 * @brief The SVBONY SV241 Pro power box as a Switch on an explicit serial port.
 *
 * Sixteen switches: DC1..DC5 (12 V), USB-C + USB1-2 and USB3-5 (5 V), the 0-15.3 V adjustable output, the two dew
 * heater outputs (raw 0-253), then read-only input voltage, power, ambient temperature, humidity, dew point and lens
 * temperature. A poll reads the box every 2 s and every getter serves its last reading (decision 0016). A write is
 * read back from the box before it returns. Connecting sends only reads: no output changes.
 *
 * @param clock TaskClock the poll and the fault stamp run on (decision 0005)
 */
std::unique_ptr<SwitchDriver> create_svbony_sv241_switch(int device_number, const std::string& serial_port,
                                                         util::TaskClock& clock = util::default_task_clock());

/// As above, with the port resolved at connect by @p resolver (the auto-detect path).
std::unique_ptr<SwitchDriver> create_svbony_sv241_switch_deferred(
    int device_number, util::ConnectionResolver<Sv241ConnectionConfig> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// Auto-detect: the @p index-th SV241 the scan finds at connect (0-based).
std::unique_ptr<SwitchDriver> create_svbony_sv241_switch_by_index(int device_number, int index = 0,
                                                                  util::TaskClock& clock = util::default_task_clock());

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3). `driver` must come from the factories above.
std::optional<util::TaskClock::clock::time_point> consume_sv241_link_lost_at_for_testing(SwitchDriver& driver);

/// Test seams of the SV241 (issue #3888): each field replaces one slot's thread factory.
struct Sv241SwitchSeams {
    /// The poll slot (decision 0006), so a case can make the poll's start fail. Set it while no Connect is in flight.
    util::TestSpawn poll_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
Sv241SwitchSeams& seams_for_testing(SwitchDriver& driver);

}  // namespace alpacacore::vendor::svbony
