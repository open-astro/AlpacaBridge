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

// The Rainbow Astro RST/MC telescope schema. No vendor header: compiles in every build (including vendors-OFF).
// vendor_label is set because the display name's first word ("Rainbow") is not the brand the router's
// "<label> support not enabled" refusal and the web form's vendor list must show.
//
// Cross-field rules, in OnStep's order and with its texts (the shared mount connectionType tests pin them):
// connection type, then the endpoint (the serial port, or the network host and TCP port). The API is refused; a
// saved config is registered so it stays listed and editable in the web UI (#380): an unknown connection type is
// read as "serial", never "auto", so it cannot auto-probe, and an empty port or host, or a TCP port outside 1-65535,
// is warned about and kept, so the connect refuses it. "auto" scans the FTDI serial ports, then falls back to the
// mount's WiFi access point, both at connect time only.

#include <cstdint>
#include <string>

#include "../../catalog/builtin_descriptors.h"
#include "rainbowastro_fields.h"

namespace alpacacore::catalog {

namespace {

NormalizeResult normalize_rainbowastro(const DeviceConfig& in, Source source) {
    NormalizeResult result;
    result.config = in;
    const bool from_api = source == Source::Api;

    std::string type = in.get(kRainbowAstroConnectionType);
    if (type != "" && type != "auto" && type != "serial" && type != "network") {
        if (from_api) {
            result.rejection = "Invalid connection type. Use 'auto', 'serial', or 'network'";
            return result;
        }
        result.warnings.push_back("saved config has connectionType \"" + type +
                                  "\", which is not one this driver knows; treating it as \"serial\" so the connect "
                                  "fails on the port path instead of auto-probing");
        type = "serial";
        result.config.set(kRainbowAstroConnectionType.key, type);
    }

    std::string endpoint_fault;
    if (type == "serial" && in.get(kRainbowAstroPortPath).empty()) {
        endpoint_fault = "Serial port path is required";
    } else if (type == "network" && in.get(kRainbowAstroHost).empty()) {
        endpoint_fault = "Host IP address is required";
    } else if (type == "network") {
        // The per-field rule has already refused (API) or dropped (saved) a port of the wrong type.
        const std::int64_t port = result.config.get(kRainbowAstroTcpPort);
        if (port < kRainbowAstroTcpPortMin || port > kRainbowAstroTcpPortMax) {
            endpoint_fault = std::string(kRainbowAstroTcpPort.key) + " is out of range (min " +
                             std::to_string(kRainbowAstroTcpPortMin) + ") (max " +
                             std::to_string(kRainbowAstroTcpPortMax) + ")";
        }
    }
    if (!endpoint_fault.empty()) {
        if (from_api) {
            result.rejection = endpoint_fault;
            return result;
        }
        result.warnings.push_back(std::move(endpoint_fault));
    }
    return result;
}

}  // namespace

void register_rainbowastro_schema(DeviceCatalog& catalog) {
    Schema schema;
    schema.key = DeviceKey{"rainbowastro", DeviceType::Telescope};
    schema.display_name = "Rainbow Astro RST/MC mount";
    schema.build_option = "ALPACACORE_ENABLE_RAINBOWASTRO";
    schema.vendor_label = "Rainbow Astro";
    schema.fields = rainbowastro_telescope_fields();
    schema.normalize = normalize_rainbowastro;
    catalog.add(std::move(schema));
}

}  // namespace alpacacore::catalog
