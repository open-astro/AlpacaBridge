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

// The Rainbow Astro RST/MC telescope factory. create_rainbowastro_telescope_auto() is hardware-free (the scan and the
// WiFi fallback run at connect, #659) -- never resolve_rainbowastro_auto() directly, which would move the scan here,
// onto the registration path. Compiled only under ALPACACORE_ENABLE_RAINBOWASTRO (unlike rainbowastro_schema.cpp), so
// the vendor header is fine here.

#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>

#include <cstdint>
#include <optional>
#include <string>

#include "../../catalog/builtin_descriptors.h"
#include "rainbowastro_fields.h"

namespace alpacacore::catalog {

namespace {

// The endpoint of a configured (non-auto) connection. normalize has left "serial" or "network" here; anything else
// is read as serial, never auto (#380). The serial link is fixed at 115200 8N1 (no baud field); the reply timeout is
// the wrapper's default (a test seam, not config).
void fill_configured_connection(const DeviceConfig& config, vendor::rainbowastro::ConnectionInfo& info) {
    if (config.get(kRainbowAstroConnectionType) == "network") {
        info.type = vendor::rainbowastro::ConnectionType::Network;
        info.host = config.get(kRainbowAstroHost);
        // Range-checked before the narrowing cast (decision 0007 rule 4): a saved port outside 1-65535
        // (normalize warned and kept it) becomes 0, which the connect refuses, never a port that wrapped.
        const std::int64_t port = config.get(kRainbowAstroTcpPort);
        info.tcp_port = port >= kRainbowAstroTcpPortMin && port <= kRainbowAstroTcpPortMax ? static_cast<int>(port) : 0;
    } else {
        info.type = vendor::rainbowastro::ConnectionType::Serial;
        info.port_path = config.get(kRainbowAstroPortPath);
    }
}

// The per-entry settings. The model field's allowed_values has already replaced an unknown saved name with the
// default, so parse_model() only misses a name this file and the driver disagree on: the default model then.
vendor::rainbowastro::TelescopeOptions configured_options(const DeviceConfig& config) {
    vendor::rainbowastro::TelescopeOptions options;
    if (const std::optional<vendor::rainbowastro::Model> model =
            vendor::rainbowastro::parse_model(config.get(kRainbowAstroModel))) {
        options.model = *model;
    }
    options.park_altitude_degrees = config.get(kRainbowAstroParkAltitude);
    options.park_azimuth_degrees = config.get(kRainbowAstroParkAzimuth);
    // find(), not get(): the 0.0 default is not a site (the OnStep and iOptron factories read it the same way). Into
    // the constructor, not set_site_elevation(): the setter refuses NotConnected before Connect.
    options.site_elevation_m = config.find(kRainbowAstroSiteElevation);
    return options;
}

}  // namespace

void register_rainbowastro_factory(DeviceCatalog& catalog, const AttachedDeviceRoots& roots) {
    Factory factory;
    factory.key = DeviceKey{"rainbowastro", DeviceType::Telescope};
    factory.create = [roots](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        const vendor::rainbowastro::TelescopeOptions options = configured_options(config);

        std::unique_ptr<TelescopeDriver> telescope;
        const std::string type = config.get(kRainbowAstroConnectionType);
        if (type.empty() || type == "auto") {
            const int mount_index = static_cast<int>(config.get(kRainbowAstroMountIndex));
            telescope =
                vendor::rainbowastro::create_rainbowastro_telescope_auto(device_number, mount_index, options, roots);
        } else {
            vendor::rainbowastro::ConnectionInfo info;
            fill_configured_connection(config, info);
            telescope = vendor::rainbowastro::create_rainbowastro_telescope(device_number, info, options);
        }

        if (const double aperture = config.get(kRainbowAstroApertureDiameter); aperture > 0.0) {
            telescope->set_aperture_diameter(aperture);
        }
        if (const double focal = config.get(kRainbowAstroFocalLength); focal > 0.0) {
            telescope->set_focal_length(focal);
        }
        apply_motion_limit_settings(*telescope, config);  // #2642
        return telescope;
    };
    catalog.add(std::move(factory));

    // The attacheddevices listing (#2312): the serial device's USB identity is the token list its raw-node scan
    // filter matches, read from the wrapper.
    using vendor::rainbowastro::rainbowastro_usb_tokens;
    catalog.add_usb_serial_identity({{"rainbowastro", DeviceType::Telescope}, rainbowastro_usb_tokens(), {}});
}

}  // namespace alpacacore::catalog
