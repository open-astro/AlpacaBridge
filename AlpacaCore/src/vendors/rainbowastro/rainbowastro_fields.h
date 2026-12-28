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

// Rainbow Astro RST/MC telescope catalog field declarations, shared by rainbowastro_schema.cpp
// (no vendor header) and rainbowastro_catalog.cpp (the factory, vendor header allowed). No vendor header here
// either: the schema file includes this one and compiles in every build (including vendors-OFF).
//
// No latitude or longitude field: the mount stores them (:Gt#/:Gg#) and the driver reads them at connect.
// siteElevation is the one site field, since the mount stores no elevation. No baud field: the USB
// link is fixed at 115200 8N1. No time-sync field: the host clock goes into the mount only while the shared host
// clock trust allows it.

#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/catalog/motion_limit_fields.h>

#include <cstdint>
#include <string>
#include <vector>

// Designated initializers of Field<T> leave most members defaulted on purpose
// (matches AlpacaHTTP/tests/test_catalog_descriptor.h).
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

// "" and "auto" scan the FTDI serial ports at connect with a read-only :AV# probe, then fall back to the mount's WiFi
// access point; "serial" names the port; "network" names the host and TCP port. No allowed_values: the per-field rule
// would substitute the default "auto" for an unknown saved value, which must be read as "serial" instead (#380), so
// the schema's normalize owns this rule.
inline const Field<std::string> kRainbowAstroConnectionType{
    .key = "connectionType", .default_value = "auto", .role = Role::Discriminator};
inline const Field<std::int64_t> kRainbowAstroMountIndex{
    .key = "mountIndex", .default_value = 0, .role = Role::EnumerationIndex};
inline const Field<std::string> kRainbowAstroPortPath{.key = "portPath",
                                                      .default_value = "",
                                                      .role = Role::PortPath,
                                                      .applies_when = AppliesWhen{"connectionType", "serial"}};
// The mount's own WiFi access point serves the Rainbow protocol on 192.168.5.1:7100 (vendor driver; station mode is
// unknown). No min/max on the port: a saved port out of range must stay in the config so the connect refuses it,
// where the per-field rule would drop it to the default and connect there; normalize owns the range rule
// (kRainbowAstroTcpPortMin/Max).
inline const Field<std::string> kRainbowAstroHost{.key = "host",
                                                  .default_value = "192.168.5.1",
                                                  .role = Role::Host,
                                                  .applies_when = AppliesWhen{"connectionType", "network"}};
inline const Field<std::int64_t> kRainbowAstroTcpPort{
    .key = "tcpPort", .default_value = 7100, .applies_when = AppliesWhen{"connectionType", "network"}};
inline constexpr std::int64_t kRainbowAstroTcpPortMin = 1;
inline constexpr std::int64_t kRainbowAstroTcpPortMax = 65535;

// The mount does not report its model. Exact names (the catalog compares whole strings): the vendor driver's prefix
// match reselects MC700GE as MC700GEII. Must list the same names as parse_model() in the driver header; a test pins
// that every name here parses and every model has a name here.
inline constexpr const char* kRainbowAstroModels[] = {"RST-135",  "RST-135E",  "RST-150H",  "RST-300", "RST-400",
                                                      "RST-1500", "RST-2000F", "MC700GEII", "MC200GE", "MC300GE",
                                                      "MC500GE",  "MC700GE",   "MC1300GE"};
inline const Field<std::string> kRainbowAstroModel{
    .key = "model", .default_value = "RST-135", .allowed_values = kRainbowAstroModels};

// The mount stores no elevation (it stores latitude and longitude, read at connect). Optional: absent or null leaves
// SiteElevation unset until a client writes it (decision 0019); the factory reads it with find(), so the 0.0 default is
// never a site. The setter's range: the API refuses a value outside it, a saved one is dropped to unset with a warning
// (the setter checks the connection, so the factory cannot use it to range-check, as SynScan's does).
inline const Field<double> kRainbowAstroSiteElevation{
    .key = "siteElevation", .default_value = 0.0, .min = -300.0, .max = 10000.0};

// The host-side park position (the mount has no park command or park state): an Alt/Az GoTo, then tracking off. The
// default is the vendor's Park1 slot (Alt 0, Az 270, EQ north). SetPark replaces it in memory for this server run.
inline const Field<double> kRainbowAstroParkAltitude{
    .key = "parkAltitude", .default_value = 0.0, .min = -90.0, .max = 90.0};
inline const Field<double> kRainbowAstroParkAzimuth{
    .key = "parkAzimuth", .default_value = 270.0, .min = 0.0, .max = 360.0};

// Applied only when > 0.
inline const Field<double> kRainbowAstroApertureDiameter{.key = "apertureDiameter", .default_value = 0.0};
inline const Field<double> kRainbowAstroFocalLength{.key = "focalLength", .default_value = 0.0};

inline const std::vector<FieldRef>& rainbowastro_telescope_fields() {
    static const std::vector<FieldRef> fields{kRainbowAstroConnectionType.ref(), kRainbowAstroMountIndex.ref(),
                                              kRainbowAstroPortPath.ref(),       kRainbowAstroHost.ref(),
                                              kRainbowAstroTcpPort.ref(),        kRainbowAstroModel.ref(),
                                              kRainbowAstroSiteElevation.ref(),  kRainbowAstroParkAltitude.ref(),
                                              kRainbowAstroParkAzimuth.ref(),    kRainbowAstroApertureDiameter.ref(),
                                              kRainbowAstroFocalLength.ref(),    kMoveAxisTimeLimitField.ref(),
                                              kSyncOffsetLimitField.ref()};
    return fields;
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
