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

// OnStep telescope, focuser, rotator and switch catalog field declarations, shared by onstep_schema.cpp
// (no vendor header) and onstep_catalog.cpp (the factory, vendor header
// allowed). No vendor header here either: the schema file includes this one and
// compiles in every build (including vendors-OFF).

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

// "" and "auto" scan the serial ports at connect (never the network); "serial"
// names the port; "network" names the host and TCP port (#2220). No
// allowed_values: the per-field rule would substitute the default "auto" for an
// unknown saved value, which must be read as "serial" instead (#380), so the
// schema's normalize owns this rule.
inline const Field<std::string> kOnStepConnectionType{
    .key = "connectionType", .default_value = "auto", .role = Role::Discriminator};
inline const Field<std::int64_t> kOnStepMountIndex{
    .key = "mountIndex", .default_value = 0, .role = Role::EnumerationIndex};
inline const Field<std::string> kOnStepPortPath{.key = "portPath",
                                                .default_value = "",
                                                .role = Role::PortPath,
                                                .applies_when = AppliesWhen{"connectionType", "serial"}};
inline const Field<std::int64_t> kOnStepBaudRate{
    .key = "baudRate", .default_value = 9600, .applies_when = AppliesWhen{"connectionType", "serial"}};
// The network endpoint (#2220). 9998 is a persistent command channel: OnStepX
// closes a client of the standard channel, 9999, a fixed 2 s after accepting it,
// while 9996-9998 extend that timeout on every byte read (Serial_IP_Wifi.cpp,
// IPSerial::available() and read(), at af1d26bf), so the status poll keeps the
// link open. No min/max on the port: a saved port out of range must stay in the
// config so the connect refuses it, where the per-field rule would drop it to
// the default 9998 and connect there; normalize owns the range rule
// (kOnStepTcpPortMin/Max).
inline const Field<std::string> kOnStepHost{
    .key = "host", .default_value = "", .role = Role::Host, .applies_when = AppliesWhen{"connectionType", "network"}};
inline const Field<std::int64_t> kOnStepTcpPort{
    .key = "tcpPort", .default_value = 9998, .applies_when = AppliesWhen{"connectionType", "network"}};
inline constexpr std::int64_t kOnStepTcpPortMin = 1;
inline constexpr std::int64_t kOnStepTcpPortMax = 65535;
// Every reply wait, and the TCP connect's wait, on either transport.
inline const Field<std::int64_t> kOnStepResponseTimeoutMs{.key = "responseTimeoutMs", .default_value = 5000};
// The 0.0 defaults below are not a site: the factory reads the site with
// find(), and an unset coordinate stays unset.
inline const Field<double> kOnStepSiteLatitude{.key = "siteLatitude", .default_value = 0.0, .min = -90.0, .max = 90.0};
inline const Field<double> kOnStepSiteLongitude{
    .key = "siteLongitude", .default_value = 0.0, .min = -180.0, .max = 180.0};
inline const Field<double> kOnStepSiteElevation{.key = "siteElevation", .default_value = 0.0};
inline const Field<bool> kOnStepSyncTimeOnConnect{.key = "syncTimeOnConnect", .default_value = false};
// Applied only when > 0, as the router arm did.
inline const Field<double> kOnStepApertureDiameter{.key = "apertureDiameter", .default_value = 0.0};
inline const Field<double> kOnStepFocalLength{.key = "focalLength", .default_value = 0.0};
// #2818: lets CommandBlind/CommandBool/CommandString send commands off the read-only allow-list (motion, limits,
// site, time). Off by default; set only in the web UI, never through Alpaca. Telescope only.
inline const Field<bool> kOnStepAllowRawMotionCommands{.key = "allowRawMotionCommands", .default_value = false};

// Which of the controller's up to six focusers (OnStepX :F1...# to :F6...#) the Focuser device drives (#2223).
inline const Field<std::int64_t> kOnStepFocuserNumber{.key = "focuserNumber", .default_value = 1, .min = 1, .max = 6};

inline const std::vector<FieldRef>& onstep_telescope_fields() {
    static const std::vector<FieldRef> fields{kOnStepConnectionType.ref(),
                                              kOnStepMountIndex.ref(),
                                              kOnStepPortPath.ref(),
                                              kOnStepBaudRate.ref(),
                                              kOnStepHost.ref(),
                                              kOnStepTcpPort.ref(),
                                              kOnStepResponseTimeoutMs.ref(),
                                              kOnStepSiteLatitude.ref(),
                                              kOnStepSiteLongitude.ref(),
                                              kOnStepSiteElevation.ref(),
                                              kOnStepSyncTimeOnConnect.ref(),
                                              kOnStepApertureDiameter.ref(),
                                              kOnStepFocalLength.ref(),
                                              kOnStepAllowRawMotionCommands.ref(),
                                              kMoveAxisTimeLimitField.ref(),
                                              kSyncOffsetLimitField.ref()};
    return fields;
}

// The focuser joins the telescope's link (#2223): the same connection fields, plus the focuser number. No site or
// optics.
inline const std::vector<FieldRef>& onstep_focuser_fields() {
    static const std::vector<FieldRef> fields{
        kOnStepConnectionType.ref(),    kOnStepMountIndex.ref(),   kOnStepPortPath.ref(),
        kOnStepBaudRate.ref(),          kOnStepHost.ref(),         kOnStepTcpPort.ref(),
        kOnStepResponseTimeoutMs.ref(), kOnStepFocuserNumber.ref()};
    return fields;
}

// The rotator joins the telescope's link (#2221): the same connection fields, nothing else (the controller has one
// rotator).
inline const std::vector<FieldRef>& onstep_rotator_fields() {
    static const std::vector<FieldRef> fields{
        kOnStepConnectionType.ref(), kOnStepMountIndex.ref(), kOnStepPortPath.ref(),         kOnStepBaudRate.ref(),
        kOnStepHost.ref(),           kOnStepTcpPort.ref(),    kOnStepResponseTimeoutMs.ref()};
    return fields;
}

// The switch joins the telescope's link (#2222): the same connection fields, nothing else (its switches are the
// controller's auxiliary features, read at connect).
inline const std::vector<FieldRef>& onstep_switch_fields() { return onstep_rotator_fields(); }

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
