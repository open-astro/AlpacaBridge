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

// SVBONY camera, SV241 power box and SV242 focuser catalog field declarations, shared by svbony_schema.cpp (no
// vendor header) and svbony_catalog.cpp (the factory, vendor header allowed).
// No vendor header here either: the schema file includes this one and compiles
// in every build (including vendors-OFF).

#include <alpacacore/catalog/device_catalog.h>

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

// Designated initializers of Field<T> leave most members defaulted on purpose
// (matches AlpacaHTTP/tests/test_catalog_descriptor.h).
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

// 0-based SVBONY SDK camera enumeration index. Bounded to [0, INT_MAX] so a
// negative or oversized value is refused at save time instead of wrapping in
// the factory's static_cast<int>; the driver still refuses an index past the
// enumerated cameras at connect.
inline const Field<std::int64_t> kSvbonyCameraIndex{.key = "cameraIndex",
                                                    .default_value = 0,
                                                    .role = Role::EnumerationIndex,
                                                    .min = 0,
                                                    .max = std::numeric_limits<int>::max(),
                                                    .invalid_saved_value = -1};

// DEL cannot occur in an SDK identity, so a damaged serial can never select a camera.
inline const Field<std::string> kSvbonySerial{
    .key = "serialNumber", .default_value = "", .invalid_saved_value = "Invalid serial\x7f"};
inline const Field<std::string> kSvbonyName{
    .key = "cameraName", .default_value = "", .invalid_saved_value = "Invalid model\x7f"};

inline const std::vector<FieldRef>& svbony_camera_fields() {
    static const std::vector<FieldRef> fields{kSvbonyCameraIndex.ref(), kSvbonySerial.ref(), kSvbonyName.ref()};
    return fields;
}

// The SV241 power box (Switch): "auto" (or unset) scans at connect and takes the sv241Index-th box found; "serial"
// names the port.
inline const Field<std::string> kSvbonySv241ConnectionType{
    .key = "connectionType", .default_value = "auto", .role = Role::Discriminator};
inline const Field<std::string> kSvbonySv241PortPath{.key = "portPath",
                                                     .default_value = "",
                                                     .role = Role::PortPath,
                                                     .applies_when = AppliesWhen{"connectionType", "serial"}};
inline const Field<std::int64_t> kSvbonySv241Index{.key = "sv241Index",
                                                   .default_value = 0,
                                                   .role = Role::EnumerationIndex,
                                                   .min = 0,
                                                   .max = std::numeric_limits<int>::max()};

inline const std::vector<FieldRef>& svbony_sv241_fields() {
    static const std::vector<FieldRef> fields{kSvbonySv241ConnectionType.ref(), kSvbonySv241PortPath.ref(),
                                              kSvbonySv241Index.ref()};
    return fields;
}

// The SV242 focuser: the same choice of auto-detect or a named port.
inline const Field<std::string> kSvbonySv242ConnectionType{
    .key = "connectionType", .default_value = "auto", .role = Role::Discriminator};
inline const Field<std::string> kSvbonySv242PortPath{.key = "portPath",
                                                     .default_value = "",
                                                     .role = Role::PortPath,
                                                     .applies_when = AppliesWhen{"connectionType", "serial"}};
inline const Field<std::int64_t> kSvbonySv242Index{.key = "sv242Index",
                                                   .default_value = 0,
                                                   .role = Role::EnumerationIndex,
                                                   .min = 0,
                                                   .max = std::numeric_limits<int>::max()};

inline const std::vector<FieldRef>& svbony_sv242_fields() {
    static const std::vector<FieldRef> fields{kSvbonySv242ConnectionType.ref(), kSvbonySv242PortPath.ref(),
                                              kSvbonySv242Index.ref()};
    return fields;
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
