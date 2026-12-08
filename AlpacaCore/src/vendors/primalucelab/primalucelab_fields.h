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

// PrimaLuceLab catalog field declarations, shared by primalucelab_schema.cpp (no vendor header, compiled in
// every build) and primalucelab_catalog.cpp (the factory). The focuser and the ARCO of one unit share the port,
// so both descriptors carry the same fields and both take index 0 on a box with one PrimaLuceLab focuser. The ECCO
// carries the same fields too; its index counts ECCO modules only, as its scan probes for #GW! alone. The
// CoverCalibrator adds primaluceCoverModel: the ALTO cover motor and the GIOTTO flat panel are two products behind
// one (vendor, CoverCalibrator) entry, and its index counts units of the chosen model only.

#include <alpacacore/catalog/device_catalog.h>

#include <cstdint>
#include <string>
#include <vector>

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

inline const Field<std::string> kPrimaLuceConnectionType{
    .key = "connectionType", .default_value = "auto", .role = Role::Discriminator};
inline const Field<std::string> kPrimaLucePortPath{.key = "portPath",
                                                   .default_value = "",
                                                   .role = Role::PortPath,
                                                   .applies_when = AppliesWhen{"connectionType", "serial"}};
inline const Field<std::int64_t> kPrimaLuceIndex{
    .key = "primaluceIndex", .default_value = 0, .role = Role::EnumerationIndex};

inline constexpr const char* kPrimaLuceCoverModels[] = {"alto", "giotto"};
// "alto" by default: an entry saved before the GIOTTO existed keeps driving its ALTO.
inline const Field<std::string> kPrimaLuceCoverModel{.key = "primaluceCoverModel",
                                                     .default_value = "alto",
                                                     .role = Role::Discriminator,
                                                     .allowed_values = kPrimaLuceCoverModels};

inline const std::vector<FieldRef>& primalucelab_fields() {
    static const std::vector<FieldRef> fields{kPrimaLuceConnectionType.ref(), kPrimaLucePortPath.ref(),
                                              kPrimaLuceIndex.ref()};
    return fields;
}

inline const std::vector<FieldRef>& primalucelab_covercalibrator_fields() {
    static const std::vector<FieldRef> fields{kPrimaLuceCoverModel.ref(), kPrimaLuceConnectionType.ref(),
                                              kPrimaLucePortPath.ref(), kPrimaLuceIndex.ref()};
    return fields;
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
