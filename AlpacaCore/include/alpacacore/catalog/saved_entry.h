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

#include <alpacacore/catalog/device_catalog.h>

#include <algorithm>
#include <span>
#include <vector>

namespace alpacacore::catalog {

// Only top-level integer and string selectors and their learned labels opt into
// repair. A corrected key absent from result.config must be erased on disk.
struct SavedEntry {
    NormalizeResult result;
    std::vector<std::string> corrections;

    SavedEntry(const DeviceCatalog& catalog, const DescriptorView& view, const DeviceConfig& decoded,
               std::span<const FieldRef* const> unreadable) {
        // Decode the entire entry before disabling a sibling selector. An unreadable
        // serial disables even an otherwise valid index, irrespective of key order.
        auto candidate = decoded;
        for (const auto* field : unreadable) field->repair_saved(candidate);
        result = catalog.normalize(view.key, candidate, Source::Persisted);
        for (const auto& field : view.fields) {
            if (!field.repair_saved) continue;
            if (std::ranges::find(unreadable, &field) == unreadable.end() &&
                unchanged(decoded.find_value(field.key), result.config.find_value(field.key)))
                continue;
            corrections.emplace_back(field.key);
            result.warnings.emplace_back(std::string("repaired invalid field ") + field.key);
        }
    }

private:
    static bool unchanged(const ConfigValue* before, const ConfigValue* after) {
        if (!before || !after) return before == after;
        if (const auto* text = std::get_if<std::string>(before)) {
            const auto* saved = std::get_if<std::string>(after);
            return saved && *text == *saved;
        }
        const auto* index = std::get_if<std::int64_t>(before);
        const auto* saved = std::get_if<std::int64_t>(after);
        return index && saved && *index == *saved;
    }
};

}  // namespace alpacacore::catalog
