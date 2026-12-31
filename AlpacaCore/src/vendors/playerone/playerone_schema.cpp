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

// The Player One schemas (camera, Phoenix filter wheel, thermal switch). No
// vendor header: compiles in every build (including vendors-OFF), so
// `available` in GET /management/v1/devicecatalog reflects only whether a
// factory is registered.

#include <algorithm>
#include <functional>
#include <string>

#include "../../catalog/builtin_descriptors.h"
#include "camera_identity_text.h"
#include "playerone_fields.h"

namespace alpacacore::catalog {

namespace {

// Two words, so the router's first-word default would say "Player".
constexpr std::string_view kPlayerOneLabel = "Player One";
constexpr std::string_view kPlayerOneBuildOption = "ALPACACORE_ENABLE_PLAYERONE";

bool valid_camera_text(const std::string& serial, std::size_t limit = 64) {
    const bool control_bytes = std::any_of(serial.begin(), serial.end(), [](char ch) {
        const auto byte = static_cast<unsigned char>(ch);
        return byte < 0x20 || byte == 0x7f;
    });
    return !control_bytes && serial.size() <= limit;
}

// The serial reaches log lines and the connect refusal a client reads, so it
// carries no control bytes; a stored entry with one loses it and binds by index.
NormalizeResult normalize_playerone_switch(const DeviceConfig& in, Source source) {
    NormalizeResult result;
    result.config = in;
    const std::string serial = in.get(kPlayerOneSerial);
    if (!valid_camera_text(serial)) {
        if (source == Source::Api) {
            result.rejection = "Invalid value for serialNumber";
            return result;
        }
        result.warnings.emplace_back("Ignoring invalid serialNumber in the stored entry");
        result.config.erase(kPlayerOneSerial.key);
    }
    return result;
}

void add_schema(DeviceCatalog& catalog, DeviceType type, std::string_view display_name,
                const std::vector<FieldRef>& fields,
                std::function<NormalizeResult(const DeviceConfig&, Source)> normalize = {}) {
    Schema schema;
    schema.key = DeviceKey{"playerone", type};
    schema.display_name = display_name;
    schema.build_option = kPlayerOneBuildOption;
    schema.fields = fields;
    schema.vendor_label = kPlayerOneLabel;
    schema.normalize = std::move(normalize);
    catalog.add(std::move(schema));
}

// Pass the result by value so the compiler does not leave exception-only NRVO cleanup on the closing brace.
NormalizeResult validate_camera_identity(NormalizeResult result, Source source) {
    const auto report = [&](const char* message) {
        if (source == Source::Persisted)
            result.warnings.emplace_back(message);
        else if (!result.rejection)
            result.rejection = message;
    };
    // A serial selects the unit on its own. Repair an unused index to its default so
    // editing the form does not require an index change that would clear the serial.
    if (source == Source::Persisted && !result.config.get(kPlayerOneCameraSerial).empty() &&
        result.config.get(kPlayerOneCameraIndex) == kPlayerOneCameraIndex.invalid_saved_value)
        result.config.set(kPlayerOneCameraIndex.key, kPlayerOneCameraIndex.default_value);
    // Keep malformed serials pinned so a damaged saved entry never selects by index.
    if (!vendor::playerone::valid_identity_text(result.config.get(kPlayerOneCameraSerial)))
        report("Invalid value for serialNumber");
    if (!vendor::playerone::valid_identity_text(result.config.get(kPlayerOneCameraName),
                                                vendor::playerone::kMaxCameraName)) {
        report("Invalid value for cameraName");
        if (source == Source::Persisted) result.config.erase(kPlayerOneCameraName.key);
    }
    return result;
}

}  // namespace

NormalizeResult normalize_playerone_camera(const DeviceConfig& in, Source source) {
    return validate_camera_identity({in, {}, {}}, source);
}

void register_playerone_schema(DeviceCatalog& catalog) {
    add_schema(catalog, DeviceType::Camera, "Player One Camera", playerone_camera_fields(), normalize_playerone_camera);
    add_schema(catalog, DeviceType::FilterWheel, "Player One Phoenix Filter Wheel", playerone_filterwheel_fields());
    add_schema(catalog, DeviceType::Switch, "Player One Thermal Switch (dew heater/fan)", playerone_switch_fields(),
               normalize_playerone_switch);
}

}  // namespace alpacacore::catalog
