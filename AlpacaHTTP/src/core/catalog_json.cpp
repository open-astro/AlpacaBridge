// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#include "catalog_json.h"

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/catalog/saved_entry.h>
#include <alpacacore/util/error_handling.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "../http/device_call.h"  // to_lower_copy

namespace alpacahttp::catalog_json {

namespace {

using alpacacore::AlpacaException;
using alpacacore::catalog::ConfigValue;
using alpacacore::catalog::DeviceConfig;
using alpacacore::catalog::FieldRef;
using alpacacore::catalog::int_bound;
using alpacacore::catalog::Role;

[[noreturn]] void throw_wrong_type(const std::string& name, const nlohmann::json& value) {
    throw AlpacaException(
        std::string("Device config field '") + name + "' has the wrong type (got " + value.type_name() + ")",
        alpacacore::AlpacaError::InvalidValue);
}

// An Int field given a fractional number or a boolean: the value is the wrong
// shape of number, not the wrong kind of JSON, so say what the field needs and
// what it got (`9600.5`, `true`).
[[noreturn]] void throw_not_whole_number(const std::string& name, const nlohmann::json& value) {
    throw AlpacaException(
        std::string("Device config field '") + name + "' must be a whole number (got " + value.dump() + ")",
        alpacacore::AlpacaError::InvalidValue);
}

// A JSON float with no fractional part that fits an int64 (e.g. 1.0), as the
// integer it holds; get_int() accepts that shape. Anything else,
// including 1.5 and a JSON true/false (which the old router read took as 1/0),
// is not a whole number here.
std::optional<std::int64_t> whole_number(const nlohmann::json& v) {
    if (!v.is_number_float()) return std::nullopt;
    const double d = v.get<double>();
    // 2^63 is exact as a double; the int64 range is [-2^63, 2^63).
    constexpr double kTwo63 = 9223372036854775808.0;
    if (!(d >= -kTwo63 && d < kTwo63) || d != std::trunc(d)) return std::nullopt;
    return static_cast<std::int64_t>(d);
}

// An unsigned JSON integer above INT64_MAX: get<std::int64_t>() would wrap it to a negative number.
bool exceeds_int64(const nlohmann::json& v) {
    return v.is_number_unsigned() &&
           v.get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
}

DeviceConfig config_from_json_fields(const nlohmann::json& object, std::span<const FieldRef> fields,
                                     const std::string& prefix, std::vector<const FieldRef*>* unreadable = nullptr) {
    DeviceConfig out;
    for (const FieldRef& f : fields) {
        const std::string name = prefix + f.key;
        const auto it = object.find(f.key);
        if (it == object.end() || it->is_null()) continue;  // absent or null: no entry (#388)
        const nlohmann::json& v = *it;
        switch (f.kind) {
            case FieldRef::Kind::Bool:
                if (!v.is_boolean()) throw_wrong_type(name, v);
                out.set(f.key, v.get<bool>());
                break;
            case FieldRef::Kind::Int:
                if (v.is_number_integer() && !exceeds_int64(v)) {
                    out.set(f.key, v.get<std::int64_t>());
                } else if (const auto whole = whole_number(v)) {
                    out.set(f.key, *whole);
                } else if (unreadable && f.repair_saved) {
                    unreadable->push_back(&f);
                } else if (v.is_boolean() || (v.is_number_float() && std::isfinite(v.get<double>()) &&
                                              v.get<double>() != std::trunc(v.get<double>()))) {
                    throw_not_whole_number(name, v);
                } else {
                    throw_wrong_type(name, v);
                }
                break;
            case FieldRef::Kind::Double:
                if (!v.is_number()) throw_wrong_type(name, v);
                if (v.is_number_integer() && !exceeds_int64(v))
                    out.set(f.key, v.get<std::int64_t>());
                else
                    out.set(f.key, v.get<double>());
                break;
            case FieldRef::Kind::String:
                if (!v.is_string() && unreadable && f.repair_saved) {
                    unreadable->push_back(&f);
                    break;
                }
                if (!v.is_string()) throw_wrong_type(name, v);
                out.set(f.key, v.get<std::string>());
                break;
            case FieldRef::Kind::StringList: {
                if (!v.is_array()) throw_wrong_type(name, v);
                std::vector<std::string> list;
                list.reserve(v.size());
                for (const auto& elem : v) {
                    if (!elem.is_string()) throw_wrong_type(name, elem);
                    list.push_back(elem.get<std::string>());
                }
                out.set(f.key, std::move(list));
                break;
            }
            case FieldRef::Kind::RecordList: {
                if (!v.is_array()) throw_wrong_type(name, v);
                std::vector<DeviceConfig> records;
                records.reserve(v.size());
                for (std::size_t i = 0; i < v.size(); ++i) {
                    const nlohmann::json& elem = v[i];
                    if (!elem.is_object()) throw_wrong_type(name, elem);
                    records.push_back(
                        config_from_json_fields(elem, f.record_fields, name + "[" + std::to_string(i) + "]."));
                }
                out.set(f.key, std::move(records));
                break;
            }
        }
    }
    return out;
}

nlohmann::json value_to_json(const ConfigValue& value) {
    return std::visit(
        [](const auto& held) -> nlohmann::json {
            using T = std::decay_t<decltype(held)>;
            if constexpr (std::is_same_v<T, std::vector<DeviceConfig>>) {
                nlohmann::json arr = nlohmann::json::array();
                for (const DeviceConfig& record : held) arr.push_back(json_from_config(record));
                return arr;
            } else {
                return nlohmann::json(held);
            }
        },
        value);
}

const char* kind_to_string(FieldRef::Kind kind) {
    switch (kind) {
        case FieldRef::Kind::Bool:
            return "bool";
        case FieldRef::Kind::Int:
            return "int";
        case FieldRef::Kind::Double:
            return "double";
        case FieldRef::Kind::String:
            return "string";
        case FieldRef::Kind::StringList:
            return "stringList";
        case FieldRef::Kind::RecordList:
            return "recordList";
    }
    return "string";
}

const char* role_to_string(Role role) {
    switch (role) {
        case Role::Plain:
            return "Plain";
        case Role::EnumerationIndex:
            return "EnumerationIndex";
        case Role::DeviceId:
            return "DeviceId";
        case Role::PortPath:
            return "PortPath";
        case Role::Host:
            return "Host";
        case Role::Secret:
            return "Secret";
        case Role::Discriminator:
            return "Discriminator";
        case Role::Url:
            return "Url";
    }
    return "Plain";
}

// field_to_json calls this for string and record lists.
bool default_is_empty_list(const FieldRef& f) {
    if (f.kind == FieldRef::Kind::StringList) {
        return std::get<std::vector<std::string>>(f.default_value).empty();
    }
    return std::get<std::vector<DeviceConfig>>(f.default_value).empty();
}

nlohmann::json field_to_json(const FieldRef& f) {
    nlohmann::json j;
    j["key"] = f.key;
    j["type"] = kind_to_string(f.kind);
    const bool is_list = f.kind == FieldRef::Kind::StringList || f.kind == FieldRef::Kind::RecordList;
    if (!is_list || !default_is_empty_list(f)) {
        j["default"] = value_to_json(f.default_value);
    }
    j["required"] = f.required;
    j["secret"] = f.role == Role::Secret;
    j["role"] = role_to_string(f.role);
    if (f.min || f.max) {
        nlohmann::json range = nlohmann::json::object();
        if (f.kind == FieldRef::Kind::Int) {
            if (f.min) range["min"] = int_bound(*f.min);
            if (f.max) range["max"] = int_bound(*f.max);
        } else {
            if (f.min) range["min"] = *f.min;
            if (f.max) range["max"] = *f.max;
        }
        j["range"] = std::move(range);
    }
    if (!f.allowed_values.empty()) {
        nlohmann::json values = nlohmann::json::array();
        for (const char* v : f.allowed_values) values.push_back(std::string(v));
        j["enum"] = std::move(values);
    }
    if (f.applies_when) {
        j["appliesWhen"] = {{"key", f.applies_when->discriminator_key}, {"value", f.applies_when->value}};
    }
    if (f.kind == FieldRef::Kind::RecordList) {
        nlohmann::json nested = nlohmann::json::array();
        for (const FieldRef& rf : f.record_fields) nested.push_back(field_to_json(rf));
        j["fields"] = std::move(nested);
    }
    return j;
}

}  // namespace

alpacacore::catalog::DeviceConfig config_from_json(const nlohmann::json& json,
                                                   std::span<const alpacacore::catalog::FieldRef> fields) {
    return config_from_json_fields(json, fields, "");
}

alpacacore::catalog::DeviceConfig config_from_json(const nlohmann::json& json,
                                                   const alpacacore::catalog::Schema& schema) {
    return config_from_json(json, schema.fields);
}

// A JSON number as an int: a JSON integer inside int, or a finite float with
// no fraction (a hand-written 3.0) inside int. nullopt for anything else, so
// no caller narrows with get<int>(), which wraps 2^32 to 0 and cuts 3.5 to 3
// (ADR 0007 rule 4).
std::optional<int> whole_json_int(const nlohmann::json& value) {
    if (value.is_number_unsigned()) {
        const auto v = value.get<std::uint64_t>();
        if (!std::in_range<int>(v)) return std::nullopt;
        return static_cast<int>(v);
    }
    if (value.is_number_integer()) {
        const auto v = value.get<std::int64_t>();
        if (!std::in_range<int>(v)) return std::nullopt;
        return static_cast<int>(v);
    }
    if (value.is_number_float()) {
        const double d = value.get<double>();
        if (!std::isfinite(d) || d != std::trunc(d) || d < static_cast<double>(std::numeric_limits<int>::min()) ||
            d > static_cast<double>(std::numeric_limits<int>::max())) {
            return std::nullopt;
        }
        return static_cast<int>(d);
    }
    return std::nullopt;
}

nlohmann::json value_or_default(const nlohmann::json& config, const FieldRef& field) {
    return has_value(config, field.key) ? config.at(field.key) : value_to_json(field.default_value);
}

bool has_value(const nlohmann::json& config, const char* key) {
    const auto it = config.find(key);
    return it != config.end() && !it->is_null();
}

std::string get_string(const nlohmann::json& config, const char* key) {
    const auto it = config.find(key);
    if (it == config.end() || it->is_null()) {
        return {};
    }
    if (!it->is_string()) {
        throw_wrong_type(key, *it);
    }
    return it->get<std::string>();
}

int get_int(const nlohmann::json& config, const char* key, int fallback) {
    const auto it = config.find(key);
    if (it == config.end() || it->is_null()) {
        return fallback;
    }
    if (it->is_number()) {
        if (const auto v = whole_json_int(*it)) return *v;
        throw AlpacaException(std::string("Device config field '") + key + "' must be a whole number inside int",
                              alpacacore::AlpacaError::InvalidValue);
    }
    throw_wrong_type(key, *it);
}

namespace {

// `out` comes in as an empty object, by value: a local returned by name would
// leave its exception cleanup on the closing brace, a line no input reaches (#2897).
nlohmann::json json_from_config_into(nlohmann::json out, const alpacacore::catalog::DeviceConfig& config) {
    for (const auto& [key, value] : config.entries()) {
        out[key] = value_to_json(value);
    }
    return out;
}

}  // namespace

nlohmann::json json_from_config(const alpacacore::catalog::DeviceConfig& config) {
    return json_from_config_into(nlohmann::json::object(), config);
}

nlohmann::json describe_json(const alpacacore::catalog::DeviceCatalog& catalog) {
    auto views = catalog.describe();
    std::sort(views.begin(), views.end(), [](const auto& a, const auto& b) {
        if (a.key.vendor != b.key.vendor) return a.key.vendor < b.key.vendor;
        return to_lower_copy(std::string(alpacacore::device_type_to_string(a.key.type))) <
               to_lower_copy(std::string(alpacacore::device_type_to_string(b.key.type)));
    });

    nlohmann::json out = nlohmann::json::array();
    for (const auto& view : views) {
        nlohmann::json descriptor;
        descriptor["vendor"] = view.key.vendor;
        descriptor["deviceType"] = to_lower_copy(std::string(alpacacore::device_type_to_string(view.key.type)));
        descriptor["displayName"] = std::string(view.display_name);
        if (!view.vendor_label.empty()) descriptor["vendorLabel"] = std::string(view.vendor_label);
        descriptor["available"] = view.available;
        descriptor["buildOption"] = std::string(view.build_option);
        nlohmann::json fields = nlohmann::json::array();
        for (const auto& f : view.fields) fields.push_back(field_to_json(f));
        descriptor["fields"] = std::move(fields);
        out.push_back(std::move(descriptor));
    }
    return out;
}

static bool camera_selector(const FieldRef& field) {
    using alpacacore::catalog::Role;
    return field.role == Role::EnumerationIndex || field.role == Role::DeviceId;
}

NormalizedEntry normalize_entry(const alpacacore::catalog::DeviceCatalog& catalog,
                                const alpacacore::catalog::DescriptorView& view, const nlohmann::json& entry,
                                alpacacore::catalog::Source source) {
    if (source == alpacacore::catalog::Source::Api) {
        auto result = catalog.normalize(view.key, config_from_json(entry, view.fields), source);
        // Camera SDKs consume int selectors. Some older descriptors accept all
        // int64 values, so check before the factory can narrow one to another unit.
        if (!result.rejection && view.key.type == alpacacore::DeviceType::Camera) {
            for (const auto& field : view.fields) {
                if (camera_selector(field) && field.kind == FieldRef::Kind::Int) (void)get_int(entry, field.key, 0);
            }
        }
        return {std::move(result)};
    }
    std::vector<const FieldRef*> unreadable;
    const auto decoded = config_from_json_fields(entry, view.fields, "", &unreadable);
    alpacacore::catalog::SavedEntry saved(catalog, view, decoded, unreadable);
    auto corrections = nlohmann::json::object();
    for (const auto& key : saved.corrections) {
        const auto* value = saved.result.config.find_value(key);
        corrections[key] = value ? value_to_json(*value) : nlohmann::json(nullptr);
    }
    return {std::move(saved.result), std::move(corrections)};
}

// A repaired unpinned camera must have a usable selector declared by its
// descriptor. Never narrow a browser-rounded index to a different camera.
static void require_camera_repair(std::span<const FieldRef> fields, const nlohmann::json& config) {
    using alpacacore::catalog::Role;
    bool selected = false;
    for (const auto& field : fields) {
        if (!has_value(config, field.key)) continue;
        if (std::string_view(field.key) == "serialNumber" ||
            (field.role == Role::DeviceId && field.kind == FieldRef::Kind::String)) {
            if (!get_string(config, field.key).empty()) selected = true;
        } else if (camera_selector(field)) {
            if (get_int(config, field.key, -1) >= 0) selected = true;
        }
    }
    if (!selected)
        throw AlpacaException("Enter a camera serial, ID or index. To use the displayed index, re-enter it.",
                              alpacacore::AlpacaError::InvalidValue);
}

void prepare_edit(const alpacacore::catalog::DeviceCatalog& catalog, const nlohmann::json& expected,
                  const nlohmann::json* saved, nlohmann::json& config) {
    if (to_lower_copy(get_string(expected, "deviceType")) != "camera") return;
    const bool snapshot = has_value(expected, "serialNumber");
    // A minimal replaces object names only the slot. Its stored selectors
    // still need validation, even without a browser snapshot to compare.
    const bool has_marker = has_value(expected, "damagedSerial");
    if (has_marker && !expected.at("damagedSerial").is_boolean())
        throw_wrong_type("damagedSerial", expected.at("damagedSerial"));
    const bool repairing_serial = has_marker && expected.at("damagedSerial").get<bool>();
    if (!snapshot && !repairing_serial && !saved) return;
    const bool damaged_serial = saved && has_value(*saved, "serialNumber") && !saved->at("serialNumber").is_string();
    const auto serial = saved && !damaged_serial ? get_string(*saved, "serialNumber") : std::string{};
    const auto id = get_string(expected, "uniqueId");
    const auto vendor = get_string(expected, "vendor");
    const auto stored_vendor = saved ? get_string(*saved, "vendor") : std::string{};
    const alpacacore::catalog::DeviceKey key{stored_vendor, alpacacore::DeviceType::Camera};
    const auto view = catalog.describe(key);
    const bool camera = get_string(config, "deviceType") == "camera";
    const auto vendor_now = get_string(config, "vendor");
    const bool same_camera_vendor = camera && vendor_now == stored_vendor;
    // Before the first connection the SDK ID or index selects the camera. Their
    // defaults differ by vendor, and a slot keeps its UniqueID across edits.
    const auto stale = [] {
        throw alpacacore::AlpacaException("The camera entry changed. Reopen the edit form.",
                                          alpacacore::AlpacaError::InvalidOperation);
    };
    if (!saved || (repairing_serial && !damaged_serial) ||
        (snapshot && (damaged_serial || get_string(expected, "serialNumber") != serial)) ||
        (!id.empty() && get_string(*saved, "uniqueId") != id) || (!vendor.empty() && stored_vendor != vendor))
        stale();
    bool needs_selection = damaged_serial || !serial.empty();
    if (serial.empty() && view) {
        for (const auto& field : view->fields) {
            if (!camera_selector(field)) continue;
            const auto original = value_or_default(*saved, field);
            if (field.kind == FieldRef::Kind::Int && original != value_to_json(field.default_value) &&
                whole_json_int(original).value_or(-1) < 0)
                needs_selection = true;
            if (!has_value(expected, field.key)) continue;
            const auto& seen = expected.at(field.key);
            // Compare oversized numbers as JavaScript saw them. Any repaired
            // index is representable exactly and cannot equal the rounded one.
            if (original.is_number() && seen.is_number() && std::abs(seen.get<double>()) >= 0x1p53) {
                if (original.get<double>() != seen.get<double>()) stale();
            } else if (original != seen) {
                stale();
            }
        }
    }
    // Changing brands can still use the same SDK slots (Player One and iCAM).
    // Check the target's selectors before dropping the previous serial.
    if (camera && needs_selection) {
        const auto target = catalog.describe({vendor_now, alpacacore::DeviceType::Camera});
        if (target && std::ranges::any_of(target->fields, camera_selector))
            require_camera_repair(target->fields, config);
    }
    const auto name = saved->find("cameraName");
    if (!serial.empty() && name != saved->end() && name->is_string() && !has_value(config, "cameraName") &&
        same_camera_vendor && get_string(config, "serialNumber") == serial) {
        // The raw file may still contain a model the schema dropped at startup.
        alpacacore::catalog::DeviceConfig learned;
        learned.set("cameraName", name->get<std::string>());
        const auto normalized = catalog.normalize(key, learned, alpacacore::catalog::Source::Persisted);
        if (const auto* model = normalized.config.find_value("cameraName"))
            config["cameraName"] = std::get<std::string>(*model);
    }
}

}  // namespace alpacahttp::catalog_json
