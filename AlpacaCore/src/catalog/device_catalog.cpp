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

#include <alpacacore/catalog/device_catalog.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <stdexcept>
#include <string>

namespace alpacacore::catalog {

namespace {

// Whether `url` names a scheme that is not http or https. "host:80/a" and
// "host/a?next=ftp://b" name none.
bool names_other_scheme(const std::string& url) {
    const std::size_t end = url.find("://");
    if (end == std::string::npos || url.find_first_of("/?#") < end) return false;
    std::string scheme = url.substr(0, end);
    std::transform(scheme.begin(), scheme.end(), scheme.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return scheme != "http" && scheme != "https";
}

bool matches_kind(FieldRef::Kind kind, const ConfigValue& v) {
    switch (kind) {
        case FieldRef::Kind::Bool:
            return std::holds_alternative<bool>(v);
        case FieldRef::Kind::Int:
            return std::holds_alternative<std::int64_t>(v);
        case FieldRef::Kind::Double:
            return std::holds_alternative<double>(v);
        case FieldRef::Kind::String:
            return std::holds_alternative<std::string>(v);
        case FieldRef::Kind::StringList:
            return std::holds_alternative<std::vector<std::string>>(v);
        case FieldRef::Kind::RecordList:
            return std::holds_alternative<std::vector<DeviceConfig>>(v);
    }
    return false;
}

// The result is a by-value parameter: a local returned by NRVO leaves its exception cleanup alone on the closing
// brace, which gcov counts as a line no test runs (#2896).
std::string allowed_list(const FieldRef& f, std::string s = {}) {
    for (const char* a : f.allowed_values) {
        if (!s.empty()) s += ", ";
        s += a;
    }
    return s;
}

// Applies the per-field rules to `in`, appending one message per failure.
// The returned config is the Persisted normalization; Api callers use only
// the messages. `out` starts as a copy of `in`, which every caller passes twice; a by-value parameter because a local
// returned by NRVO leaves its exception cleanup alone on the closing brace, which gcov counts as a line no test runs
// (#2896).
DeviceConfig normalize_fields(std::span<const FieldRef> fields, const DeviceConfig& in, const std::string& prefix,
                              std::vector<std::string>& messages, DeviceConfig out) {
    for (const FieldRef& f : fields) {
        const std::string name = prefix + f.key;
        const ConfigValue* v = in.find_value(f.key);
        ConfigValue widened;
        if (v && f.kind == FieldRef::Kind::Double && std::holds_alternative<std::int64_t>(*v)) {
            // JSON has one number type: an integer literal in a double field is a valid double.
            widened = static_cast<double>(std::get<std::int64_t>(*v));
            out.set(f.key, widened);
            v = &widened;
        }
        if (!v) {
            if (f.required) messages.push_back(name + " is required");
            continue;  // Persisted: stays absent
        }
        if (!matches_kind(f.kind, *v)) {
            messages.push_back(name + " has the wrong type");
            out.erase(f.key);
            continue;
        }
        if (f.kind == FieldRef::Kind::String && !f.allowed_values.empty()) {
            const std::string& s = std::get<std::string>(*v);
            bool ok = false;
            for (const char* a : f.allowed_values) ok = ok || s == a;
            if (!ok) {
                messages.push_back(name + " must be one of: " + allowed_list(f));
                out.set(f.key, f.default_value);
            }
        } else if (f.kind == FieldRef::Kind::Int || f.kind == FieldRef::Kind::Double) {
            const double d =
                f.kind == FieldRef::Kind::Int ? static_cast<double>(std::get<std::int64_t>(*v)) : std::get<double>(*v);
            if ((f.min && !(d >= *f.min)) || (f.max && !(d <= *f.max))) {
                std::string range = "out of range";
                if (f.min) {
                    range += " (min ";
                    range += format_bound(f.kind, *f.min);
                    range += ")";
                }
                if (f.max) {
                    range += " (max ";
                    range += format_bound(f.kind, *f.max);
                    range += ")";
                }
                std::string message = name;
                message += " is ";
                message += range;
                messages.push_back(std::move(message));
                out.erase(f.key);  // Persisted: dropped to unset
            }
        } else if (f.kind == FieldRef::Kind::String && (f.role == Role::Host || f.role == Role::PortPath)) {
            // open-astro#2292 (ADR 0007 rule 4): a host name or device path has a byte bound.
            const std::size_t limit = f.role == Role::Host ? kMaxHostBytes : kMaxPortPathBytes;
            const std::size_t size = std::get<std::string>(*v).size();
            if (size > limit) {
                messages.push_back(name + " is " + std::to_string(size) + " bytes; the limit is " +
                                   std::to_string(limit));
                // Persisted: kept, so the connect refuses it instead of an empty path auto-detecting.
            }
        } else if (f.kind == FieldRef::Kind::String && f.role == Role::Url) {
            const std::string& url = std::get<std::string>(*v);
            if (url.size() > kMaxUrlBytes) {
                messages.push_back(name + " is " + std::to_string(url.size()) + " bytes; the limit is " +
                                   std::to_string(kMaxUrlBytes));
            } else if (names_other_scheme(url)) {
                messages.push_back(name + " must be an http or https address");
            }
        } else if (f.kind == FieldRef::Kind::RecordList) {
            std::vector<DeviceConfig> records = std::get<std::vector<DeviceConfig>>(*v);
            for (std::size_t i = 0; i < records.size(); ++i) {
                records[i] = normalize_fields(f.record_fields, records[i], name + "[" + std::to_string(i) + "].",
                                              messages, records[i]);
            }
            out.set(f.key, std::move(records));
        }
    }
    return out;
}

// The result is a by-value parameter: a local returned by NRVO leaves its exception cleanup alone on the closing
// brace, which gcov counts as a line no test runs (#2896).
DeviceConfig sanitize_fields(std::span<const FieldRef> fields, const DeviceConfig& in, DeviceConfig out = {}) {
    for (const FieldRef& f : fields) {
        if (f.role == Role::Secret) continue;
        const ConfigValue* v = in.find_value(f.key);
        if (!v) continue;
        if (f.kind == FieldRef::Kind::RecordList) {
            if (const auto* records = std::get_if<std::vector<DeviceConfig>>(v)) {
                std::vector<DeviceConfig> kept;
                kept.reserve(records->size());
                for (const DeviceConfig& r : *records) kept.push_back(sanitize_fields(f.record_fields, r));
                out.set(f.key, std::move(kept));
            }
            continue;  // a record list holding anything else is dropped, not copied through
        }
        out.set(f.key, *v);
    }
    return out;
}

// The keys of the factories with a create or bind callable. The result is a by-value parameter: a local returned by
// NRVO leaves its exception cleanup alone on the closing brace, which gcov counts as a line no test runs (#2896).
template <typename Factories>
std::vector<DeviceKey> creatable_keys(const Factories& factories, std::vector<DeviceKey> keys = {}) {
    keys.reserve(factories.size());
    for (const auto& f : factories) {
        if (f.create || f.bind) keys.push_back(f.key);
    }
    return keys;
}

// The vendors with a callable lister, in registration order. By value as creatable_keys() is.
std::vector<std::string> vendors_with_lister(std::span<const DeviceCatalog::CameraRegistration> listers,
                                             std::vector<std::string> vendors = {}) {
    for (const auto& entry : listers) {
        if (entry.list) vendors.push_back(entry.vendor);
    }
    return vendors;
}

std::string describe_key(const DeviceKey& k) { return "'" + k.vendor + "' " + device_type_to_string(k.type); }

}  // namespace

// Formats a range bound for a message: an Int field without a fraction, a
// Double field in its shortest round-trip form (0.5, 100).
std::string format_bound(FieldRef::Kind kind, double bound) {
    if (kind == FieldRef::Kind::Int) return std::to_string(int_bound(bound));
    char buf[32];
    auto res = std::to_chars(buf, buf + sizeof(buf), bound);
    return std::string(buf, res.ptr);
}

std::vector<DescriptorView> DeviceCatalog::describe() const {
    std::vector<DescriptorView> views;
    views.reserve(schemas_.size());
    for (const Schema& s : schemas_) {
        views.push_back({s.key, s.display_name, s.build_option, find_factory(s.key) != nullptr, s.fields,
                         s.vendor_label, s.forget_dropped_selectors});
    }
    return views;
}

std::optional<DescriptorView> DeviceCatalog::describe(const DeviceKey& key) const {
    const Schema* s = find_schema(key);
    if (s == nullptr) return std::nullopt;
    return DescriptorView{s->key,
                          s->display_name,
                          s->build_option,
                          find_factory(s->key) != nullptr,
                          s->fields,
                          s->vendor_label,
                          s->forget_dropped_selectors};
}

std::vector<DeviceKey> DeviceCatalog::factory_keys() const { return creatable_keys(factories_); }

NormalizeResult DeviceCatalog::normalize(const DeviceKey& key, const DeviceConfig& in, Source source) const {
    NormalizeResult result;
    // #508 item 2: one fold rule. "Network" and "SERIAL" mean what their lower-case forms mean.
    DeviceConfig folded = in;
    fold_connection_type(folded);
    result.config = folded;
    const Schema* schema = find_schema(key);
    if (!schema) {
        std::string msg = "unknown device " + describe_key(key);
        if (source == Source::Api)
            result.rejection = msg;
        else
            result.warnings.push_back(msg);
        return result;
    }

    std::vector<std::string> messages;
    DeviceConfig normalized = normalize_fields(schema->fields, folded, "", messages, folded);
    if (source == Source::Api) {
        if (!messages.empty()) {
            result.rejection = messages.front();
            return result;
        }
        result.config = std::move(normalized);
    } else {
        if (schema->invalid_saved_index && !messages.empty()) {
            for (const auto& field : schema->fields) {
                if (field.role == Role::EnumerationIndex && folded.has(field.key) && !normalized.has(field.key)) {
                    normalized.set(field.key, *schema->invalid_saved_index);
                }
            }
        }
        result.warnings = std::move(messages);
        result.config = std::move(normalized);
    }

    if (schema->normalize) {
        NormalizeResult cross = schema->normalize(result.config, source);
        if (cross.rejection) {
            if (source == Source::Api) {
                result.rejection = std::move(cross.rejection);
                result.config = in;  // a rejection returns the config as given
                return result;
            }
            cross.warnings.push_back(*cross.rejection);
        }
        for (auto& w : cross.warnings) result.warnings.push_back(std::move(w));
        // A rejected Persisted config keeps the per-field result: the device must still register.
        if (!cross.rejection) result.config = std::move(cross.config);
    }
    return result;
}

DeviceConfig DeviceCatalog::sanitize(const DeviceKey& key, const DeviceConfig& in) const {
    const Schema* schema = find_schema(key);
    return schema ? sanitize_fields(schema->fields, in) : DeviceConfig{};
}

namespace {
// The factory for a key that has a schema, or the error create() and bind() share.
const Factory& require_factory(const Schema* schema, const Factory* factory, const DeviceKey& key) {
    if (!schema) {
        throw std::runtime_error("cannot create unknown device " + describe_key(key));
    }
    if (!factory) {
        throw std::runtime_error("device " + describe_key(key) + " is not available in this build (built without " +
                                 std::string(schema->build_option) + ")");
    }
    return *factory;
}
}  // namespace

std::unique_ptr<AlpacaDriver> DeviceCatalog::create(const DeviceKey& key, const DeviceConfig& normalized,
                                                    int device_number) const {
    const Factory& factory = require_factory(find_schema(key), find_factory(key), key);
    if (!factory.create) {
        throw std::runtime_error("device " + describe_key(key) + " is created through bind(), not create()");
    }
    return factory.create(normalized, device_number);
}

bool DeviceCatalog::has_bind(const DeviceKey& key) const {
    const Factory* factory = find_factory(key);
    return factory && factory->bind;
}

BindResult DeviceCatalog::bind(const DeviceKey& key, const DeviceConfig& normalized, int device_number,
                               const BindContext& context) const {
    const Factory& factory = require_factory(find_schema(key), find_factory(key), key);
    if (factory.bind) return factory.bind(normalized, device_number, context);
    BindResult result;
    result.driver = factory.create(normalized, device_number);
    return result;
}

void DeviceCatalog::add(Schema schema) {
    for (Schema& s : schemas_) {
        if (s.key == schema.key) {
            s = std::move(schema);
            return;
        }
    }
    schemas_.push_back(std::move(schema));
}

void DeviceCatalog::add(Factory factory) {
    for (Factory& f : factories_) {
        if (f.key == factory.key) {
            f = std::move(factory);
            return;
        }
    }
    factories_.push_back(std::move(factory));
}

void DeviceCatalog::add_thermal_camera_lister(std::string vendor, ThermalCameraLister lister) {
    for (auto& entry : thermal_camera_listers_) {
        if (entry.first == vendor) {
            entry.second = std::move(lister);
            return;
        }
    }
    thermal_camera_listers_.emplace_back(std::move(vendor), std::move(lister));
}

std::optional<std::vector<util::ThermalCameraCandidate>> DeviceCatalog::list_thermal_cameras(
    std::string_view vendor) const {
    for (const auto& entry : thermal_camera_listers_) {
        if (entry.first == vendor && entry.second) return entry.second();
    }
    return std::nullopt;
}

void DeviceCatalog::add_camera_lister(std::string vendor, CameraLister lister, CameraListingPolicy policy) {
    for (auto& entry : camera_listers_) {
        if (entry.vendor == vendor) {
            entry.list = std::move(lister);
            entry.policy = std::move(policy);
            return;
        }
    }
    camera_listers_.push_back({std::move(vendor), std::move(lister), std::move(policy)});
}

std::optional<std::vector<AttachedCamera>> DeviceCatalog::list_cameras(std::string_view vendor) const {
    for (const auto& entry : camera_listers_) {
        if (entry.vendor == vendor && entry.list) return entry.list();
    }
    return std::nullopt;
}

std::vector<std::string> DeviceCatalog::camera_lister_vendors() const { return vendors_with_lister(camera_listers_); }

void DeviceCatalog::add_usb_serial_identity(UsbSerialIdentity identity) {
    usb_serial_identities_.push_back(std::move(identity));
}

void DeviceCatalog::add_hid_lister(DeviceKey key, HidLister lister) {
    for (auto& entry : hid_listers_) {
        if (entry.first == key) {
            entry.second = std::move(lister);
            return;
        }
    }
    hid_listers_.emplace_back(std::move(key), std::move(lister));
}

void DeviceCatalog::add_network_adapter_finder(std::string vendor, NetworkAdapterFinder finder) {
    for (auto& entry : network_adapter_finders_) {
        if (entry.first == vendor) {
            entry.second = std::move(finder);
            return;
        }
    }
    network_adapter_finders_.emplace_back(std::move(vendor), std::move(finder));
}

bool DeviceCatalog::has_network_adapter_finder(std::string_view vendor) const {
    return std::any_of(network_adapter_finders_.begin(), network_adapter_finders_.end(),
                       [&](const auto& entry) { return entry.first == vendor && entry.second; });
}

std::optional<std::vector<FoundNetworkAdapter>> DeviceCatalog::find_network_adapters(std::string_view vendor) const {
    for (const auto& entry : network_adapter_finders_) {
        if (entry.first == vendor && entry.second) return entry.second();
    }
    return std::nullopt;
}

const Schema* DeviceCatalog::find_schema(const DeviceKey& key) const {
    for (const Schema& s : schemas_) {
        if (s.key == key) return &s;
    }
    return nullptr;
}

const Factory* DeviceCatalog::find_factory(const DeviceKey& key) const {
    for (const Factory& f : factories_) {
        // A factory with nothing to call is not a factory: describe().available and create() must agree.
        if (f.key == key) return (f.create || f.bind) ? &f : nullptr;
    }
    return nullptr;
}

}  // namespace alpacacore::catalog
