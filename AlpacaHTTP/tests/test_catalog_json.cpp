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

// The JSON bridge of the device catalog (open-astro#664, Part A), over the
// test descriptor in test_catalog_descriptor.h. Hand-rolled EXPECT tests,
// like the other AlpacaHTTP suites. No vendor header, no hardware.
//
// Contracts pinned here (each is stated in core/catalog_json.h):
//   1. config_from_json converts only declared keys; undeclared keys drop.
//   2. A JSON null or an absent key produces no entry, inside records too (#388).
//   3. A value of the wrong JSON kind throws AlpacaException(InvalidValue) whose
//      message names the field the way catalog_json::get_string() does; a nested field is
//      named with its index, "ports[1].name". The check is on the JSON kind,
//      not on nlohmann's get<>(): a bool converts to int64 there, so `true` in
//      an int field must still be refused.
//   4. A JSON integer in a double field is accepted and stored as the integer;
//      DeviceCatalog::normalize widens it, so the round trip stays exact.
//   5. json_from_config(config_from_json(j)) == j restricted to declared,
//      non-null keys.
//   6. describe_json emits exactly the Part B shape, ordered by vendor then
//      device type, integer range bounds for int fields, and `default` only
//      where the field has one (scalars always; lists only when non-empty).

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/error_handling.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <variant>
#include <vector>

#include "core/catalog_json.h"
#include "test_assert.h"
#include "test_catalog_descriptor.h"

namespace {

namespace cj = alpacahttp::catalog_json;
namespace tc = alpacahttp::test_catalog;
// AlpacaError is a namespace of int constants, not a type: a using-declaration
// cannot name it (unlike AlpacaException below), only a namespace alias can.
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::catalog::DeviceCatalog;
using alpacacore::catalog::DeviceConfig;
using alpacacore::catalog::Source;

// Runs the bridge over `text` and returns the InvalidValue message, or "" when
// nothing was thrown (which the caller EXPECTs against).
std::string invalid_value_message(const std::string& text) {
    try {
        (void)cj::config_from_json(nlohmann::json::parse(text), tc::make_schema());
    } catch (const AlpacaException& e) {
        EXPECT(e.error_code() == AlpacaError::InvalidValue);
        return e.what();
    }
    return "";
}

std::set<std::string> keys_of(const nlohmann::json& object) {
    std::set<std::string> keys;
    for (auto it = object.begin(); it != object.end(); ++it) keys.insert(it.key());
    return keys;
}

const nlohmann::json& field_named(const nlohmann::json& descriptor, const std::string& key) {
    for (const auto& f : descriptor.at("fields")) {
        if (f.at("key") == key) return f;
    }
    static const nlohmann::json none;
    return none;
}

}  // namespace

int main() {
    const auto schema = tc::make_schema();

    {
        // case: camera edits check SDK IDs and discard malformed stored models
        DeviceCatalog catalog;
        alpacacore::catalog::register_builtin_schemas(catalog);
        nlohmann::json expected = {
            {"vendor", "zwo"}, {"deviceType", "camera"}, {"serialNumber", ""}, {"cameraIndex", -1}, {"cameraId", 17}};
        auto saved = expected;
        saved.erase("cameraIndex");
        auto candidate = expected;
        cj::prepare_edit(catalog, expected, &saved, candidate);
        saved["cameraId"] = 18;
        try {
            cj::prepare_edit(catalog, expected, &saved, candidate);
            EXPECT(false);
        } catch (const AlpacaException& error) {
            EXPECT(error.error_code() == AlpacaError::InvalidOperation);
        }
        expected = {
            {"vendor", "gphoto"}, {"deviceType", "camera"}, {"serialNumber", ""}, {"cameraIndex", 9007199254740992LL}};
        saved = expected;
        saved["cameraIndex"] = 9007199254740993LL;
        candidate = expected;
        candidate.erase("cameraIndex");
        candidate["serialNumber"] = "ignored";
        try {
            cj::prepare_edit(catalog, expected, &saved, candidate);
            EXPECT(false);
        } catch (const AlpacaException& error) {
            EXPECT(error.error_code() == AlpacaError::InvalidValue);
        }
        for (const auto* vendor : {"playerone", "ioptron", "qhy"}) {
            const nlohmann::json damaged = {
                {"vendor", vendor}, {"deviceType", "camera"}, {"serialNumber", ""}, {"cameraIndex", -1}};
            candidate = damaged;
            candidate.erase("cameraIndex");
            const nlohmann::json partial = {{"deviceType", "Camera"}, {"deviceNumber", 17}};
            try {
                cj::prepare_edit(catalog, partial, &damaged, candidate);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidValue);
            }
            candidate["cameraIndex"] = 0;
            cj::prepare_edit(catalog, damaged, &damaged, candidate);
        }
        for (const auto& view : catalog.describe()) {
            if (view.key.type != alpacacore::DeviceType::Camera) continue;
            const auto declares = [&](std::string_view key) {
                return std::ranges::any_of(view.fields, [&](const auto& field) { return field.key == key; });
            };
            if (!declares("serialNumber") || !declares("cameraIndex")) continue;
            const nlohmann::json minimal = {{"deviceType", "camera"}, {"deviceNumber", 17}};
            const nlohmann::json damaged = {
                {"vendor", view.key.vendor}, {"deviceType", "camera"}, {"serialNumber", "bad\nserial"}};
            nlohmann::json repair = {{"vendor", view.key.vendor}, {"deviceType", "camera"}};
            try {
                cj::prepare_edit(catalog, minimal, &damaged, repair);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidValue);
            }
            repair["cameraIndex"] = 0;
            cj::prepare_edit(catalog, minimal, &damaged, repair);
            auto pinned = damaged;
            pinned["serialNumber"] = "SN17";
            cj::prepare_edit(catalog, pinned, &pinned, repair);
            repair.erase("cameraIndex");
            for (const auto& replaces : {minimal, pinned}) {
                try {
                    cj::prepare_edit(catalog, replaces, &pinned, repair);
                    EXPECT(false);
                } catch (const AlpacaException& error) {
                    EXPECT(error.error_code() == AlpacaError::InvalidValue);
                }
            }
        }
        for (const auto* vendor : {"playerone", "ioptron"}) {
            const nlohmann::json pin = {{"vendor", vendor}, {"deviceType", "camera"}, {"serialNumber", "SN17"}};
            const auto* other = std::string_view(vendor) == "playerone" ? "ioptron" : "playerone";
            nlohmann::json change = {{"vendor", other}, {"deviceType", "camera"}};
            try {
                cj::prepare_edit(catalog, pin, &pin, change);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidValue);
            }
            auto inherited = pin;
            inherited["vendor"] = "gphoto";
            try {
                cj::prepare_edit(catalog, pin, &pin, inherited);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidValue);
            }
            auto missing = pin;
            missing.erase("serialNumber");
            missing["cameraIndex"] = -1;
            try {
                cj::prepare_edit(catalog, missing, &missing, change);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidValue);
            }
            change["cameraIndex"] = 0;
            cj::prepare_edit(catalog, pin, &pin, change);
        }
        for (const auto* vendor : {"qhy", "zwo"}) {
            expected["vendor"] = vendor;
            saved["vendor"] = vendor;
            candidate = expected;
            candidate.erase("cameraIndex");
            candidate["cameraId"] = std::string_view(vendor) == "qhy" ? nlohmann::json("QHY-17") : nlohmann::json(17);
            cj::prepare_edit(catalog, expected, &saved, candidate);
        }
        for (const auto* vendor : {"touptek", "altair"}) {
            expected = {{"vendor", vendor},
                        {"deviceType", "camera"},
                        {"serialNumber", ""},
                        {"cameraIndex", 9007199254740992LL}};
            saved = expected;
            saved["cameraIndex"] = 9007199254740993LL;
            const auto view = catalog.describe({vendor, alpacacore::DeviceType::Camera});
            EXPECT(view.has_value());
            try {
                (void)cj::normalize_entry(catalog, *view, {{"cameraIndex", 4294967296LL}}, Source::Api);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidValue);
            }
            for (const auto& invalid : nlohmann::json::array({-1, nullptr, 9007199254740992LL})) {
                candidate = expected;
                candidate["cameraIndex"] = invalid;
                try {
                    cj::prepare_edit(catalog, expected, &saved, candidate);
                    EXPECT(false);
                } catch (const AlpacaException& error) {
                    EXPECT(error.error_code() == AlpacaError::InvalidValue);
                }
            }
            candidate.erase("cameraIndex");
            candidate["serialNumber"] = "replacement";
            cj::prepare_edit(catalog, expected, &saved, candidate);
            candidate = {{"vendor", "qhy"}, {"deviceType", "camera"}, {"cameraId", "QHY-17"}};
            cj::prepare_edit(catalog, expected, &saved, candidate);
            candidate = expected;
            candidate["cameraIndex"] = 1;
            cj::prepare_edit(catalog, expected, &saved, candidate);
            saved = candidate;
            candidate["cameraIndex"] = 0;
            try {
                cj::prepare_edit(catalog, expected, &saved, candidate);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidOperation);
            }
            const nlohmann::json minimal = {{"deviceType", "camera"}, {"deviceNumber", 17}};
            saved["serialNumber"] = 123;
            candidate.erase("cameraIndex");
            try {
                cj::prepare_edit(catalog, minimal, &saved, candidate);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidValue);
            }
            candidate["cameraIndex"] = 0;
            cj::prepare_edit(catalog, minimal, &saved, candidate);
            auto repair_snapshot = minimal;
            repair_snapshot["damagedSerial"] = nullptr;
            cj::prepare_edit(catalog, repair_snapshot, &saved, candidate);
            repair_snapshot["damagedSerial"] = "true";
            try {
                cj::prepare_edit(catalog, repair_snapshot, &saved, candidate);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidValue);
            }
            repair_snapshot["damagedSerial"] = true;
            cj::prepare_edit(catalog, repair_snapshot, &saved, candidate);
            expected["cameraIndex"] = saved.at("cameraIndex");
            try {
                cj::prepare_edit(catalog, expected, &saved, candidate);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidOperation);
            }
            saved.erase("serialNumber");
            try {
                cj::prepare_edit(catalog, repair_snapshot, &saved, candidate);
                EXPECT(false);
            } catch (const AlpacaException& error) {
                EXPECT(error.error_code() == AlpacaError::InvalidOperation);
            }
            expected = {{"vendor", vendor}, {"deviceType", "camera"}, {"serialNumber", "SN-17"}};
            saved = expected;
            saved["cameraName"] = "bad\nmodel";
            candidate = expected;
            cj::prepare_edit(catalog, expected, &saved, candidate);
            EXPECT(!candidate.contains("cameraName"));
            saved["cameraName"] = "Guide";
            cj::prepare_edit(catalog, expected, &saved, candidate);
            EXPECT(candidate.value("cameraName", "") == "Guide");
        }
    }

    // 2. null and absent keys produce no entry, including ports[1].name.
    {
        const auto j = nlohmann::json::parse(
            R"({"enabled":true,"count":null,"ports":[{"name":"p0","pwm":null},{"name":null,"pwm":true}]})");
        const DeviceConfig c = cj::config_from_json(j, schema);
        EXPECT(c.has("enabled"));
        EXPECT(!c.has("count"));
        EXPECT(!c.has("ratio"));
        const auto ports = c.find(tc::ports_field());
        EXPECT(ports.has_value() && ports->size() == 2);
        EXPECT((*ports)[0].has("name") && !(*ports)[0].has("pwm"));
        EXPECT(!(*ports)[1].has("name") && (*ports)[1].has("pwm"));
        // An empty record list is an entry (has() true), not an absence.
        const DeviceConfig e = cj::config_from_json(nlohmann::json::parse(R"({"ports":[]})"), schema);
        EXPECT(e.has("ports"));
    }

    // 3. Wrong JSON kind: InvalidValue, naming the field.
    {
        EXPECT(invalid_value_message(R"({"count":"seven"})") ==
               "Device config field 'count' has the wrong type (got string)");
        EXPECT(invalid_value_message(R"({"enabled":1})").find("enabled") != std::string::npos);
        EXPECT(invalid_value_message(R"({"count":true})").find("count") != std::string::npos);
        EXPECT(invalid_value_message(R"({"count":1.5})").find("count") != std::string::npos);
        EXPECT(invalid_value_message(R"({"mode":7})").find("mode") != std::string::npos);
        EXPECT(invalid_value_message(R"({"filterNames":"L,R"})").find("filterNames") != std::string::npos);
        EXPECT(invalid_value_message(R"({"filterNames":["L",2]})").find("filterNames") != std::string::npos);
        EXPECT(invalid_value_message(R"({"ports":{"name":"p0"}})").find("ports") != std::string::npos);
        EXPECT(invalid_value_message(R"({"ports":[{"name":"p0"},"p1"]})").find("ports") != std::string::npos);
        EXPECT(invalid_value_message(R"({"ports":[{"name":"p0"},{"name":5}]})").find("ports[1].name") !=
               std::string::npos);
        // The message is about the type, not about validation: an out-of-range
        // or out-of-enum value is the catalog's business and converts cleanly.
        EXPECT(invalid_value_message(R"({"count":99,"mode":"zzz"})").empty());
    }

    // 3a. A whole-valued JSON float in an int field (e.g. 1.0) is accepted and
    // stored as the integer, as catalog_json::get_int() accepts it; a fractional
    // float gets the whole-number text (the case below), an out-of-int64-range
    // float is still the wrong type.
    {
        const DeviceConfig c = cj::config_from_json(nlohmann::json::parse(R"({"count":2.0})"), schema);
        const auto* v = c.find_value("count");
        EXPECT(v != nullptr && std::holds_alternative<std::int64_t>(*v) && std::get<std::int64_t>(*v) == 2);
        EXPECT(invalid_value_message(R"({"count":-3.0})").empty());
        EXPECT(invalid_value_message(R"({"count":1e300})").find("count") != std::string::npos);
    }

    {
        // case: a fractional number or a boolean in an int field says it must be a whole number
        EXPECT(invalid_value_message(R"({"count":1.5})") ==
               "Device config field 'count' must be a whole number (got 1.5)");
        EXPECT(invalid_value_message(R"({"count":true})") ==
               "Device config field 'count' must be a whole number (got true)");
        EXPECT(invalid_value_message(R"({"count":-0.25})") ==
               "Device config field 'count' must be a whole number (got -0.25)");
        // Other wrong kinds keep the type text.
        EXPECT(invalid_value_message(R"({"count":[1]})") ==
               "Device config field 'count' has the wrong type (got array)");
        EXPECT(invalid_value_message(R"({"count":{"a":1}})") ==
               "Device config field 'count' has the wrong type (got object)");
        EXPECT(invalid_value_message(R"({"count":"7"})") ==
               "Device config field 'count' has the wrong type (got string)");
        // A bool field given a number, and an out-of-range float, keep the type text too.
        EXPECT(invalid_value_message(R"({"enabled":1})") ==
               "Device config field 'enabled' has the wrong type (got number)");
        EXPECT(invalid_value_message(R"({"count":1e300})") ==
               "Device config field 'count' has the wrong type (got number)");
    }

    {
        // case: an unsigned integer above INT64_MAX is the wrong type, not a wrapped negative
        // 2^64 - 1 wrapped to -1, which a "not set" sentinel field (ZWO's -1 selectors) accepts.
        EXPECT(invalid_value_message(R"({"count":18446744073709551615})").find("count") != std::string::npos);
        EXPECT(invalid_value_message(R"({"count":9223372036854775808})").find("count") != std::string::npos);
        EXPECT(invalid_value_message(R"({"count":9223372036854775807})").empty());
        // In a double field the same number stays a (large) double instead of wrapping negative.
        const DeviceConfig big =
            cj::config_from_json(nlohmann::json::parse(R"({"ratio":18446744073709551615})"), schema);
        const auto* big_value = big.find_value("ratio");
        EXPECT(big_value != nullptr && std::holds_alternative<double>(*big_value) &&
               std::get<double>(*big_value) > 1e19);
    }

    // 4. An integer in a double field is accepted; normalize widens it.
    {
        const DeviceConfig c = cj::config_from_json(nlohmann::json::parse(R"({"ratio":2})"), schema);
        const auto* v = c.find_value("ratio");
        EXPECT(v != nullptr && std::holds_alternative<std::int64_t>(*v) && std::get<std::int64_t>(*v) == 2);
        DeviceCatalog catalog;
        tc::add_schema(catalog);
        const auto r = catalog.normalize(tc::kKey, c, Source::Api);
        EXPECT(!r.rejection.has_value());
        EXPECT(r.config.find(tc::kRatio).has_value() && *r.config.find(tc::kRatio) == 2.0);
        // A JSON double in a double field is stored as the double.
        const DeviceConfig d = cj::config_from_json(nlohmann::json::parse(R"({"ratio":0.75})"), schema);
        EXPECT(d.find(tc::kRatio).has_value() && *d.find(tc::kRatio) == 0.75);
    }

    // 1. Undeclared keys drop; declared keys keep their kinds.
    {
        const auto j = nlohmann::json::parse(
            R"({"vendor":"zzz","deviceType":"focuser","deviceNumber":3,"junk":1,"count":4,"mode":"b","filterNames":["L","R"]})");
        const DeviceConfig c = cj::config_from_json(j, schema);
        EXPECT(!c.has("vendor") && !c.has("deviceType") && !c.has("deviceNumber") && !c.has("junk"));
        EXPECT(c.get(tc::kCount) == 4);
        EXPECT(c.get(tc::kMode) == "b");
        const std::vector<std::string> names{"L", "R"};
        EXPECT(c.get(tc::kFilterNames) == names);
        EXPECT(c.entries().size() == 3);
    }

    // 5. Round trip: declared, non-null keys survive exactly; nothing else does.
    {
        const auto j = nlohmann::json::parse(
            R"({"enabled":false,"count":3,"ratio":0.75,"mode":"b","host":"h","token":"t","filterNames":["L"],)"
            R"("ports":[{"name":"p0","pwm":true},{"name":"p1","pwm":null}],"junk":null,"extra":1,"absent":null})");
        const auto expected = nlohmann::json::parse(
            R"({"enabled":false,"count":3,"ratio":0.75,"mode":"b","host":"h","token":"t","filterNames":["L"],)"
            R"("ports":[{"name":"p0","pwm":true},{"name":"p1"}]})");
        const nlohmann::json back = cj::json_from_config(cj::config_from_json(j, schema));
        EXPECT(back == expected);
        EXPECT(back.dump() == expected.dump());
        // The integer-in-a-double-field case round-trips as the integer it was.
        const auto i = nlohmann::json::parse(R"({"ratio":2})");
        EXPECT(cj::json_from_config(cj::config_from_json(i, schema)).dump() == i.dump());
        // Empty config in, empty object out.
        EXPECT(cj::json_from_config(DeviceConfig{}).dump() == "{}");
    }

    // 6. describe_json: the Part B shape, exactly.
    {
        DeviceCatalog catalog;
        tc::add_schema(catalog);
        // A second descriptor with a vendor that sorts first, added last, to
        // pin "ordered by vendor then device type" rather than insertion order.
        alpacacore::catalog::Schema first = tc::make_schema();
        first.key = alpacacore::catalog::DeviceKey{"aaa", alpacacore::DeviceType::Switch};
        first.display_name = "First Switch";
        first.build_option = "ALPACACORE_ENABLE_AAA";
        catalog.add(first);
        // Same vendor as the focuser, a device type that sorts before it,
        // added after it: pins the device-type tie-break within one vendor.
        alpacacore::catalog::Schema camera = tc::make_schema();
        camera.key = alpacacore::catalog::DeviceKey{"zzz", alpacacore::DeviceType::Camera};
        camera.display_name = "Test Camera";
        camera.build_option = "ALPACACORE_ENABLE_ZZZ";
        catalog.add(camera);

        nlohmann::json described = cj::describe_json(catalog);
        EXPECT(described.is_array() && described.size() == 3);
        EXPECT(described[0].at("vendor") == "aaa" && described[0].at("deviceType") == "switch");
        EXPECT(described[1].at("vendor") == "zzz" && described[1].at("deviceType") == "camera");
        EXPECT(described[2].at("vendor") == "zzz" && described[2].at("deviceType") == "focuser");

        const nlohmann::json& zzz = described[2];
        const std::set<std::string> descriptor_keys{"vendor",    "deviceType",  "displayName",
                                                    "available", "buildOption", "fields"};
        EXPECT(keys_of(zzz) == descriptor_keys);
        EXPECT(zzz.at("displayName") == "Test Focuser");
        EXPECT(zzz.at("buildOption") == "ALPACACORE_ENABLE_ZZZ");
        EXPECT(zzz.at("available").is_boolean() && zzz.at("available") == false);
        EXPECT(zzz.at("fields").is_array() && zzz.at("fields").size() == 8);
        // Declaration order inside a descriptor.
        EXPECT(zzz.at("fields")[0].at("key") == "enabled" && zzz.at("fields")[7].at("key") == "ports");

        const auto& count = field_named(zzz, "count");
        const std::set<std::string> count_keys{"key", "type", "default", "required", "secret", "role", "range"};
        EXPECT(keys_of(count) == count_keys);
        EXPECT(count.at("type") == "int" && count.at("role") == "Plain");
        EXPECT(count.at("default").is_number_integer() && count.at("default") == 1);
        EXPECT(count.at("required") == false && count.at("secret") == false);
        // Integer bounds for an int field: "1", not "1.0".
        EXPECT(count.at("range").dump() == R"({"max":8,"min":1})");

        const auto& ratio = field_named(zzz, "ratio");
        EXPECT(ratio.at("type") == "double" && ratio.at("default") == 1.5);
        EXPECT(ratio.at("range").dump() == R"({"min":0.5})");

        const auto& enabled = field_named(zzz, "enabled");
        EXPECT(enabled.at("type") == "bool" && enabled.at("default").is_boolean() && enabled.at("default") == false);
        EXPECT(!enabled.contains("range") && !enabled.contains("enum") && !enabled.contains("appliesWhen") &&
               !enabled.contains("fields"));

        const auto& mode = field_named(zzz, "mode");
        EXPECT(mode.at("type") == "string" && mode.at("role") == "Discriminator" && mode.at("default") == "a");
        EXPECT(mode.at("enum").dump() == R"(["a","b"])");

        const auto& host = field_named(zzz, "host");
        EXPECT(host.at("role") == "Host" && host.at("default") == "");
        EXPECT(host.at("appliesWhen").dump() == R"({"key":"mode","value":"b"})");

        const auto& token = field_named(zzz, "token");
        EXPECT(token.at("role") == "Secret" && token.at("secret") == true);

        const auto& names = field_named(zzz, "filterNames");
        EXPECT(names.at("type") == "stringList" && !names.contains("default") && !names.contains("fields"));

        const auto& ports = field_named(zzz, "ports");
        EXPECT(ports.at("type") == "recordList" && !ports.contains("default"));
        EXPECT(ports.at("fields").is_array() && ports.at("fields").size() == 2);
        const auto& name = ports.at("fields")[0];
        EXPECT(name.at("key") == "name" && name.at("type") == "string" && name.at("required") == true);
        EXPECT((keys_of(name) == std::set<std::string>{"key", "type", "default", "required", "secret", "role"}));
        EXPECT(ports.at("fields")[1].at("key") == "pwm" && ports.at("fields")[1].at("type") == "bool");

        // A factory flips `available` and nothing else. A fresh variable, not a
        // reassignment of `described`, because `zzz` is a reference into its old
        // content: reassigning through operator= would invalidate it before the
        // comparison below reads it.
        catalog.add(tc::make_factory());
        const nlohmann::json described_with_factory = cj::describe_json(catalog);
        EXPECT(described_with_factory[2].at("available") == true);
        EXPECT(described_with_factory[2].at("fields") == zzz.at("fields"));
    }

    // 6. An int64 extreme bound: Field::ref() widens INT64_MAX to the double 2^63,
    // which no int64 holds, and the range must still read INT64_MAX.
    {
        static const alpacacore::catalog::Field<std::int64_t> kBig{
            .key = "big", .default_value = 0, .min = 0, .max = std::numeric_limits<std::int64_t>::max()};
        static const std::vector<alpacacore::catalog::FieldRef> big_fields{kBig.ref()};
        alpacacore::catalog::Schema big = tc::make_schema();
        big.fields = big_fields;
        DeviceCatalog catalog;
        catalog.add(big);
        const nlohmann::json described = cj::describe_json(catalog);
        EXPECT(field_named(described[0], "big").at("range").dump() == R"({"max":9223372036854775807,"min":0})");
    }

    // 6b. vendorLabel is served only when the schema sets one; the web UI groups
    // the vendors of one device type that share it.
    {
        // case: describe_json emits vendorLabel when the schema sets vendor_label and omits it otherwise
        alpacacore::catalog::Schema labelled = tc::make_schema();
        labelled.vendor_label = "Test Brand";
        DeviceCatalog catalog;
        catalog.add(labelled);
        EXPECT(cj::describe_json(catalog)[0].at("vendorLabel") == "Test Brand");
        DeviceCatalog unlabelled;
        unlabelled.add(tc::make_schema());
        EXPECT(!cj::describe_json(unlabelled)[0].contains("vendorLabel"));
    }

    {
        // case: unknown catalog field metadata uses the string and plain descriptor defaults
        using alpacacore::catalog::Field;
        using alpacacore::catalog::FieldRef;
        using alpacacore::catalog::Role;
        const Field<std::string> declared{.key = "label",
                                          .default_value = "preserved",
                                          .applies_when = {},
                                          .record_fields = {},
                                          .allowed_values = {},
                                          .min = {},
                                          .max = {}};
        FieldRef fallback = declared.ref();
        fallback.kind = static_cast<FieldRef::Kind>(255);
        fallback.role = static_cast<Role>(255);
        const std::array fields{fallback};
        auto description = tc::make_schema();
        description.fields = fields;
        DeviceCatalog catalog;
        catalog.add(description);
        const auto described = cj::describe_json(catalog);
        const auto& label = field_named(described.at(0), "label");
        EXPECT(label.at("type") == "string");
        EXPECT(label.at("role") == "Plain");
        EXPECT(label.at("default") == "preserved");
        EXPECT(label.at("secret") == false);
    }

    // 7. The raw reads of vendor / deviceType / deviceNumber, before a descriptor
    // exists: null and absent read as absent, a wrong kind or a number that
    // is not a whole int is refused with the field named.
    {
        // case: raw device config reads treat null as absent and refuse a wrong kind or a non-whole int
        const auto message_of = [](auto&& read) {
            try {
                read();
            } catch (const AlpacaException& e) {
                EXPECT(e.error_code() == AlpacaError::InvalidValue);
                return std::string(e.what());
            }
            return std::string();
        };
        const nlohmann::json absent = {{"vendor", nullptr}};
        EXPECT(!cj::has_value(absent, "vendor") && !cj::has_value(absent, "deviceType"));
        EXPECT(cj::get_string(absent, "vendor").empty() && cj::get_int(absent, "deviceNumber", -1) == -1);
        EXPECT(cj::get_string({{"vendor", "zzz"}}, "vendor") == "zzz");
        EXPECT(cj::get_int({{"deviceNumber", 3.0}}, "deviceNumber", -1) == 3);
        EXPECT(message_of([] { (void)cj::get_string({{"vendor", 7}}, "vendor"); }) ==
               "Device config field 'vendor' has the wrong type (got number)");
        EXPECT(message_of([] { (void)cj::get_int({{"deviceNumber", "3"}}, "deviceNumber", -1); }) ==
               "Device config field 'deviceNumber' has the wrong type (got string)");
        EXPECT(message_of([] { (void)cj::get_int({{"deviceNumber", true}}, "deviceNumber", -1); }) ==
               "Device config field 'deviceNumber' has the wrong type (got boolean)");
        for (const char* bad : {"4294967299", "3.5"}) {
            EXPECT(message_of([bad] {
                       (void)cj::get_int({{"deviceNumber", nlohmann::json::parse(bad)}}, "deviceNumber", -1);
                   }) == "Device config field 'deviceNumber' must be a whole number inside int");
        }
    }

    std::cout << "All catalog JSON bridge tests passed!\n";
    return 0;
}
