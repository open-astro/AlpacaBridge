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

// Exercise configuredevice through the real router with the same descriptors in every vendor build (#4184).
#include <stdexcept>

#include "test_routing_support.h"

namespace {
namespace catalog = alpacacore::catalog;
namespace stub = alpacahttp::test_catalog;
using alpacacore::DeviceType;
using alpacahttp::Router;
using nlohmann::json;

void extend_catalog(catalog::DeviceCatalog& c) {
    stub::add_schema_and_bind_factory(c);
    const auto add = [&](const char* vendor, catalog::Factory factory, catalog::Schema schema = stub::make_schema()) {
        schema.key.vendor = vendor;
        factory.key = schema.key;
        c.add(std::move(schema));
        c.add(std::move(factory));
    };
    // The bind stub checks for duplicate counts. A plain factory lets all 128 saved devices register.
    add("plain", stub::make_factory());

    auto disabled = stub::make_schema();
    disabled.key.vendor = "disabled";
    c.add(std::move(disabled));

    const auto refuse = [&](const char* vendor, const char* message) {
        catalog::Factory factory;
        factory.bind = [message](const catalog::DeviceConfig&, int, const catalog::BindContext&) {
            catalog::BindResult result;
            result.rejection = message;
            return result;
        };
        add(vendor, std::move(factory));
    };
    refuse("empty", "");
    refuse("hardware", "Hardware config refused: pin reserved");

    catalog::Factory throwing;
    throwing.create = [](const catalog::DeviceConfig&, int) -> std::unique_ptr<alpacacore::AlpacaDriver> {
        throw std::runtime_error("factory failure");
    };
    add("broken", std::move(throwing));

    static const catalog::Field<std::string> token{
        .key = "token", .default_value = "", .required = true, .role = catalog::Role::Secret};
    static const catalog::Field<std::string> feed{.key = "feed", .default_value = "", .role = catalog::Role::Url};
    static const catalog::FieldRef fields[]{token.ref(), feed.ref()};
    auto credentials = stub::make_schema();
    credentials.fields = fields;
    add("credentials", stub::make_factory(), std::move(credentials));
}

json focuser(const std::string& vendor, int number = 0, json fields = json::object()) {
    fields["vendor"] = vendor;
    fields["deviceType"] = "focuser";
    fields["deviceNumber"] = number;
    return fields;
}

void check_reply(Router& router, const json& request, int error, int status, const std::string& text) {
    const auto response = route_request(router, "POST", "/management/v1/configuredevice", request.dump());
    const auto body = json::parse(response.body());
    const char* field = error == 0 ? "Value" : "ErrorMessage";
    const bool matches = response.status_code() == status && body.at("ErrorNumber") == error && body.at(field) == text;
    if (!matches) {
        std::cerr << "Expected HTTP " << status << ", error " << error << ", " << text << "\nReceived HTTP "
                  << response.status_code() << " " << body << '\n';
    }
    EXPECT(matches);
}
}  // namespace

int main() {
    auto& registry = alpacacore::management::DeviceRegistry::instance();
    constexpr auto success = "Device registered successfully";
    {
        // case: configuredevice returns the HTTP status, error number and text for each registration outcome
        struct Case {
            json request;
            int error;
            int status;
            const char* text;
            int already_registered = 0;
        };
        const Case cases[] = {
            {focuser("zzz"), 0, 200, success},
            {focuser("zzz", 0, {{"enabled", true}}), 0, 200,
             "Device registered successfully. Warning: zzz focuser 0 is enabled"},
            {{{"vendor", "zzz"}, {"deviceNumber", 0}}, 0x401, 200, "Missing required fields: deviceType and vendor"},
            {{{"deviceType", "focuser"}, {"deviceNumber", 0}},
             0x401,
             200,
             "Missing required fields: deviceType and vendor"},
            {{{"deviceType", "focuser"}, {"vendor", "zzz"}},
             0x401,
             200,
             "Missing required fields: deviceType, vendor, and deviceNumber"},
            {focuser("zzz", 0, {{"count", 0}}), 0x401, 200, "count is out of range (min 1) (max 8)"},
            {focuser("zzz", 1), 0x401, 200, "Invalid value for count: another zzz focuser already uses it", 1},
            {focuser("empty"), 0x401, 200, "Failed to register device. Please verify the configuration."},
            {focuser("hardware"), 0x401, 400, "Hardware config refused: pin reserved"},
            {focuser("disabled"), 0x400, 200, "Test support not enabled. Rebuild with -DALPACACORE_ENABLE_ZZZ=ON"},
            {focuser("unknown"), 0x400, 200, "Vendor/device type combination not yet supported: unknown/focuser"},
            {{{"vendor", "zzz"}, {"deviceType", "unknown"}, {"deviceNumber", 0}},
             0x400,
             200,
             "Vendor/device type combination not yet supported: zzz/unknown"},
            {focuser("zzz"), 0x401, 200, "Failed to register device. Device may already exist.", 1},
            {focuser("plain", 128), 0x40B, 200,
             "The server holds 128 configured devices, the most it keeps; remove one before adding another", 128},
            {focuser("credentials", 0, {{"token", "test-token"}, {"feed", "http://joe:********@feed.test/a.json"}}),
             0x401, 200,
             "Enter the password in feed again: the server keeps a password only for the address it was saved with"},
            {focuser("zzz", 0, {{"count", true}}), 0x401, 200,
             "Device config field 'count' must be a whole number (got true)"},
            {focuser("broken"), 0x500, 200, "factory failure"},
        };
        for (const auto& row : cases) {
            const ScopedCwd scratch;
            if (row.already_registered) {
                json saved = json::array();
                for (int i = 0; i < row.already_registered; ++i) saved.push_back(focuser(row.request.at("vendor"), i));
                std::filesystem::create_directory("config");
                std::ofstream("config/registered_devices.json") << saved;
            }
            Router router(extend_catalog);
            check_reply(router, row.request, row.error, row.status, row.text);
            registry.clear();
        }
    }
    {
        // case: a required secret stays with the old device number when an edit leaves the key empty
        const ScopedCwd scratch;
        Router router(extend_catalog);
        check_reply(router, focuser("credentials", 0, {{"token", "test-token"}}), 0, 200, success);
        const auto original = registry.get_device(DeviceType::Focuser, 0);
        EXPECT(original != nullptr);
        auto edit = focuser("credentials", 1);
        edit["token"] = "";
        edit["uniqueId"] = original->get_unique_id();
        edit["replaces"] = {{"deviceType", "focuser"}, {"deviceNumber", 0}};
        check_reply(router, edit, 0x401, 200, "token is required");
        EXPECT(registry.get_device(DeviceType::Focuser, 0) == original);
        EXPECT(registry.get_device(DeviceType::Focuser, 1) == nullptr);
        edit["deviceNumber"] = 0;
        check_reply(router, edit, 0, 200, success);
        registry.clear();
    }
}
