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

#include "test_routing_support.h"

void run_http_errors_and_logs() {
    {
        // case: every AlpacaBridge-only 405 names the methods its handler accepts in Allow (RFC 9110 s15.5.6)
        alpacahttp::Router router;
        const auto expect_allow = [&](const std::string& method, const std::string& path, const std::string& allow) {
            const auto resp = route_request(router, method, path, "");
            EXPECT(resp.status_code() == 405);
            EXPECT(resp.get_header("Allow") == allow);
        };
        expect_allow("DELETE", "/management/v1/configuredevice", "POST, PUT");
        expect_allow("GET", "/management/v1/configuredevice", "POST, PUT");
        expect_allow("GET", "/management/v1/removedevice", "POST, PUT");
        expect_allow("GET", "/management/v1/shutdown", "POST, PUT");
        expect_allow("GET", "/management/v1/restart", "POST, PUT");
        expect_allow("DELETE", "/management/v1/synctime", "GET, POST, PUT");
    }
    {
        // case: a wrong verb on a log endpoint answers 405 with Allow, not 200 (#2484)
        alpacahttp::Router router;
        const auto expect_allow = [&](const std::string& method, const std::string& path, const std::string& allow) {
            const auto resp = route_request(router, method, path, "");
            EXPECT(resp.status_code() == 405);
            EXPECT(resp.get_header("Allow") == allow);
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == 0x40B);
        };
        // Each probe uses a verb the endpoint does not accept: DELETE is real on both logfiles forms.
        for (const std::string prefix : {"/management/v1", "/management"}) {
            expect_allow("DELETE", prefix + "/loglevel", "GET, POST, PUT");
            expect_allow("PUT", prefix + "/logs", "GET");
            expect_allow("PUT", prefix + "/logfiles", "GET, DELETE");
            expect_allow("POST", prefix + "/logfiles/alpaca.log", "GET, DELETE");
        }
    }
    {
        // case: every AlpacaBridge-only 405 carries InvalidOperation (0x40B) (#2484)
        alpacahttp::Router router;
        const auto expect_invalid_operation = [&](const std::string& method, const std::string& path) {
            const auto resp = route_request(router, method, path, "");
            EXPECT(resp.status_code() == 405);
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == 0x40B);
        };
        expect_invalid_operation("PUT", "/management/v1/faileddevices");
        expect_invalid_operation("GET", "/management/v1/configuredevice");
        expect_invalid_operation("GET", "/management/v1/removedevice");
        expect_invalid_operation("GET", "/management/v1/updatedevice");
        expect_invalid_operation("GET", "/management/v1/shutdown");
        expect_invalid_operation("GET", "/management/v1/restart");
        expect_invalid_operation("DELETE", "/management/v1/synctime");
    }
    {
        // case: routes outside the Alpaca schema are rejected (#576)
        constexpr int kSchemaDevice = 9576;
        class AsyncSwitchStub final : public route_table_stubs::SwitchStub {
        public:
            using SwitchStub::SwitchStub;
            bool get_connected() const override { return true; }
            int get_max_switch() const override { return 1; }
            bool get_can_async(int id) const override {
                if (id < 0 || id >= get_max_switch()) {
                    throw alpacacore::AlpacaException("Switch id out of range", alpacacore::AlpacaError::InvalidValue);
                }
                return true;
            }
        };
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::DomeStub>(kSchemaDevice)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::ObservingConditionsStub>(kSchemaDevice)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::TelescopeStub>(kSchemaDevice)));
        EXPECT(registry.register_device(std::make_shared<AsyncSwitchStub>(kSchemaDevice)));
        alpacahttp::Router router;
        const std::string n = std::to_string(kSchemaDevice);
        auto body_of = [&](const std::string& verb, const std::string& path) {
            const auto response = route_request(router, verb, path, verb == "PUT" ? "ClientID=1" : "");
            // A Device API 400 is text/plain, not JSON (#1476): carry its text as ErrorMessage.
            const auto parsed = nlohmann::json::parse(response.body(), nullptr, false);
            return std::make_pair(response.status_code(),
                                  parsed.is_object() ? parsed : nlohmann::json{{"ErrorMessage", response.body()}});
        };

        for (const std::string path :
             {"/api/v1/dome/" + n + "/canslew", "/api/v1/observingconditions/" + n + "/seeing"}) {
            const auto [status, json] = body_of("GET", path);
            EXPECT(status == 400);
            EXPECT(json.value("ErrorMessage", "").rfind("Unknown method: ", 0) == 0);
        }

        // The "mount" alias of telescope is gone; the real path still works.
        {
            const auto [status, json] = body_of("GET", "/api/v1/mount/" + n + "/connected");
            EXPECT(status == 400);
            EXPECT(json.value("ErrorMessage", "") == "Unknown device type: mount");
            const auto [real_status, real_json] = body_of("GET", "/api/v1/telescope/" + n + "/connected");
            EXPECT(real_status == 200);
            EXPECT(real_json.value("ErrorNumber", -1) == 0);
        }

        // A switch that does not override cancel_async(): both verbs answer
        // NotImplemented even when the switch is async-capable, never a success
        // that cancelled nothing.
        for (const std::string verb : {"GET", "PUT"}) {
            const auto [status, json] = body_of(verb, "/api/v1/switch/" + n + "/cancelasync?Id=0");
            EXPECT(status == 200);
            EXPECT(json.value("ErrorNumber", -1) == 0x400);
            // An out-of-range Id is still InvalidValue (ConformU checks it).
            const auto [bad_status, bad_json] = body_of(verb, "/api/v1/switch/" + n + "/cancelasync?Id=-1");
            EXPECT(bad_status == 200);
            EXPECT(bad_json.value("ErrorNumber", -1) == 0x401);
        }

        registry.unregister_device(alpacacore::DeviceType::Dome, kSchemaDevice);
        registry.unregister_device(alpacacore::DeviceType::ObservingConditions, kSchemaDevice);
        registry.unregister_device(alpacacore::DeviceType::Telescope, kSchemaDevice);
        registry.unregister_device(alpacacore::DeviceType::Switch, kSchemaDevice);
    }

    {
        // case: PUT switch cancelasync reaches the driver's cancel_async, a GET cancels nothing
        constexpr int kCancelDevice = 9583;
        class CancellingSwitchStub final : public route_table_stubs::SwitchStub {
        public:
            using SwitchStub::SwitchStub;
            int get_max_switch() const override { return 2; }
            void cancel_async(int id) override { cancelled.push_back(id); }
            std::vector<int> cancelled;
        };
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto cancelling = std::make_shared<CancellingSwitchStub>(kCancelDevice);
        EXPECT(registry.register_device(cancelling));
        alpacahttp::Router router;
        const std::string path = "/api/v1/switch/" + std::to_string(kCancelDevice) + "/cancelasync";
        const auto put = route_request(router, "PUT", path, "Id=1&ClientID=1");
        EXPECT(put.status_code() == 200);
        const auto put_json = nlohmann::json::parse(put.body(), nullptr, false);
        EXPECT(!put_json.is_discarded() && put_json.value("ErrorNumber", -1) == 0);
        EXPECT((cancelling->cancelled == std::vector<int>{1}));
        // The spec defines CancelAsync as a PUT: this server's GET answers without calling the driver.
        const auto get = route_request(router, "GET", path + "?Id=1", "");
        const auto get_json = nlohmann::json::parse(get.body(), nullptr, false);
        EXPECT(!get_json.is_discarded() && get_json.value("ErrorNumber", -1) == 0x400);
        EXPECT(cancelling->cancelled.size() == 1);
        registry.unregister_device(alpacacore::DeviceType::Switch, kCancelDevice);

        // The default member of a switch with no asynchronous control checks the connection first: NotConnected.
        auto idle = std::make_shared<route_table_stubs::SwitchStub>(kCancelDevice);
        EXPECT(registry.register_device(idle));
        const auto disconnected = route_request(router, "PUT", path, "Id=0&ClientID=1");
        const auto disconnected_json = nlohmann::json::parse(disconnected.body(), nullptr, false);
        EXPECT(!disconnected_json.is_discarded() && disconnected_json.value("ErrorNumber", -1) == 0x407);
        registry.unregister_device(alpacacore::DeviceType::Switch, kCancelDevice);
    }

    {
        // case: a JSON integer parameter that is not a whole int is HTTP 400 text in every dispatcher (#1476)
        // The query and form paths already refuse "0.5" and values outside int
        // (parse_int_value); the JSON-body path truncated 0.5 to 0 and wrapped
        // 2^32 to 0, so a stub that accepts 0 answered success.
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        constexpr int kNum = 9476;
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::TelescopeStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::CameraStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::SwitchStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::FilterWheelStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::FocuserStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::CoverCalibratorStub>(kNum)));
        alpacahttp::Router router;
        struct Probe {
            const char* path;
            const char* param;
        };
        const Probe probes[] = {
            {"/api/v1/telescope/9476/slewsettletime", "SlewSettleTime"},
            {"/api/v1/camera/9476/gain", "Gain"},
            {"/api/v1/switch/9476/setswitchvalue", "Id"},
            {"/api/v1/filterwheel/9476/position", "Position"},
            {"/api/v1/focuser/9476/move", "Position"},
            {"/api/v1/covercalibrator/9476/calibratoron", "Brightness"},
        };
        std::vector<std::string> wrong;  // every probe that did not answer as expected, printed before the EXPECT
        for (const auto& probe : probes) {
            for (const char* bad : {"0.5", "4294967296", "-2147483649"}) {
                const std::string body = std::string("{\"") + probe.param + "\":" + bad + ",\"Value\":0}";
                const auto response = route_request(router, "PUT", probe.path, body);
                // Not a whole int: the request is not interpretable, HTTP 400 text (Alpaca API Reference s2.5).
                if (response.status_code() != 400 || response.get_header("Content-Type").find("text/plain") != 0 ||
                    response.body().find(probe.param) == std::string::npos) {
                    wrong.push_back(std::string(probe.path) + " " + probe.param + "=" + bad + " -> HTTP " +
                                    std::to_string(response.status_code()) + " body '" + response.body() + "'");
                }
            }
            // A whole number written as 0.0 stays accepted, as the query path accepts "0".
            const std::string whole = std::string("{\"") + probe.param + "\":0.0,\"Value\":0}";
            const auto ok_response = route_request(router, "PUT", probe.path, whole);
            const auto ok = nlohmann::json::parse(ok_response.body(), nullptr, false);
            if (ok_response.status_code() != 200 || ok.is_discarded() || ok.value("ErrorNumber", -1) != 0) {
                wrong.push_back(std::string(probe.path) + " " + probe.param + "=0.0 not accepted (ErrorNumber " +
                                std::to_string(ok.is_discarded() ? -2 : ok.value("ErrorNumber", -1)) + ")");
            }
        }
        for (const auto& line : wrong) std::cerr << "  " << line << "\n";
        EXPECT(wrong.empty());
        // A known method with its parameter missing is HTTP 400 text naming it (#1476).
        const auto missing = route_request(router, "PUT", "/api/v1/focuser/9476/move", "{\"ClientID\":1}");
        EXPECT(missing.status_code() == 400);
        EXPECT(missing.get_header("Content-Type").find("text/plain") == 0);
        EXPECT(missing.body().find("Missing parameter: Position") != std::string::npos);
        registry.unregister_device(alpacacore::DeviceType::Telescope, kNum);
        registry.unregister_device(alpacacore::DeviceType::Camera, kNum);
        registry.unregister_device(alpacacore::DeviceType::Switch, kNum);
        registry.unregister_device(alpacacore::DeviceType::FilterWheel, kNum);
        registry.unregister_device(alpacacore::DeviceType::Focuser, kNum);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, kNum);
    }
    {
        // case: a verb other than GET on an Alpaca-defined management path is 400 + text/plain (#1508)
        alpacahttp::Router router;
        for (const std::string path :
             {"/management/apiversions", "/management/v1/apiversions", "/management/v1/configureddevices",
              "/management/configureddevices", "/management/v1/description", "/management/description"}) {
            const auto get = route_request(router, "GET", path);
            EXPECT(get.status_code() == 200);
            for (const char* verb : {"PUT", "POST", "DELETE"}) {
                if (path.find("description") != std::string::npos && std::string(verb) != "DELETE") continue;
                const auto response = route_request(router, verb, path, "{}");
                EXPECT(response.status_code() == 400);
                EXPECT(response.get_header("Content-Type").find("text/plain") == 0);
                EXPECT(response.body().find("Unsupported HTTP method") == 0);
            }
        }
    }
    {
        // case: a description write the server cannot interpret is refused with 400 (#1476)
        // Missing body, bad JSON, no known property and an invalid field value
        // join the AllowedHosts and self-lockout refusals at 400 (ADR 0007).
        const ScopedCwd scratch;
        alpacahttp::Router router;
        const std::string path = "/management/v1/description";
        struct Bad {
            const char* body;
            int error;
        };
        const Bad cases[] = {
            {"", 0x402},
            {"not json", 0x401},
            {"{}", 0x402},
            {"{\"HostCheckEnabled\":\"maybe\"}", 0x401},
            {"{\"Location\":42}", 0x401},
            {"{\"ProfileName\":null}", 0x401},
            {"{\"profile_name\":[]}", 0x401},
        };
        for (const char* verb : {"PUT", "POST"}) {
            for (const auto& bad : cases) {
                const auto response = route_request(router, verb, path, bad.body);
                EXPECT(response.status_code() == 400);
                const auto json = nlohmann::json::parse(response.body(), nullptr, false);
                EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == bad.error);
            }
        }
        EXPECT(route_request(router, "GET", path).status_code() == 200);
    }

    {
        // case: description validation names the field spelling supplied by the client
        const ScopedCwd scratch;
        alpacahttp::Router router;
        const auto location = route_request(router, "PUT", "/management/v1/description", R"({"location":5})");
        EXPECT(location.status_code() == 400);
        const auto location_body = nlohmann::json::parse(location.body(), nullptr, false);
        EXPECT(!location_body.is_discarded() && location_body.value("ErrorNumber", 0) == 0x401);
        EXPECT(location_body.value("ErrorMessage", "") == "Invalid value for location");

        const auto host_check =
            route_request(router, "PUT", "/management/v1/description", R"({"host_check_enabled":5})");
        EXPECT(host_check.status_code() == 400);
        const auto host_body = nlohmann::json::parse(host_check.body(), nullptr, false);
        EXPECT(!host_body.is_discarded() && host_body.value("ErrorNumber", 0) == 0x401);
        EXPECT(host_body.value("ErrorMessage", "") == "Invalid value for host_check_enabled");
    }

    {
        // case: a missing or unparsable parameter is HTTP 400 text/plain naming it, never a driver call (#1476)
        // Alpaca API Reference s2.5: "All information required present?" NO -> 400. A parsed value
        // the device refuses (out of range) stays 200 + InvalidValue.
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        constexpr int kNum = 9477;
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::FocuserStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::TelescopeStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::CameraStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::FilterWheelStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::RotatorStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::DomeStub>(kNum)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::ObservingConditionsStub>(kNum)));
        alpacahttp::Router router;
        struct Bad {
            const char* verb;
            const char* path;
            const char* body;
            const char* param;
        };
        const Bad cases[] = {
            {"PUT", "/api/v1/focuser/9477/move", "", "Position"},                           // missing
            {"PUT", "/api/v1/focuser/9477/move", "{\"ClientID\":1}", "Position"},           // missing, JSON
            {"PUT", "/api/v1/focuser/9477/move?Position=abc", "", "Position"},              // query
            {"PUT", "/api/v1/focuser/9477/move", "Position=abc", "Position"},               // form
            {"PUT", "/api/v1/focuser/9477/move", "{\"Position\":\"abc\"}", "Position"},     // JSON string
            {"PUT", "/api/v1/focuser/9477/move", "{\"Position\":[1]}", "Position"},         // JSON wrong type
            {"PUT", "/api/v1/focuser/9477/move", "{\"Position\":0.5}", "Position"},         // not whole
            {"PUT", "/api/v1/focuser/9477/move", "{\"Position\":4294967296}", "Position"},  // outside int
            {"PUT", "/api/v1/focuser/9477/move?Position=4294967296", "", "Position"},       // outside int
            {"PUT", "/api/v1/focuser/9477/tempcomp?TempComp=maybe", "", "TempComp"},        // bool
            {"PUT", "/api/v1/telescope/9477/slewtocoordinatesasync?RightAscension=x&Declination=1", "",
             "RightAscension"},
            {"PUT", "/api/v1/telescope/9477/synctocoordinates?RightAscension=1", "", "Declination"},
            {"PUT", "/api/v1/camera/9477/gain?Gain=1.5", "", "Gain"},
            {"PUT", "/api/v1/camera/9477/startexposure?Duration=1", "", "Light"},
            {"PUT", "/api/v1/focuser/9477/connected?Connected=perhaps", "", "Connected"},
            {"PUT", "/api/v1/telescope/9477/utcdate", "{\"UTCDate\":5}", "UTCDate"},  // JSON wrong type
            {"PUT", "/api/v1/telescope/9477/utcdate", "{\"Value\":5}", "UTCDate"},    // JSON wrong type
            {"PUT", "/api/v1/filterwheel/9477/focusoffsets", "{\"FocusOffsets\":\"abc\"}", "FocusOffsets"},
            {"PUT", "/api/v1/filterwheel/9477/focusoffsets", "{\"FocusOffsets\":5}", "FocusOffsets"},
            {"PUT", "/api/v1/filterwheel/9477/focusoffsets", "{\"FocusOffsets\":[\"x\"]}", "FocusOffsets"},
            {"PUT", "/api/v1/filterwheel/9477/focusoffsets", "{\"FocusOffsets\":[0.5]}", "FocusOffsets"},
            {"PUT", "/api/v1/filterwheel/9477/focusoffsets", "{\"FocusOffsets\":[4294967296]}", "FocusOffsets"},
            {"PUT", "/api/v1/rotator/9477/moveabsolute", "Position=abc", "Position"},
            {"PUT", "/api/v1/dome/9477/slewtoazimuth", "Azimuth=abc", "Azimuth"},
            {"PUT", "/api/v1/observingconditions/9477/averageperiod", "AveragePeriod=abc", "AveragePeriod"},
            {"GET", "/api/v1/observingconditions/9477/sensordescription", "", "SensorName"},  // missing
        };
        std::vector<std::string> wrong;
        for (const auto& bad : cases) {
            const auto response = route_request(router, bad.verb, bad.path, bad.body);
            const bool text = response.get_header("Content-Type").find("text/plain") == 0;
            const bool json = !nlohmann::json::parse(response.body(), nullptr, false).is_discarded() &&
                              nlohmann::json::parse(response.body(), nullptr, false).is_object();
            if (response.status_code() != 400 || !text || json || response.body().empty() ||
                response.body().find(bad.param) == std::string::npos) {
                wrong.push_back(std::string(bad.path) + " [" + bad.body + "] -> HTTP " +
                                std::to_string(response.status_code()) + " type '" +
                                response.get_header("Content-Type") + "' body '" + response.body() + "'");
            }
        }
        for (const auto& line : wrong) std::cerr << "  " << line << "\n";
        EXPECT(wrong.empty());
        const auto offsets =
            route_request(router, "PUT", "/api/v1/filterwheel/9477/focusoffsets", "{\"FocusOffsets\":[1,2]}");
        EXPECT(offsets.status_code() == 200);
        EXPECT(nlohmann::json::parse(offsets.body(), nullptr, false).value("ErrorNumber", -1) == 0);
        // A numeric string element parses like any JSON integer parameter (json_int_value).
        const auto string_offsets =
            route_request(router, "PUT", "/api/v1/filterwheel/9477/focusoffsets", "{\"FocusOffsets\":[\"5\",2]}");
        EXPECT(string_offsets.status_code() == 200);
        EXPECT(nlohmann::json::parse(string_offsets.body(), nullptr, false).value("ErrorNumber", -1) == 0);
        const auto read_back = route_request(router, "GET", "/api/v1/filterwheel/9477/focusoffsets");
        EXPECT(nlohmann::json::parse(read_back.body(), nullptr, false).value("Value", nlohmann::json()) ==
               nlohmann::json::array({5, 2}));

        // A parsed value the driver range-checks stays 200 + InvalidValue (0x401).
        class RangeCheckedSwitch final : public route_table_stubs::SwitchStub {
        public:
            using SwitchStub::SwitchStub;
            int get_max_switch() const override { return 1; }
            bool get_can_async(int id) const override {
                if (id < 0 || id >= get_max_switch()) {
                    throw alpacacore::AlpacaException("Switch id out of range", alpacacore::AlpacaError::InvalidValue);
                }
                return true;
            }
        };
        EXPECT(registry.register_device(std::make_shared<RangeCheckedSwitch>(kNum)));
        const auto range = route_request(router, "GET", "/api/v1/switch/9477/canasync?Id=7");
        EXPECT(range.status_code() == 200);
        EXPECT(nlohmann::json::parse(range.body(), nullptr, false).value("ErrorNumber", -1) == 0x401);
        const auto in_range = route_request(router, "GET", "/api/v1/switch/9477/canasync?Id=0");
        EXPECT(in_range.status_code() == 200);
        EXPECT(nlohmann::json::parse(in_range.body(), nullptr, false).value("ErrorNumber", -1) == 0);
        const auto unparsable = route_request(router, "GET", "/api/v1/switch/9477/canasync?Id=seven");
        EXPECT(unparsable.status_code() == 400);
        registry.unregister_device(alpacacore::DeviceType::Switch, kNum);

        registry.unregister_device(alpacacore::DeviceType::Focuser, kNum);
        registry.unregister_device(alpacacore::DeviceType::Telescope, kNum);
        registry.unregister_device(alpacacore::DeviceType::Camera, kNum);
        registry.unregister_device(alpacacore::DeviceType::FilterWheel, kNum);
        registry.unregister_device(alpacacore::DeviceType::Rotator, kNum);
        registry.unregister_device(alpacacore::DeviceType::Dome, kNum);
        registry.unregister_device(alpacacore::DeviceType::ObservingConditions, kNum);
    }
    {
        // case: every Device API 400 is text/plain with a non-empty message, no JSON envelope (#1476)
        alpacahttp::Router router;
        struct Site {
            const char* verb;
            const char* path;
            const char* needle;
        };
        const Site sites[] = {
            {"GET", "/api/v1/widget/0/name", "device type"},               // unknown device type
            {"GET", "/api/v1/focuser/99999999999/name", "device number"},  // invalid device number
            {"GET", "/api/v1/focuser/0/nosuchmethod", "method"},           // unknown method
            {"PUT", "/api/v1/focuser/0/name", "name"},                     // wrong verb
            {"GET", "/api/v1/focuser/4242/name", "4242"},                  // unregistered device
        };
        std::vector<std::string> wrong;
        for (const auto& site : sites) {
            const auto response = route_request(router, site.verb, site.path, "");
            const auto parsed = nlohmann::json::parse(response.body(), nullptr, false);
            if (response.status_code() != 400 || response.get_header("Content-Type").find("text/plain") != 0 ||
                response.body().empty() || parsed.is_object() ||
                response.body().find(site.needle) == std::string::npos) {
                wrong.push_back(std::string(site.path) + " -> HTTP " + std::to_string(response.status_code()) +
                                " type '" + response.get_header("Content-Type") + "' body '" + response.body() + "'");
            }
        }
        // The over-long path is answered before routing, text/plain on every path.
        const auto long_path = route_request(router, "GET", "/" + std::string(70000, 'a'));
        if (long_path.status_code() != 400 || long_path.get_header("Content-Type").find("text/plain") != 0 ||
            nlohmann::json::parse(long_path.body(), nullptr, false).is_object()) {
            wrong.push_back("over-long path -> HTTP " + std::to_string(long_path.status_code()) + " type '" +
                            long_path.get_header("Content-Type") + "'");
        }
        for (const auto& line : wrong) std::cerr << "  " << line << "\n";
        EXPECT(wrong.empty());
    }
    {
        // case: the AlpacaBridge-only management 400s keep the JSON envelope (#1476, ADR 0007)
        const ScopedCwd scratch;
        alpacahttp::Router router;
        const auto description = route_request(router, "PUT", "/management/v1/description", "{}");
        EXPECT(description.status_code() == 400);
        EXPECT(description.get_header("Content-Type").find("application/json") == 0);
        EXPECT(nlohmann::json::parse(description.body(), nullptr, false).is_object());
        // The update/channel 400 envelope is pinned in "update channel route", whose router has a manager.
    }

    {
        // case: the log archive download stays within its 32 MiB cap (#1737)
        const ScopedCwd scratch;
        const auto log_dir = std::filesystem::current_path() / "logs";
        std::filesystem::create_directories(log_dir);
        // 5 x 9 MiB: each file is under util::kMaxLogFileReadBytes, together well over the cap.
        const std::string line(1023, 'x');
        for (int day = 1; day <= 5; ++day) {
            std::ofstream out(log_dir / ("alpacabridge-2026-01-0" + std::to_string(day) + ".log"), std::ios::binary);
            for (int i = 0; i < 9 * 1024; ++i) out << line << '\n';
        }
        alpacahttp::util::configure_log_directory(log_dir.string(), true);
        alpacahttp::Router router;
        const auto response = route_request(router, "GET", "/management/v1/logfiles?download=1");
        alpacahttp::util::configure_log_directory("", false);
        EXPECT(response.get_header("Content-Type").find("application/gzip") == 0);
        const std::string archive = gunzip_for_test(response.body());
        EXPECT(!archive.empty());
        constexpr std::size_t kCap = 32ull * 1024 * 1024;
        constexpr std::size_t kSeparators = 4096;  // "=====" headers and the omitted note
        EXPECT(archive.size() <= kCap + kSeparators);
        EXPECT(archive.find("older log file(s) omitted: archive capped at 32 MiB") != std::string::npos);
    }

    {
        // case: a second log archive download is refused while one is building (#1737)
        const ScopedCwd scratch;
        alpacahttp::Router router;
        const auto held = router.hold_log_archive_lock_for_test();
        // Route from a second thread: try_lock on a mutex this thread owns is undefined behaviour.
        const auto busy = std::async(std::launch::async, [&] {
                              return route_request(router, "GET", "/management/v1/logfiles?download=1");
                          }).get();
        EXPECT(busy.get_header("Content-Type").find("application/json") == 0);
        const auto json = nlohmann::json::parse(busy.body(), nullptr, false);
        EXPECT(json.is_object());
        EXPECT(json.value("ErrorNumber", 0) == 0x40B);
        EXPECT(json.value("ErrorMessage", "") == "Log archive build already in progress; retry shortly");
    }
}
