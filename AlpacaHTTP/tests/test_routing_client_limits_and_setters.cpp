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

void run_client_limits_and_setters() {
    {
        // case: configureddevices reports ActiveClients and LastClientRequestAgeMs from the client registry (#1764)
        const ScopedCwd scratch;
        auto now = std::chrono::steady_clock::now();
        alpacahttp::Router router({}, 0, [&now] { return now; });
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<ConnectStubDriver>(9764);
        EXPECT(registry.register_device(stub));
        const std::string base = "/api/v1/covercalibrator/9764";
        const auto row = [&router] { return listed_entry(router, "CoverCalibrator", 9764); };

        // No client yet: zero active clients and no age.
        EXPECT(row().value("ActiveClients", -1) == 0);
        EXPECT(!row().contains("LastClientRequestAgeMs"));

        put_connected(router, base, "1", true);
        EXPECT(row().value("ActiveClients", -1) == 1);
        EXPECT(row().value("LastClientRequestAgeMs", -1) == 0);

        // Past 60 s the age is reported, still one active client; reading the
        // listing is not client activity.
        now += std::chrono::seconds(61);
        EXPECT(row().value("LastClientRequestAgeMs", -1) == 61000);
        EXPECT(row().value("LastClientRequestAgeMs", -1) == 61000);
        EXPECT(row().value("ActiveClients", -1) == 1);

        // Any request from the client refreshes it; a second client counts too.
        route_request(router, "GET", base + "/name?ClientID=1");
        EXPECT(row().value("LastClientRequestAgeMs", -1) == 0);
        now += std::chrono::seconds(5);
        put_connected(router, base, "2", true);
        EXPECT(row().value("ActiveClients", -1) == 2);
        EXPECT(row().value("LastClientRequestAgeMs", -1) == 0);

        // Past the 10 minute window no slot is active and no age is reported;
        // the device itself stays connected (the window is unchanged).
        now += std::chrono::minutes(10) + std::chrono::seconds(1);
        EXPECT(row().value("ActiveClients", -1) == 0);
        EXPECT(!row().contains("LastClientRequestAgeMs"));
        EXPECT(stub->get_connected());

        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9764);
    }

    {
        // case: a PUT whose ClientID is in the wrong case registers no client under that id (#3991)
        const ScopedCwd scratch;
        alpacahttp::Router router;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(std::make_shared<ConnectStubDriver>(9765)));
        const std::string path = "/api/v1/covercalibrator/9765/connected";
        EXPECT(routed_value(router, "PUT", path, "Connected=true&clientid=5").is_null());
        EXPECT(routed_value(router, "GET", path + "?ClientID=5") == false);
        EXPECT(routed_value(router, "PUT", path, "Connected=true&ClientID=5").is_null());
        EXPECT(routed_value(router, "GET", path + "?clientid=5") == true);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9765);
    }

    {
        // case: the web UI's own device requests do not refresh client activity (#1764)
        const ScopedCwd scratch;
        auto now = std::chrono::steady_clock::now();
        alpacahttp::Router router({}, 0, [&now] { return now; });
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<ConnectStubDriver>(9765);
        EXPECT(registry.register_device(stub));
        const std::string base = "/api/v1/covercalibrator/9765";
        const auto age = [&router] {
            return listed_entry(router, "CoverCalibrator", 9765).value("LastClientRequestAgeMs", -1);
        };
        // A ClientID-less client and the browser share the peer address, so
        // they share the anonymous slot: only the header tells them apart.
        const std::string peer = "192.168.1.50";
        put_connected(router, base, "", true, peer);
        now += std::chrono::seconds(61);

        const auto from_web_ui = [&] {
            alpacahttp::Request request;
            request.set_remote_address(peer);
            EXPECT(request.parse("GET " + base +
                                 "/name HTTP/1.1\r\nHost: localhost\r\nX-AlpacaBridge-Client: web-ui\r\n\r\n"));
            return router.route(request, 1);
        };
        EXPECT(from_web_ui().status_code() == 200);
        EXPECT(age() == 61000);

        route_request(router, "GET", base + "/name", "", peer);
        EXPECT(age() == 0);

        put_connected(router, base, "", false, peer);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9765);
    }

    {
        // case: an over-long Command, Action or Parameters is InvalidValue before the driver (#2292)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<CommandRecordingStubDriver>(9292);
        EXPECT(registry.register_device(stub));
        alpacahttp::Router router;
        const std::string base = "/api/v1/covercalibrator/9292";
        const auto error_of = [](const alpacahttp::Response& response) {
            EXPECT(response.status_code() == 200);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            return std::make_pair(json.value("ErrorNumber", -1), json.value("ErrorMessage", std::string()));
        };
        for (const char* method : {"commandblind", "commandbool", "commandstring"}) {
            const int before = stub->calls;
            const auto [code, message] =
                error_of(route_request(router, "PUT", base + "/" + method, "Command=" + std::string(1025, 'c')));
            EXPECT(code == 0x401);
            EXPECT(message == "Command is 1025 bytes; the limit is 1024");
            EXPECT(stub->calls == before);
            EXPECT(error_of(route_request(router, "PUT", base + "/" + method, "Command=" + std::string(1024, 'c')))
                       .first == 0);
            EXPECT(stub->calls == before + 1);
        }
        const int before = stub->calls;
        const auto [name_code, name_message] =
            error_of(route_request(router, "PUT", base + "/action", "Action=" + std::string(257, 'a')));
        EXPECT(name_code == 0x401);
        EXPECT(name_message == "Action is 257 bytes; the limit is 256");
        const auto [params_code, params_message] =
            error_of(route_request(router, "PUT", base + "/action", "Action=x&Parameters=" + std::string(8193, 'p')));
        EXPECT(params_code == 0x401);
        EXPECT(params_message == "Parameters is 8193 bytes; the limit is 8192");
        EXPECT(stub->calls == before);
        EXPECT(error_of(route_request(router, "PUT", base + "/action",
                                      "Action=" + std::string(256, 'a') + "&Parameters=" + std::string(8192, 'p')))
                   .first == 0);
        EXPECT(stub->calls == before + 1);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9292);
    }

    {
        // case: an over-long switch name or filter name is InvalidValue before the driver (#2292)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::SwitchStub>(9294)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::FilterWheelStub>(9294)));
        alpacahttp::Router router;
        const auto error_of = [&router](const std::string& path, const std::string& body) {
            const auto response = route_request(router, "PUT", path, body);
            EXPECT(response.status_code() == 200);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            return std::make_pair(json.value("ErrorNumber", -1), json.value("ErrorMessage", std::string()));
        };
        const std::string switch_path = "/api/v1/switch/9294/setswitchname";
        const auto [switch_code, switch_message] = error_of(switch_path, "Id=0&Name=" + std::string(257, 'n'));
        EXPECT(switch_code == 0x401);
        EXPECT(switch_message == "Name is 257 bytes; the limit is 256");
        EXPECT(error_of(switch_path, "Id=0&Name=" + std::string(256, 'n')).first == 0);
        const std::string names_path = "/api/v1/filterwheel/9294/names";
        const auto [names_code, names_message] =
            error_of(names_path, nlohmann::json{{"Names", {"L", std::string(257, 'f')}}}.dump());
        EXPECT(names_code == 0x401);
        EXPECT(names_message == "A filter name is 257 bytes; the limit is 256");
        EXPECT(error_of(names_path, nlohmann::json{{"Names", {"L", std::string(256, 'f')}}}.dump()).first == 0);
        registry.unregister_device(alpacacore::DeviceType::Switch, 9294);
        registry.unregister_device(alpacacore::DeviceType::FilterWheel, 9294);
    }

    {
        // case: a Location or ProfileName over 256 bytes is refused with 400 and not applied (#2292)
        const ScopedCwd scratch;
        alpacahttp::Router router;
        const std::string path = "/management/v1/description";
        const auto described = [&] {
            const auto json = nlohmann::json::parse(route_request(router, "GET", path).body(), nullptr, false);
            EXPECT(!json.is_discarded());
            return json.value("Value", nlohmann::json::object());
        };
        for (const char* field : {"Location", "ProfileName"}) {
            const nlohmann::json before = described();
            const auto response =
                route_request(router, "PUT", path, nlohmann::json{{field, std::string(257, 'l')}}.dump());
            EXPECT(response.status_code() == 400);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == 0x401);
            EXPECT(json.value("ErrorMessage", std::string()) == std::string(field) + " is 257 bytes; the limit is 256");
            EXPECT(described() == before);
            const std::string at_limit(256, 'l');
            EXPECT(route_request(router, "PUT", path, nlohmann::json{{field, at_limit}}.dump()).status_code() == 200);
            EXPECT(described().value(field, std::string()) == at_limit);
        }
    }

    {
        // case: a device holds at most 256 client registrations and refuses a new client past them (#2292)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<ConnectStubDriver>(9293);
        EXPECT(registry.register_device(stub));
        auto now = std::chrono::steady_clock::now();
        alpacahttp::Router router({}, 0, [&now] { return now; });
        const std::string base = "/api/v1/covercalibrator/9293";
        // The no-address client 1 and 255 more, at most 32 to an address.
        put_connected(router, base, "1", true);
        for (int id = 2; id <= 256; ++id) {
            put_connected(router, base, std::to_string(id), true, "10.0.0." + std::to_string(id / 32 + 1));
        }
        const auto refused = route_request(router, "PUT", base + "/connected", "Connected=true&ClientID=257");
        const auto json = nlohmann::json::parse(refused.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == 0x40B);
        EXPECT(!get_connected_value(router, base, "257"));
        // The Platform 7 connect registers the same way and is refused the same way.
        const auto refused_connect = route_request(router, "PUT", base + "/connect", "ClientID=257");
        const auto connect_json = nlohmann::json::parse(refused_connect.body(), nullptr, false);
        EXPECT(!connect_json.is_discarded() && connect_json.value("ErrorNumber", 0) == 0x40B);
        EXPECT(!get_connected_value(router, base, "257"));
        // The refusal leaves the driver as the 256 clients left it.
        EXPECT(stub->get_connected());
        put_connected(router, base, "1", true);  // a registered client still refreshes
        put_connected(router, base, "1", false);
        put_connected(router, base, "257", true);  // a slot left, so the newcomer gets it
        EXPECT(get_connected_value(router, base, "257"));
        // Registrations past the stale window no longer count.
        now += std::chrono::minutes(11);
        put_connected(router, base, "258", true);
        EXPECT(get_connected_value(router, base, "258"));
        put_connected(router, base, "258", false);
        EXPECT(!stub->get_connected());
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9293);
    }

    {
        // case: configuredevice keeps at most 128 entries and a removal frees a place (#2292)
        const ScopedCwd scratch;
        alpacahttp::Router router;
        alpacahttp::test_catalog::add_schema_and_factory(router.catalog());
        const auto configure = [&](int number) {
            const nlohmann::json body = {{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", number}};
            const auto response = route_request(router, "POST", "/management/v1/configuredevice", body.dump());
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            return std::make_pair(json.value("ErrorNumber", -1), json.value("ErrorMessage", std::string()));
        };
        for (int number = 12000; number < 12128; ++number) {
            EXPECT(configure(number).first == 0);
        }
        const auto [code, message] = configure(12128);
        EXPECT(code == 0x40B);
        EXPECT(message ==
               "The server holds 128 configured devices, the most it keeps; remove one before adding another");
        EXPECT(listed_entry(router, "Focuser", 12128).is_null());
        remove_device(router, "zzz", "focuser", 12000);
        EXPECT(configure(12128).first == 0);
        for (int number = 12001; number <= 12128; ++number) {
            remove_device(router, "zzz", "focuser", number);
        }
    }

    {
        // case: a cross-origin device PUT that reaches a driver gets 403 and never calls it (decision 0007 rule 2)
        // The guard used to sit only on the wrong-verb path (and on UTCDate and
        // Site*), so a cross-origin PUT reached the driver and only the missing
        // CORS preflight answer stood in the way. Same-origin and no-Origin PUTs
        // (NINA, ConformU, Ara) still reach the driver.
        struct CountingTelescope : route_table_stubs::TelescopeStub {
            using TelescopeStub::TelescopeStub;
            int calls = 0;
            void slew_to_coordinates_async(double, double) override { ++calls; }
        };
        struct CountingCamera : route_table_stubs::CameraStub {
            using CameraStub::CameraStub;
            int calls = 0;
            void start_exposure(double, bool) override { ++calls; }
        };
        struct CountingFocuser : route_table_stubs::FocuserStub {
            using FocuserStub::FocuserStub;
            int calls = 0;
            void move(int) override { ++calls; }
        };
        struct CountingSwitch : route_table_stubs::SwitchStub {
            using SwitchStub::SwitchStub;
            int calls = 0;
            void set_switch(int, bool) override { ++calls; }
        };
        auto telescope = std::make_shared<CountingTelescope>(9871);
        auto camera = std::make_shared<CountingCamera>(9872);
        auto focuser = std::make_shared<CountingFocuser>(9873);
        auto sw = std::make_shared<CountingSwitch>(9874);
        auto connect = std::make_shared<ConnectStubDriver>(9875);
        auto command = std::make_shared<CommandRecordingStubDriver>(9876);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        for (const std::shared_ptr<alpacacore::AlpacaDriver>& device :
             std::initializer_list<std::shared_ptr<alpacacore::AlpacaDriver>>{telescope, camera, focuser, sw, connect,
                                                                              command}) {
            EXPECT(registry.register_device(device));
        }
        alpacahttp::Router router;
        const auto send = [&](const std::string& path, const std::string& body, const std::string& origin) {
            std::ostringstream raw;
            raw << "PUT " << path << " HTTP/1.1\r\nHost: localhost\r\n";
            if (!origin.empty()) {
                raw << "Origin: " << origin << "\r\n";
            }
            raw << "Content-Type: application/x-www-form-urlencoded\r\n"
                << "Content-Length: " << body.size() << "\r\n\r\n"
                << body;
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            return router.route(request, 1);
        };
        struct Case {
            std::string path;
            std::string body;
            std::string second_body;  // the no-Origin request; differs only for Connected
            std::function<int()> calls;
        };
        const Case cases[] = {
            {"/api/v1/telescope/9871/slewtocoordinatesasync", "RightAscension=1&Declination=2&ClientID=1", "",
             [&] { return telescope->calls; }},
            {"/api/v1/camera/9872/startexposure", "Duration=1&Light=true&ClientID=1", "",
             [&] { return camera->calls; }},
            {"/api/v1/focuser/9873/move", "Position=100&ClientID=1", "", [&] { return focuser->calls; }},
            {"/api/v1/switch/9874/setswitch", "Id=0&State=true&ClientID=1", "", [&] { return sw->calls; }},
            {"/api/v1/covercalibrator/9875/connected", "Connected=true&ClientID=1", "Connected=false&ClientID=1",
             [&] { return connect->connect_count + connect->disconnect_count; }},
            {"/api/v1/covercalibrator/9876/action", "Action=x&Parameters=y&ClientID=1", "",
             [&] { return command->calls; }},
        };
        for (const auto& c : cases) {
            const auto blocked = send(c.path, c.body + "&ClientTransactionID=55", "http://evil.example");
            EXPECT(blocked.status_code() == 403);
            const auto json = nlohmann::json::parse(blocked.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            EXPECT(json.value("ClientTransactionID", 0U) == 55U);
            EXPECT(json.value("ErrorMessage", "") == "Cross-origin device method requests are not allowed");
            EXPECT(c.calls() == 0);

            EXPECT(send(c.path, c.body, "http://localhost").status_code() == 200);
            EXPECT(c.calls() == 1);
            EXPECT(send(c.path, c.second_body.empty() ? c.body : c.second_body, "").status_code() == 200);
            EXPECT(c.calls() == 2);
        }
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9871);
        registry.unregister_device(alpacacore::DeviceType::Camera, 9872);
        registry.unregister_device(alpacacore::DeviceType::Focuser, 9873);
        registry.unregister_device(alpacacore::DeviceType::Switch, 9874);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9875);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9876);
    }

    {
        // case: every Telescope setter and parameterised command hands the parsed value to the driver (#2897)
        struct RecordingTelescope : route_table_stubs::TelescopeStub {
            using TelescopeStub::TelescopeStub;
            std::vector<std::string> calls;
            void note(const std::string& what, const nlohmann::json& args) { calls.push_back(what + args.dump()); }
            void set_does_refraction(bool v) override { note("does_refraction", {v}); }
            void set_slew_settle_time(int v) override { note("slew_settle_time", {v}); }
            void set_tracking(bool v) override { note("tracking", {v}); }
            void set_declination_rate(double v) override { note("declination_rate", {v}); }
            void set_right_ascension_rate(double v) override { note("right_ascension_rate", {v}); }
            void set_tracking_rate(int v) override { note("tracking_rate", {v}); }
            void set_target_declination(double v) override { note("target_declination", {v}); }
            void set_target_right_ascension(double v) override { note("target_right_ascension", {v}); }
            void set_side_of_pier(int v) override { note("side_of_pier", {v}); }
            void set_site_elevation(double v) override { note("site_elevation", {v}); }
            void set_site_latitude(double v) override { note("site_latitude", {v}); }
            void set_site_longitude(double v) override { note("site_longitude", {v}); }
            void sync_to_alt_az(double alt, double az) override { note("sync_to_alt_az", {alt, az}); }
            void sync_to_coordinates(double ra, double dec) override { note("sync_to_coordinates", {ra, dec}); }
            void pulse_guide(int direction, int duration) override { note("pulse_guide", {direction, duration}); }
        };
        constexpr int kNum = 9921;
        auto telescope = std::make_shared<RecordingTelescope>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(telescope));
        alpacahttp::Router router;
        const std::string base = "/api/v1/telescope/" + std::to_string(kNum) + "/";
        const std::pair<const char*, const char*> puts[] = {
            {"doesrefraction", "DoesRefraction=true"},
            {"slewsettletime", "SlewSettleTime=3"},
            {"tracking", "Tracking=true"},
            {"declinationrate", "DeclinationRate=0.5"},
            {"rightascensionrate", "RightAscensionRate=-0.25"},
            {"trackingrate", "TrackingRate=2"},
            {"targetdeclination", "TargetDeclination=45.5"},
            {"targetrightascension", "TargetRightAscension=12.25"},
            {"sideofpier", "SideOfPier=1"},
            {"siteelevation", "SiteElevation=250.5"},
            {"sitelatitude", "SiteLatitude=51.5"},
            {"sitelongitude", "SiteLongitude=-0.25"},
            {"synctoaltaz", "Altitude=30.5&Azimuth=120.25"},
            {"synctocoordinates", "RightAscension=6.5&Declination=-20.25"},
            {"pulseguide", "Direction=2&Duration=150"},
        };
        for (const auto& [method, body] : puts) {
            const auto value = routed_value(router, "PUT", base + method, body);
            if (!value.is_null()) std::cerr << "  PUT " << method << ": " << value.dump() << "\n";
            EXPECT(value.is_null());
        }
        const std::vector<std::string> expected = {
            "does_refraction[true]",
            "slew_settle_time[3]",
            "tracking[true]",
            "declination_rate[0.5]",
            "right_ascension_rate[-0.25]",
            "tracking_rate[2]",
            "target_declination[45.5]",
            "target_right_ascension[12.25]",
            "side_of_pier[1]",
            "site_elevation[250.5]",
            "site_latitude[51.5]",
            "site_longitude[-0.25]",
            "sync_to_alt_az[30.5,120.25]",
            "sync_to_coordinates[6.5,-20.25]",
            "pulse_guide[2,150]",
        };
        for (const auto& call : telescope->calls) std::cerr << "  driver saw " << call << "\n";
        EXPECT(telescope->calls == expected);
        registry.unregister_device(alpacacore::DeviceType::Telescope, kNum);
    }

    {
        // case: Telescope TrackingRates lists the driver's rates and DestinationSideOfPier needs RA and Dec (#2897)
        struct ListingTelescope : route_table_stubs::TelescopeStub {
            using TelescopeStub::TelescopeStub;
            mutable std::vector<std::pair<double, double>> asked;
            std::vector<int> get_tracking_rates() const override { return {0, 2, 3}; }
            int get_destination_side_of_pier(double ra, double dec) const override {
                asked.emplace_back(ra, dec);
                return ra > dec ? 1 : 0;
            }
        };
        constexpr int kNum = 9922;
        auto telescope = std::make_shared<ListingTelescope>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(telescope));
        alpacahttp::Router router;
        const std::string base = "/api/v1/telescope/" + std::to_string(kNum) + "/";
        EXPECT(routed_value(router, "GET", base + "trackingrates") == nlohmann::json::array({0, 2, 3}));
        EXPECT(routed_value(router, "GET", base + "destinationsideofpier?RightAscension=21.5&Declination=20") ==
               nlohmann::json(1));
        EXPECT((telescope->asked == std::vector<std::pair<double, double>>{{21.5, 20.0}}));
        // Missing Declination is a request the server cannot interpret: 400 text, no driver call.
        const auto missing = route_request(router, "GET", base + "destinationsideofpier?RightAscension=13.5");
        EXPECT(missing.status_code() == 400);
        EXPECT(missing.body() == "Missing parameter: Declination");
        EXPECT(telescope->asked.size() == 1);
        registry.unregister_device(alpacacore::DeviceType::Telescope, kNum);
    }

    {
        // case: PUT UTCDate keeps three fraction digits, pads a short fraction and refuses a non-numeric one (#2897)
        constexpr int kNum = 9923;
        auto scope = std::make_shared<TelescopeClockStubDriver>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(scope));
        alpacahttp::Router router;
        // A disciplined host is never stepped, so only the driver sees the value.
        router.set_host_clock_hooks([] { return true; },
                                    [](std::chrono::system_clock::time_point, std::string&) { return false; });
        const std::string path = "/api/v1/telescope/" + std::to_string(kNum) + "/utcdate";
        using namespace std::chrono;
        const auto second = sys_days{year{2026} / 1 / 2} + hours{3} + minutes{4} + seconds{5};
        EXPECT(routed_value(router, "PUT", path, R"({"UTCDate":"2026-01-02T03:04:05.12345Z"})").is_null());
        EXPECT(scope->get_utc_date() == second + milliseconds{123});
        EXPECT(routed_value(router, "PUT", path, R"({"UTCDate":"2026-01-02T03:04:05.5Z"})").is_null());
        EXPECT(scope->get_utc_date() == second + milliseconds{500});
        const auto garbled = route_request(router, "PUT", path, R"({"UTCDate":"2026-01-02T03:04:05.x9Z"})");
        EXPECT(garbled.status_code() == 400);
        EXPECT(garbled.body() == "Invalid UTC date format: 2026-01-02T03:04:05.x9Z");
        EXPECT(scope->utc_writes == 2);
        registry.unregister_device(alpacacore::DeviceType::Telescope, kNum);
    }

    {
        // case: PUT UTCDate one second before the epoch reaches the driver (#2897)
        // timegm() answers -1 for 1969-12-31T23:59:59, a valid instant. The route took
        // that for a failed conversion and answered 400, so the driver never saw it.
        constexpr int kNum = 9933;
        auto scope = std::make_shared<TelescopeClockStubDriver>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(scope));
        alpacahttp::Router router;
        router.set_host_clock_hooks([] { return true; },
                                    [](std::chrono::system_clock::time_point, std::string&) { return false; });
        const std::string path = "/api/v1/telescope/" + std::to_string(kNum) + "/utcdate";
        const auto value = routed_value(router, "PUT", path, R"({"UTCDate":"1969-12-31T23:59:59Z"})");
        if (!value.is_null()) std::cerr << "  PUT utcdate 1969-12-31T23:59:59Z: " << value.dump() << "\n";
        EXPECT(value.is_null());
        EXPECT(scope->utc_writes == 1);
        EXPECT(scope->get_utc_date() == std::chrono::system_clock::from_time_t(-1));
        registry.unregister_device(alpacacore::DeviceType::Telescope, kNum);
    }

    {
        // case: every Camera setter hands the parsed value to the driver (#2897)
        struct RecordingCamera : route_table_stubs::CameraStub {
            using CameraStub::CameraStub;
            std::vector<std::string> calls;
            void note(const std::string& what, const nlohmann::json& args) { calls.push_back(what + args.dump()); }
            void set_bin_x(int v) override { note("bin_x", {v}); }
            void set_bin_y(int v) override { note("bin_y", {v}); }
            void set_fast_readout(bool v) override { note("fast_readout", {v}); }
            void set_cooler_on(bool v) override { note("cooler_on", {v}); }
            void set_set_ccd_temperature(double v) override { note("set_ccd_temperature", {v}); }
            void set_num_x(int v) override { note("num_x", {v}); }
            void set_num_y(int v) override { note("num_y", {v}); }
            void set_offset(int v) override { note("offset", {v}); }
            void set_readout_mode(int v) override { note("readout_mode", {v}); }
            void set_start_x(int v) override { note("start_x", {v}); }
            void set_start_y(int v) override { note("start_y", {v}); }
            void set_sub_exposure_duration(double v) override { note("sub_exposure_duration", {v}); }
            void pulse_guide(int direction, int duration) override { note("pulse_guide", {direction, duration}); }
        };
        constexpr int kNum = 9924;
        auto camera = std::make_shared<RecordingCamera>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(camera));
        alpacahttp::Router router;
        const std::string base = "/api/v1/camera/" + std::to_string(kNum) + "/";
        const std::pair<const char*, const char*> puts[] = {
            {"binx", "BinX=2"},
            {"biny", "BinY=3"},
            {"fastreadout", "FastReadout=true"},
            {"cooleron", "CoolerOn=true"},
            {"setccdtemperature", "SetCCDTemperature=-10.5"},
            {"numx", "NumX=640"},
            {"numy", "NumY=480"},
            {"offset", "Offset=12"},
            {"readoutmode", "ReadoutMode=1"},
            {"startx", "StartX=16"},
            {"starty", "StartY=8"},
            {"subexposureduration", "SubExposureDuration=0.25"},
            {"pulseguide", "Direction=3&Duration=200"},
        };
        for (const auto& [method, body] : puts) {
            const auto value = routed_value(router, "PUT", base + method, body);
            if (!value.is_null()) std::cerr << "  PUT " << method << ": " << value.dump() << "\n";
            EXPECT(value.is_null());
        }
        const std::vector<std::string> expected = {
            "bin_x[2]",
            "bin_y[3]",
            "fast_readout[true]",
            "cooler_on[true]",
            "set_ccd_temperature[-10.5]",
            "num_x[640]",
            "num_y[480]",
            "offset[12]",
            "readout_mode[1]",
            "start_x[16]",
            "start_y[8]",
            "sub_exposure_duration[0.25]",
            "pulse_guide[3,200]",
        };
        for (const auto& call : camera->calls) std::cerr << "  driver saw " << call << "\n";
        EXPECT(camera->calls == expected);
        registry.unregister_device(alpacacore::DeviceType::Camera, kNum);
    }

    {
        // case: Camera Gains, Offsets and ReadoutModes list the driver's names and PercentCompleted is whole (#2897)
        struct ListingCamera : route_table_stubs::CameraStub {
            using CameraStub::CameraStub;
            std::vector<std::string> get_gains() const override { return {"Low", "High"}; }
            std::vector<std::string> get_offsets() const override { return {"Zero", "Ten"}; }
            std::vector<std::string> get_readout_modes() const override { return {"Normal", "Fast"}; }
            alpacacore::CameraState get_camera_state() const override { return alpacacore::CameraState::Exposing; }
            double get_percent_completed() const override { return 42.9; }
        };
        constexpr int kNum = 9925;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(std::make_shared<ListingCamera>(kNum)));
        alpacahttp::Router router;
        const std::string base = "/api/v1/camera/" + std::to_string(kNum) + "/";
        EXPECT(routed_value(router, "GET", base + "gains") == nlohmann::json::array({"Low", "High"}));
        EXPECT(routed_value(router, "GET", base + "offsets") == nlohmann::json::array({"Zero", "Ten"}));
        EXPECT(routed_value(router, "GET", base + "readoutmodes") == nlohmann::json::array({"Normal", "Fast"}));
        const auto percent = routed_value(router, "GET", base + "percentcompleted");
        EXPECT(percent.is_number_integer() && percent == 42);
        registry.unregister_device(alpacacore::DeviceType::Camera, kNum);
    }

    {
        // case: every Switch Id getter answers for the Id asked and SetAsync and SetAsyncValue reach the driver (#2897)
        struct RecordingSwitch : route_table_stubs::SwitchStub {
            using SwitchStub::SwitchStub;
            std::vector<std::string> calls;
            bool get_can_write(int id) const override { return id == 1; }
            bool get_switch(int id) const override { return id == 2; }
            double get_switch_value(int id) const override { return id * 1.5; }
            std::string get_switch_name(int id) const override { return "Switch " + std::to_string(id); }
            std::string get_switch_description(int id) const override { return "Port " + std::to_string(id); }
            double get_min_switch_value(int id) const override { return -id; }
            double get_max_switch_value(int id) const override { return id * 10.0; }
            bool get_state_change_complete(int id) const override { return id == 3; }
            double get_switch_step(int id) const override { return id * 0.5; }
            void set_async(int id, bool state) override {
                calls.push_back("set_async" + nlohmann::json{id, state}.dump());
            }
            void set_async_value(int id, double value) override {
                calls.push_back("set_async_value" + nlohmann::json{id, value}.dump());
            }
        };
        constexpr int kNum = 9926;
        auto sw = std::make_shared<RecordingSwitch>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(sw));
        alpacahttp::Router router;
        const std::string base = "/api/v1/switch/" + std::to_string(kNum) + "/";
        EXPECT(routed_value(router, "GET", base + "canwrite?Id=1") == true);
        EXPECT(routed_value(router, "GET", base + "getswitch?Id=2") == true);
        EXPECT(routed_value(router, "GET", base + "getswitchvalue?Id=3") == 4.5);
        EXPECT(routed_value(router, "GET", base + "getswitchname?Id=8") == "Switch 8");
        EXPECT(routed_value(router, "GET", base + "getswitchdescription?Id=4") == "Port 4");
        EXPECT(routed_value(router, "GET", base + "minswitchvalue?Id=5") == -5.0);
        EXPECT(routed_value(router, "GET", base + "maxswitchvalue?Id=6") == 60.0);
        EXPECT(routed_value(router, "GET", base + "statechangecomplete?Id=3") == true);
        EXPECT(routed_value(router, "GET", base + "switchstep?Id=7") == 3.5);
        EXPECT(routed_value(router, "PUT", base + "setasync", "Id=1&State=true").is_null());
        EXPECT(routed_value(router, "PUT", base + "setasyncvalue", "Id=2&Value=7.5").is_null());
        EXPECT((sw->calls == std::vector<std::string>{"set_async[1,true]", "set_async_value[2,7.5]"}));
        registry.unregister_device(alpacacore::DeviceType::Switch, kNum);
    }

    {
        // case: every Rotator setter and move hands the parsed position to the driver (#2897)
        struct RecordingRotator : route_table_stubs::RotatorStub {
            using RotatorStub::RotatorStub;
            std::vector<std::string> calls;
            void note(const std::string& what, const nlohmann::json& args) { calls.push_back(what + args.dump()); }
            void set_reverse(bool v) override { note("reverse", {v}); }
            void move(double v) override { note("move", {v}); }
            void move_absolute(double v) override { note("move_absolute", {v}); }
            void move_mechanical(double v) override { note("move_mechanical", {v}); }
            void sync(double v) override { note("sync", {v}); }
            void set_target_position(double v) override { note("target_position", {v}); }
        };
        constexpr int kNum = 9927;
        auto rotator = std::make_shared<RecordingRotator>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(rotator));
        alpacahttp::Router router;
        const std::string base = "/api/v1/rotator/" + std::to_string(kNum) + "/";
        const std::pair<const char*, const char*> puts[] = {
            {"reverse", "Reverse=true"},        {"move", "Position=10.5"},
            {"moveabsolute", "Position=90.25"}, {"movemechanical", "Position=180.5"},
            {"sync", "Position=45.75"},         {"targetposition", "TargetPosition=270.5"},
        };
        for (const auto& [method, body] : puts) {
            EXPECT(routed_value(router, "PUT", base + method, body).is_null());
        }
        EXPECT((rotator->calls == std::vector<std::string>{"reverse[true]", "move[10.5]", "move_absolute[90.25]",
                                                           "move_mechanical[180.5]", "sync[45.75]",
                                                           "target_position[270.5]"}));
        registry.unregister_device(alpacacore::DeviceType::Rotator, kNum);
    }

    {
        // case: every Dome setter and slew hands the parsed value to the driver (#2897)
        struct RecordingDome : route_table_stubs::DomeStub {
            using DomeStub::DomeStub;
            std::vector<std::string> calls;
            void note(const std::string& what, const nlohmann::json& args) { calls.push_back(what + args.dump()); }
            void set_slaved(bool v) override { note("slaved", {v}); }
            void slew_to_azimuth(double v) override { note("slew_to_azimuth", {v}); }
            void slew_to_altitude(double v) override { note("slew_to_altitude", {v}); }
            void sync_to_azimuth(double v) override { note("sync_to_azimuth", {v}); }
        };
        constexpr int kNum = 9928;
        auto dome = std::make_shared<RecordingDome>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(dome));
        alpacahttp::Router router;
        const std::string base = "/api/v1/dome/" + std::to_string(kNum) + "/";
        EXPECT(routed_value(router, "PUT", base + "slaved", "Slaved=true").is_null());
        EXPECT(routed_value(router, "PUT", base + "slewtoazimuth", "Azimuth=123.5").is_null());
        EXPECT(routed_value(router, "PUT", base + "slewtoaltitude", "Altitude=45.25").is_null());
        EXPECT(routed_value(router, "PUT", base + "synctoazimuth", "Azimuth=200.75").is_null());
        EXPECT((dome->calls == std::vector<std::string>{"slaved[true]", "slew_to_azimuth[123.5]",
                                                        "slew_to_altitude[45.25]", "sync_to_azimuth[200.75]"}));
        registry.unregister_device(alpacacore::DeviceType::Dome, kNum);
    }

    {
        // case: Focuser TempComp PUT hands the parsed value to the driver (#2897)
        struct RecordingFocuser : route_table_stubs::FocuserStub {
            using FocuserStub::FocuserStub;
            std::vector<bool> temp_comp;
            void set_temp_comp(bool v) override { temp_comp.push_back(v); }
        };
        constexpr int kNum = 9929;
        auto focuser = std::make_shared<RecordingFocuser>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(focuser));
        alpacahttp::Router router;
        const std::string path = "/api/v1/focuser/" + std::to_string(kNum) + "/tempcomp";
        EXPECT(routed_value(router, "PUT", path, "TempComp=true").is_null());
        EXPECT(routed_value(router, "PUT", path, "TempComp=false").is_null());
        EXPECT((focuser->temp_comp == std::vector<bool>{true, false}));
        registry.unregister_device(alpacacore::DeviceType::Focuser, kNum);
    }

    {
        // case: ObservingConditions reads the sensor name from the query, a JSON body or a form body (#2897)
        struct NamingConditions : route_table_stubs::ObservingConditionsStub {
            using ObservingConditionsStub::ObservingConditionsStub;
            mutable std::vector<std::string> asked;
            double get_time_since_last_update(std::string_view name) const override {
                asked.emplace_back(name);
                return 2.5;
            }
            std::string get_sensor_description(std::string_view name) const override {
                asked.emplace_back(name);
                return "sensor " + std::string(name);
            }
        };
        constexpr int kNum = 9930;
        auto conditions = std::make_shared<NamingConditions>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(conditions));
        alpacahttp::Router router;
        const std::string base = "/api/v1/observingconditions/" + std::to_string(kNum) + "/";
        EXPECT(routed_value(router, "GET", base + "timesincelastupdate?PropertyName=Humidity") == 2.5);
        EXPECT(routed_value(router, "GET", base + "sensordescription?SensorName=Pressure") == "sensor Pressure");
        EXPECT(routed_value(router, "GET", base + "sensordescription", R"({"PropertyName":"Temperature"})") ==
               "sensor Temperature");
        EXPECT(routed_value(router, "GET", base + "sensordescription", R"({"SensorName":"WindSpeed"})") ==
               "sensor WindSpeed");
        EXPECT(routed_value(router, "GET", base + "sensordescription", "PropertyName=SkyQuality") ==
               "sensor SkyQuality");
        EXPECT(routed_value(router, "GET", base + "sensordescription", "SensorName=RainRate") == "sensor RainRate");
        // A JSON name that is not a string is a request the server cannot interpret.
        for (const char* body : {R"({"PropertyName":5})", R"({"SensorName":true})"}) {
            const auto refused = route_request(router, "GET", base + "sensordescription", body);
            EXPECT(refused.status_code() == 400);
            EXPECT(refused.body().rfind("Invalid JSON value for parameter: ", 0) == 0);
        }
        EXPECT((conditions->asked == std::vector<std::string>{"Humidity", "Pressure", "Temperature", "WindSpeed",
                                                              "SkyQuality", "RainRate"}));
        registry.unregister_device(alpacacore::DeviceType::ObservingConditions, kNum);
    }

    {
        // case: ObservingConditions AveragePeriod PUT hands the parsed period to the driver (#2897)
        struct PeriodConditions : route_table_stubs::ObservingConditionsStub {
            using ObservingConditionsStub::ObservingConditionsStub;
            std::vector<double> periods;
            void set_average_period(double hours) override { periods.push_back(hours); }
        };
        constexpr int kNum = 9931;
        auto conditions = std::make_shared<PeriodConditions>(kNum);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(conditions));
        alpacahttp::Router router;
        EXPECT(routed_value(router, "PUT", "/api/v1/observingconditions/" + std::to_string(kNum) + "/averageperiod",
                            "AveragePeriod=0.5")
                   .is_null());
        EXPECT((conditions->periods == std::vector<double>{0.5}));
        registry.unregister_device(alpacacore::DeviceType::ObservingConditions, kNum);
    }

    {
        // case: FilterWheel Names PUT refuses a value that is not an array of strings with 400 (#2897)
        constexpr int kNum = 9932;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::FilterWheelStub>(kNum)));
        alpacahttp::Router router;
        const std::string path = "/api/v1/filterwheel/" + std::to_string(kNum) + "/names";
        for (const char* body : {R"({"Names":"Red"})", R"({"Names":["Red",5]})"}) {
            const auto refused = route_request(router, "PUT", path, body);
            EXPECT(refused.status_code() == 400);
            EXPECT(refused.body() == "Names must be an array of strings");
        }
        EXPECT(routed_value(router, "PUT", path, R"({"Names":["Red","Green"]})").is_null());
        EXPECT(routed_value(router, "GET", path) == nlohmann::json::array({"Red", "Green"}));
        registry.unregister_device(alpacacore::DeviceType::FilterWheel, kNum);
    }
}
