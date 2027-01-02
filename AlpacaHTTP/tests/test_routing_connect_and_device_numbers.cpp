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

#include "fake_http_client.h"
#include "test_routing_support.h"

void run_connect_and_device_numbers() {
    {
        // case: Connected=false reports a pending disconnect at timeout or server stop
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        const std::string base = "/api/v1/covercalibrator/9705";
        enum class Outcome { Timeout, Stop, Complete };
        for (auto outcome : {Outcome::Timeout, Outcome::Stop, Outcome::Complete}) {
            alpacahttp::Router wait_router;
            if (outcome == Outcome::Timeout) {
                wait_router.set_disconnect_wait_limit_for_test(std::chrono::milliseconds(0));
            }
            auto stub = std::make_shared<ConnectStubDriver>(9705);
            EXPECT(registry.register_device(stub));
            put_connected(wait_router, base, "1", true);
            int polls = 0;
            stub->disconnect_pending = [&] {
                if (outcome == Outcome::Stop && polls == 1) {
                    wait_router.set_stopping(true);
                }
                // A missed stop or deadline reaches completion and wrongly returns success.
                return ++polls <= 3;
            };
            const auto response = route_request(wait_router, "PUT", base + "/connected", "Connected=false&ClientID=1");
            EXPECT(response.status_code() == 200);
            const auto json = nlohmann::json::parse(response.body());
            if (outcome == Outcome::Complete) {
                EXPECT(json.value("ErrorNumber", -1) == 0);
                EXPECT(!stub->get_connecting());
            } else {
                EXPECT(json.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::DriverException));
                EXPECT(json.value("ErrorMessage", "").find("Connect Stub was still disconnecting") !=
                       std::string::npos);
            }
            EXPECT(stub->disconnect_count == 1);

            // A live link after teardown must not restore the caller's registration.
            stub->disconnect_pending = {};
            stub->set_connected(true);
            EXPECT(!get_connected_value(wait_router, base, "1"));
            registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9705);
        }
    }

    // Issue #776: a synchronous connect() that throws NotConnected is reported
    // as a DriverException, and the failed client's registration is dropped.
    {
        // case: sync connect failure
        alpacahttp::Router router;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<ThrowingSyncConnectStubDriver>(9651);
        EXPECT(registry.register_device(stub));

        const auto failed = nlohmann::json::parse(
            route_request(router, "PUT", "/api/v1/covercalibrator/9651/connected", "Connected=true&ClientID=1").body(),
            nullptr, false);
        EXPECT(!failed.is_discarded());
        EXPECT(failed.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::DriverException));
        EXPECT(failed.value("ErrorMessage", "") == std::string(ThrowingSyncConnectStubDriver::kReason));

        // Client 1 holds no registration, so another client's disconnect is
        // the last one out and reaches the driver.
        const auto released = nlohmann::json::parse(
            route_request(router, "PUT", "/api/v1/covercalibrator/9651/connected", "Connected=false&ClientID=2").body(),
            nullptr, false);
        EXPECT(!released.is_discarded() && released.value("ErrorNumber", -1) == 0);
        EXPECT(stub->disconnect_calls == 1);

        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9651);
    }

    // Issue #384: the cross-origin 403 echoes the client's transaction id.
    {
        alpacahttp::Router router;

        // Both callers of reject_cross_origin_request() had already parsed the
        // real ClientTransactionID and passed it to every other error path in
        // the same handler; only this one returned a hardcoded 0. The Alpaca
        // convention is that ClientTransactionID echoes what the client sent,
        // and clients are allowed to match responses to requests on it -- so
        // the one reply whose explanation a client most needs to surface was
        // the one reply it could not attribute.
        const auto rejected = [&router](const std::string& path, const std::string& body) {
            std::ostringstream raw;
            raw << "PUT " << path << "?ClientTransactionID=4242 HTTP/1.1\r\n"
                << "Host: localhost\r\n"
                << "Origin: http://evil.example\r\n"
                << "Content-Type: application/json\r\n"
                << "Content-Length: " << body.size() << "\r\n\r\n"
                << body;
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            return router.route(request, 1);
        };

        // The utcdate setter is the third caller (added by #401, because a
        // UTCDate write can step the host clock), and it is the one whose
        // ClientTransactionID comes from the DeviceCall built in handle_device
        // rather than from a line or two up -- so it is the easiest of the
        // three to leave on the hardcoded 0. It needs a registered telescope
        // to reach the setter at all.
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto cross_origin_scope = std::make_shared<TelescopeClockStubDriver>(9804);
        EXPECT(registry.register_device(cross_origin_scope));

        // The management endpoints read ClientTransactionID from the query
        // string; a device PUT reads it from the BODY (handle_device()), so
        // the utcdate case has to send it there or it would assert against a
        // 0 the fix never touches -- a test that fails for the wrong reason.
        struct Case {
            const char* path;
            const char* body;
        };
        for (const Case& c : {Case{"/management/v1/synctime", "{}"}, Case{"/management/v1/wifi/connect", "{}"},
                              Case{"/api/v1/telescope/9804/utcdate", R"({"ClientTransactionID": 4242})"}}) {
            const char* path = c.path;
            const auto response = rejected(path, c.body);
            EXPECT(response.status_code() == 403);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            EXPECT(json.value("ClientTransactionID", 0U) == 4242U);
            // Still the cross-origin rejection and not some other error that
            // happens to echo the id.
            EXPECT(json.value("ErrorMessage", "").find("Cross-origin") != std::string::npos);
        }

        // A request that sends no ClientTransactionID still gets 0 back, which
        // is what the Alpaca default means -- the fix is an echo, not a
        // synthesised value.
        {
            std::ostringstream raw;
            raw << "PUT /management/v1/synctime HTTP/1.1\r\n"
                << "Host: localhost\r\n"
                << "Origin: http://evil.example\r\n"
                << "Content-Type: application/json\r\n"
                << "Content-Length: 2\r\n\r\n{}";
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            const auto response = router.route(request, 1);
            EXPECT(response.status_code() == 403);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ClientTransactionID", 99U) == 0U);
        }

        registry.unregister_device(alpacacore::DeviceType::Telescope, 9804);
    }

    // Issue #509: the 403 also echoes a ClientTransactionID that arrives only
    // in the JSON body.
    {
        alpacahttp::Router router;
        for (const char* path : {"/management/v1/description", "/management/v1/loglevel", "/management/v1/synctime"}) {
            for (const char* method : {"PUT", "POST"}) {
                const std::string body = R"({"ClientTransactionID": 4242})";
                std::ostringstream raw;
                raw << method << " " << path << " HTTP/1.1\r\n"
                    << "Host: localhost\r\n"
                    << "Origin: http://evil.example\r\n"
                    << "Content-Type: application/json\r\n"
                    << "Content-Length: " << body.size() << "\r\n\r\n"
                    << body;
                alpacahttp::Request request;
                EXPECT(request.parse(raw.str()));
                const auto response = router.route(request, 1);
                EXPECT(response.status_code() == 403);
                const auto json = nlohmann::json::parse(response.body(), nullptr, false);
                EXPECT(!json.is_discarded());
                EXPECT(json.value("ClientTransactionID", 0U) == 4242U);
                EXPECT(json.value("ErrorMessage", "").find("Cross-origin") != std::string::npos);
            }
        }
    }

    {
        // case: a deviceNumber outside int or with a fraction is refused by name, logged below WARNING (#1476)
        // ADR 0007 rule 4: get<int>() wrapped 4294967299 to device 3 and cut
        // 3.5 to 3. Rule 9: a config error the client sent is not logged at
        // WARNING or above.
        std::vector<std::string> loud;
        std::mutex loud_mutex;
        struct SinkRestore {
            alpacacore::logging::LogSink sink = alpacacore::logging::get_log_sink();
            ~SinkRestore() { alpacacore::logging::set_log_sink(sink); }
        } sink_restore;
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level < alpacacore::logging::LogLevel::Warn) return;
                std::lock_guard<std::mutex> lock(loud_mutex);
                loud.emplace_back(message);
            });

        alpacahttp::Router router;
        for (const auto& [path, body, field] : {
                 std::tuple{"/management/v1/configuredevice",
                            R"({"vendor":"nosuchvendor","deviceType":"focuser","deviceNumber":4294967299})",
                            "deviceNumber"},
                 std::tuple{"/management/v1/configuredevice",
                            R"({"vendor":"nosuchvendor","deviceType":"focuser","deviceNumber":3.5})", "deviceNumber"},
                 std::tuple{"/management/v1/removedevice",
                            R"({"vendor":"nosuchvendor","deviceType":"focuser","deviceNumber":4294967299})",
                            "deviceNumber"},
                 std::tuple{"/management/v1/configuredevice",
                            R"({"vendor":"nosuchvendor","deviceType":"focuser","deviceNumber":true})",
                            "'deviceNumber' has the wrong type (got boolean)"},
                 std::tuple{"/management/v1/removedevice",
                            R"({"vendor":"nosuchvendor","deviceType":"focuser","deviceNumber":true})",
                            "'deviceNumber' has the wrong type (got boolean)"},
                 std::tuple{"/management/v1/configuredevice",
                            R"({"vendor":"nosuchvendor","deviceType":5,"deviceNumber":1})", "deviceType"},
                 std::tuple{"/management/v1/removedevice",
                            R"({"vendor":"nosuchvendor","deviceType":5,"deviceNumber":1})", "deviceType"},
             }) {
            const auto response = route_request(router, "POST", path, body);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            const auto message = json.is_discarded() ? std::string{} : json.value("ErrorMessage", std::string{});
            if (message.find(field) == std::string::npos) {
                std::cerr << path << " " << body << " -> " << response.body() << "\n";
            }
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
            EXPECT(message.find(field) != std::string::npos);
        }
        {
            std::lock_guard<std::mutex> lock(loud_mutex);
            for (const auto& line : loud) std::cerr << "logged at WARNING or above: " << line << "\n";
            EXPECT(loud.empty());
        }
    }

    {
        // case: a persisted deviceNumber outside int is listed as failed with no number (#1476)
        // It has no key, so it does not stand in for device 3, the number
        // get<int>() wrapped it to.
        const ScopedCwd scratch;
        std::filesystem::create_directories("config");
        {
            std::ofstream out(std::filesystem::path("config") / "registered_devices.json", std::ios::trunc);
            out << R"([{"vendor":"nosuchvendor","deviceType":"focuser","deviceNumber":4294967299}])";
        }
        alpacahttp::Router router;
        const auto listed =
            nlohmann::json::parse(route_request(router, "GET", "/management/v1/faileddevices").body(), nullptr, false);
        EXPECT(!listed.is_discarded() && listed.contains("Value") && listed["Value"].is_array());
        EXPECT(listed["Value"].size() == 1);
        if (listed["Value"][0].value("DeviceNumber", 0) != -1) std::cerr << listed.dump() << "\n";
        EXPECT(listed["Value"][0].value("DeviceNumber", 0) == -1);
    }

#ifdef ALPACACORE_ENABLE_SKYWATCHER
    // Issue #388: an explicit JSON null in a device config reads as absence,
    // not as a type error.
    {
        alpacahttp::Router router;

        // `contains()` is true for an explicit null and json::value() throws
        // type_error rather than returning the default, so this used to throw
        // out of the vendor branch, get caught by the handler's outer catch,
        // and come back as an nlohmann type complaint instead of the specific
        // message the field has. Since #274/#353 these two fields decide
        // whether the device connects at all, so the difference matters.
        nlohmann::json config = {{"vendor", "skywatcher"},     {"deviceType", "telescope"}, {"deviceNumber", 0},
                                 {"connectionType", "serial"}, {"portPath", "/dev/null"},   {"siteLatitude", nullptr},
                                 {"siteLongitude", nullptr}};
        const auto response = route_request(router, "POST", "/management/v1/configuredevice", config.dump());
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        const std::string message = json.value("ErrorMessage", "");
        EXPECT(message.find("Site latitude and longitude are required") != std::string::npos);
        // The failure mode this replaces: any nlohmann type_error text.
        EXPECT(message.find("json.exception") == std::string::npos);
    }

    {
        // Issue #388, the other half: a config field of a genuinely wrong TYPE
        // is still an error -- silently falling back would accept a typo'd
        // config and register a device with defaults nobody asked for -- but
        // config_from_json() (the catalog bridge) reports it as an AlpacaException naming
        // the field rather than letting nlohmann's type_error reach the outer catch.
        //
        // The null case above does NOT cover this: it asserts only the absence
        // of "json.exception" text, and passes with or without the try/catch,
        // because a null never reaches get<T>() at all. Deleting the wrong-type
        // check in config_from_json() (the Double arm) must fail HERE.
        alpacahttp::Router router;
        nlohmann::json config = {{"vendor", "skywatcher"},  {"deviceType", "telescope"},
                                 {"deviceNumber", 50},      {"connectionType", "serial"},
                                 {"portPath", "/dev/null"}, {"siteLatitude", "-43.5"},  // a string, not a number
                                 {"siteLongitude", 172.6}};
        const auto response = route_request(router, "POST", "/management/v1/configuredevice", config.dump());
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        const std::string message = json.value("ErrorMessage", "");
        // Names the field, and says what it got.
        EXPECT(message.find("siteLatitude") != std::string::npos);
        EXPECT(message.find("wrong type") != std::string::npos);
        // The failure mode this replaces: a raw nlohmann type_error naming nothing.
        EXPECT(message.find("json.exception") == std::string::npos);
    }

    // Issue #398: site coordinates are range-checked, not just checked for
    // presence.
    {
        alpacahttp::Router router;

        // The driver already rejects exactly these through the ASCOM setters
        // (InvalidValue outside +/-90 and +/-180), so a client could not do
        // this at runtime -- only a config could. Latitude 200 reads as
        // northern to hemisphere_south_locked() and longitude 999 goes into
        // every LST computation at face value.
        int next_device_number = 40;  // clear of the devices other cases register
        const auto configure = [&router, &next_device_number](const nlohmann::json& overrides) {
            nlohmann::json config = {
                {"vendor", "skywatcher"},     {"deviceType", "telescope"}, {"deviceNumber", next_device_number++},
                {"connectionType", "serial"}, {"portPath", "/dev/null"},   {"siteLatitude", -43.5},
                {"siteLongitude", 172.6}};
            config.update(overrides);
            const auto response = route_request(router, "POST", "/management/v1/configuredevice", config.dump());
            return nlohmann::json::parse(response.body(), nullptr, false);
        };

        for (const auto& bad : {nlohmann::json{{"siteLatitude", 200.0}}, nlohmann::json{{"siteLatitude", -90.5}},
                                nlohmann::json{{"siteLongitude", 999.0}}, nlohmann::json{{"siteLongitude", -180.5}}}) {
            const auto json = configure(bad);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
            EXPECT(json.value("ErrorMessage", "").find("out of range") != std::string::npos);
        }

        // The limits are inclusive, and the poles and the antimeridian are
        // real places.
        const int first_accepted = next_device_number;
        for (const auto& edge : {nlohmann::json{{"siteLatitude", 90.0}}, nlohmann::json{{"siteLatitude", -90.0}},
                                 nlohmann::json{{"siteLongitude", 180.0}}, nlohmann::json{{"siteLongitude", -180.0}}}) {
            // A unique device number per iteration, so this is the real
            // "accepted and registered" path rather than a later
            // "device already exists" refusal that happens not to say
            // "out of range".
            const auto json = configure(edge);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
        }

        // Unregister what the accepted half just registered. These four go
        // through the real configure path, so they are also PERSISTED to
        // config/registered_devices.json -- and a second run of this binary
        // against the same working directory would then get "Device already
        // registered" from configure() and fail the EXPECT above on a device
        // that is fine. CI never saw it because it starts from a clean
        // checkout; running the suite twice locally did.
        for (int device = first_accepted; device < next_device_number; ++device) {
            remove_device(router, "skywatcher", "telescope", device);
        }
    }

    // open-astro#744: an Int field takes an integer or a whole-number float
    // (9600 or 9600.0); a fractional value is a wrong-type refusal naming the
    // field, as for every catalog vendor (catalog_json.cpp whole_number()).
    // The deleted arm's get<int>() read 9600.5 as 9600 without a word. The
    // catalog rule wins; the PR body quotes the change.
    {
        alpacahttp::Router router;
        const auto fractional = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"skywatcher","deviceType":"telescope","deviceNumber":9259,)"
                                  R"("connectionType":"serial","portPath":"/dev/ttyUSB6","baudRate":9600.5,)"
                                  R"("siteLatitude":51.477833,"siteLongitude":-0.0015})"),
            "Telescope");
        EXPECT(!fractional.ok);
        EXPECT(fractional.message.find("baudRate") != std::string::npos);
        EXPECT(fractional.message == "Device config field 'baudRate' must be a whole number (got 9600.5)");
        EXPECT(listed_entry(router, "Telescope", 9259).is_null());

        const auto boolean =
            api_attempt(router,
                        nlohmann::json::parse(R"({"vendor":"skywatcher","deviceType":"telescope","deviceNumber":9259,)"
                                              R"("connectionType":"serial","portPath":"/dev/ttyUSB6","baudRate":true,)"
                                              R"("siteLatitude":51.477833,"siteLongitude":-0.0015})"),
                        "Telescope");
        EXPECT(!boolean.ok);
        EXPECT(boolean.message == "Device config field 'baudRate' must be a whole number (got true)");

        const auto text = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"skywatcher","deviceType":"telescope","deviceNumber":9259,)"
                                  R"("connectionType":"serial","portPath":"/dev/ttyUSB6","baudRate":"9600",)"
                                  R"("siteLatitude":51.477833,"siteLongitude":-0.0015})"),
            "Telescope");
        EXPECT(!text.ok);
        EXPECT(text.message == "Device config field 'baudRate' has the wrong type (got string)");

        const auto whole = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"skywatcher","deviceType":"telescope","deviceNumber":9259,)"
                                  R"("connectionType":"serial","portPath":"/dev/ttyUSB6","baudRate":9600.0,)"
                                  R"("siteLatitude":51.477833,"siteLongitude":-0.0015})"),
            "Telescope");
        EXPECT(whole.ok);
        EXPECT(whole.config.value("baudRate", -1) == 9600);
        remove_device(router, "skywatcher", "telescope", 9259);
    }
#endif  // ALPACACORE_ENABLE_SKYWATCHER

#ifdef ALPACACORE_ENABLE_IOPTRON
    // The iOptron schema's normalize words the refusal with the text the router's
    // read_site_coordinates() had: the numbers print in their short form, not std::to_string's
    // "200.000000" / "-90.000000".
    {
        alpacahttp::Router router;
        for (const auto& [override_json, expected] :
             {std::pair{nlohmann::json{{"siteLatitude", 200.0}},
                        std::string("siteLatitude 200 is out of range: must be between -90 and 90 degrees")},
              std::pair{nlohmann::json{{"siteLongitude", 999.5}},
                        std::string("siteLongitude 999.5 is out of range: must be between -180 and 180 degrees")}}) {
            nlohmann::json config = {{"vendor", "ioptron"},
                                     {"deviceType", "telescope"},
                                     {"deviceNumber", 9641},
                                     {"connectionType", "serial"},
                                     {"portPath", "/dev/null"}};
            config.update(override_json);
            const auto response = route_request(router, "POST", "/management/v1/configuredevice", config.dump());
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
            EXPECT(json.value("ErrorMessage", "").find(expected) != std::string::npos);
        }
    }
#endif

    // Issue #348: every state-changing management endpoint carries the
    // cross-origin guard, not just synctime and wifi.
    {
        alpacahttp::Router router;

        // The management surface is unauthenticated by design under the
        // trusted-LAN model. The guard is what stops that stance from also
        // covering a page the operator merely has open in a browser on the
        // same LAN: a POST with Content-Type: text/plain is not preflighted,
        // and these handlers parse the body regardless of content type, so
        // nothing on the browser side would have stopped a drive-by.
        const auto request_with = [](const std::string& method, const std::string& path, const std::string& origin,
                                     const std::string& body) {
            std::ostringstream raw;
            raw << method << " " << path << "?ClientTransactionID=77 HTTP/1.1\r\n"
                << "Host: localhost\r\n";
            if (!origin.empty()) {
                raw << "Origin: " << origin << "\r\n";
            }
            // text/plain on purpose: the un-preflighted shape is the one the
            // guard exists for, and it must reach the handler all the same.
            raw << "Content-Type: text/plain\r\n"
                << "Content-Length: " << body.size() << "\r\n\r\n"
                << body;
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            return request;
        };

        struct Endpoint {
            const char* method;
            const char* path;
            const char* body;
            // The endpoint's own `what` label. docs/wifi-api.md and the
            // CHANGELOG both claim "the rejection message names the
            // endpoint"; asserting only "Cross-origin" left all eight free to
            // pass the same string with the loop still green.
            const char* what;
        };
        const Endpoint endpoints[] = {
            {"PUT", "/management/v1/description", R"({"Location":"moved"})", "server description"},
            {"POST", "/management/v1/configuredevice", R"({"DeviceType":"telescope"})", "device configuration"},
            {"POST", "/management/v1/removedevice", R"({"DeviceType":"telescope","DeviceNumber":0})", "device removal"},
            {"PUT", "/management/v1/loglevel", R"({"Level":"TRACE"})", "log level"},
            {"POST", "/management/v1/shutdown", "{}", "shutdown"},
            {"POST", "/management/v1/restart", "{}", "restart"},
            // Software update (docs/software-update.md): check fetches from
            // the network, install starts the root helper unit.
            {"POST", "/management/v1/update/check", "{}", "software update"},
            {"POST", "/management/v1/update/install", "{}", "software update"},
            {"POST", "/management/v1/update/channel", R"({"Channel":"beta"})", "software update"},
            // Suite install (docs/suite-install.md): the same two.
            {"POST", "/management/v1/suite/check", "{}", "suite install"},
            {"POST", "/management/v1/suite/install", "{}", "suite install"},
            // Remote access (docs/remote-access.md): who can reach this server.
            {"POST", "/management/v1/tailscale/on", "{}", "remote access"},
            {"POST", "/management/v1/tailscale/off", "{}", "remote access"},
            {"POST", "/management/v1/tailscale/unlink", "{}", "remote access"},
            {"DELETE", "/management/v1/logfiles/alpaca.log", "", "log file"},
            // The collection form deletes EVERY log file. Guarding the
            // per-file DELETE and not this one would have been exactly the
            // accidental difference the audit exists to remove.
            {"DELETE", "/management/v1/logfiles", "", "log files"},
        };

        for (const auto& ep : endpoints) {
            // A foreign origin is refused before the handler does anything.
            const auto blocked = router.route(request_with(ep.method, ep.path, "http://evil.example", ep.body), 1);
            EXPECT(blocked.status_code() == 403);
            const auto blocked_json = nlohmann::json::parse(blocked.body(), nullptr, false);
            EXPECT(!blocked_json.is_discarded());
            EXPECT(blocked_json.value("ErrorMessage", "") ==
                   std::string("Cross-origin ") + ep.what + " requests are not allowed");
            EXPECT(blocked_json.value("ClientTransactionID", 0U) == 77U);
            // The echo IS asserted: #384 landed on main before this branch
            // merged, so the shared helper now carries the client's id into
            // the 403 body instead of a hardcoded 0. request_with() sends 77,
            // and each of these endpoints reaches the helper through its own
            // handler -- so this also checks every one of them passes a real
            // client id rather than a literal, which is the mistake #384 was.

            // The same-origin portal is unaffected. What the handler then
            // does with the request is its own business -- these run against a
            // router with no shutdown/restart callback and no such device --
            // so the assertion is only that the guard did not fire.
            const auto same_origin = router.route(request_with(ep.method, ep.path, "http://localhost", ep.body), 1);
            EXPECT(same_origin.status_code() != 403);

            // A non-browser client (curl, a native app) sends no Origin at all.
            const auto no_origin = router.route(request_with(ep.method, ep.path, "", ep.body), 1);
            EXPECT(no_origin.status_code() != 403);
        }

        // GET stays exempt everywhere, so the web UI's polling keeps working
        // from any origin -- including the log viewer and the level readback,
        // whose handlers share a function with the guarded methods.
        for (const char* path : {"/management/v1/description", "/management/v1/loglevel", "/management/v1/logfiles",
                                 // The log VIEWER, not just the listing: this
                                 // is the one read path whose handler guards
                                 // ahead of all its own logic, so it is the
                                 // one most likely to lose its GET exemption.
                                 "/management/v1/logfiles/alpaca.log", "/management/v1/configureddevices"}) {
            const auto response = router.route(request_with("GET", path, "http://evil.example", ""), 1);
            EXPECT(response.status_code() != 403);
        }

        // The one documented asymmetry, pinned so docs/wifi-api.md cannot
        // drift from it: the collection's guard sits inside its DELETE
        // branch, so a cross-origin PUT here is answered by the method check
        // (405, #2484) rather than refused, while the per-file form returns 403.
        const auto collection_put =
            router.route(request_with("PUT", "/management/v1/logfiles", "http://evil.example", ""), 1);
        EXPECT(collection_put.status_code() == 405);
        EXPECT(collection_put.get_header("Allow") == "GET, DELETE");
        const auto collection_json = nlohmann::json::parse(collection_put.body(), nullptr, false);
        EXPECT(!collection_json.is_discarded() && collection_json.value("ErrorNumber", 0) != 0);
        const auto item_put =
            router.route(request_with("PUT", "/management/v1/logfiles/alpaca.log", "http://evil.example", ""), 1);
        EXPECT(item_put.status_code() == 403);
    }

    // Software update endpoints (docs/software-update.md) over a scripted
    // backend: the route, the envelope, the not-configured answer, and that
    // the router maps the manager's refusals onto their Alpaca codes.
    {
        // Not configured (no manager installed): every sub-endpoint answers
        // NOT_IMPLEMENTED rather than 404, like restart without a callback.
        alpacahttp::Router bare;
        const auto bare_json =
            nlohmann::json::parse(route_request(bare, "GET", "/management/v1/update/status").body(), nullptr, false);
        EXPECT(!bare_json.is_discarded());
        EXPECT(bare_json.value("ErrorNumber", 0) == alpacahttp::util::ErrorCode::NOT_IMPLEMENTED);
        EXPECT(bare_json.value("ErrorMessage", "").find("not configured") != std::string::npos);

        class ScriptedBackend final : public alpacahttp::util::SoftwareUpdateBackend {
        public:
            std::string index = "Package: alpacabridge\nVersion: 99.0.0\n";
            int starts = 0;
            alpacahttp::util::InstallerState state;
            std::string fetch_url(const std::string& url, std::chrono::milliseconds) override {
                if (url.find("notes.example") != std::string::npos) return "# AlpacaBridge 99.0.0\n\n- New.\n";
                return index;
            }
            void start_installer() override {
                ++starts;
                state.state = "running";
            }
            alpacahttp::util::InstallerState installer_state() override { return state; }
            alpacahttp::util::UpdateChannel channel = alpacahttp::util::UpdateChannel::Stable;
            std::vector<alpacahttp::util::UpdateChannel> switches;
            alpacahttp::util::InstallerState channel_state;
            alpacahttp::util::UpdateChannel read_channel() override { return channel; }
            void start_channel_switch(alpacahttp::util::UpdateChannel requested) override {
                switches.push_back(requested);
                channel_state.state = "running";
            }
            alpacahttp::util::InstallerState channel_switch_state() override { return channel_state; }
        };

        alpacahttp::Router router;
        auto backend = std::make_unique<ScriptedBackend>();
        auto* scripted = backend.get();
        router.set_software_update_manager(std::make_unique<alpacahttp::util::SoftwareUpdateManager>(
            alpacahttp::util::SoftwareUpdateSettings{alpacahttp::kVersion, "https://apt.example/Packages",
                                                     "alpacabridge", "https://notes.example/{version}.md",
                                                     "https://rel.example/v{version}"},
            std::move(backend)));

        // GET status before any check: the running version, nothing else.
        auto json = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/update/status?ClientTransactionID=4242").body(), nullptr,
            false);
        EXPECT(!json.is_discarded());
        EXPECT(json.value("ErrorNumber", -1) == 0);
        EXPECT(json.value("ClientTransactionID", 0U) == 4242U);
        EXPECT(json["Value"]["InstalledVersion"] == std::string(alpacahttp::kVersion));
        EXPECT(json["Value"]["LatestVersion"].is_null());
        EXPECT(json["Value"]["UpdateAvailable"] == false);
        EXPECT(json["Value"]["Installer"]["State"] == "idle");

        // Install before a check is INVALID_OPERATION and never reaches the backend.
        json = nlohmann::json::parse(route_request(router, "POST", "/management/v1/update/install", "{}").body(),
                                     nullptr, false);
        EXPECT(json.value("ErrorNumber", 0) == alpacahttp::util::ErrorCode::INVALID_OPERATION);
        EXPECT(scripted->starts == 0);

        // The unversioned alias and PUT are accepted for check.
        json = nlohmann::json::parse(route_request(router, "PUT", "/management/update/check", "{}").body(), nullptr,
                                     false);
        EXPECT(json.value("ErrorNumber", -1) == 0);
        EXPECT(json["Value"]["LatestVersion"] == "99.0.0");
        EXPECT(json["Value"]["UpdateAvailable"] == true);
        EXPECT(json["Value"]["CheckedAt"].is_number_integer());
        EXPECT(json["Value"]["CheckError"].is_null());
        // The newer version's notes and links ride along for the card.
        EXPECT(json["Value"]["ReleaseNotes"] == "# AlpacaBridge 99.0.0\n\n- New.\n");
        EXPECT(json["Value"]["ReleaseNotesUrl"] == "https://notes.example/99.0.0.md");
        EXPECT(json["Value"]["ReleaseUrl"] == "https://rel.example/v99.0.0");

        // Install now starts the helper exactly once and reports it running.
        json = nlohmann::json::parse(route_request(router, "POST", "/management/v1/update/install", "{}").body(),
                                     nullptr, false);
        EXPECT(json.value("ErrorNumber", -1) == 0);
        EXPECT(scripted->starts == 1);
        EXPECT(json["Value"]["Installer"]["State"] == "running");

        // A known sub-endpoint with the wrong verb is a 405 with Allow (#2648, test_route_table section G).
        const auto wrong_verb = route_request(router, "GET", "/management/v1/update/install");
        EXPECT(wrong_verb.status_code() == 405);
        EXPECT(wrong_verb.get_header("Allow") == "POST, PUT");
        json = nlohmann::json::parse(wrong_verb.body(), nullptr, false);
        EXPECT(json.value("ErrorNumber", 0) == alpacacore::AlpacaError::InvalidOperation);
        const auto wrong_status = route_request(router, "POST", "/management/v1/update/status", "{}");
        EXPECT(wrong_status.status_code() == 405);
        EXPECT(wrong_status.get_header("Allow") == "GET");
        // An unknown sub-endpoint: INVALID_VALUE, still HTTP 200.
        const auto unknown = route_request(router, "GET", "/management/v1/update/bogus");
        EXPECT(unknown.status_code() == 200);
        json = nlohmann::json::parse(unknown.body(), nullptr, false);
        EXPECT(json.value("ErrorNumber", 0) == alpacahttp::util::ErrorCode::INVALID_VALUE);
        {
            // case: update channel route
            // Channel switch (issue #1103): body {"Channel":"stable"|"beta"}.
            // The stock stable index follows the channel; a configured URL would pin it.
            alpacahttp::Router router;
            auto channel_backend = std::make_unique<ScriptedBackend>();
            auto* scripted = channel_backend.get();
            router.set_software_update_manager(std::make_unique<alpacahttp::util::SoftwareUpdateManager>(
                alpacahttp::util::SoftwareUpdateSettings{alpacahttp::kVersion, alpacahttp::util::kDefaultPackagesUrl,
                                                         "alpacabridge", "", ""},
                std::move(channel_backend)));
            auto channel_json = [&](const std::string& method, const std::string& body) {
                const auto response = route_request(router, method, "/management/v1/update/channel", body);
                return std::make_pair(response.status_code(), nlohmann::json::parse(response.body(), nullptr, false));
            };
            for (const char* bad : {"{}", "", "not json", R"({"Channel":"Beta"})", R"({"Channel":"beta;x"})",
                                    R"({"Channel":1})", R"({"Channel":null})", R"({"Channel":"../stable"})"}) {
                const auto [status, reply] = channel_json("POST", bad);
                EXPECT(status == 400);
                EXPECT(!reply.is_discarded());
                EXPECT(reply.value("ErrorNumber", 0) == alpacahttp::util::ErrorCode::INVALID_VALUE);
                // The rejected text is not echoed back.
                EXPECT(reply.value("ErrorMessage", "").find("beta;x") == std::string::npos);
            }
            EXPECT(scripted->switches.empty());
            // An AlpacaBridge-only request: its 400 keeps the JSON envelope (#1476, ADR 0007).
            const auto refused = route_request(router, "PUT", "/management/v1/update/channel", R"({"Channel":"nope"})");
            EXPECT(refused.status_code() == 400);
            EXPECT(refused.get_header("Content-Type").find("application/json") == 0);
            EXPECT(route_request(router, "GET", "/management/v1/update/channel").status_code() == 405);
            EXPECT(scripted->switches.empty());
            {
                const auto [status, reply] = channel_json("POST", R"({"Channel":"beta"})");
                EXPECT(status == 200);
                EXPECT(reply.value("ErrorNumber", -1) == 0);
                EXPECT(scripted->switches.size() == 1);
                EXPECT(scripted->switches[0] == alpacahttp::util::UpdateChannel::Beta);
                EXPECT(reply["Value"]["Channel"] == "stable");  // the marker has not changed yet
                EXPECT(reply["Value"]["ChannelSwitch"]["State"] == "running");
                // Busy: refused with the install route's INVALID_OPERATION, 200 envelope.
                const auto [busy_status, busy] = channel_json("PUT", R"({"Channel":"stable"})");
                EXPECT(busy_status == 200);
                EXPECT(busy.value("ErrorNumber", 0) == alpacahttp::util::ErrorCode::INVALID_OPERATION);
                EXPECT(scripted->switches.size() == 1);
            }
            scripted->channel = alpacahttp::util::UpdateChannel::Beta;
            scripted->channel_state.state = "succeeded";
            json = nlohmann::json::parse(route_request(router, "GET", "/management/v1/update/status").body(), nullptr,
                                         false);
            EXPECT(json["Value"]["Channel"] == "beta");
            EXPECT(json["Value"]["ChannelOverridden"] == false);
            EXPECT(json["Value"]["ChannelSwitch"]["State"] == "succeeded");
        }

        {
            // case: update install is refused while a registered mount is tracking
            class TrackingMount final : public route_table_stubs::TelescopeStub {
            public:
                TrackingMount() : TelescopeStub(9706) {}
                bool tracking = true;
                std::string get_name() const override { return "Tracking Mount"; }
                bool get_tracking() const override { return tracking; }
            };
            auto& registry = alpacacore::management::DeviceRegistry::instance();
            auto mount = std::make_shared<TrackingMount>();
            mount->set_connected(true);
            EXPECT(registry.register_device(mount));
            const std::string reason = "Tracking Mount is tracking. Stop tracking or disconnect it, then try again.";

            alpacahttp::Router router;
            auto busy_backend = std::make_unique<ScriptedBackend>();
            auto* scripted = busy_backend.get();
            router.set_software_update_manager(std::make_unique<alpacahttp::util::SoftwareUpdateManager>(
                alpacahttp::util::SoftwareUpdateSettings{alpacahttp::kVersion, "https://apt.example/Packages",
                                                         "alpacabridge", "", ""},
                std::move(busy_backend)));
            const auto update = [&](const std::string& method, const std::string& sub) {
                const auto response = route_request(router, method, "/management/v1/update/" + sub, "{}");
                EXPECT(response.status_code() == 200);
                return nlohmann::json::parse(response.body(), nullptr, false);
            };
            // The check itself works, and says what would refuse the install.
            json = update("POST", "check");
            EXPECT(json["Value"]["UpdateAvailable"] == true);
            EXPECT(json["Value"]["RigBusy"] == reason);
            json = update("POST", "install");
            EXPECT(json.value("ErrorNumber", 0) == alpacahttp::util::ErrorCode::INVALID_OPERATION);
            EXPECT(json.value("ErrorMessage", "") == reason);
            EXPECT(scripted->starts == 0);
            EXPECT(mount->tracking);

            mount->tracking = false;
            json = update("GET", "status");
            EXPECT(json["Value"].contains("RigBusy") && json["Value"]["RigBusy"].is_null());
            json = update("POST", "install");
            EXPECT(json.value("ErrorNumber", -1) == 0);
            EXPECT(scripted->starts == 1);
            registry.unregister_device(alpacacore::DeviceType::Telescope, 9706);
        }

        // A path outside the sub-endpoint grammar is not a management route.
        EXPECT(route_request(router, "GET", "/management/v1/update/status/extra").status_code() == 404);
    }

    {
        // case: the suite endpoints check, install and keep an update waiting meanwhile
        class ScriptedBackend final : public alpacahttp::util::SoftwareUpdateBackend {
        public:
            int fetches = 0;
            int starts = 0;
            alpacahttp::util::InstallerState state;
            std::string fetch_url(const std::string&, std::chrono::milliseconds) override {
                ++fetches;
                return "Package: alpacabridge\nVersion: 99.0.0\n\nPackage: openastro-guider\nVersion: 3.1.0\n";
            }
            void start_installer() override {
                ++starts;
                state.state = "running";
            }
            alpacahttp::util::InstallerState installer_state() override { return state; }
            alpacahttp::util::UpdateChannel read_channel() override { return alpacahttp::util::UpdateChannel::Stable; }
            void start_channel_switch(alpacahttp::util::UpdateChannel) override { ++starts; }
            alpacahttp::util::InstallerState channel_switch_state() override { return {}; }
        };
        const auto reply_of = [](alpacahttp::Router& router, const char* method, const char* path) {
            const auto response = route_request(router, method, path, "{}");
            EXPECT(response.status_code() == 200);
            return nlohmann::json::parse(response.body());
        };
        alpacahttp::Router router;
        for (const char* path : {"/management/v1/suite/status", "/management/suite/status"}) {
            const auto bare = reply_of(router, "GET", path);
            EXPECT(bare["ErrorNumber"] == alpacahttp::util::ErrorCode::NOT_IMPLEMENTED);
            EXPECT(bare["ErrorMessage"] == "Suite install not configured");
        }

        auto update_backend = std::make_unique<ScriptedBackend>();
        auto suite_backend = std::make_unique<ScriptedBackend>();
        auto* update = update_backend.get();
        auto* suite = suite_backend.get();
        router.set_software_update_manager(std::make_unique<alpacahttp::util::SoftwareUpdateManager>(
            alpacahttp::util::SoftwareUpdateSettings{alpacahttp::kVersion, alpacahttp::util::kDefaultPackagesUrl,
                                                     "alpacabridge", "", ""},
            std::move(update_backend)));
        alpacacore::test::FakeHttpClient ara_server;
        ara_server.refuse_next(1000);  // none runs here
        router.set_suite_install_manager(std::make_unique<alpacahttp::util::SuiteInstallManager>(
            alpacahttp::util::SuiteInstallSettings{alpacahttp::util::kDefaultPackagesUrl, "no-dpkg-status", "no-log"},
            std::move(suite_backend), std::make_unique<ScriptedBackend>(), ara_server.client()));

        auto json = reply_of(router, "GET", "/management/v1/suite/status?ClientTransactionID=4242");
        EXPECT(json["ErrorNumber"] == 0 && json["ClientTransactionID"] == 4242U);
        EXPECT(json["Value"]["ContractVersion"] == 2 && json["Value"]["Packages"].size() == 3);
        EXPECT(json["Value"]["BlockedCode"].is_null() && suite->fetches == 0);
        // The server does not have Ara Server yet: the check says so and an install is refused with the same words.
        json = reply_of(router, "PUT", "/management/suite/check");
        EXPECT(json["ErrorNumber"] == 0 && suite->fetches == 1);
        EXPECT(json["Value"]["BlockedCode"] == "not_on_server");
        const std::string blocked = json["Value"]["BlockedText"];
        json = reply_of(router, "POST", "/management/v1/suite/install");
        EXPECT(json["ErrorNumber"] == alpacahttp::util::ErrorCode::INVALID_OPERATION);
        EXPECT(json["ErrorMessage"] == blocked && suite->starts == 0);
        EXPECT(reply_of(router, "GET", "/management/v1/suite/bogus")["ErrorNumber"] ==
               alpacahttp::util::ErrorCode::INVALID_VALUE);

        // While the suite unit runs, neither the updater nor a channel switch starts.
        EXPECT(reply_of(router, "POST", "/management/v1/update/check")["Value"]["UpdateAvailable"] == true);
        suite->state.state = "running";
        for (const char* path : {"/management/v1/update/install", "/management/v1/update/channel"}) {
            json = reply_of(router, "POST", path);
            EXPECT(json["ErrorNumber"] == alpacahttp::util::ErrorCode::INVALID_OPERATION);
            EXPECT(json["ErrorMessage"].get<std::string>().rfind("Ara is being installed", 0) == 0);
        }
        EXPECT(update->starts == 0);
        suite->state.state = "idle";
        EXPECT(reply_of(router, "POST", "/management/v1/update/install")["ErrorNumber"] == 0);
        EXPECT(update->starts == 1);
    }

    {
        // case: the suite status tells that a registered device is working
        alpacahttp::Router router;
        class IdleBackend final : public alpacahttp::util::SoftwareUpdateBackend {
        public:
            std::string fetch_url(const std::string&, std::chrono::milliseconds) override { return ""; }
            void start_installer() override {}
            alpacahttp::util::InstallerState installer_state() override { return {}; }
            alpacahttp::util::UpdateChannel read_channel() override { return alpacahttp::util::UpdateChannel::Stable; }
            void start_channel_switch(alpacahttp::util::UpdateChannel) override {}
            alpacahttp::util::InstallerState channel_switch_state() override { return {}; }
        };
        alpacacore::test::FakeHttpClient ara_server;
        ara_server.refuse_next(1000);
        class TrackingMount final : public route_table_stubs::TelescopeStub {
        public:
            using TelescopeStub::TelescopeStub;
            bool get_tracking() const override { return true; }
        };
        class ExposingCamera final : public route_table_stubs::CameraStub {
        public:
            using CameraStub::CameraStub;
            alpacacore::CameraState get_camera_state() const override { return alpacacore::CameraState::Exposing; }
        };
        router.set_suite_install_manager(std::make_unique<alpacahttp::util::SuiteInstallManager>(
            alpacahttp::util::SuiteInstallSettings{alpacahttp::util::kDefaultPackagesUrl, "no-dpkg-status", "no-log"},
            std::make_unique<IdleBackend>(), std::make_unique<IdleBackend>(), ara_server.client()));
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto mount = std::make_shared<TrackingMount>(97);
        mount->set_connected(true);
        const auto code = [&] {
            return nlohmann::json::parse(
                route_request(router, "GET", "/management/v1/suite/status").body())["Value"]["BlockedCode"];
        };
        EXPECT(code().is_null());
        EXPECT(registry.register_device(mount));
        EXPECT(code() == "tracking");
        auto camera = std::make_shared<ExposingCamera>(98);
        camera->set_connected(true);
        EXPECT(registry.register_device(camera));
        EXPECT(code() == "busy");
        EXPECT(registry.unregister_device(alpacacore::DeviceType::Camera, 98));
        EXPECT(registry.unregister_device(alpacacore::DeviceType::Telescope, 97));
        EXPECT(code().is_null());
    }

    // Issue #444: the buildinfo endpoint the menu's build badge reads. Nothing
    // pinned the route, the endpoint name, or the payload keys before this,
    // so a rename on either side would have been caught only by opening the
    // web UI and noticing the badge had gone quiet.
    {
        alpacahttp::Router router;

        const auto fetch_build_info = [&router](const std::string& path) {
            const auto response = route_request(router, "GET", path);
            return nlohmann::json::parse(response.body(), nullptr, false);
        };

        const auto json = fetch_build_info("/management/v1/buildinfo");
        EXPECT(!json.is_discarded());
        EXPECT(json.value("ErrorNumber", -1) == 0);
        EXPECT(json.contains("Value") && json["Value"].is_object());

        // Every key the badge reads, with the type it reads it as. The two
        // booleans matter most: GitIsRelease arriving as a string would be
        // truthy in JS for BOTH "true" and "false", which would hide the
        // badge on every build.
        const auto& value = json["Value"];
        EXPECT(value.contains("Version") && value["Version"].is_string());
        EXPECT(value.contains("GitBranch") && value["GitBranch"].is_string());
        EXPECT(value.contains("GitCommit") && value["GitCommit"].is_string());
        EXPECT(value.contains("GitRemoteUrl") && value["GitRemoteUrl"].is_string());
        EXPECT(value.contains("GitDirty") && value["GitDirty"].is_boolean());
        EXPECT(value.contains("GitIsRelease") && value["GitIsRelease"].is_boolean());
        EXPECT(value.value("Version", "") == std::string(alpacahttp::kVersion));

        // The unversioned alias resolves to the same handler.
        const auto alias = fetch_build_info("/management/buildinfo");
        EXPECT(!alias.is_discarded());
        EXPECT(alias.value("ErrorNumber", -1) == 0);
        EXPECT(alias["Value"] == value);

        // ClientTransactionID is echoed, as on every other management route.
        const auto echoed = fetch_build_info("/management/v1/buildinfo?ClientTransactionID=8271");
        EXPECT(!echoed.is_discarded());
        EXPECT(echoed.value("ClientTransactionID", 0) == 8271);
    }
}
