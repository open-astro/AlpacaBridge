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

void run_requests_and_telescope_motion(alpacahttp::Router& router) {
    {
        // case: a request combines repeated Accept fields in arrival order
        alpacahttp::Request accepts;
        EXPECT(
            accepts.parse("GET /image HTTP/1.1\r\nAccept: application/json\r\n"
                          "aCcEpT: application/imagebytes\r\n\r\n"));
        EXPECT(accepts.get_header("ACCEPT") == "application/json, application/imagebytes");
    }

    {
        // case: a request may have an empty query and refuses an empty message
        alpacahttp::Request empty_query;
        EXPECT(empty_query.parse("GET /status? HTTP/1.1\r\n\r\n"));
        EXPECT(empty_query.path() == "/status");
        EXPECT(empty_query.query_params().empty());
        EXPECT(alpacahttp::Request{}.parse("GET /status HTTP/1.1\r\n\r\n"));
        EXPECT(!alpacahttp::Request{}.parse(""));
    }

    // Framing (#1692): a body shorter than Content-Length, a header name with
    // whitespace before the colon (RFC 7230 section 3.2.4) or a header line
    // that starts with whitespace (obs-fold, section 3.2.6) is refused so the
    // parser never disagrees with the server's socket read loop.
    {
        // case: parse refuses a short body or whitespace before a colon
        // A fresh Request each time: parse keeps headers from an earlier
        // call, and a stale Content-Length would refuse every later case.
        const auto parses = [](const char* raw) { return alpacahttp::Request{}.parse(raw); };
        EXPECT(!parses("PUT /api/v1/telescope/0/connected HTTP/1.1\r\nContent-Length: 31\r\n\r\n"));
        EXPECT(!parses("PUT /api/v1/telescope/0/connected HTTP/1.1\r\nContent-Length : 2\r\n\r\n{}"));
        EXPECT(!parses("GET /management/apiversions HTTP/1.1\r\nX-Foo\t: bar\r\n\r\n"));
        EXPECT(!alpacahttp::Request::header_line_ok("X: a\nB: c"));
        EXPECT(!alpacahttp::Request::header_line_ok("X: a\rB: c"));
        EXPECT(!alpacahttp::Request::header_line_ok(" X: a"));
        EXPECT(!parses("PUT /x HTTP/1.1\n Content-Length: 2\n\n{}"));
        alpacahttp::Request good;
        EXPECT(good.parse("PUT /api/v1/telescope/0/connected HTTP/1.1\r\nContent-Length: 2\r\n\r\n{}"));
        EXPECT(good.body() == "{}");
    }

    // Conformance: HTTP 400 "indicates that the device could not interpret the
    // request e.g. an invalid device number or misspelt device type". These
    // must be 400 (Bad Request), not 404, with a text/plain message (#1476).
    {
        // Misspelt / unknown device type.
        const auto resp = route_request(router, "GET", "/api/v1/wibble/0/connected");
        EXPECT(resp.status_code() == 400);
        EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);  // #1476
        EXPECT(!resp.body().empty());
    }
    {
        // Valid device type, unknown method.
        const auto resp = route_request(router, "GET", "/api/v1/telescope/0/notarealmethod");
        EXPECT(resp.status_code() == 400);
        // The verb-mask 400 and "Device not found" answer 400 as well: pin the text.
        EXPECT(resp.body().rfind("Unknown method: notarealmethod", 0) == 0);
        EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);  // #1476
        EXPECT(!resp.body().empty());
    }
    {
        // Valid type and method, but no device registered at that number.
        const auto resp = route_request(router, "GET", "/api/v1/telescope/4242/connected");
        EXPECT(resp.status_code() == 400);
        EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);  // #1476
        EXPECT(!resp.body().empty());
    }

    {
        // case: telescope guide-rate PUT preserves the independent axis
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9777);
        scope->guide_rate = {0.001, 0.002};
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9777/";
        const auto ra = route_request(router, "PUT", base + "guideraterightascension?GuideRateRightAscension=0.0005");
        EXPECT(nlohmann::json::parse(ra.body()).at("ErrorNumber") == 0);
        EXPECT(scope->guide_rate.ra == 0.0005 && scope->guide_rate.dec == 0.002);
        const auto dec = route_request(router, "PUT", base + "guideratedeclination?GuideRateDeclination=0.0004");
        EXPECT(nlohmann::json::parse(dec.body()).at("ErrorNumber") == 0);
        EXPECT(scope->guide_rate.ra == 0.0005 && scope->guide_rate.dec == 0.0004);
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9777);
    }
#ifdef ALPACACORE_ENABLE_ZWO
    {
        // case: ZWO guide-rate PUT validates before disconnected reads
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        alpacacore::catalog::DeviceConfig config;
        config.set("connectionType", std::string("serial"));
        config.set("portPath", std::string("/dev/null"));
        std::shared_ptr<alpacacore::AlpacaDriver> scope =
            router.catalog().create({"zwo", alpacacore::DeviceType::Telescope}, config, 9776);
        EXPECT(registry.register_device(scope));
        for (const auto& axis : {std::string("Declination"), std::string("RightAscension")}) {
            std::string method = "guiderate" + axis;
            std::transform(method.begin(), method.end(), method.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            const std::string path = "/api/v1/telescope/9776/" + method;
            for (const auto* value : {"50", "-50"}) {
                const auto response = route_request(router, "PUT", path + "?GuideRate" + axis + "=" + value);
                EXPECT(response.status_code() == 200);
                EXPECT(nlohmann::json::parse(response.body()).at("ErrorNumber") == 0x401);
            }
            const auto valid = route_request(router, "PUT", path + "?GuideRate" + axis + "=0.002");
            EXPECT(valid.status_code() == 200);
            EXPECT(nlohmann::json::parse(valid.body()).at("ErrorNumber") == 0);
            const auto read = route_request(router, "GET", path);
            EXPECT(nlohmann::json::parse(read.body()).at("ErrorNumber") == 0x407);
            EXPECT(route_request(router, "PUT", path + "?GuideRate" + axis + "=nan").status_code() == 400);
        }
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9776);
    }
#endif
    {
        // case: telescope synchronous slews follow the driver's CanSlew (#775, #1660)
        // CanSlew reports the driver's value; SlewToCoordinates and
        // SlewToTarget are refused 0x400 before any parse, target write or
        // driver call when the driver cannot slew, and served through the
        // async calls with a bounded wait otherwise. AltAz stays refused.
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9775);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9775";
        const auto value_of = [&](const std::string& path) {
            const auto json = nlohmann::json::parse(route_request(router, "GET", base + path).body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            return json["Value"].get<bool>();
        };
        const auto error_of = [&](const std::string& path) {
            const auto json = nlohmann::json::parse(route_request(router, "PUT", base + path).body(), nullptr, false);
            EXPECT(!json.is_discarded());
            return json.value("ErrorNumber", -1);
        };
        // Driver cannot slew: CanSlew false, both forms refused untouched.
        EXPECT(!value_of("/canslew"));
        for (const char* path :
             {"/slewtocoordinates?RightAscension=5&Declination=10", "/slewtotarget", "/slewtocoordinates"}) {
            EXPECT(error_of(path) == 0x400);
        }
        EXPECT(scope->sync_slew_calls == 0 && scope->async_slew_calls == 0);
        // Driver can slew: CanSlew true, forms served via the async calls,
        // returning once Slewing clears (here after 3 polls).
        scope->can_slew_flags = true;
        EXPECT(value_of("/canslew"));
        scope->slewing_polls_left = 3;
        EXPECT(error_of("/slewtocoordinates?RightAscension=5&Declination=10") == 0);
        EXPECT(scope->async_slew_calls == 1 && scope->slewing_polls_left.load() < 0);
        EXPECT(error_of("/slewtotarget") == 0);
        EXPECT(scope->async_slew_calls == 2 && scope->sync_slew_calls == 0);  // the blocking slews are never called
        // Missing parameter still fails the same way as the async form (#1476: 400, text/plain).
        const auto missing = route_request(router, "PUT", base + "/slewtocoordinates");
        const auto missing_async = route_request(router, "PUT", base + "/slewtocoordinatesasync");
        EXPECT(missing.status_code() == 400 && missing.status_code() == missing_async.status_code());
        EXPECT(missing.body() == missing_async.body());
        EXPECT(scope->async_slew_calls == 2);
        // Timeout: the slew keeps running, the call fails naming the limit.
        router.set_sync_slew_wait_limit(std::chrono::milliseconds(100));
        scope->slewing_polls_left = 1000000;
        const auto timed_out =
            nlohmann::json::parse(route_request(router, "PUT", base + "/slewtotarget").body(), nullptr, false);
        EXPECT(!timed_out.is_discarded() && timed_out.value("ErrorNumber", 0) == 0x500);
        EXPECT(timed_out.value("ErrorMessage", "").find("poll Slewing") != std::string::npos);
        router.set_sync_slew_wait_limit(std::chrono::milliseconds(90000));
        scope->slewing_polls_left = 0;
        // AltAz is unchanged: false and MethodNotImplemented.
        EXPECT(!value_of("/canslewaltaz"));
        const int before = scope->sync_slew_calls;
        EXPECT(error_of("/slewtoaltaz?Altitude=45&Azimuth=90") == 0x400);
        EXPECT(scope->sync_slew_calls == before);
        for (const char* path : {"/slewtocoordinatesasync?RightAscension=5&Declination=10", "/slewtotargetasync",
                                 "/slewtoaltazasync?Altitude=45&Azimuth=90"}) {
            EXPECT(error_of(path) == 0);
        }
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9775);
    }

    {
        // case: moveaxislease checks its value first, reads back per client and is listed while connected (#2771)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9774);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9774";
        const auto action = [&](const std::string& body, const std::string& header = std::string()) {
            const auto response = route_request(router, "PUT", base + "/action", body, "192.0.2.10", header);
            EXPECT(response.status_code() == 200);
            return nlohmann::json::parse(response.body());
        };
        const auto code_of = [&](const std::string& body) { return action(body).value("ErrorNumber", -1); };
        const auto value_of = [&](const std::string& body) {
            const auto json = action(body);
            EXPECT(json.value("ErrorNumber", -1) == 0);
            return json.value("Value", std::string("<none>"));
        };
        const auto form = [](const std::string& parameters, int client) {
            return "Action=moveaxislease&Parameters=" + parameters + "&ClientID=" + std::to_string(client);
        };
        const auto listed = [&] {
            const auto json = nlohmann::json::parse(route_request(router, "GET", base + "/supportedactions").body());
            return static_cast<int>(std::count(json.at("Value").begin(), json.at("Value").end(), "moveaxislease"));
        };
        // Disconnected: an out-of-range or malformed value is InvalidValue before the connection check; a
        // good value and a read are NotConnected; the action is not listed.
        for (const char* bad : {"31", "-1", "abc", "1.5", "5s", "\"31\"", "{\"a\":1}"}) {
            EXPECT(code_of(form(bad, 1)) == 0x401);
        }
        EXPECT(code_of(R"({"Action":"moveaxislease","Parameters":31,"ClientID":1})") == 0x401);
        EXPECT(code_of(form("5", 1)) == 0x407);
        EXPECT(code_of(form("", 1)) == 0x407);
        EXPECT(listed() == 0);
        // Connected: listed once; the caller reads 0, sets 1..30 (form, JSON string, JSON number), reads its
        // own lease back however it asks, and another ClientID reads its own (none). Only a client that sent
        // Connected=true sets one (#2857).
        EXPECT(nlohmann::json::parse(
                   route_request(router, "PUT", base + "/connected", "Connected=true&ClientID=1", "192.0.2.10").body())
                   .value("ErrorNumber", -1) == 0);
        EXPECT(listed() == 1);
        EXPECT(value_of(form("", 1)) == "0");
        EXPECT(value_of(form("5", 1)) == "5");
        EXPECT(value_of(form("", 1)) == "5");
        EXPECT(value_of("Action=MoveAxisLease&ClientID=1") == "5");  // no Parameters: the router's "{}"
        EXPECT(value_of(form("", 2)) == "0");
        EXPECT(value_of(R"({"Action":"MOVEAXISLEASE","Parameters":"7","ClientID":1})") == "7");
        EXPECT(value_of(R"({"Action":"moveaxislease","Parameters":30,"ClientID":1})") == "30");
        EXPECT(value_of(R"({"Action":"moveaxislease","Parameters":"","ClientID":1})") == "30");
        EXPECT(code_of(form("31", 1)) == 0x401);
        EXPECT(value_of(form("", 1)) == "30");  // a refused value leaves the lease as it was
        EXPECT(value_of(form("0", 1)) == "0");
        EXPECT(value_of(form("", 1)) == "0");
        // The web UI's own requests never hold a lease.
        EXPECT(action(form("5", 3), "X-AlpacaBridge-Client: web-ui").value("ErrorNumber", -1) == 0x40B);
        EXPECT(value_of(form("", 3)) == "0");
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9774);
    }
    {
        // case: a Platform 7 Disconnect drops the caller's MoveAxis lease and no other client's (#2771)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9769);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9769";
        const auto put = [&](const std::string& method, const std::string& body) {
            return nlohmann::json::parse(route_request(router, "PUT", base + method, body, "192.0.2.15").body());
        };
        EXPECT(put("/connect", "ClientID=1").value("ErrorNumber", -1) == 0);
        EXPECT(put("/connect", "ClientID=2").value("ErrorNumber", -1) == 0);
        EXPECT(put("/action", "Action=moveaxislease&Parameters=5&ClientID=1").value("Value", "") == "5");
        EXPECT(put("/action", "Action=moveaxislease&Parameters=6&ClientID=2").value("Value", "") == "6");
        EXPECT(put("/disconnect", "ClientID=1").value("ErrorNumber", -1) == 0);
        EXPECT(scope->get_connected());  // client 2 still holds it
        EXPECT(put("/action", "Action=moveaxislease&Parameters=&ClientID=1").value("Value", "") == "0");
        EXPECT(put("/action", "Action=moveaxislease&Parameters=&ClientID=2").value("Value", "") == "6");
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9769);
    }
    {
        // case: a client that leaves a telescope drops its MoveAxis lease (#2771)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9773);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9773";
        const auto put = [&](const std::string& method, const std::string& body) {
            return nlohmann::json::parse(route_request(router, "PUT", base + method, body, "192.0.2.11").body());
        };
        EXPECT(put("/connected", "Connected=true&ClientID=1").value("ErrorNumber", -1) == 0);
        EXPECT(put("/connected", "Connected=true&ClientID=2").value("ErrorNumber", -1) == 0);
        EXPECT(put("/action", "Action=moveaxislease&Parameters=5&ClientID=1").value("Value", "") == "5");
        EXPECT(put("/action", "Action=moveaxislease&Parameters=6&ClientID=2").value("Value", "") == "6");
        EXPECT(put("/connected", "Connected=false&ClientID=1").value("ErrorNumber", -1) == 0);
        EXPECT(scope->get_connected());  // client 2 still holds it
        EXPECT(put("/action", "Action=moveaxislease&Parameters=&ClientID=1").value("Value", "") == "0");
        EXPECT(put("/action", "Action=moveaxislease&Parameters=&ClientID=2").value("Value", "") == "6");
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9773);
    }
    {
        // case: moveaxislease sets a lease only for a client that sent Connected=true (#2857)
        // One LAN host cycling ClientIDs could fill the 256-lease book; a set from a key the Connected registry
        // does not hold is now refused, while reading and clearing stay open.
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9768);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9768";
        const auto put = [&](const std::string& method, const std::string& body) {
            return nlohmann::json::parse(route_request(router, "PUT", base + method, body, "192.0.2.16").body());
        };
        const auto lease = [&](const std::string& parameters, int client) {
            return put("/action",
                       "Action=moveaxislease&Parameters=" + parameters + "&ClientID=" + std::to_string(client));
        };
        EXPECT(put("/connected", "Connected=true&ClientID=1").value("ErrorNumber", -1) == 0);
        EXPECT(put("/connect", "ClientID=3").value("ErrorNumber", -1) == 0);
        // Client 2 never connected: its set is InvalidOperation and leaves nothing; its read and clear work.
        EXPECT(lease("5", 2).value("ErrorNumber", -1) == 0x40B);
        EXPECT(lease("", 2).value("Value", "") == "0");
        EXPECT(lease("0", 2).value("ErrorNumber", -1) == 0);
        // Registered clients (Connected=true, and a Platform 7 Connect) set theirs.
        EXPECT(lease("5", 1).value("Value", "") == "5");
        EXPECT(lease("6", 3).value("Value", "") == "6");
        // A client that left is unregistered again; client 3 keeps the telescope connected.
        EXPECT(put("/connected", "Connected=false&ClientID=1").value("ErrorNumber", -1) == 0);
        EXPECT(scope->get_connected());
        EXPECT(lease("5", 1).value("ErrorNumber", -1) == 0x40B);
        EXPECT(lease("", 1).value("Value", "") == "0");
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9768);
    }
    {
        // case: an unrenewed MoveAxis lease stops its axis once, even with the silence watchdog off (#2771)
        // Another client's polling and requests never renew it; only the leasing client's own MoveAxis would.
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9772);
        EXPECT(registry.register_device(scope));
        scope->set_connected(true);
        const auto saved_interval = router.motion_watchdog_interval();
        router.set_motion_watchdog_interval(std::chrono::milliseconds(0));
        const std::string base = "/api/v1/telescope/9772";
        const auto put = [&](const std::string& method, const std::string& body) {
            return nlohmann::json::parse(route_request(router, "PUT", base + method, body, "192.0.2.12").body())
                .value("ErrorNumber", -1);
        };
        EXPECT(put("/connected", "Connected=true&ClientID=1") == 0);  // a lease needs Connected=true (#2857)
        EXPECT(put("/action", "Action=moveaxislease&Parameters=3&ClientID=1") == 0);
        EXPECT(put("/moveaxis", "Axis=1&Rate=2.0&ClientID=1") == 0);
        const auto t0 = std::chrono::steady_clock::now();
        for (int poll = 0; poll < 5; ++poll) {
            route_request(router, "GET", base + "/slewing?ClientID=2", std::string(), "192.0.2.12");
            route_request(router, "GET", base + "/rightascension?ClientID=2", std::string(), "192.0.2.12");
        }
        EXPECT(put("/moveaxis", "Axis=0&Rate=1.0&ClientID=2") == 0);  // another axis, another client
        router.run_motion_watchdogs(t0 + std::chrono::seconds(2));
        EXPECT(scope->axis_stops() == 0);
        router.run_motion_watchdogs(t0 + std::chrono::seconds(3));
        EXPECT(scope->axis_stops() == 1);
        EXPECT(scope->moves.back() == std::make_pair(1, 0.0));
        router.run_motion_watchdogs(t0 + std::chrono::seconds(4));
        router.run_motion_watchdogs(t0 + std::chrono::seconds(60));
        EXPECT(scope->axis_stops() == 1);  // one stop, and never client 2's unleased axis 0
        EXPECT(scope->aborts == 0);
        // MoveAxis(axis, 0) from the client ends its lease entry: nothing fires later.
        EXPECT(put("/moveaxis", "Axis=1&Rate=2.0&ClientID=1") == 0);
        EXPECT(put("/moveaxis", "Axis=1&Rate=0&ClientID=1") == 0);
        const int stops = scope->axis_stops();
        router.run_motion_watchdogs(std::chrono::steady_clock::now() + std::chrono::seconds(10));
        EXPECT(scope->axis_stops() == stops);
        router.set_motion_watchdog_interval(saved_interval);
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9772);
    }
    {
        // case: a GoTo, Park, FindHome or AbortSlew after a leased MoveAxis is never stopped by its expiry (#2771)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9771);
        EXPECT(registry.register_device(scope));
        scope->set_connected(true);
        const std::string base = "/api/v1/telescope/9771";
        const auto put = [&](const std::string& method, const std::string& body) {
            return nlohmann::json::parse(route_request(router, "PUT", base + method, body, "192.0.2.13").body())
                .value("ErrorNumber", -1);
        };
        EXPECT(put("/connected", "Connected=true&ClientID=1") == 0);  // a lease needs Connected=true (#2857)
        EXPECT(put("/action", "Action=moveaxislease&Parameters=2&ClientID=1") == 0);
        // The synchronous slews need CanSlew; the stub's Slewing reads false at once, so their wait ends at once.
        scope->can_slew_flags = true;
        for (const char* motion : {"/slewtocoordinatesasync?RightAscension=5&Declination=10", "/slewtotargetasync",
                                   "/slewtoaltazasync?Altitude=45&Azimuth=90", "/park", "/findhome", "/abortslew",
                                   "/slewtocoordinates?RightAscension=5&Declination=10", "/slewtotarget"}) {
            EXPECT(put("/moveaxis", "Axis=0&Rate=1.0&ClientID=1") == 0);
            EXPECT(put(motion, "ClientID=1") == 0);
            router.run_motion_watchdogs(std::chrono::steady_clock::now() + std::chrono::seconds(5));
            EXPECT(scope->axis_stops() == 0);
        }
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9771);
    }
    {
        // case: silence stops a MoveAxis after the MoveAxis interval and a GoTo after the configured one (#2771)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9770);
        EXPECT(registry.register_device(scope));
        scope->set_connected(true);
        scope->slewing_polls_left = 1000000;
        const auto saved_interval = router.motion_watchdog_interval();
        router.set_motion_watchdog_interval(std::chrono::seconds(30));
        const std::string base = "/api/v1/telescope/9770";
        const auto put = [&](const std::string& method, const std::string& body) {
            return nlohmann::json::parse(route_request(router, "PUT", base + method, body, "192.0.2.14").body())
                .value("ErrorNumber", -1);
        };
        EXPECT(put("/moveaxis", "Axis=0&Rate=1.0&ClientID=1") == 0);  // no lease
        const auto t0 = std::chrono::steady_clock::now();
        router.run_motion_watchdogs(t0 + alpacacore::util::kMoveAxisSilenceStopInterval - std::chrono::seconds(1));
        EXPECT(scope->aborts == 0);
        router.run_motion_watchdogs(t0 + alpacacore::util::kMoveAxisSilenceStopInterval + std::chrono::seconds(1));
        EXPECT(scope->aborts == 1);
        EXPECT(put("/slewtocoordinatesasync?RightAscension=5&Declination=10", "ClientID=1") == 0);
        const auto t1 = std::chrono::steady_clock::now();
        router.run_motion_watchdogs(t1 + std::chrono::seconds(29));
        EXPECT(scope->aborts == 1);
        router.run_motion_watchdogs(t1 + std::chrono::seconds(31));
        EXPECT(scope->aborts == 2);
        router.set_motion_watchdog_interval(saved_interval);
        scope->slewing_polls_left = 0;
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9770);
    }
    {
        // case: a Connect ends the MoveAxis a lost link left in the lease book, with no timer tick between (#2856)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9856);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9856";
        for (const std::string connect : {"/connect", "/connected"}) {
            const auto put = [&](const std::string& method, const std::string& body) {
                return nlohmann::json::parse(route_request(router, "PUT", base + method, body, "192.0.2.15").body())
                    .value("ErrorNumber", -1);
            };
            EXPECT(put("/connected", "Connected=true&ClientID=1") == 0);
            EXPECT(put("/moveaxis", "Axis=0&Rate=1.0&ClientID=1") == 0);
            EXPECT(scope->move_axis_leases().move_axis_running());
            scope->set_connected(false);  // the link was lost: the relink stop goes out inside the next Connect
            EXPECT(put(connect, "Connected=true&ClientID=1") == 0);
            EXPECT(scope->get_connected());
            EXPECT(!scope->move_axis_leases().move_axis_running());
            EXPECT(put("/connected", "Connected=false&ClientID=1") == 0);
        }
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9856);
    }

    {
        // case: Server::stop() ends the waits of synchronous slews and connects (#1705)
        // A worker parked in the 90 s slew wait or the 60 s connect wait made
        // a stop or restart last as long as the wait. stop() now tells the
        // router, the waits leave their loops, the slew is not aborted, and
        // start() clears the flag so a restart waits as before.
        using Ms = std::chrono::milliseconds;
        const auto elapsed_ms = [](std::chrono::steady_clock::time_point since) {
            return std::chrono::duration_cast<Ms>(std::chrono::steady_clock::now() - since).count();
        };
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9776);
        scope->can_slew_flags = true;
        EXPECT(registry.register_device(scope));
        auto slow = std::make_shared<LockedSlowConnectStubDriver>(9777, Ms(4000));
        EXPECT(registry.register_device(slow));

        alpacahttp::Config stop_config;
        stop_config.set_http_port(0);
        stop_config.set_discovery_enabled(false);
        alpacahttp::Server stop_server(stop_config);
        auto& stop_router = stop_server.router_for_test();
        const auto put = [&](const std::string& path, const std::string& body) {
            return nlohmann::json::parse(route_request(stop_router, "PUT", path, body).body(), nullptr, false);
        };
        const auto stop_after = [&](Ms delay) {
            return std::thread([&stop_server, delay] {
                std::this_thread::sleep_for(delay);
                stop_server.stop();
            });
        };

        // Slew wait, default 90 s limit.
        stop_server.start_async();
        scope->slewing_polls_left = 1000000;
        auto stopper = stop_after(Ms(300));
        auto started = std::chrono::steady_clock::now();
        auto json = put("/api/v1/telescope/9776/slewtotarget", "");
        const auto slew_ms = elapsed_ms(started);
        stopper.join();
        EXPECT(slew_ms < 2000);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == 0x500);
        EXPECT(json.value("ErrorMessage", "").find("stopping") != std::string::npos);
        EXPECT(json.value("ErrorMessage", "").find("poll Slewing") != std::string::npos);

        // Connect wait, default 60 s limit.
        stop_server.start_async();
        stopper = stop_after(Ms(300));
        started = std::chrono::steady_clock::now();
        json = put("/api/v1/covercalibrator/9777/connected", "Connected=true&ClientID=1");
        const auto connect_ms = elapsed_ms(started);
        stopper.join();
        EXPECT(connect_ms < 2000);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == 0x500);
        EXPECT(json.value("ErrorMessage", "").find("stopping") != std::string::npos);
        EXPECT(json.value("ErrorMessage", "").find("after ") == std::string::npos);

        // Restart: start() cleared the flag, the slew waits to its limit again.
        stop_server.start_async();
        stop_router.set_sync_slew_wait_limit(Ms(600));
        scope->slewing_polls_left = 1000000;
        started = std::chrono::steady_clock::now();
        json = put("/api/v1/telescope/9776/slewtotarget", "");
        EXPECT(elapsed_ms(started) >= 550);
        EXPECT(json.value("ErrorMessage", "").find("stopping") == std::string::npos);
        EXPECT(json.value("ErrorMessage", "").find("poll Slewing") != std::string::npos);
        stop_server.stop();
        for (int i = 0; i < 100 && slow->get_connecting(); ++i) {
            std::this_thread::sleep_for(Ms(100));
        }
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9776);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9777);
    }

    {
        // #515: CanMoveAxis and AxisRates default to axis 0 when the Axis
        // query parameter is absent, instead of raising InvalidValue like
        // every other required-parameter telescope method. Vendor-free stub
        // so this doesn't need any ALPACACORE_ENABLE_* vendor.
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9660);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9660";

        {
            const auto resp = route_request(router, "GET", base + "/canmoveaxis");
            EXPECT(resp.status_code() == 400);  // #1476: Axis missing is not interpretable
            EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);
        }
        {
            const auto resp = route_request(router, "GET", base + "/axisrates");
            EXPECT(resp.status_code() == 400);  // #1476: Axis missing is not interpretable
            EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);
        }
        // With Axis explicitly supplied, both succeed.
        {
            const auto resp = route_request(router, "GET", base + "/canmoveaxis?Axis=0");
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
        }
        {
            const auto resp = route_request(router, "GET", base + "/axisrates?Axis=0");
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
        }

        registry.unregister_device(alpacacore::DeviceType::Telescope, 9660);
    }

    {
        // open-astro#547: the router's single device-dispatch choke point
        // stamps client activity on the telescope for ANY request addressed
        // to it (including the client's own Slewing polls), and only for
        // that device -- not for a request to a different device number.
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<TelescopeClockStubDriver>(9850);
        auto other = std::make_shared<TelescopeClockStubDriver>(9851);
        EXPECT(registry.register_device(stub));
        EXPECT(registry.register_device(other));

        EXPECT(!stub->last_client_activity().has_value());

        route_request(router, "GET", "/api/v1/telescope/9850/connected");
        EXPECT(stub->last_client_activity().has_value());
        const auto first_stamp = *stub->last_client_activity();

        // A different device's traffic must not stamp this one.
        route_request(router, "GET", "/api/v1/telescope/9851/connected");
        EXPECT(*stub->last_client_activity() == first_stamp);

        // The client's own Slewing poll counts too (no per-endpoint list).
        // Strict '>' (not '>=') -- steady_clock is monotonic, so '>=' would
        // pass even if this request never re-stamped anything.
        route_request(router, "GET", "/api/v1/telescope/9850/slewing");
        EXPECT(*stub->last_client_activity() > first_stamp);

        registry.unregister_device(alpacacore::DeviceType::Telescope, 9850);
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9851);
    }

    {
        // #574: three router-level request-validation gaps, all vendor-free
        // against a fresh TelescopeClockStubDriver (its set_target_declination
        // is a no-op, so a NaN that reached the driver would return
        // ErrorNumber 0 rather than throw — making the rejection here
        // unambiguously the router's, not the driver's).
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9574);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9574";

        // 1. Non-finite / hex-float doubles are rejected (HTTP 400 text, #1476)
        // before reaching the driver's setter.
        for (const std::string& raw : {"nan", "inf", "-infinity", "0x1p3"}) {
            const auto resp =
                route_request(router, "PUT", base + "/targetdeclination", "TargetDeclination=" + raw + "&ClientID=1");
            // #1476: it does not parse as an Alpaca number, so HTTP 400 text.
            EXPECT(resp.status_code() == 400);
            EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);
            EXPECT(resp.body().find("TargetDeclination") != std::string::npos);
        }

        // 2. A valid method on the wrong verb is rejected with 400 before the
        // ASCOM operation, not translated into a 200/0x400 NotImplemented.
        {
            // "altitude" is GET-only.
            const auto resp = route_request(router, "PUT", base + "/altitude", "ClientID=1");
            EXPECT(resp.status_code() == 400);
        }
        {
            // "abortslew" is PUT-only.
            const auto resp = route_request(router, "GET", base + "/abortslew");
            EXPECT(resp.status_code() == 400);
        }
        {
            // "action" (a common method) is PUT-only.
            const auto resp = route_request(router, "GET", base + "/action");
            EXPECT(resp.status_code() == 400);
        }
        {
            // Positive control: GET altitude (the correct verb) still works.
            const auto resp = route_request(router, "GET", base + "/altitude");
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(resp.status_code() == 200);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
        }
        // A verb no Alpaca endpoint accepts (POST, DELETE) is a wrong verb
        // too; a foreign Origin is still refused with 403 first: the device
        // guard runs before the verb check (decision 0007 rule 2).
        {
            const auto send = [&](const std::string& verb, const std::string& member, const std::string& origin) {
                std::ostringstream raw;
                raw << verb << " " << base << "/" << member << " HTTP/1.1\r\n"
                    << "Host: localhost\r\n";
                if (!origin.empty()) {
                    raw << "Origin: " << origin << "\r\n";
                }
                raw << "\r\n";
                alpacahttp::Request request;
                EXPECT(request.parse(raw.str()));
                return router.route(request, 1);
            };
            EXPECT(send("POST", "altitude", "").status_code() == 400);
            EXPECT(send("DELETE", "abortslew", "").status_code() == 400);
            EXPECT(send("POST", "utcdate", "").status_code() == 400);
            EXPECT(send("POST", "utcdate", "http://evil.example").status_code() == 403);
            EXPECT(send("DELETE", "altitude", "http://evil.example").status_code() == 403);
            // A forged POST to a Site* setter is refused with 403, not
            // answered 400 (or 200/0x400 before #574).
            EXPECT(send("POST", "sitelatitude", "http://evil.example").status_code() == 403);
            EXPECT(send("POST", "sitelatitude", "").status_code() == 400);
        }

        // 3. Device numbers that don't fit in a uint32_t are rejected with
        // 400 instead of wrapping (2^32 -> N) or surfacing as an internal
        // DRIVER_ERROR 200 (a digit string overflowing even a 64-bit parse).
        //
        // The wrap case needs a device registered at the number the old cast
        // wraps to: 4294976870 is 2^32 + 9574, which wrapped to 9574, and
        // 9574 is still registered here (it is unregistered just below), so
        // the pre-fix router answered 200. The obvious 4294967296 would be
        // vacuous: it wraps to device 0, which is not registered, and the
        // old router already answered 400 "Device not found" for it.
        {
            const auto resp = route_request(router, "GET", "/api/v1/telescope/4294976870/connected");
            EXPECT(resp.status_code() == 400);
        }

        registry.unregister_device(alpacacore::DeviceType::Telescope, 9574);

        {
            const auto resp = route_request(router, "GET", "/api/v1/telescope/99999999999999999999/connected");
            EXPECT(resp.status_code() == 400);
            EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);
            EXPECT(!resp.body().empty());
        }

        // 4. #627: a valid uint32 device number above INT_MAX names no device
        // (the registry keys devices by int). It gets the ordinary not-found
        // reply naming the number as sent, never a lookup of the negative int
        // a narrowing cast would give (4294967295 -> -1, 2147483648 ->
        // INT_MIN). Stubs sit at both negative numbers, so the old cast
        // found one and answered 200.
        EXPECT(registry.register_device(std::make_shared<TelescopeClockStubDriver>(-1)));
        EXPECT(registry.register_device(std::make_shared<TelescopeClockStubDriver>(std::numeric_limits<int>::min())));
        EXPECT(registry.get_device(alpacacore::DeviceType::Telescope, -1) != nullptr);
        EXPECT(registry.get_device(alpacacore::DeviceType::Telescope, std::numeric_limits<int>::min()) != nullptr);
        for (const std::string number : {"4294967295", "2147483648"}) {
            const auto resp = route_request(router, "GET", "/api/v1/telescope/" + number + "/connected");
            EXPECT(resp.status_code() == 400);
            EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);
            EXPECT(resp.body() == "Device not found: telescope #" + number);
        }
        registry.unregister_device(alpacacore::DeviceType::Telescope, -1);
        registry.unregister_device(alpacacore::DeviceType::Telescope, std::numeric_limits<int>::min());
    }
}
