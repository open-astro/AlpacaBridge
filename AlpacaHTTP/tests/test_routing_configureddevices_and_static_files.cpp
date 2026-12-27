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

void run_configureddevices_and_static_files(alpacahttp::Router& router) {
    // configureddevices carries Connected from get_connected() (web UI status
    // dot); it is omitted when the call throws.
    {
        // case: configureddevices Connected field
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto up = std::make_shared<FirmwareStubDriver>(9511, std::nullopt);
        auto down = std::make_shared<FirmwareStubDriver>(9512, std::nullopt);
        down->connected = false;
        auto broken = std::make_shared<FirmwareStubDriver>(9513, std::nullopt);
        broken->connected_throws = true;
        EXPECT(registry.register_device(up));
        EXPECT(registry.register_device(down));
        EXPECT(registry.register_device(broken));
        auto faulted = std::make_shared<FirmwareStubDriver>(9514, std::nullopt);
        faulted->link_fault = "no status frame for 12 s";
        auto fault_throws = std::make_shared<FirmwareStubDriver>(9515, std::nullopt);
        fault_throws->link_fault_throws = true;
        EXPECT(registry.register_device(faulted));
        EXPECT(registry.register_device(fault_throws));

        const auto json =
            nlohmann::json::parse(route_request(router, "GET", "/management/v1/configureddevices").body());
        int seen = 0;
        for (const auto& entry : json["Value"]) {
            if (entry.value("DeviceType", "") != "CoverCalibrator") {
                continue;
            }
            const int number = entry.value("DeviceNumber", -1);
            if (number == 9511) {
                EXPECT(entry.contains("Connected") && entry["Connected"].get<bool>() == true);
                EXPECT(!entry.contains("LinkFault"));
                ++seen;
            } else if (number == 9512) {
                EXPECT(entry.contains("Connected") && entry["Connected"].get<bool>() == false);
                ++seen;
            } else if (number == 9513) {
                EXPECT(!entry.contains("Connected"));
                ++seen;
            } else if (number == 9514) {
                EXPECT(entry["Connected"].get<bool>() == true);
                EXPECT(entry.contains("LinkFault") &&
                       entry["LinkFault"].get<std::string>() == "no status frame for 12 s");
                ++seen;
            } else if (number == 9515) {
                EXPECT(entry["Connected"].get<bool>() == true);
                EXPECT(!entry.contains("LinkFault"));
                ++seen;
            }
        }
        EXPECT(seen == 5);
    }

    // A driver's exception text reaches the router's log lines escaped (issue
    // #2087): a newline in it must not start a forged log line, nor an escape
    // sequence drive the operator's terminal.
    {
        // case: configureddevices logs a throwing driver's message escaped
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto forged = std::make_shared<FirmwareStubDriver>(9518, std::nullopt);
        forged->connected_throws = true;
        forged->connected_error = "probe failed\n2026-11-13 [ERROR] forged line\x1b[31m";
        EXPECT(registry.register_device(forged));
        std::mutex lines_mutex;
        std::vector<std::string> lines;
        auto previous_sink = alpacacore::logging::get_log_sink();
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
                if (message.find("forged line") != std::string_view::npos) {
                    std::lock_guard<std::mutex> lock(lines_mutex);
                    lines.emplace_back(message);
                }
            });
        route_request(router, "GET", "/management/v1/configureddevices");
        alpacacore::logging::set_log_sink(previous_sink);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9518);
        EXPECT(lines.size() == 1);
        EXPECT(lines[0].find("Connected query failed") != std::string::npos);
        EXPECT(lines[0].find("probe failed\\x0a2026-11-13 [ERROR] forged line\\x1b[31m") != std::string::npos);
        EXPECT(lines[0].find_first_of("\n\x1b") == std::string::npos);
    }

    {
        // case: configureddevices lists each device's Description
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto dev = std::make_shared<FirmwareStubDriver>(9517, std::nullopt);
        EXPECT(registry.register_device(dev));
        const auto json =
            nlohmann::json::parse(route_request(router, "GET", "/management/v1/configureddevices").body());
        int seen = 0;
        for (const auto& entry : json["Value"]) {
            if (entry.value("DeviceType", "") == "CoverCalibrator" && entry.value("DeviceNumber", -1) == 9517) {
                EXPECT(entry.value("Description", "") == "fake device");
                ++seen;
            }
        }
        EXPECT(seen == 1);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9517);
    }

    // A device mid-connect is listed Connected=false without get_connected()
    // being called: real drivers hold their coarse mutex across the connect and
    // that call would stall the whole listing (issue #910).
    {
        // case: configureddevices skips get_connected while connecting
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto mid = std::make_shared<FirmwareStubDriver>(9516, std::nullopt);
        mid->connecting = true;
        EXPECT(registry.register_device(mid));
        const auto json =
            nlohmann::json::parse(route_request(router, "GET", "/management/v1/configureddevices").body());
        int seen = 0;
        for (const auto& entry : json["Value"]) {
            if (entry.value("DeviceType", "") == "CoverCalibrator" && entry.value("DeviceNumber", -1) == 9516) {
                EXPECT(entry.contains("Connected") && entry["Connected"].get<bool>() == false);
                ++seen;
            }
        }
        EXPECT(seen == 1);
        EXPECT(mid->get_connected_calls.load() == 0);
    }

    // configureddevices surfaces Firmware and SdkVersion independently, each only
    // when the live driver reports that specific value.
    {
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        // Real device firmware only (e.g. WandererCover / a mount).
        auto firmware_dev = std::make_shared<FirmwareStubDriver>(9501, std::string("2025-05-04"));
        // Vendor SDK version only (e.g. ZWO camera — no device firmware API).
        auto sdk_dev = std::make_shared<FirmwareStubDriver>(9502, std::nullopt, std::string("1.7.7.0"));
        // Neither.
        auto silent = std::make_shared<FirmwareStubDriver>(9503, std::nullopt);
        EXPECT(registry.register_device(firmware_dev));
        EXPECT(registry.register_device(sdk_dev));
        EXPECT(registry.register_device(silent));

        const auto response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto json = nlohmann::json::parse(response.body());
        EXPECT(json.value("ErrorNumber", -1) == 0);

        bool checked_firmware = false;
        bool checked_sdk = false;
        bool checked_silent = false;
        for (const auto& entry : json["Value"]) {
            if (entry.value("DeviceType", "") != "CoverCalibrator") {
                continue;
            }
            if (entry.value("DeviceNumber", -1) == 9501) {
                EXPECT(entry.contains("Firmware"));
                EXPECT(entry.value("Firmware", "") == "2025-05-04");
                EXPECT(!entry.contains("SdkVersion"));
                checked_firmware = true;
            } else if (entry.value("DeviceNumber", -1) == 9502) {
                EXPECT(!entry.contains("Firmware"));
                EXPECT(entry.contains("SdkVersion"));
                EXPECT(entry.value("SdkVersion", "") == "1.7.7.0");
                checked_sdk = true;
            } else if (entry.value("DeviceNumber", -1) == 9503) {
                EXPECT(!entry.contains("Firmware"));
                EXPECT(!entry.contains("SdkVersion"));
                checked_silent = true;
            }
        }
        EXPECT(checked_firmware);
        EXPECT(checked_sdk);
        EXPECT(checked_silent);

        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9501);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9502);
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9503);
    }

    // Issue #160: per-client Connected refcounting. Two clients sharing one
    // device (imaging app + guider on the same mount): the first client in
    // powers the upstream link, the last one out tears it down, and one
    // client's disconnect must never take the device away from the other.
    {
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<ConnectStubDriver>(9701);
        EXPECT(registry.register_device(stub));
        const std::string base = "/api/v1/covercalibrator/9701";

        // Before anyone connects: false for everyone.
        EXPECT(!get_connected_value(router, base, "1"));
        EXPECT(!get_connected_value(router, base, ""));

        // Client 1 connects: the device link comes up exactly once.
        put_connected(router, base, "1", true);
        EXPECT(stub->connect_count == 1);
        EXPECT(get_connected_value(router, base, "1"));

        // A client that never connected reads false even though the device is
        // up; a ClientID-less probe reads raw device state (legacy behavior).
        EXPECT(!get_connected_value(router, base, "2"));
        EXPECT(get_connected_value(router, base, ""));

        // Client 2 joins: no second upstream connect.
        put_connected(router, base, "2", true);
        EXPECT(stub->connect_count == 1);
        EXPECT(get_connected_value(router, base, "2"));

        // Client 2 leaves: the device MUST stay up for client 1 (the bug in
        // issue #160 tore it down here).
        put_connected(router, base, "2", false);
        EXPECT(stub->disconnect_count == 0);
        EXPECT(stub->get_connected());
        EXPECT(get_connected_value(router, base, "1"));
        EXPECT(!get_connected_value(router, base, "2"));

        // Last client out: now the link is torn down.
        put_connected(router, base, "1", false);
        EXPECT(stub->disconnect_count == 1);
        EXPECT(!stub->get_connected());

        // Disconnecting a client that was never registered on a live device
        // must not touch the link.
        put_connected(router, base, "1", true);
        EXPECT(stub->connect_count == 2);
        put_connected(router, base, "99", false);
        EXPECT(stub->disconnect_count == 1);
        EXPECT(stub->get_connected());

        // Upstream failure: the link dies underneath the bridge. Every
        // client's registration is invalidated so all observers see the
        // disconnect, and a reconnect works from a clean slate.
        stub->drop_link();
        EXPECT(!get_connected_value(router, base, "1"));
        put_connected(router, base, "1", true);
        EXPECT(stub->connect_count == 3);
        EXPECT(get_connected_value(router, base, "1"));
        put_connected(router, base, "1", false);
        EXPECT(stub->disconnect_count == 2);

        // Platform 7 connect/disconnect endpoints share the same refcount.
        route_request(router, "PUT", base + "/connect", "ClientID=1");
        route_request(router, "PUT", base + "/connect", "ClientID=2");
        EXPECT(stub->connect_count == 4);
        route_request(router, "PUT", base + "/disconnect", "ClientID=1");
        EXPECT(stub->get_connected());
        route_request(router, "PUT", base + "/disconnect", "ClientID=2");
        EXPECT(!stub->get_connected());

        // JSON PUT bodies carry ClientID too (numeric JSON ClientID).
        const auto resp = route_request(router, "PUT", base + "/connected", R"({"Connected": true, "ClientID": 7})");
        const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
        EXPECT(get_connected_value(router, base, "7"));
        EXPECT(!get_connected_value(router, base, "8"));
        put_connected(router, base, "7", false);
        EXPECT(!stub->get_connected());

        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9701);
    }

    // A false link-health getter does not prove driver teardown completed.
    // Both Platform 6 and 7 must deliver an explicit disconnect to the driver.
    {
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<ConnectStubDriver>(9790);
        EXPECT(registry.register_device(stub));
        const std::string base = "/api/v1/covercalibrator/9790";
        for (bool platform7 : {false, true}) {
            put_connected(router, base, "445", true);
            stub->drop_link();
            EXPECT(!get_connected_value(router, base, "445"));
            EXPECT(stub->cleanup_pending);
            if (platform7)
                route_request(router, "PUT", base + "/disconnect", "ClientID=445");
            else
                put_connected(router, base, "445", false);
            EXPECT(!stub->cleanup_pending);
            EXPECT(!stub->get_connected());
        }
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9790);
    }

    // Issue #163: the client key is qualified by peer address, so two clients
    // that omit ClientID (or reuse the same one) on DIFFERENT hosts get
    // distinct registry slots and can no longer shadow-disconnect each other.
    {
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<ConnectStubDriver>(9702);
        EXPECT(registry.register_device(stub));
        const std::string base = "/api/v1/covercalibrator/9702";

        // Two anonymous (no-ClientID) clients on different hosts.
        put_connected(router, base, "", true, "10.0.0.1");
        put_connected(router, base, "", true, "10.0.0.2");
        EXPECT(stub->connect_count == 1);

        // Host 2's anonymous disconnect must not drop host 1's link (the
        // pre-#163 shared anonymous slot did exactly that).
        put_connected(router, base, "", false, "10.0.0.2");
        EXPECT(stub->disconnect_count == 0);
        EXPECT(stub->get_connected());

        // Last anonymous client out tears it down.
        put_connected(router, base, "", false, "10.0.0.1");
        EXPECT(stub->disconnect_count == 1);

        // Same ClientID from different hosts are distinct clients too, and
        // GET answers per (ClientID, host).
        put_connected(router, base, "5", true, "10.0.0.1");
        put_connected(router, base, "5", true, "10.0.0.2");
        EXPECT(stub->connect_count == 2);
        EXPECT(get_connected_value(router, base, "5", "10.0.0.1"));
        put_connected(router, base, "5", false, "10.0.0.2");
        EXPECT(stub->get_connected());
        EXPECT(get_connected_value(router, base, "5", "10.0.0.1"));
        EXPECT(!get_connected_value(router, base, "5", "10.0.0.2"));
        put_connected(router, base, "5", false, "10.0.0.1");
        EXPECT(!stub->get_connected());

        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9702);
    }

    // Issue #1738: a ClientID that is not a uint32 counts as absent, so one
    // client cannot grow the registry with a distinct key per request. Each
    // bad value registers in the anonymous slot, which a ClientID-less
    // disconnect from the same peer then releases.
    {
        // case: a ClientID that is not a uint32 registers in the anonymous slot (#1738)
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stub = std::make_shared<ConnectStubDriver>(9703);
        EXPECT(registry.register_device(stub));
        const std::string base = "/api/v1/covercalibrator/9703";
        const std::string huge(60 * 1024, 'x');
        const std::string bad_ids[] = {huge, "4294967296", "12345678901", "-1", "1x", "00000000001a"};
        for (const auto& bad : bad_ids) {
            const int disconnects = stub->disconnect_count;
            put_connected(router, base, bad, true);
            EXPECT(stub->get_connected());
            put_connected(router, base, "", false);
            EXPECT(stub->disconnect_count == disconnects + 1);
            EXPECT(!stub->get_connected());
        }
        // JSON body: over-range integer and non-numeric string.
        for (const char* body :
             {R"({"Connected": true, "ClientID": 4294967296})", R"({"Connected": true, "ClientID": "abc"})",
              R"({"Connected": true, "ClientID": -5})"}) {
            const int disconnects = stub->disconnect_count;
            EXPECT(nlohmann::json::parse(route_request(router, "PUT", base + "/connected", body).body())
                       .value("ErrorNumber", -1) == 0);
            put_connected(router, base, "", false);
            EXPECT(stub->disconnect_count == disconnects + 1);
        }
        // GET with a bad ClientID reads raw device state, like no ClientID.
        put_connected(router, base, "", true);
        EXPECT(get_connected_value(router, base, huge));
        put_connected(router, base, "", false);
        // Valid ids, including the uint32 bounds, keep their own slots.
        for (const char* good : {"0", "4294967295", "0000000007"}) {
            put_connected(router, base, good, true);
            EXPECT(get_connected_value(router, base, good));
            put_connected(router, base, "", false);
            EXPECT(stub->get_connected());
            put_connected(router, base, good, false);
            EXPECT(!stub->get_connected());
        }
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9703);
    }

    // Security: path traversal via the static-file handler must be rejected
    // (404) without leaking file contents (audit finding C1).
    {
        const char* traversal_paths[] = {"/web/../../../../etc/passwd", "/web/../secret",
                                         "/web/../../AlpacaHTTP/CMakeLists.txt", "/web/subdir/../../secret"};
        for (const char* path : traversal_paths) {
            const auto resp = route_request(router, "GET", path);
            EXPECT(resp.status_code() == 404 || resp.status_code() == 403 || resp.status_code() == 400);
            EXPECT(resp.body().find("root:") == std::string::npos);
            EXPECT(resp.body().find("cmake_minimum_required") == std::string::npos);
        }
    }

    {
        // case: static files take the content type from the extension and a web/ directory is 404 (#1741)
        const auto index = route_request(router, "GET", "/web/index.html");
        EXPECT(index.status_code() == 200);  // the web root resolves from the test's cwd
        EXPECT(index.get_header("Content-Type") == "text/html");
        EXPECT(route_request(router, "GET", "/web/app.js").get_header("Content-Type") == "application/javascript");
        EXPECT(route_request(router, "GET", "/web/favicon.ico").get_header("Content-Type") == "image/x-icon");
        EXPECT(route_request(router, "GET", "/web/assets").status_code() == 404);
    }

    // Security: Content-Length must be bounded and validated (audit finding
    // M1). An absurd or malformed value must fail parsing rather than drive a
    // multi-gigabyte body_.resize().
    {
        // case: request body length must be a whole in-range number
        // Hostile size (about 4 GB) — over the kMaxBodyBytes cap.
        std::string oversize =
            "POST /management/v1/configuredevice HTTP/1.1\r\n"
            "Content-Length: 4294967295\r\n\r\n{}";
        EXPECT(!alpacahttp::Request{}.parse(oversize));

        // Just over the cap.
        std::string over_cap =
            "POST /management/v1/configuredevice HTTP/1.1\r\n"
            "Content-Length: " +
            std::to_string(alpacahttp::Request::kMaxBodyBytes + 1) + "\r\n\r\n{}";
        EXPECT(!alpacahttp::Request{}.parse(over_cap));

        // Non-numeric and overflowing values must be rejected, not ignored.
        std::string non_numeric =
            "POST /management/v1/configuredevice HTTP/1.1\r\n"
            "Content-Length: banana\r\n\r\n{}";
        EXPECT(!alpacahttp::Request{}.parse(non_numeric));

        std::string overflow =
            "POST /management/v1/configuredevice HTTP/1.1\r\n"
            "Content-Length: 99999999999999999999999999\r\n\r\n{}";
        EXPECT(!alpacahttp::Request{}.parse(overflow));

        EXPECT(!alpacahttp::Request{}.parse(
            "POST /management/v1/configuredevice HTTP/1.1\r\nContent-Length: 2x\r\n\r\n{}"));

        // A well-formed request within the cap still parses.
        alpacahttp::Request good_request;
        std::string good =
            "POST /management/v1/configuredevice HTTP/1.1\r\n"
            "Content-Length: 2\r\n\r\n{}";
        EXPECT(good_request.parse(good));
        EXPECT(good_request.body() == "{}");

        // The cap is 64 KiB (issue #741): one byte over fails to parse, and a
        // body of exactly the cap parses in full.
        alpacahttp::Request over_64k_request;
        std::string over_64k =
            "POST /management/v1/configuredevice HTTP/1.1\r\n"
            "Content-Length: 65537\r\n\r\n" +
            std::string(65537, 'x');
        EXPECT(!over_64k_request.parse(over_64k));

        alpacahttp::Request at_64k_request;
        std::string at_64k =
            "POST /management/v1/configuredevice HTTP/1.1\r\n"
            "Content-Length: 65536\r\n\r\n" +
            std::string(65536, 'x');
        EXPECT(at_64k_request.parse(at_64k));
        EXPECT(at_64k_request.body().size() == 65536);
    }

    {
        // case: a request rejects a repeated Content-Length field
        const char* raw =
            "POST /message HTTP/1.1\r\nContent-Length: 2\r\n"
            "content-length: 2\r\n\r\nOK";
        EXPECT(!alpacahttp::Request{}.parse(raw));
    }

    {
        // case: Telescope DeviceState UTCDate matches the UTCDate endpoint
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9802);
        EXPECT(registry.register_device(scope));
        alpacahttp::Router clock_router;
        const std::string base = "/api/v1/telescope/9802";
        const auto empty_response = route_request(clock_router, "GET", base + "/devicestate");
        EXPECT(empty_response.status_code() == 200);
        const auto empty_state = nlohmann::json::parse(empty_response.body());
        EXPECT(empty_state.at("ErrorNumber") == 0);
        EXPECT(empty_state.at("Value") == nlohmann::json::array());
        scope->set_connected(true);
        for (const auto ms : {0, 123, 999}) {
            const std::string fraction = ms == 0 ? "000" : ms == 123 ? "123" : "999";
            scope->set_utc_date(std::chrono::system_clock::from_time_t(978307200) + std::chrono::milliseconds{ms});
            const auto utc = nlohmann::json::parse(route_request(clock_router, "GET", base + "/utcdate").body());
            const auto state = nlohmann::json::parse(route_request(clock_router, "GET", base + "/devicestate").body());
            EXPECT(utc.at("ErrorNumber") == 0);
            EXPECT(state.at("ErrorNumber") == 0);
            EXPECT(state.at("Value").is_array());
            int utc_entries = 0;
            for (const auto& entry : state.at("Value")) {
                if (entry.at("Name") == "UTCDate") {
                    ++utc_entries;
                    EXPECT(entry.at("Value").is_string());
                    EXPECT(entry.at("Value") == utc.at("Value"));
                    EXPECT(entry.at("Value") == "2001-01-01T00:00:00." + fraction + "Z");
                }
            }
            EXPECT(utc_entries == 1);
        }
        EXPECT(registry.unregister_device(alpacacore::DeviceType::Telescope, 9802));
    }
}
