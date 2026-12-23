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

void run_paths_and_camera_images(alpacahttp::Router& router) {
    // open-astro#711: libstdc++ std::regex recurses once per repeated
    // character, so a ~60,000-byte path segment overflowed the worker stack
    // and killed the server. route() refuses a path over 2048 bytes with 400
    // + a text/plain message before any regex, and never echoes the path back.
    {
        const auto length_refusal = [&](const std::string& path) {
            const auto resp = route_request(router, "GET", path + "?ClientTransactionID=711");
            // #1476: text/plain, no JSON envelope (and so no ClientTransactionID echo).
            const std::string message = resp.body();
            const bool refused = message.find("the limit is 2048 bytes") != std::string::npos;
            if (refused) {
                EXPECT(resp.status_code() == 400);
                EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);
                EXPECT(message.find(std::to_string(path.size())) != std::string::npos);
                EXPECT(message.find("aaaa") == std::string::npos);
            }
            return refused;
        };
        const std::string long_segment(60000, 'a');
        EXPECT(length_refusal("/api/v1/" + long_segment + "/0/connected"));
        EXPECT(length_refusal("/setup/v1/" + long_segment + "/0/setup"));
        EXPECT(length_refusal("/management/v1/wifi/profiles/" + long_segment));
        EXPECT(length_refusal("/management/v1/logfiles/" + long_segment));
        EXPECT(length_refusal("/web/" + long_segment));

        // Boundary: 2048 bytes still routes, 2049 bytes is refused.
        const std::string prefix = "/api/v1/";
        const std::string suffix = "/0/connected";
        const std::string at_limit = prefix + std::string(2048 - prefix.size() - suffix.size(), 'a') + suffix;
        EXPECT(at_limit.size() == 2048);
        EXPECT(!length_refusal(at_limit));
        const std::string over_limit = prefix + std::string(2049 - prefix.size() - suffix.size(), 'a') + suffix;
        EXPECT(over_limit.size() == 2049);
        EXPECT(length_refusal(over_limit));

        // No regression on an ordinary device path: no device at 0 is still
        // the handler's 400, not the length refusal.
        EXPECT(!length_refusal("/api/v1/telescope/0/connected"));
        const auto resp = route_request(router, "GET", "/api/v1/telescope/0/connected");
        EXPECT(resp.status_code() == 400);
        EXPECT(resp.get_header("Content-Type").find("text/plain") == 0);
        EXPECT(!resp.body().empty());
    }

    // open-astro#740: a setup path the regex rejects is client input, so its
    // log line is DEBUG, not WARNING, and the path in it is cut to 256 bytes
    // plus "... (<N> bytes)". The 404 response is unchanged.
    {
        struct CapturedLine {
            alpacacore::logging::LogLevel level;
            std::string message;
        };
        std::vector<CapturedLine> captured;
        std::mutex captured_mutex;
        struct LoggingRestore {
            alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
            alpacacore::logging::LogSink sink = alpacacore::logging::get_log_sink();
            ~LoggingRestore() {
                alpacacore::logging::set_log_sink(sink);
                alpacacore::logging::set_log_level(level);
            }
        } logging_restore;
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Debug);
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                std::lock_guard<std::mutex> lock(captured_mutex);
                captured.push_back({level, std::string(message)});
            });

        const std::string prefix = "/setup/v1/nonsense";
        const std::string path = prefix + std::string(1000 - prefix.size(), 'x');
        EXPECT(path.size() == 1000);
        const auto resp = route_request(router, "GET", path);
        EXPECT(resp.status_code() == 404);
        EXPECT(resp.body().find("Endpoint not found: " + path) != std::string::npos);

        const std::string tag = "Setup endpoint regex did not match: ";
        const std::string expected = tag + path.substr(0, 256) + "... (1000 bytes)";
        std::lock_guard<std::mutex> lock(captured_mutex);
        int matched = 0;
        for (const auto& line : captured) {
            EXPECT(line.level != alpacacore::logging::LogLevel::Warn);
            EXPECT(line.level != alpacacore::logging::LogLevel::Error);
            if (line.message.find(tag) != std::string::npos) {
                ++matched;
                EXPECT(line.level == alpacacore::logging::LogLevel::Debug);
                EXPECT(line.message == expected);
            }
        }
        EXPECT(matched == 1);
    }

    // Client text in a log line is escaped (open-astro#753): a request path, a
    // moveaxis body and an Accept header reach the log with control bytes and
    // invalid UTF-8 as \xNN, and the 256-byte cut never splits a multi-byte
    // character. The request line cannot carry a newline (the parser splits it
    // on whitespace), so the path uses ESC; a body and a header value can.
    {
        std::vector<std::string> captured;
        std::mutex captured_mutex;
        struct LoggingRestore {
            alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
            alpacacore::logging::LogSink sink = alpacacore::logging::get_log_sink();
            ~LoggingRestore() {
                alpacacore::logging::set_log_sink(sink);
                alpacacore::logging::set_log_level(level);
            }
        } logging_restore;
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Debug);
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
                std::lock_guard<std::mutex> lock(captured_mutex);
                captured.emplace_back(message);
            });
        auto count_logged = [&](const std::string& line) {
            std::lock_guard<std::mutex> lock(captured_mutex);
            return std::count(captured.begin(), captured.end(), line);
        };
        auto raw_byte_logged = [&](char byte) {
            std::lock_guard<std::mutex> lock(captured_mutex);
            return std::any_of(captured.begin(), captured.end(),
                               [&](const std::string& line) { return line.find(byte) != std::string::npos; });
        };

        // 255 bytes, then a 2-byte character that would end at byte 257.
        const std::string head = std::string("/setup/v1/x\x1b[31m") + "\xff";
        const std::string path = head + std::string(255 - head.size(), 'a') + "\xC3\xA9" + "tail";
        const std::string shown = "/setup/v1/x\\x1b[31m\\xff" + std::string(255 - head.size(), 'a') + "... (261 bytes)";
        EXPECT(path.size() == 261);
        EXPECT(route_request(router, "GET", path).status_code() == 404);
        EXPECT(count_logged("HTTP GET " + shown) == 1);
        EXPECT(count_logged("Handling setup endpoint: " + shown) == 1);
        EXPECT(count_logged("Setup endpoint regex did not match: " + shown) == 1);
        EXPECT(!raw_byte_logged('\x1b'));
        EXPECT(!raw_byte_logged('\xff'));
        EXPECT(!raw_byte_logged('\xC3'));

        auto& registry = alpacacore::management::DeviceRegistry::instance();
        constexpr int kStubNumber = 9753;
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::TelescopeStub>(kStubNumber)));
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::CameraStub>(kStubNumber)));
        auto send_raw = [&](const std::string& raw) {
            alpacahttp::Request request;
            EXPECT(request.parse(raw));
            return router.route(request, 1);
        };

        const std::string body = "Axis=0&Rate=0\nHTTP GET /forged";
        send_raw("PUT /api/v1/telescope/" + std::to_string(kStubNumber) +
                 "/moveaxis HTTP/1.1\r\nHost: localhost\r\n"
                 "Content-Type: application/x-www-form-urlencoded\r\nContent-Length: " +
                 std::to_string(body.size()) + "\r\n\r\n" + body);
        EXPECT(count_logged("moveaxis body: Axis=0&Rate=0\\x0aHTTP GET /forged") == 1);
        EXPECT(count_logged("HTTP GET /forged") == 0);

        send_raw("GET /api/v1/camera/" + std::to_string(kStubNumber) +
                 "/imagearray HTTP/1.1\r\nHost: localhost\r\nAccept: x\x1b[2Jy\r\n\r\n");
        EXPECT(count_logged("Camera imagearray Accept: x\\x1b[2Jy, imagebytes=false") == 1);
        EXPECT(!raw_byte_logged('\x1b'));

        // A validation message that quotes a decoded client value (the UTCDate
        // text) reaches the DEBUG log escaped too: %0A in a form value decodes
        // to a newline that would otherwise start a forged log line.
        {
            const std::string utc_body = "UTCDate=nope%0AHTTP+GET+/forged";
            send_raw("PUT /api/v1/telescope/" + std::to_string(kStubNumber) +
                     "/utcdate HTTP/1.1\r\nHost: localhost\r\n"
                     "Content-Type: application/x-www-form-urlencoded\r\nContent-Length: " +
                     std::to_string(utc_body.size()) + "\r\n\r\n" + utc_body);
            EXPECT(count_logged("Unparsable request parameter: Invalid UTC date format: "
                                "nope\\x0aHTTP GET /forged") == 1);
            EXPECT(!raw_byte_logged('\n'));
        }

        // configuredevice with a deviceType carrying a newline: the DEBUG
        // lines in register_device_from_config / sanitize_device_config quote
        // it and the exception text, both client text.
        {
            const std::string cfg_body =
                "{\"vendor\":\"zwo\",\"deviceType\":\"cam\\nHTTP GET /forged\","
                "\"deviceNumber\":0}";
            send_raw(
                "POST /management/v1/configuredevice HTTP/1.1\r\nHost: localhost\r\n"
                "Content-Type: application/json\r\nContent-Length: " +
                std::to_string(cfg_body.size()) + "\r\n\r\n" + cfg_body);
            EXPECT(count_logged("register_device_from_config: device type \"cam\\x0aHTTP GET /forged\" is not "
                                "catalog-recognized (Unknown device type: cam\\x0aHTTP GET /forged); the device "
                                "is answered as not supported") == 1);
            EXPECT(!raw_byte_logged('\n'));
        }

        registry.unregister_device(alpacacore::DeviceType::Telescope, kStubNumber);
        registry.unregister_device(alpacacore::DeviceType::Camera, kStubNumber);
    }

    {
        // case: ImageArray asked too early is logged at DEBUG, a fault InvalidOperation at ERROR (#1167)
        constexpr int kCameraNumber = 8981;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        EXPECT(registry.register_device(camera));

        struct CapturedLine {
            alpacacore::logging::LogLevel level;
            std::string message;
        };
        std::vector<CapturedLine> captured;
        std::mutex captured_mutex;
        struct LoggingRestore {
            alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
            alpacacore::logging::LogSink sink = alpacacore::logging::get_log_sink();
            ~LoggingRestore() {
                alpacacore::logging::set_log_sink(sink);
                alpacacore::logging::set_log_level(level);
            }
        } logging_restore;
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Debug);
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                std::lock_guard<std::mutex> lock(captured_mutex);
                captured.push_back({level, std::string(message)});
            });
        // The level of the one router line about this exception, and the client's view of it.
        auto read_image = [&](const std::string& method, const std::string& text) {
            {
                std::lock_guard<std::mutex> lock(captured_mutex);
                captured.clear();
            }
            const auto resp =
                route_request(router, "GET", "/api/v1/camera/" + std::to_string(kCameraNumber) + "/" + method);
            EXPECT(resp.status_code() == 200);
            const auto body = nlohmann::json::parse(resp.body());
            EXPECT(body.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
            EXPECT(body.value("ErrorMessage", "") == text);
            const std::string line = "AlpacaException in camera method '" + method + "': " + text;
            std::lock_guard<std::mutex> lock(captured_mutex);
            int matched = 0;
            alpacacore::logging::LogLevel level = alpacacore::logging::LogLevel::Trace;
            for (const auto& c : captured) {
                if (c.message == line) {
                    ++matched;
                    level = c.level;
                }
            }
            EXPECT(matched == 1);
            return level;
        };

        camera->set_image_array_error(alpacacore::AlpacaException::asked_too_early("Image not ready"));
        EXPECT(read_image("imagearray", "Image not ready") == alpacacore::logging::LogLevel::Debug);

        camera->set_image_array_error(alpacacore::AlpacaException("Exposure stopped during image retrieval",
                                                                  alpacacore::AlpacaError::InvalidOperation));
        EXPECT(read_image("imagearray", "Exposure stopped during image retrieval") ==
               alpacacore::logging::LogLevel::Error);
        camera->set_image_array_error(std::nullopt);
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: ImageArrayVariant returns the Alpaca unsupported-property error without reading an image (#906)
        constexpr int kCameraNumber = 8983;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        EXPECT(registry.register_device(camera));

        for (bool connected : {false, true}) {
            camera->set_connected(connected);
            for (bool image_available : {false, true}) {
                camera->set_image_array({{1, 2, 3, 4}, 2, 2, 2});
                camera->set_image_array_error(
                    image_available ? std::nullopt
                                    : std::optional{alpacacore::AlpacaException::asked_too_early("Image not ready")});
                for (const std::string accept : {"", "application/json", "application/imagebytes"}) {
                    alpacahttp::Request request;
                    std::string raw = "GET /api/v1/camera/" + std::to_string(kCameraNumber) +
                                      "/imagearrayvariant?ClientTransactionID=906 HTTP/1.1\r\nHost: localhost\r\n";
                    if (!accept.empty()) {
                        raw += "Accept: " + accept + "\r\n";
                    }
                    raw += "\r\n";
                    EXPECT(request.parse(raw));
                    const auto response = router.route(request, 904);
                    EXPECT(response.status_code() == 200);
                    EXPECT(response.get_header("Content-Type") == "application/json");
                    EXPECT(response.get_header("Content-Length") == std::to_string(response.body().size()));
                    const auto body = nlohmann::json::parse(response.body());
                    EXPECT(body.at("ErrorNumber") == (connected ? alpacacore::AlpacaError::PropertyNotImplemented
                                                                : alpacacore::AlpacaError::NotConnected));
                    EXPECT(body.at("ClientTransactionID") == 906);
                    EXPECT(body.at("ServerTransactionID") == 904);
                    EXPECT(!body.value("ErrorMessage", "").empty());
                    if (connected) {
                        EXPECT(body.value("ErrorMessage", "").find("use ImageArray") != std::string::npos);
                    }
                    EXPECT(!body.contains("Value"));
                    EXPECT(camera->image_getter_calls == 0);
                }
            }
        }
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: GET PercentCompleted outside Exposing is InvalidOperation, not the driver's raw 0 (#1477)
        constexpr int kCameraNumber = 8982;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(std::make_shared<route_table_stubs::CameraStub>(kCameraNumber)));
        const auto resp =
            route_request(router, "GET", "/api/v1/camera/" + std::to_string(kCameraNumber) + "/percentcompleted");
        EXPECT(resp.status_code() == 200);
        const auto body = nlohmann::json::parse(resp.body());
        EXPECT(body.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: LastExposure getters map disconnected and fresh-session errors to HTTP 200 (#1477)
        constexpr int kCameraNumber = 8984;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        EXPECT(registry.register_device(camera));
        for (bool connected : {false, true}) {
            camera->set_connected(connected);
            for (const std::string method : {"lastexposureduration", "lastexposurestarttime"}) {
                const auto response = route_request(
                    router, "GET",
                    "/api/v1/camera/" + std::to_string(kCameraNumber) + "/" + method + "?ClientTransactionID=1477");
                EXPECT(response.status_code() == 200);
                const auto body = nlohmann::json::parse(response.body());
                EXPECT(body.at("ErrorNumber") == (connected ? 0x40B : 0x407));
                EXPECT(!body.at("ErrorMessage").get<std::string>().empty());
                EXPECT(body.at("ClientTransactionID") == 1477);
                EXPECT(body.at("ServerTransactionID") == 1);
                EXPECT(!body.contains("Value"));
            }
        }
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: LastExposure success serializes a double duration and whole-second UTC ISO time (#1477)
        struct TimezoneRestore {
            std::optional<std::string> previous;
            TimezoneRestore() {
                if (const char* tz = std::getenv("TZ")) previous = tz;
                EXPECT(setenv("TZ", "EST5", 1) == 0);
                tzset();
            }
            ~TimezoneRestore() {
                if (previous) {
                    EXPECT(setenv("TZ", previous->c_str(), 1) == 0);
                } else {
                    EXPECT(unsetenv("TZ") == 0);
                }
                tzset();
            }
        } timezone_restore;
        constexpr int kCameraNumber = 8984;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        camera->set_connected(true);
        const auto start = std::chrono::sys_days{std::chrono::year{2026} / 10 / 24} + std::chrono::hours{12} +
                           std::chrono::minutes{34} + std::chrono::seconds{56} + std::chrono::milliseconds{789};
        camera->set_last_exposure(1.25, start);
        EXPECT(registry.register_device(camera));

        const auto duration_response =
            route_request(router, "GET", "/api/v1/camera/" + std::to_string(kCameraNumber) + "/lastexposureduration");
        EXPECT(duration_response.status_code() == 200);
        const auto duration = nlohmann::json::parse(duration_response.body());
        EXPECT(duration.at("ErrorNumber") == 0);
        EXPECT(duration.at("Value").is_number_float());
        EXPECT(duration.at("Value").get<double>() == 1.25);

        const auto start_response =
            route_request(router, "GET", "/api/v1/camera/" + std::to_string(kCameraNumber) + "/lastexposurestarttime");
        EXPECT(start_response.status_code() == 200);
        const auto timestamp = nlohmann::json::parse(start_response.body());
        EXPECT(timestamp.at("ErrorNumber") == 0);
        EXPECT(timestamp.at("Value").is_string());
        // The FITS form ASCOM names: CCYY-MM-DDThh:mm:ss[.sss...], no timezone suffix (issue #3922).
        EXPECT(timestamp.at("Value") == "2026-10-24T12:34:56.789");
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: LastExposure driver failures preserve exact Alpaca codes and messages at HTTP 200 (#1477)
        constexpr int kCameraNumber = 8984;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        camera->set_connected(true);
        EXPECT(registry.register_device(camera));
        for (int error : {alpacacore::AlpacaError::PropertyNotImplemented, alpacacore::AlpacaError::DriverException}) {
            camera->set_last_exposure_error(alpacacore::AlpacaException("Metadata read failed", error));
            for (const std::string method : {"lastexposureduration", "lastexposurestarttime"}) {
                const auto response =
                    route_request(router, "GET", "/api/v1/camera/" + std::to_string(kCameraNumber) + "/" + method);
                EXPECT(response.status_code() == 200);
                const auto body = nlohmann::json::parse(response.body());
                EXPECT(body.at("ErrorNumber") == error);
                EXPECT(body.at("ErrorMessage") == "Metadata read failed");
                EXPECT(!body.contains("Value"));
            }
        }
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: parallel imagearray GETs for one exposure build once and a new exposure is a new frame (#1716)
        constexpr int kCameraNumber = 8979;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        camera->set_connected(true);
        EXPECT(registry.register_device(camera));
        camera->image_array_delay = std::chrono::milliseconds(300);

        const auto get_image = [&](const std::string& accept, std::uint32_t client_tx, std::uint32_t server_tx) {
            alpacahttp::Request request;
            std::string raw = "GET /api/v1/camera/" + std::to_string(kCameraNumber) +
                              "/imagearray?ClientTransactionID=" + std::to_string(client_tx) +
                              " HTTP/1.1\r\nHost: localhost\r\nAccept: " + accept + "\r\n\r\n";
            EXPECT(request.parse(raw));
            return router.route(request, server_tx);
        };
        const auto put_camera = [&](const std::string& method, const std::string& body) {
            return route_request(router, "PUT", "/api/v1/camera/" + std::to_string(kCameraNumber) + "/" + method, body);
        };
        const auto frame = [](std::int32_t first) {
            alpacacore::ImageArray image;
            image.width = 2;
            image.height = 2;
            image.rank = 2;
            image.data = {first, first + 1, first + 2, first + 3};
            return image;
        };
        constexpr int kThreads = 6;
        const auto run_parallel = [&](const std::string& accept) {
            std::vector<alpacahttp::Response> responses(kThreads);
            std::atomic<bool> go{false};
            std::vector<std::thread> threads;
            for (int i = 0; i < kThreads; ++i) {
                threads.emplace_back([&, i] {
                    while (!go.load()) {
                        std::this_thread::yield();
                    }
                    responses[i] = get_image(accept, 100 + i, 200 + i);
                });
            }
            go = true;
            for (auto& thread : threads) {
                thread.join();
            }
            return responses;
        };

        // The bytes a response puts on the wire after its headers.
        const auto wire_body = [](const alpacahttp::Response& response) {
            return response.body() + std::string(response.body_tail());
        };
        // Every joined response points at one encoded frame, not a copy each (#1716).
        const auto share_one_frame = [](const std::vector<alpacahttp::Response>& responses) {
            for (const auto& response : responses) {
                EXPECT(!response.body_tail().empty());
                EXPECT(response.body_tail().data() == responses[0].body_tail().data());
            }
        };

        // JSON: one getter call, every response is what a lone request with the same ids gets.
        camera->set_image_array(frame(10));
        camera->image_getter_calls = 0;
        const auto json_responses = run_parallel("application/json");
        EXPECT(camera->image_getter_calls == 1);
        share_one_frame(json_responses);
        camera->image_array_delay = std::chrono::milliseconds(0);
        for (int i = 0; i < kThreads; ++i) {
            const auto alone = get_image("application/json", 100 + i, 200 + i);
            EXPECT(json_responses[i].status_code() == 200);
            EXPECT(wire_body(json_responses[i]) == wire_body(alone));
            EXPECT(json_responses[i].get_header("Content-Length") == std::to_string(alone.body_size()));
            EXPECT(json_responses[i].get_header("Content-Type") == "application/json");
            EXPECT(json_responses[i].to_string() == alone.to_string());
        }
        EXPECT(wire_body(json_responses[0]) ==
               "{\"ClientTransactionID\":100,\"ServerTransactionID\":200,\"ErrorNumber\":0,\"ErrorMessage\":\"\","
               "\"Type\":2,\"Rank\":2,\"Value\":[[10,12],[11,13]]}");

        // ImageBytes: the same, ids at bytes 8 and 12.
        camera->image_array_delay = std::chrono::milliseconds(300);
        camera->image_getter_calls = 0;
        const auto bytes_responses = run_parallel("application/imagebytes");
        EXPECT(camera->image_getter_calls == 1);
        share_one_frame(bytes_responses);
        camera->image_array_delay = std::chrono::milliseconds(0);
        for (int i = 0; i < kThreads; ++i) {
            const auto alone = get_image("application/imagebytes", 100 + i, 200 + i);
            EXPECT(bytes_responses[i].get_header("Content-Type") == "application/imagebytes");
            EXPECT(bytes_responses[i].body().size() == 44);  // the metadata header is the head
            EXPECT(wire_body(bytes_responses[i]) == wire_body(alone));
            EXPECT(bytes_responses[i].get_header("Content-Length") == std::to_string(alone.body_size()));
        }

        // A new exposure is a new frame, also when requests overlap a StartExposure.
        camera->set_image_array(frame(50));
        EXPECT(put_camera("startexposure", "Duration=1&Light=true").status_code() == 200);
        const auto fresh = get_image("application/json", 1, 2);
        EXPECT(nlohmann::json::parse(wire_body(fresh)).at("Value") == nlohmann::json::parse("[[50,52],[51,53]]"));
        camera->set_image_array(frame(70));
        camera->image_array_delay = std::chrono::milliseconds(300);
        camera->image_getter_calls = 0;
        std::thread old_frame_reader([&] {
            const auto old_frame = get_image("application/json", 3, 4);
            EXPECT(nlohmann::json::parse(wire_body(old_frame)).at("Value") ==
                   nlohmann::json::parse("[[70,72],[71,73]]"));
        });
        // The reader has copied frame 70 once the stub counts the call; only then replace the member.
        while (camera->image_getter_calls.load() == 0) std::this_thread::yield();
        camera->set_image_array(frame(90));
        EXPECT(put_camera("abortexposure", "").status_code() == 200);
        const auto after_abort = get_image("application/json", 5, 6);
        EXPECT(nlohmann::json::parse(wire_body(after_abort)).at("Value") == nlohmann::json::parse("[[90,92],[91,93]]"));
        old_frame_reader.join();

        // Error paths are unchanged: every parallel request reports the driver's error with its own ids.
        camera->image_array_delay = std::chrono::milliseconds(100);
        camera->set_image_array_error(
            alpacacore::AlpacaException("No image ready", alpacacore::AlpacaError::InvalidOperation));
        camera->image_getter_calls = 0;
        const auto error_responses = run_parallel("application/json");
        EXPECT(camera->image_getter_calls == 1);
        for (int i = 0; i < kThreads; ++i) {
            const auto body = nlohmann::json::parse(error_responses[i].body());
            EXPECT(body.at("ErrorNumber") == alpacacore::AlpacaError::InvalidOperation);
            EXPECT(body.at("ErrorMessage") == "No image ready");
            EXPECT(body.at("ClientTransactionID") == 100 + i);
            EXPECT(body.at("ServerTransactionID") == 200 + i);
        }
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: imagearray GETs reuse the frame an unsent response holds, and only that frame
        constexpr int kCameraNumber = 8978;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        camera->set_connected(true);
        EXPECT(registry.register_device(camera));
        const std::string base = "/api/v1/camera/" + std::to_string(kCameraNumber) + "/";
        const auto get_image = [&] { return route_request(router, "GET", base + "imagearray", ""); };
        const auto exposed_at = std::chrono::system_clock::time_point(std::chrono::seconds(1000));
        camera->set_image_array({{1, 2, 3, 4}, 2, 2, 2});

        // No exposure to name the frame by: every GET fetches.
        const auto unnamed = get_image();
        EXPECT(get_image().status_code() == 200);
        EXPECT(camera->image_array_calls == 2);

        camera->set_last_exposure(1.0, exposed_at);
        camera->image_ready = true;
        camera->image_array_calls = 0;
        std::optional<alpacahttp::Response> unsent = get_image();
        const auto again = get_image();
        EXPECT(camera->image_array_calls == 1);
        EXPECT(!again.body_tail().empty() && again.body_tail().data() == unsent->body_tail().data());

        // Each of these is a frame of its own, or none.
        camera->image_ready = false;
        EXPECT(get_image().status_code() == 200);
        EXPECT(camera->image_array_calls == 2);
        camera->image_ready = true;
        camera->set_last_exposure(1.0, exposed_at + std::chrono::seconds(1));
        unsent = get_image();
        EXPECT(camera->image_array_calls == 3);
        EXPECT(route_request(router, "PUT", base + "startexposure", "Duration=1&Light=true").status_code() == 200);
        EXPECT(get_image().status_code() == 200);
        EXPECT(camera->image_array_calls == 4);
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: ImageBytes preserves metadata, ordering, and element bytes
        constexpr int kCameraNumber = 8980;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        EXPECT(registry.register_device(camera));

        auto request_image = [&](const std::string& accept) {
            alpacahttp::Request request;
            std::string raw = "GET /api/v1/camera/" + std::to_string(kCameraNumber) +
                              "/imagearray?ClientTransactionID=77 HTTP/1.1\r\nHost: localhost\r\n";
            if (!accept.empty()) {
                raw += "Accept: " + accept + "\r\n";
            }
            raw += "\r\n";
            EXPECT(request.parse(raw));
            return router.route(request, 1);
        };
        auto check_imagebytes = [&](alpacacore::ImageArray image, std::uint32_t transmission_type, std::uint32_t rank,
                                    std::uint32_t width, std::uint32_t height, const std::string& pixels) {
            camera->set_image_array(image);
            const auto response = request_image("application/imagebytes");
            const auto body = response.body() + std::string(response.body_tail());
            EXPECT(response.get_header("Content-Type") == "application/imagebytes");
            EXPECT(response.get_header("Content-Length") == std::to_string(body.size()));
            EXPECT(body.size() == 44 + pixels.size());
            auto read_u32 = [&](std::size_t offset) {
                return static_cast<std::uint32_t>(static_cast<unsigned char>(body[offset])) |
                       (static_cast<std::uint32_t>(static_cast<unsigned char>(body[offset + 1])) << 8) |
                       (static_cast<std::uint32_t>(static_cast<unsigned char>(body[offset + 2])) << 16) |
                       (static_cast<std::uint32_t>(static_cast<unsigned char>(body[offset + 3])) << 24);
            };
            EXPECT(read_u32(0) == 1);
            EXPECT(read_u32(4) == 0);
            EXPECT(read_u32(8) == 77);
            EXPECT(read_u32(12) == 1);
            EXPECT(read_u32(16) == 44);
            EXPECT(read_u32(20) == 2);
            EXPECT(read_u32(24) == transmission_type);
            EXPECT(read_u32(28) == rank);
            EXPECT(read_u32(32) == width);
            EXPECT(read_u32(36) == height);
            EXPECT(read_u32(40) == (rank == 3 ? 3 : 0));
            EXPECT(body.substr(44) == pixels);
        };
        auto append_u16 = [](std::string& bytes, std::uint16_t value) {
            bytes.push_back(static_cast<char>(value & 0xff));
            bytes.push_back(static_cast<char>(value >> 8));
        };
        auto append_i32 = [](std::string& bytes, std::int32_t value) {
            const auto bits = static_cast<std::uint32_t>(value);
            for (unsigned shift = 0; shift < 32; shift += 8) {
                bytes.push_back(static_cast<char>((bits >> shift) & 0xff));
            }
        };
        auto bytes = [](std::initializer_list<std::uint8_t> values) {
            std::string result;
            for (const auto value : values) {
                result.push_back(static_cast<char>(value));
            }
            return result;
        };

        check_imagebytes({{0, 1, 2, 3, 4, 5}, 3, 2, 2}, 6, 2, 3, 2, bytes({0, 3, 1, 4, 2, 5}));
        check_imagebytes({{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12}, 2, 2, 3}, 6, 3, 2, 2,
                         bytes({1, 2, 3, 7, 8, 9, 4, 5, 6, 10, 11, 12}));

        std::string uint16_pixels;
        for (std::uint16_t value : {0, 256, 65535}) {
            append_u16(uint16_pixels, value);
        }
        check_imagebytes({{0, 256, 65535}, 3, 1, 2}, 8, 2, 3, 1, uint16_pixels);

        std::string int16_pixels;
        for (std::int16_t value : {-32768, 0, -1, 1, 32767, 2}) {
            append_u16(int16_pixels, static_cast<std::uint16_t>(value));
        }
        check_imagebytes({{-32768, -1, 32767, 0, 1, 2}, 3, 2, 2}, 1, 2, 3, 2, int16_pixels);

        std::string int32_pixels;
        append_i32(int32_pixels, std::numeric_limits<std::int32_t>::min());
        append_i32(int32_pixels, std::numeric_limits<std::int32_t>::max());
        check_imagebytes(
            {{std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max()}, 2, 1, 2}, 2, 2, 2, 1,
            int32_pixels);

        alpacacore::ImageArray edge_image;
        edge_image.width = 65;
        edge_image.height = 67;
        edge_image.rank = 2;
        for (std::int32_t i = 0; i < edge_image.width * edge_image.height; ++i) {
            edge_image.data.push_back(i - 2177);
        }
        std::string edge_pixels;
        for (int x = 0; x < edge_image.width; ++x) {
            for (int y = 0; y < edge_image.height; ++y) {
                auto source = edge_image.data[static_cast<std::size_t>(y) * edge_image.width + x];
                append_u16(edge_pixels, static_cast<std::uint16_t>(static_cast<std::int16_t>(source)));
            }
        }
        check_imagebytes(edge_image, 1, 2, 65, 67, edge_pixels);

        camera->set_image_array({{0, 1, 2, 3, 4, 5}, 3, 2, 2});
        const auto json_response = request_image("");
        EXPECT(json_response.get_header("Content-Type") == "application/json");
        const auto json = nlohmann::json::parse(json_response.body() + std::string(json_response.body_tail()));
        EXPECT(json["Value"] == nlohmann::json::array({nlohmann::json::array({0, 3}), nlohmann::json::array({1, 4}),
                                                       nlohmann::json::array({2, 5})}));

        auto expect_invalid_image = [&](alpacacore::ImageArray image) {
            camera->set_image_array(std::move(image));
            for (const std::string& accept : {std::string{}, std::string{"application/imagebytes"}}) {
                const auto response = request_image(accept);
                EXPECT(response.get_header("Content-Type") == "application/json");
                const auto error = nlohmann::json::parse(response.body());
                EXPECT(error.value("ErrorNumber", 0) == alpacacore::AlpacaError::DriverException);
                EXPECT(error.value("ErrorMessage", "").find("Camera returned invalid image data") != std::string::npos);
            }
        };
        expect_invalid_image({{1}, 2, 1, 2});
        expect_invalid_image({{1}, 0, 1, 2});
        expect_invalid_image({{1}, 1, 1, 0});
        expect_invalid_image({{}, std::numeric_limits<int>::max(), std::numeric_limits<int>::max(), 3});

        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }
}
