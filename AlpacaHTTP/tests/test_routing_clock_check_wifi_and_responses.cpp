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

void run_clock_check_wifi_and_responses(alpacahttp::Router& router) {
    // open-astro#2419: the server timer's host clock check. Both cases pin the
    // kernel probe that HostClockTrust reads and clear its latch, and restore
    // both on the way out.
    struct HostClockTrustRestore {
        explicit HostClockTrustRestore(bool synchronized) {
            alpacacore::util::HostClockTrust::reset_for_testing();
            alpacacore::util::ClientUtcWarning::set_host_synchronized_probe([synchronized] { return synchronized; });
        }
        ~HostClockTrustRestore() {
            alpacacore::util::ClientUtcWarning::set_host_synchronized_probe(nullptr);
            alpacacore::util::HostClockTrust::reset_for_testing();
        }
    };
    {
        // case: the host clock check hands a realtime step to each telescope once and latches trust (#2419)
        using alpacacore::util::HostClockEvent;
        using alpacacore::util::HostClockTrust;
        HostClockTrustRestore untrusted(false);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9811);
        EXPECT(registry.register_device(scope));
        alpacahttp::Router clock_router;
        const auto sys0 = std::chrono::system_clock::time_point(std::chrono::seconds(1795079157));
        const auto mono0 = std::chrono::steady_clock::time_point(std::chrono::seconds(100));
        clock_router.check_host_clock(sys0, mono0);  // primes the detector
        clock_router.check_host_clock(sys0 + std::chrono::seconds(1), mono0 + std::chrono::seconds(1));
        EXPECT(scope->host_clock_events == 0);
        EXPECT(!HostClockTrust::trusted());
        // RC51: the Pi clock jumped 6 h 48 min 27 s forward between two ticks.
        const auto step = std::chrono::milliseconds(24507000);
        clock_router.check_host_clock(sys0 + std::chrono::seconds(2) + step, mono0 + std::chrono::seconds(2));
        EXPECT(scope->host_clock_events == 1);
        EXPECT(scope->last_host_clock_event.kind == HostClockEvent::Kind::Stepped);
        EXPECT(scope->last_host_clock_event.step == step);
        EXPECT(HostClockTrust::latched());
        // The step latched trust in the same tick: no BecameTrusted after it, and nothing on a quiet tick.
        clock_router.check_host_clock(sys0 + std::chrono::seconds(3) + step, mono0 + std::chrono::seconds(3));
        EXPECT(scope->host_clock_events == 1);
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9811);
    }
    {
        // case: the host clock check hands the untrusted-to-trusted edge to each telescope once (#2419)
        using alpacacore::util::HostClockEvent;
        HostClockTrustRestore untrusted(false);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9812);
        EXPECT(registry.register_device(scope));
        alpacahttp::Router clock_router;
        const auto sys0 = std::chrono::system_clock::time_point(std::chrono::seconds(1795079157));
        const auto mono0 = std::chrono::steady_clock::time_point(std::chrono::seconds(100));
        clock_router.check_host_clock(sys0, mono0);
        clock_router.check_host_clock(sys0 + std::chrono::seconds(1), mono0 + std::chrono::seconds(1));
        EXPECT(scope->host_clock_events == 0);
        // NTP slewed the clock in: synchronised, with no step.
        alpacacore::util::ClientUtcWarning::set_host_synchronized_probe([] { return true; });
        clock_router.check_host_clock(sys0 + std::chrono::seconds(2), mono0 + std::chrono::seconds(2));
        EXPECT(scope->host_clock_events == 1);
        EXPECT(scope->last_host_clock_event.kind == HostClockEvent::Kind::BecameTrusted);
        clock_router.check_host_clock(sys0 + std::chrono::seconds(3), mono0 + std::chrono::seconds(3));
        EXPECT(scope->host_clock_events == 1);
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9812);
    }
    {
        // case: a client UTCDate that steps or confirms the host clock trusts it for mount clocks (#2419)
        using alpacacore::util::HostClockTrust;
        HostClockTrustRestore untrusted(false);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto scope = std::make_shared<TelescopeClockStubDriver>(9813);
        EXPECT(registry.register_device(scope));
        const std::string base = "/api/v1/telescope/9813";
        auto write = [&](alpacahttp::Router& router_under_test, const std::string& body) {
            const auto response = route_request(router_under_test, "PUT", base + "/utcdate", body);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
        };
        // Out of range: the host clock is left as it is, and nothing says it is right.
        {
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [](std::chrono::system_clock::time_point, std::string&) { return true; });
            write(clock_router, R"({"UTCDate":"1999-01-01T00:00:00.000Z"})");
            EXPECT(!HostClockTrust::latched());
        }
        // Stepped: the client set the host clock.
        {
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [](std::chrono::system_clock::time_point, std::string&) { return true; });
            write(clock_router, R"({"UTCDate":"2001-01-01T00:00:00.000Z"})");
            EXPECT(HostClockTrust::latched());
        }
        HostClockTrust::reset_for_testing();
        // SkippedSmall: the client's time agrees with the host's to within 1 s.
        {
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks(
                [] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return false; });
            const auto now = std::chrono::system_clock::now();
            const std::time_t now_t = std::chrono::system_clock::to_time_t(now);
            const auto now_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
            char stamp[32];
            std::strftime(stamp, sizeof(stamp), "%Y-%m-%dT%H:%M:%S", std::gmtime(&now_t));
            char stamp_ms[8];
            std::snprintf(stamp_ms, sizeof(stamp_ms), ".%03lldZ", static_cast<long long>(now_ms));
            write(clock_router, std::string(R"({"UTCDate":")") + stamp + stamp_ms + R"("})");
            EXPECT(HostClockTrust::latched());
        }
        registry.unregister_device(alpacacore::DeviceType::Telescope, 9813);
    }

    {
        // case: Sync Time via HostClock: fake hooks set the clock, write the RTC, latch trust (#2479)
        using alpacacore::util::HostClock;
        using alpacacore::util::HostClockTrust;
        HostClockTrustRestore untrusted(false);
        const auto clock_field = [](const nlohmann::json& desc, const char* key) -> nlohmann::json {
            if (desc.is_discarded() || !desc.contains("Value") || !desc["Value"].contains(key)) {
                return nlohmann::json();
            }
            return desc["Value"][key];
        };
        const auto sync_time = [](alpacahttp::Router& r) {
            return nlohmann::json::parse(
                route_request(r, "POST", "/management/v1/synctime", R"({"Epoch": 978307200})").body(), nullptr, false);
        };
        // Set: the epoch reaches the setter, the RTC is written, trust latches.
        {
            int rtc_writes = 0;
            int set_calls = 0;
            std::chrono::system_clock::time_point set_to{};
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks([] { return false; },
                                              [&](std::chrono::system_clock::time_point tp, std::string&) {
                                                  ++set_calls;
                                                  set_to = tp;
                                                  return true;
                                              },
                                              [] { return false; },
                                              [&](std::string& device, std::string&) {
                                                  ++rtc_writes;
                                                  device = "/dev/rtc0";
                                                  return HostClock::RtcWrite::Written;
                                              });
            const auto json = sync_time(clock_router);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            EXPECT(json.value("Value", int64_t{0}) == 978307200);
            EXPECT(set_calls == 1);
            EXPECT(set_to == std::chrono::system_clock::time_point(std::chrono::seconds(978307200)));
            EXPECT(rtc_writes == 1);
            EXPECT(HostClockTrust::latched());
            const auto desc = nlohmann::json::parse(
                route_request(clock_router, "GET", "/management/v1/description").body(), nullptr, false);
            EXPECT(clock_field(desc, "ClockSource") == "client");
        }
        HostClockTrust::reset_for_testing();
        // Refused: the setter's error text goes back, nothing is trusted or written.
        {
            int rtc_writes = 0;
            alpacahttp::Router clock_router;
            clock_router.set_host_clock_hooks(
                [] { return false; },
                [](std::chrono::system_clock::time_point, std::string& error) {
                    error = "clock_settime failed (requires CAP_SYS_TIME): Operation not permitted";
                    return false;
                },
                [] { return false; },
                [&](std::string&, std::string&) {
                    ++rtc_writes;
                    return HostClock::RtcWrite::Written;
                });
            const auto json = sync_time(clock_router);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == alpacacore::AlpacaError::DriverException);
            EXPECT(json.value("ErrorMessage", std::string()) ==
                   "clock_settime failed (requires CAP_SYS_TIME): Operation not permitted");
            EXPECT(rtc_writes == 0);
            EXPECT(!HostClockTrust::latched());
        }
    }

    // synctime management endpoint: GET reads the clock, POST validates the
    // epoch range before touching it. A default Router still uses the real
    // hooks, whose clock_settime() succeeds only with CAP_SYS_TIME, so this
    // block pins the routing, the read path, and every rejection path; the
    // "Sync Time via HostClock" case above covers the successful set with fake
    // hooks.
    {
        alpacahttp::Router router;

        const auto get_response = route_request(router, "GET", "/management/v1/synctime");
        const auto get_json = nlohmann::json::parse(get_response.body(), nullptr, false);
        EXPECT(!get_json.is_discarded() && get_json.value("ErrorNumber", -1) == 0);
        // Value must be a plausible current epoch (build machines are NTP-synced).
        EXPECT(get_json["Value"].is_number_integer());
        EXPECT(get_json["Value"].get<std::int64_t>() > 1600000000);  // after 2020-09

        // open-astro#670: GET answers through the NowFn seam and refuses a
        // host clock outside the range POST accepts.
        {
            const auto at = [&](std::int64_t secs) {
                router.set_now_fn([secs] { return std::chrono::system_clock::time_point(std::chrono::seconds(secs)); });
                return nlohmann::json::parse(route_request(router, "GET", "/management/v1/synctime").body(), nullptr,
                                             false);
            };
            const auto ok = at(1790467200);  // 2026-09-27T00:00:00Z
            EXPECT(!ok.is_discarded() && ok.value("ErrorNumber", -1) == 0);
            EXPECT(ok["Value"].get<std::int64_t>() == 1790467200);
            for (const std::int64_t bad : {std::int64_t{10}, std::int64_t{4102444801}}) {
                const auto j = at(bad);
                EXPECT(!j.is_discarded());
                EXPECT(j.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::InvalidOperation));
                EXPECT(j.value("ErrorMessage", "") ==
                       "Host clock is outside 2000-01-01..2100-01-01 UTC; set the time with POST "
                       "/management/v1/synctime.");
                EXPECT(!j.contains("Value"));
            }
            for (const std::int64_t edge : {std::int64_t{946684800}, std::int64_t{4102444800}}) {
                const auto j = at(edge);
                EXPECT(j.value("ErrorNumber", -1) == 0);
                EXPECT(j["Value"].get<std::int64_t>() == edge);
            }
            router.set_now_fn([] { return std::chrono::system_clock::now(); });
        }

        // Out-of-range epochs are rejected without setting the clock. The
        // status check is not redundant with ErrorNumber: a 403 from the
        // cross-origin guard (issue #298) also carries a non-zero
        // ErrorNumber, so without it this loop would keep passing if the
        // guard ever started rejecting a request that carries no Origin at
        // all -- which is every non-browser client, Ara included. That is the
        // invariant most worth not breaking here.
        for (const auto* body : {"{\"Epoch\": 100}", "{\"Epoch\": 5000000000}", "{\"Epoch\": -1}", "{}", "not json"}) {
            const auto response = route_request(router, "POST", "/management/v1/synctime", body);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
            EXPECT(response.status_code() != 403);
        }

        // DELETE is not a supported method.
        const auto del_response = route_request(router, "DELETE", "/management/v1/synctime");
        const auto del_json = nlohmann::json::parse(del_response.body(), nullptr, false);
        EXPECT(!del_json.is_discarded() && del_json.value("ErrorNumber", 0) != 0);
        // ...and without an Origin it is refused as an unsupported method, not
        // by the guard, so the next case can attribute its 403 to the guard.
        EXPECT(del_response.status_code() != 403);

        // The guard runs before the method check, so a cross-origin DELETE is
        // refused for being cross-origin rather than for being a DELETE. The
        // CHANGELOG calls this out as a status change from 405 to 403; this
        // pins it.
        {
            std::ostringstream raw;
            raw << "DELETE /management/v1/synctime HTTP/1.1\r\n"
                << "Host: localhost\r\n"
                << "Origin: http://evil.example\r\n\r\n";
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            const auto response = router.route(request, 1);
            EXPECT(response.status_code() == 403);
        }

        // CSRF guard (issue #298): this endpoint sets the system clock and,
        // since #291, marks the host client-stepped, so it takes the same
        // Origin check the wifi endpoints use. A cross-origin mutating
        // request is rejected with 403 before the body is acted on.
        {
            const std::string body = "{\"Epoch\": 100}";
            std::ostringstream raw;
            raw << "POST /management/v1/synctime HTTP/1.1\r\n"
                << "Host: localhost\r\n"
                << "Origin: http://evil.example\r\n"
                << "Content-Type: text/plain\r\n"
                << "Content-Length: " << body.size() << "\r\n\r\n"
                << body;
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            const auto response = router.route(request, 1);
            EXPECT(response.status_code() == 403);
        }

        // A same-origin request passes the guard. It still fails here --
        // the epoch is deliberately outside the handler's 2000-2100 window,
        // so the request is refused after the guard and clock_settime is
        // never reached. Both cases above use an out-of-range epoch for that
        // reason: a run with CAP_SYS_TIME (sudo, a root container, a root
        // shell on a test SBC) would otherwise set the machine's clock from
        // a unit test, which AlpacaCore/tests/test_host_clock.cpp forbids.
        // The distinction the case needs is still visible: 403 means the
        // guard fired, 200 with a non-zero ErrorNumber means it did not.
        {
            const std::string body = "{\"Epoch\": 100}";
            std::ostringstream raw;
            raw << "POST /management/v1/synctime HTTP/1.1\r\n"
                << "Host: localhost\r\n"
                << "Origin: http://localhost\r\n"
                << "Content-Type: application/json\r\n"
                << "Content-Length: " << body.size() << "\r\n\r\n"
                << body;
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            const auto response = router.route(request, 1);
            // The concrete pass path, not just "not 403": a 404 from broken
            // routing would satisfy the negation too. 200 with the epoch
            // window's own complaint means the guard let it through and the
            // handler refused it on the epoch, which is what this case is
            // for.
            EXPECT(response.status_code() == 200);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
            EXPECT(json.value("ErrorMessage", "").find("Unix timestamp") != std::string::npos);
        }

        // A GET carrying a cross-origin Origin header changes nothing, so it
        // is still served rather than rejected.
        {
            std::ostringstream raw;
            raw << "GET /management/v1/synctime HTTP/1.1\r\n"
                << "Host: localhost\r\n"
                << "Origin: http://evil.example\r\n\r\n";
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            const auto response = router.route(request, 1);
            EXPECT(response.status_code() == 200);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            // A plausible epoch, so a served-but-empty reply cannot pass.
            EXPECT(json["Value"].is_number_integer() && json["Value"].get<std::int64_t>() > 1600000000);
        }

        // open-astro#674: a ClientTransactionID sent only in the JSON body is
        // echoed on every reply, not only on the cross-origin 403 (#509). A
        // successful POST would set this machine's clock, which a unit test
        // must never do (see above), so the success reply is the GET, served
        // through the NowFn seam; the POST cases are the InvalidValue replies.
        {
            const auto echoed = [](const alpacahttp::Response& response) {
                const auto json = nlohmann::json::parse(response.body(), nullptr, false);
                EXPECT(!json.is_discarded());
                return json.value("ClientTransactionID", 0U);
            };
            router.set_now_fn([] { return std::chrono::system_clock::time_point(std::chrono::seconds(1790467200)); });
            const auto ok = route_request(router, "GET", "/management/v1/synctime", R"({"ClientTransactionID": 4242})");
            EXPECT(nlohmann::json::parse(ok.body(), nullptr, false).value("ErrorNumber", -1) == 0);
            EXPECT(echoed(ok) == 4242U);
            router.set_now_fn([] { return std::chrono::system_clock::now(); });

            for (const char* body :
                 {R"({"Epoch": 100, "ClientTransactionID": 4242})", R"({"ClientTransactionID": 4242})"}) {
                const auto response = route_request(router, "POST", "/management/v1/synctime", body);
                const auto json = nlohmann::json::parse(response.body(), nullptr, false);
                EXPECT(!json.is_discarded());
                EXPECT(json.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::InvalidValue));
                EXPECT(echoed(response) == 4242U);
            }

            // Same precedence as the 403 path: a non-zero query-string ID wins.
            const auto both = route_request(router, "POST", "/management/v1/synctime?ClientTransactionID=7",
                                            R"({"Epoch": 100, "ClientTransactionID": 4242})");
            EXPECT(echoed(both) == 7U);
        }
    }

    // open-astro#675: set_now_fn() may replace the clock while a request
    // thread is inside the previous one. The call in flight must keep its
    // callable alive until it returns, the shape HostClock::set_hooks() has
    // (#399); a plain std::function assignment destroys it under the reader.
    {
        alpacahttp::Router router;
        // Function-local statics, not captures: on the unfixed code the
        // callable is destroyed while it runs, and a body that reached its
        // own captures after that would read freed memory before the check
        // below could report it.
        static std::mutex gate_mutex;
        static std::condition_variable gate_cv;
        static bool entered = false;
        static bool release = false;
        struct Token {
            std::shared_ptr<std::atomic<bool>> destroyed;
            ~Token() { destroyed->store(true); }
        };
        const auto destroyed = std::make_shared<std::atomic<bool>>(false);
        auto token = std::make_shared<Token>();
        token->destroyed = destroyed;
        router.set_now_fn([token] {
            std::unique_lock<std::mutex> lock(gate_mutex);
            entered = true;
            gate_cv.notify_all();
            gate_cv.wait(lock, [] { return release; });
            return std::chrono::system_clock::time_point(std::chrono::seconds(1790467200));
        });
        token.reset();

        nlohmann::json reply;
        std::thread reader([&] {
            reply =
                nlohmann::json::parse(route_request(router, "GET", "/management/v1/synctime").body(), nullptr, false);
        });
        {
            std::unique_lock<std::mutex> lock(gate_mutex);
            EXPECT(gate_cv.wait_for(lock, std::chrono::seconds(30), [] { return entered; }));
        }
        router.set_now_fn([] { return std::chrono::system_clock::now(); });
        const bool alive_after_swap = !destroyed->load();
        {
            std::lock_guard<std::mutex> lock(gate_mutex);
            release = true;
        }
        gate_cv.notify_all();
        reader.join();
        EXPECT(alive_after_swap);
        // The in-flight call finished on the callable it started with...
        EXPECT(reply.value("ErrorNumber", -1) == 0);
        EXPECT(reply.value("Value", std::int64_t{0}) == 1790467200);
        // ...which was released once it returned, not leaked...
        EXPECT(destroyed->load());
        // ...and the next request uses the replacement.
        const auto next =
            nlohmann::json::parse(route_request(router, "GET", "/management/v1/synctime").body(), nullptr, false);
        EXPECT(next.value("Value", std::int64_t{0}) > 1600000000 && next.value("Value", std::int64_t{0}) != 1790467200);
    }

    // wifi management endpoints: routing + input validation. The happy paths
    // need a running NetworkManager (validated on hardware); here we pin that
    // the routes resolve, replies are well-formed Alpaca JSON, and invalid
    // input is rejected regardless of whether NM is present on the build box.
    {
        alpacahttp::Router router;

        // status always answers with valid Alpaca JSON (ErrorNumber 0 with a
        // Value on NM boxes, or a WiFi error where the system bus/NM is absent).
        const auto status_response = route_request(router, "GET", "/management/v1/wifi/status");
        const auto status_json = nlohmann::json::parse(status_response.body(), nullptr, false);
        EXPECT(!status_json.is_discarded() && status_json.contains("ErrorNumber"));

        // An unknown sub-endpoint is rejected with an error envelope, HTTP 200.
        {
            const auto response = route_request(router, "GET", "/management/v1/wifi/bogus");
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(response.status_code() == 200);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        }
        // A wrong verb on a known sub-endpoint is a 405 with Allow (#2648, test_route_table section G).
        for (const auto& [method, path] : {
                 std::pair{"PUT", "/management/v1/wifi/status"},
                 std::pair{"GET", "/management/v1/wifi/connect"},
                 std::pair{"DELETE", "/management/v1/wifi/profiles"},
             }) {
            const auto response = route_request(router, method, path);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(response.status_code() == 405);
            EXPECT(!response.get_header("Allow").empty());
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == alpacacore::AlpacaError::InvalidOperation);
        }

        // CSRF guard: a cross-origin mutating request (browser-attached
        // Origin header not matching Host) is rejected with 403; a
        // same-origin one passes the guard (and proceeds to validation).
        {
            alpacahttp::Request request;
            std::string body = "{\"Alpha2\": \"US\"}";
            std::ostringstream raw;
            raw << "PUT /management/v1/wifi/country HTTP/1.1\r\n"
                << "Host: localhost\r\n"
                << "Origin: http://evil.example\r\n"
                << "Content-Type: application/json\r\n"
                << "Content-Length: " << body.size() << "\r\n\r\n"
                << body;
            EXPECT(request.parse(raw.str()));
            const auto response = router.route(request, 1);
            EXPECT(response.status_code() == 403);

            alpacahttp::Request same_origin;
            std::ostringstream raw2;
            raw2 << "PUT /management/v1/wifi/country HTTP/1.1\r\n"
                 << "Host: localhost\r\n"
                 << "Origin: http://localhost\r\n"
                 << "Content-Type: application/json\r\n"
                 << "Content-Length: 2\r\n\r\n{}";
            EXPECT(same_origin.parse(raw2.str()));
            const auto ok_response = router.route(same_origin, 1);
            // Passes the guard; fails body validation (Alpha2 missing), not 403.
            EXPECT(ok_response.status_code() != 403);
        }

        // Body validation fires before any NM traffic.
        for (const auto& [path, body] : {
                 std::pair{"/management/v1/wifi/country", "{\"Alpha2\": \"usa\"}"},
                 std::pair{"/management/v1/wifi/country", "{}"},
                 std::pair{"/management/v1/wifi/profiles", "{\"Passphrase\": \"x\"}"},
                 std::pair{"/management/v1/wifi/profiles", "{\"SsidHex\": \"gg\"}"},
                 std::pair{"/management/v1/wifi/connect", "not json"},
                 std::pair{"/management/v1/wifi/ap", "{\"Ssid\": \"x\", \"Band\": \"g\"}"},
                 std::pair{"/management/v1/wifi/ap", "{\"SsidHex\": \"f\"}"},
                 std::pair{"/management/v1/wifi/radio", "{\"Enabled\": \"yes\"}"},
             }) {
            const auto response = route_request(router, "PUT", path, body);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        }
    }

    {
        // case: PUT wifi/adapter refuses a missing or malformed Mac before NetworkManager, and a cross-origin write
        // (#856)
        alpacahttp::Router router;
        for (const char* body : {"{}", "{\"Mac\": 5}", "{\"Mac\": \"wlan1\"}", "{\"Mac\": \"aa:bb:cc:dd:ee\"}",
                                 "{\"Mac\": \"aa:bb:cc:dd:ee:ff:00:11\"}", "not json"}) {
            const auto response = route_request(router, "PUT", "/management/v1/wifi/adapter", body);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            const auto message = json.is_discarded() ? std::string{} : json.value("ErrorMessage", std::string{});
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
            // The refusal names the field: it came from the validation, not from a missing system bus.
            EXPECT(message.find("Mac") != std::string::npos || message.find("JSON object") != std::string::npos);
        }
        // GET is not a route for it: a state change is never a GET (decision 0007 rule 1).
        const auto get = route_request(router, "GET", "/management/v1/wifi/adapter");
        EXPECT(get.status_code() == 405);
        EXPECT(get.get_header("Allow") == "POST, PUT");

        alpacahttp::Request cross_origin;
        const std::string body = "{\"Mac\": \"aa:bb:cc:dd:ee:ff\"}";
        std::ostringstream raw;
        raw << "PUT /management/v1/wifi/adapter HTTP/1.1\r\n"
            << "Host: localhost\r\n"
            << "Origin: http://evil.example\r\n"
            << "Content-Type: application/json\r\n"
            << "Content-Length: " << body.size() << "\r\n\r\n"
            << body;
        EXPECT(cross_origin.parse(raw.str()));
        EXPECT(router.route(cross_origin, 1).status_code() == 403);
    }

    {
        // case: a Wi-Fi integer outside its field's type is refused by name, never wrapped (#1476, ADR 0007)
        // get<int>() wrapped Priority 4294967296 to 0 and get<uint32_t>() Channel
        // 4294967297 to 1. A wrapped call still fails later in NetworkManager,
        // so the field name in ErrorMessage is the signal.
        alpacahttp::Router router;
        for (const auto& [path, body, field] : {
                 std::tuple{"/management/v1/wifi/profiles", "{\"Ssid\":\"x\",\"Priority\":4294967296}", "Priority"},
                 std::tuple{"/management/v1/wifi/profiles", "{\"Ssid\":\"x\",\"Priority\":18446744073709551615}",
                            "Priority"},
                 std::tuple{"/management/v1/wifi/ap", "{\"Ssid\":\"x\",\"Channel\":4294967297}", "Channel"},
             }) {
            const auto response = route_request(router, "PUT", path, body);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            const auto message = json.is_discarded() ? std::string{} : json.value("ErrorMessage", std::string{});
            if (message.find(field) == std::string::npos) {
                std::cerr << path << " " << body << " -> " << response.body() << "\n";
            }
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
            EXPECT(message.find(field) != std::string::npos);
        }
    }

    // Response header names are case-insensitive (RFC 7230 §3.2). The server's
    // keep-alive override does get_header("Connection") then set_header(
    // "Connection", ...) on top of whatever a handler set; with a
    // case-sensitive map a handler's "connection: keep-alive" would survive
    // beside the server's "Connection: close" and BOTH would go on the wire,
    // contradicting each other on a socket the server is about to close.
    {
        alpacahttp::Response response;
        response.set_header("connection", "keep-alive");
        EXPECT(response.get_header("Connection") == "keep-alive");
        response.set_header("Connection", "close");
        EXPECT(response.get_header("connection") == "close");
        const std::string wire = response.to_string();
        std::size_t occurrences = 0;
        std::string lower = wire;
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        for (std::size_t pos = lower.find("\r\nconnection:"); pos != std::string::npos;
             pos = lower.find("\r\nconnection:", pos + 1)) {
            ++occurrences;
        }
        EXPECT(occurrences == 1);
        EXPECT(wire.find("Connection: close\r\n") != std::string::npos);
        // And the default still applies when nothing set it, under any casing.
        alpacahttp::Response bare;
        EXPECT(bare.to_string().find("Connection: close\r\n") != std::string::npos);
    }

    // Every response carries a Content-Length, so none is framed by
    // connection close (unframeable on a persistent connection). A response
    // with no body gets "Content-Length: 0"; set_body() already sets the
    // header, and to_string() must not emit a second one beside it.
    {
        alpacahttp::Response bare;
        EXPECT(bare.to_string().find("Content-Length: 0\r\n") != std::string::npos);

        alpacahttp::Response with_body;
        with_body.set_body("{}");
        const std::string wire = with_body.to_string();
        std::string lower = wire;
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        std::size_t occurrences = 0;
        for (std::size_t pos = lower.find("\r\ncontent-length:"); pos != std::string::npos;
             pos = lower.find("\r\ncontent-length:", pos + 1)) {
            ++occurrences;
        }
        EXPECT(occurrences == 1);
        EXPECT(wire.find("Content-Length: 2\r\n") != std::string::npos);
    }

    {
        // case: a shared body tail is framed and serialized after the head, and a plain body drops it (#1716)
        const auto frame = std::make_shared<const std::string>("HEADER-of-builder|pixels");
        alpacahttp::Response response;
        response.set_body("mine|", frame, 17);
        EXPECT(response.body() == "mine|");
        EXPECT(response.body_tail() == "|pixels");
        EXPECT(response.body_tail().data() == frame->data() + 17);  // shared, not copied
        EXPECT(response.body_size() == 12);
        EXPECT(response.get_header("Content-Length") == "12");
        const std::string wire = response.to_string();
        EXPECT(wire.size() >= 12 && wire.compare(wire.size() - 12, 12, "mine||pixels") == 0);
        // An offset past the end leaves an empty tail, never an out-of-range view.
        response.set_body("h", frame, 1000);
        EXPECT(response.body_tail().empty());
        EXPECT(response.get_header("Content-Length") == "1");
        response.set_body("h", frame, 17);
        response.set_body("plain");
        EXPECT(response.body_tail().empty());
        EXPECT(response.get_header("Content-Length") == "5");
    }

    // Issue #130: a driver whose get_connected() blocks behind an in-flight
    // connect (async_connectable.h's blocking list is empty today; no real
    // driver has this shape). SynScan produced #130 and its getter has been a
    // bare atomic load since that fix. The router must poll
    // get_connecting(), the non-blocking signal, so GET connected/connecting
    // answer at once mid-connect and the PUT connected wait honours its
    // deadline instead of stalling for the whole handshake.
    {
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        using Ms = std::chrono::milliseconds;
        const auto elapsed_ms = [](std::chrono::steady_clock::time_point since) {
            return std::chrono::duration_cast<Ms>(std::chrono::steady_clock::now() - since).count();
        };

        // Platform 7 Connect returns immediately; the task then holds the
        // mutex for 1500 ms. GET connected / connecting inside that window
        // must answer at once (false / true), not after the handshake. The
        // 800 ms budget below is generous headroom over the couple of HTTP
        // dispatch + JSON round trips it actually costs — plenty under a
        // sanitizer's instrumentation overhead (ASan/TSan), while still far
        // short of the 1500 ms handshake, so a real regression back to
        // blocking on the mutex still fails this.
        auto stub = std::make_shared<LockedSlowConnectStubDriver>(9702, Ms(1500));
        EXPECT(registry.register_device(stub));
        const std::string base = "/api/v1/covercalibrator/9702";
        {
            const auto resp = route_request(router, "PUT", base + "/connect", "ClientID=1");
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
        }
        std::this_thread::sleep_for(Ms(100));  // the task is inside the "handshake"
        EXPECT(stub->get_connecting());
        const auto get_started = std::chrono::steady_clock::now();
        EXPECT(!get_connected_value(router, base, "1"));
        {
            const auto resp = route_request(router, "GET", base + "/connecting");
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("Value", false));
        }
        EXPECT(elapsed_ms(get_started) < 800);
        // Once the task finishes the same client reads true.
        std::this_thread::sleep_for(Ms(1800));
        EXPECT(!stub->get_connecting());
        EXPECT(get_connected_value(router, base, "1"));
        put_connected(router, base, "1", false);
        EXPECT(!stub->get_connected());

        // The PUT connected wait: its first get_connected() call used to block
        // on the driver mutex for the entire connect, so the wait deadline
        // never fired. Issue #776: PUT Connected=true now returns only once
        // the connect has finished, so a 9.5 s handshake (past the old 8 s
        // reply) answers success with the link already up and Connecting
        // false. (Deliberately ~10 s of wall clock: the old 8 s reply is the
        // thing under test.)
        auto slow = std::make_shared<LockedSlowConnectStubDriver>(9703, Ms(9500));
        EXPECT(registry.register_device(slow));
        const std::string slow_base = "/api/v1/covercalibrator/9703";
        const auto put_started = std::chrono::steady_clock::now();
        put_connected(router, slow_base, "1", true);
        EXPECT(elapsed_ms(put_started) >= 9500);
        EXPECT(!slow->get_connecting());
        EXPECT(slow->get_connected());
        EXPECT(get_connected_value(router, slow_base, "1"));
        put_connected(router, slow_base, "1", false);
        EXPECT(!slow->get_connected());

        // The wait still has a bound, and #130 still matters for it: with a
        // 1 s limit and a 4 s handshake that holds the driver mutex, the reply
        // comes back near the limit (not after the handshake) as a
        // DriverException, and the abandoned connect is withdrawn so the
        // device does not come up behind a client that was told it failed.
        alpacahttp::Router wait_router;
        wait_router.set_connect_wait_limit(Ms(1000));
        auto capped = std::make_shared<LockedSlowConnectStubDriver>(9704, Ms(4000));
        EXPECT(registry.register_device(capped));
        const std::string capped_base = "/api/v1/covercalibrator/9704";
        const auto capped_started = std::chrono::steady_clock::now();
        {
            const auto resp =
                route_request(wait_router, "PUT", capped_base + "/connected", "Connected=true&ClientID=1");
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            EXPECT(json.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::DriverException));
            EXPECT(json.value("ErrorMessage", "").find("still connecting") != std::string::npos);
        }
        EXPECT(elapsed_ms(capped_started) < 2500);
        EXPECT(!get_connected_value(wait_router, capped_base, "1"));
        for (int i = 0; i < 100 && capped->get_connecting(); ++i) {
            std::this_thread::sleep_for(Ms(100));
        }
        EXPECT(!capped->get_connecting());
        EXPECT(!capped->get_connected());
        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9704);
    }

    // open-astro#289: the description carries the host-clock state, and the
    // client-clock policy can be toggled and persisted through the same PUT
    // that owns Location/ProfileName.
    {
        alpacahttp::Router clock_router;
        char path_template[] = "/tmp/alpacahttp_test_routing_clock_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        ::unlink(config_path.c_str());  // the router creates it on first persist
        clock_router.set_config_path(config_path);

        auto desc = [&]() {
            const auto resp = route_request(clock_router, "GET", "/management/v1/description");
            const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            return json["Value"];
        };
        auto v = desc();
        EXPECT(v.contains("ClockSynchronized") && v["ClockSynchronized"].is_boolean());
        EXPECT(v.contains("ClockSource") && v["ClockSource"].is_string());
        const std::string source = v["ClockSource"].get<std::string>();
        EXPECT(source == "ntp" || source == "rtc" || source == "none");  // never "client" before a UTCDate write
        EXPECT(v["ClockSynchronized"].get<bool>() == (source == "ntp"));
        EXPECT(v.value("SyncSystemClockFromClients", false) == true);
        EXPECT(clock_router.sync_system_clock_from_clients());
        // open-astro#354: the host zone rides along as an IANA name or "".
        // What it resolves to depends on the build host, so pin the payload
        // to the resolver's own answer for this host (a stubbed-out
        // desc["TimeZone"] = "" would fail on any host with a zone) and its
        // shape; the resolver's own table is the block below.
        EXPECT(v.contains("TimeZone") && v["TimeZone"].is_string());
        {
            const std::string tz = v["TimeZone"].get<std::string>();
            EXPECT(tz == alpacahttp::util::host_time_zone());
            EXPECT(tz.empty() || alpacahttp::util::looks_like_iana_zone(tz));
        }

        // Boolean and string forms are both accepted; the value persists to the config file.
        auto put = route_request(clock_router, "PUT", "/management/v1/description",
                                 R"({"SyncSystemClockFromClients": false})");
        auto put_json = nlohmann::json::parse(put.body(), nullptr, false);
        EXPECT(!put_json.is_discarded() && put_json.value("ErrorNumber", -1) == 0);
        EXPECT(!clock_router.sync_system_clock_from_clients());
        EXPECT(desc().value("SyncSystemClockFromClients", true) == false);
        {
            std::ifstream in(config_path);
            std::stringstream buf;
            buf << in.rdbuf();
            EXPECT(buf.str().find("sync_system_clock_from_clients: \"false\"") != std::string::npos);
        }
        put = route_request(clock_router, "PUT", "/management/v1/description",
                            R"({"syncSystemClockFromClients": "true"})");
        put_json = nlohmann::json::parse(put.body(), nullptr, false);
        EXPECT(!put_json.is_discarded() && put_json.value("ErrorNumber", -1) == 0);
        EXPECT(clock_router.sync_system_clock_from_clients());
        // A non-bool value is rejected and leaves the setting alone.
        put = route_request(clock_router, "PUT", "/management/v1/description", R"({"SyncSystemClockFromClients": 3})");
        put_json = nlohmann::json::parse(put.body(), nullptr, false);
        EXPECT(!put_json.is_discarded() && put_json.value("ErrorNumber", 0) != 0);
        EXPECT(clock_router.sync_system_clock_from_clients());
        ::unlink(config_path.c_str());
    }

    // Issue #358: a connect failure carries the driver's reason, not a constant.
    {
        alpacahttp::Router router;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto refusing = std::make_shared<RefusingConnectStubDriver>(9650);
        EXPECT(registry.register_device(refusing));

        // The ASCOM path. Before this, the driver's explanation reached the
        // server log and stopped there: the client was told "Connection
        // failed" and nothing else, so every "why won't it connect" question
        // started with asking the operator for the log.
        const auto response = route_request(router, "PUT", "/api/v1/covercalibrator/9650/connected", "Connected=true");
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded());
        // Issue #776: a DriverException. ASCOM Connected says "Do not use a
        // NotConnectedException here": the device refused, it was not asked
        // to work while disconnected.
        EXPECT(json.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::DriverException));
        EXPECT(json.value("ErrorMessage", "") == std::string(RefusingConnectStubDriver::kReason));

        // The Platform 7 path has no slot for this: PUT /connect returns
        // success immediately by design and completion is observed through
        // Connecting, so a failed task leaves no response to carry an error.
        // The reason surfaces on the management side instead, where the web UI
        // shows it -- the only place an operator on that path can see it.
        const auto connect_response = route_request(router, "PUT", "/api/v1/covercalibrator/9650/connect", "");
        const auto connect_json = nlohmann::json::parse(connect_response.body(), nullptr, false);
        EXPECT(!connect_json.is_discarded() && connect_json.value("ErrorNumber", -1) == 0);
        for (int i = 0; i < 100 && refusing->get_connecting(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        EXPECT(!refusing->get_connecting());
        EXPECT(!refusing->get_connected());

        // Issue #776: the completion property reports the failure. GET
        // Connecting raises the driver's reason as a DriverException, on every
        // read, until the client's next Connect or Disconnect, and for 30 s at
        // most (#3619).
        const auto connecting_reply = [&router]() {
            return nlohmann::json::parse(route_request(router, "GET", "/api/v1/covercalibrator/9650/connecting").body(),
                                         nullptr, false);
        };
        for (int read = 0; read < 2; ++read) {
            const auto failed = connecting_reply();
            EXPECT(!failed.is_discarded());
            EXPECT(failed.value("ErrorNumber", 0) == static_cast<int>(alpacacore::AlpacaError::DriverException));
            EXPECT(failed.value("ErrorMessage", "") == std::string(RefusingConnectStubDriver::kReason));
        }

        const auto listed = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/configureddevices").body(), nullptr, false);
        EXPECT(!listed.is_discarded() && listed.contains("Value"));
        bool found_reason = false;
        for (const auto& entry : listed["Value"]) {
            if (entry.value("DeviceType", "") == "CoverCalibrator" && entry.value("DeviceNumber", -1) == 9650) {
                found_reason = entry.value("LastConnectError", "") == std::string(RefusingConnectStubDriver::kReason);
            }
        }
        EXPECT(found_reason);

        // Disconnect resets the Connecting error; LastConnectError stays.
        EXPECT(nlohmann::json::parse(route_request(router, "PUT", "/api/v1/covercalibrator/9650/disconnect", "").body(),
                                     nullptr, false)
                   .value("ErrorNumber", -1) == 0);
        for (int i = 0; i < 100 && refusing->get_connecting(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        {
            const auto cleared = connecting_reply();
            EXPECT(!cleared.is_discarded() && cleared.value("ErrorNumber", -1) == 0);
            EXPECT(cleared.contains("Value") && cleared["Value"] == false);
        }
        EXPECT(refusing->get_last_connect_error() == std::string(RefusingConnectStubDriver::kReason));

        registry.unregister_device(alpacacore::DeviceType::CoverCalibrator, 9650);
    }
}
