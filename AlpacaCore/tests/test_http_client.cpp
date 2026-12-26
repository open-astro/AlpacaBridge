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

// util::HttpClient (decision 0023, issue #1753): the libcurl implementation against a loopback HTTP server, and the
// test-only LockedHttpClient decorator. These hold the decision 0007 bounds of an outbound client in one place: the
// response body cap, http and https only on the request and on every redirect, and the per-call timeout.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "fake_http_client.h"
#include "locked_http_client.h"
#include "loopback_http_server.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::test::LoopbackHttpServer;
using alpacacore::util::HttpResponse;
using alpacacore::util::kHttpMaxResponseBytes;

constexpr std::chrono::milliseconds kTimeout{3000};

std::shared_ptr<alpacacore::util::HttpClient> client() {
    return alpacacore::util::make_curl_http_client("AlpacaBridge-test/1.0");
}

// The error a call throws; DriverException is the only one the seam may throw.
template <typename Fn>
std::string driver_error_of(Fn&& fn) {
    try {
        fn();
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::DriverException);
        return e.what();
    }
    FAIL("the request must throw DriverException");
    return "";
}

// A 127.0.0.1 TCP port that is bound but not listening, so a connect to it is refused at once (RST). The socket is
// held until destruction, so no other process can take the port meanwhile.
class ClosedLoopbackPort {
public:
    ClosedLoopbackPort() {
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        REQUIRE(fd_ >= 0);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        REQUIRE(::bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
        socklen_t length = sizeof(address);
        REQUIRE(::getsockname(fd_, reinterpret_cast<sockaddr*>(&address), &length) == 0);
        port_ = ntohs(address.sin_port);
    }
    ~ClosedLoopbackPort() { ::close(fd_); }
    ClosedLoopbackPort(const ClosedLoopbackPort&) = delete;
    ClosedLoopbackPort& operator=(const ClosedLoopbackPort&) = delete;

    std::string url() const { return "http://127.0.0.1:" + std::to_string(port_) + "/"; }

private:
    int fd_ = -1;
    int port_ = 0;
};

// What a call threw: refused (HttpConnectRefused), another failure (AlpacaException) or nothing.
enum class Failure { None, Refused, Other };

template <typename Fn>
Failure failure_of(Fn&& fn) {
    try {
        fn();
    } catch (const alpacacore::util::HttpConnectRefused& e) {
        CHECK(e.error_code() == AlpacaError::DriverException);
        return Failure::Refused;
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::DriverException);
        return Failure::Other;
    }
    return Failure::None;
}

}  // namespace

TEST_CASE("HttpClient - a refused connection is HttpConnectRefused, a stall is not", "[util][http-client]") {
    ClosedLoopbackPort closed;
    CHECK(failure_of([&] { (void)client()->get(closed.url(), kTimeout); }) == Failure::Refused);
    CHECK(failure_of([&] { (void)client()->put_form(closed.url(), "A=1", kTimeout); }) == Failure::Refused);

    LoopbackHttpServer stalled;
    stalled.set_mode(LoopbackHttpServer::Mode::Stall);
    CHECK(failure_of([&] { (void)client()->get(stalled.url(), std::chrono::milliseconds(200)); }) == Failure::Other);
    LoopbackHttpServer dropped;
    dropped.set_mode(LoopbackHttpServer::Mode::DropAfterAccept);
    CHECK(failure_of([&] { (void)client()->get(dropped.url(), kTimeout); }) == Failure::Other);
}

// #3922: a caller must know whether its command can have arrived. The broadcast address has no TCP route.
TEST_CASE("HttpClient - a request that did not go out is HttpNotSent, one that got no reply is not",
          "[util][http-client]") {
    using alpacacore::util::HttpNotSent;
    CHECK_THROWS_AS(client()->put_form("http://255.255.255.255/", "A=1", kTimeout), HttpNotSent);
    alpacacore::util::set_curl_alloc_fault_for_testing(alpacacore::util::CurlAllocFault::Handle);
    CHECK_THROWS_AS(client()->put_form("http://127.0.0.1/", "A=1", kTimeout), HttpNotSent);
    LoopbackHttpServer dropped;
    dropped.set_mode(LoopbackHttpServer::Mode::DropAfterAccept);
    try {
        (void)client()->put_form(dropped.url(), "A=1", kTimeout);
        FAIL("the dropped connection gave a reply");
    } catch (const AlpacaException& e) {
        CHECK(dynamic_cast<const HttpNotSent*>(&e) == nullptr);
    }
}

TEST_CASE("HttpClient - GET returns the status and the body", "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_body("{\"ok\":true}");
    const HttpResponse response = client()->get(server.url("/current"), kTimeout);
    CHECK(response.status == 200);
    CHECK(response.body == "{\"ok\":true}");
    CHECK(server.last_request().rfind("GET /current HTTP/1.1\r\n", 0) == 0);
    CHECK(server.last_request().find("User-Agent: AlpacaBridge-test/1.0\r\n") != std::string::npos);
}

TEST_CASE("HttpClient - PUT sends the form body with the form content type", "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_body("{\"ErrorNumber\":0}");
    const std::string form = "Connected=True&ClientID=7&ClientTransactionID=12";
    const HttpResponse response = client()->put_form(server.url("/api/v1/camera/0/connected"), form, kTimeout);
    CHECK(response.status == 200);
    CHECK(response.body == "{\"ErrorNumber\":0}");
    const std::string request = server.last_request();
    CHECK(request.rfind("PUT /api/v1/camera/0/connected HTTP/1.1\r\n", 0) == 0);
    CHECK(request.find("Content-Type: application/x-www-form-urlencoded\r\n") != std::string::npos);
    CHECK(request.find("Content-Length: " + std::to_string(form.size()) + "\r\n") != std::string::npos);
    CHECK(request.substr(request.size() - form.size()) == form);
}

TEST_CASE("HttpClient - an HTTP error status is returned, not thrown", "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_mode(LoopbackHttpServer::Mode::ServerError);
    CHECK(client()->get(server.url(), kTimeout).status == 500);
    CHECK(client()->put_form(server.url(), "a=1", kTimeout).status == 500);
}

TEST_CASE("HttpClient - a body at the 1 MiB cap is read and one past it is refused", "[util][http-client]") {
    for (const bool declare_length : {true, false}) {
        CAPTURE(declare_length);
        LoopbackHttpServer server;
        server.set_declare_length(declare_length);
        server.set_body(std::string(kHttpMaxResponseBytes, 'x'));
        CHECK(client()->get(server.url(), kTimeout).body.size() == kHttpMaxResponseBytes);
        server.set_body(std::string(kHttpMaxResponseBytes + 1, 'x'));
        (void)driver_error_of([&] { (void)client()->get(server.url(), kTimeout); });
        (void)driver_error_of([&] { (void)client()->put_form(server.url(), "a=1", kTimeout); });
    }
}

// get_with() (the remotealpaca camera's ImageBytes download, issue #2703): its Accept header goes out, its own body cap
// replaces the 1 MiB one in both directions, and the reply's Content-Type comes back.
TEST_CASE("HttpClient - get_with sends its Accept header, takes its own body cap and returns the Content-Type",
          "[util][http-client]") {
    using alpacacore::util::HttpGetOptions;
    for (const bool declare_length : {true, false}) {
        CAPTURE(declare_length);
        LoopbackHttpServer server;
        server.set_declare_length(declare_length);
        server.set_content_type("application/imagebytes");
        const std::size_t large = kHttpMaxResponseBytes * 3;
        server.set_body(std::string(large, 'x'));
        const HttpResponse response =
            client()->get_with(server.url(), kTimeout, HttpGetOptions{"application/imagebytes", large});
        CHECK(response.status == 200);
        CHECK(response.body.size() == large);
        CHECK(response.content_type == "application/imagebytes");
        CHECK(server.last_request().find("Accept: application/imagebytes\r\n") != std::string::npos);
        // One byte past its cap is refused, and a smaller cap than the default holds too.
        (void)driver_error_of([&] { (void)client()->get_with(server.url(), kTimeout, HttpGetOptions{"", large - 1}); });
        server.set_body(std::string(100, 'x'));
        (void)driver_error_of([&] { (void)client()->get_with(server.url(), kTimeout, HttpGetOptions{"", 99}); });
        // get() keeps the default cap and sends no Accept of its own choosing.
        server.set_body(std::string(kHttpMaxResponseBytes + 1, 'x'));
        (void)driver_error_of([&] { (void)client()->get(server.url(), kTimeout); });
        server.set_body("{}");
        CHECK(client()->get(server.url(), kTimeout).content_type == "application/imagebytes");
        CHECK(server.last_request().find("Accept: application/imagebytes") == std::string::npos);
    }
}

TEST_CASE("HttpClient - a redirect to http is followed", "[util][http-client]") {
    LoopbackHttpServer target;
    target.set_body("moved here");
    LoopbackHttpServer server;
    server.set_status_line("302 Found");
    server.set_extra_headers("Location: " + target.url("/new") + "\r\n");
    const HttpResponse response = client()->get(server.url(), kTimeout);
    CHECK(response.status == 200);
    CHECK(response.body == "moved here");
    CHECK(target.requests() == 1);
}

TEST_CASE("HttpClient - a redirect to a scheme other than http and https is refused, not followed",
          "[util][http-client]") {
    // The target listens, so a client that followed the ftp redirect would connect to it.
    LoopbackHttpServer target;
    LoopbackHttpServer server;
    server.set_status_line("302 Found");
    server.set_extra_headers("Location: ftp://127.0.0.1:" + std::to_string(target.port()) + "/feed\r\n");
    (void)driver_error_of([&] { (void)client()->get(server.url(), kTimeout); });
    CHECK(server.requests() == 1);
    CHECK(target.requests() == 0);
}

TEST_CASE("HttpClient - a request URL with a scheme other than http and https is refused", "[util][http-client]") {
    LoopbackHttpServer target;
    const std::string text = driver_error_of(
        [&] { (void)client()->get("ftp://127.0.0.1:" + std::to_string(target.port()) + "/", kTimeout); });
    CHECK(text.rfind("HTTP request failed: ", 0) == 0);
    CHECK(target.requests() == 0);
    (void)driver_error_of([&] { (void)client()->get("file:///etc/hostname", kTimeout); });
}

TEST_CASE("HttpClient - a stalled server ends at the call timeout", "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_mode(LoopbackHttpServer::Mode::Stall);
    const auto t0 = std::chrono::steady_clock::now();
    (void)driver_error_of([&] { (void)client()->get(server.url(), std::chrono::milliseconds(300)); });
    const auto elapsed = std::chrono::steady_clock::now() - t0;
    // It waited for the timeout (not a quicker failure) and no longer.
    CHECK(elapsed >= std::chrono::milliseconds(250));
    CHECK(elapsed < std::chrono::seconds(3));
}

TEST_CASE("HttpClient - a PUT is not redirected: its 3xx comes back and the target gets nothing",
          "[util][http-client]") {
    LoopbackHttpServer target;
    LoopbackHttpServer server;
    server.set_status_line("307 Temporary Redirect");
    server.set_extra_headers("Location: " + target.url("/new") + "\r\n");
    const HttpResponse response = client()->put_form(server.url(), "Brightness=5", kTimeout);
    CHECK(response.status == 307);
    CHECK(server.requests() == 1);
    CHECK(target.requests() == 0);
}

TEST_CASE("LockedHttpClient over FakeHttpClient - requests forward one at a time", "[util][http-client]") {
    alpacacore::test::FakeHttpClient fake{[] { return std::string("body"); }};
    fake.set_delay(std::chrono::milliseconds(20));
    alpacacore::test::LockedHttpClient locked(fake.client());
    // The workers only record their answers: Catch2 assertions are not thread-safe, so the CHECKs run after the
    // join.
    std::atomic<int> good_bodies{0};
    std::vector<std::thread> threads;
    for (int i = 0; i < 4; ++i) {
        threads.emplace_back([&locked, &good_bodies, i] {
            const auto r =
                (i % 2 == 0) ? locked.get("http://x/", kTimeout) : locked.put_form("http://x/", "a=1", kTimeout);
            if (r.body == "body") ++good_bodies;
        });
    }
    for (auto& t : threads) {
        t.join();
    }
    CHECK(good_bodies.load() == 4);
    CHECK(fake.calls() == 4);
    CHECK(fake.max_in_flight() == 1);
    const auto requests = fake.requests();
    REQUIRE(requests.size() == 4);
    int puts = 0;
    for (const auto& r : requests) {
        if (r.method == "PUT") {
            ++puts;
            CHECK(r.form_body == "a=1");
        }
    }
    CHECK(puts == 2);
}

// open-astro#2896
TEST_CASE("HttpClient - a zero body cap refuses any body in the write callback", "[util][http-client]") {
    // libcurl reads a MAXFILESIZE of 0 as no limit, so only the write callback's own cap check refuses it.
    LoopbackHttpServer server;
    server.set_body("x");
    const std::string error = driver_error_of(
        [&] { (void)client()->get_with(server.url(), kTimeout, alpacacore::util::HttpGetOptions{"", 0}); });
    CHECK(error.find("Failed writing") != std::string::npos);
}

TEST_CASE("HttpClient - a declared length the body string cannot hold fails the request, not the process",
          "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_declare_length(false);
    server.set_extra_headers("Content-Length: 9223372036854775807\r\n");  // past std::string::max_size()
    server.set_body("abc");
    const auto cap = static_cast<std::size_t>(std::numeric_limits<std::int64_t>::max());
    const std::string error = driver_error_of(
        [&] { (void)client()->get_with(server.url(), kTimeout, alpacacore::util::HttpGetOptions{"", cap}); });
    CHECK(error.find("Failed writing") != std::string::npos);  // the reserve threw length_error: a short count
}

TEST_CASE("HttpClient - a handle or header that cannot be allocated is a DriverException", "[util][http-client]") {
    using alpacacore::util::CurlAllocFault;
    LoopbackHttpServer server;
    server.set_body("{}");
    alpacacore::util::set_curl_alloc_fault_for_testing(CurlAllocFault::Handle);
    CHECK(driver_error_of([&] {
              (void)client()->get(server.url(), kTimeout);
          }).find("Unable to initialize HTTP client") != std::string::npos);
    alpacacore::util::set_curl_alloc_fault_for_testing(CurlAllocFault::Headers);
    CHECK(driver_error_of([&] {
              (void)client()->get_with(server.url(), kTimeout, alpacacore::util::HttpGetOptions{"text/plain"});
          }).find("Unable to build the HTTP request headers") != std::string::npos);
    // open-astro#3761: a reply header that cannot be copied ends the call; no exception leaves the C callback.
    alpacacore::util::set_curl_alloc_fault_for_testing(CurlAllocFault::ReplyHeader);
    (void)driver_error_of([&] { (void)client()->get(server.url(), kTimeout); });
    CHECK(client()->get(server.url(), kTimeout).body == "{}");  // one-shot: the next request is unaffected
}

namespace {

using alpacacore::util::HttpAbort;
using alpacacore::util::HttpAborted;
using alpacacore::util::HttpGetOptions;

constexpr const char* kEtag = "\"v1-3507646\"";
constexpr const char* kLastModified = "Wed, 16 Dec 2026 19:32:00 GMT";

// Whether a call threw HttpAborted (true) or ended another way (false: an answer or another failure).
template <typename Fn>
bool aborted_by(Fn&& fn) {
    try {
        fn();
    } catch (const HttpAborted& e) {
        CHECK(e.error_code() == AlpacaError::DriverException);
        return true;
    } catch (const AlpacaException&) {
        return false;
    }
    return false;
}

}  // namespace

// open-astro#3761
TEST_CASE("HttpClient - a conditional GET is answered 304 with no body, and the validators round-trip",
          "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_extra_headers(std::string("ETag: ") + kEtag + "\r\nLast-Modified: " + kLastModified + "\r\n");
    const std::string frame(4096, 'j');
    server.set_responder([&frame](const std::string& request) -> std::pair<std::string, std::string> {
        const bool same_etag = request.find(std::string("If-None-Match: ") + kEtag + "\r\n") != std::string::npos;
        const bool same_time =
            request.find(std::string("If-Modified-Since: ") + kLastModified + "\r\n") != std::string::npos;
        if (same_etag && same_time) return {"304 Not Modified", ""};
        return {"200 OK", frame};
    });

    const HttpResponse first = client()->get_with(server.url("/image.jpg"), kTimeout, HttpGetOptions{});
    CHECK(first.status == 200);
    CHECK(first.body == frame);
    CHECK(first.etag == kEtag);
    CHECK(first.last_modified == kLastModified);
    // An unconditional request sends neither header.
    CHECK(server.last_request().find("If-None-Match") == std::string::npos);
    CHECK(server.last_request().find("If-Modified-Since") == std::string::npos);

    HttpGetOptions conditional;
    conditional.if_none_match = first.etag;
    conditional.if_modified_since = first.last_modified;
    const HttpResponse second = client()->get_with(server.url("/image.jpg"), kTimeout, conditional);
    CHECK(second.status == 304);
    CHECK(second.body.empty());
    CHECK(second.etag == kEtag);
    CHECK(server.requests() == 2);
}

// open-astro#3761
TEST_CASE("HttpClient - the validators are the final reply's, not a redirect's, in any header case",
          "[util][http-client]") {
    LoopbackHttpServer target;
    target.set_extra_headers("etag: W/\"new\"\r\n");  // lower case, weak; no Last-Modified
    target.set_body("moved here");
    LoopbackHttpServer server;
    server.set_status_line("302 Found");
    server.set_extra_headers("ETag: \"old\"\r\nLast-Modified: " + std::string(kLastModified) +
                             "\r\nLocation: " + target.url("/new") + "\r\n");
    const HttpResponse response = client()->get_with(server.url(), kTimeout, HttpGetOptions{});
    CHECK(response.status == 200);
    CHECK(response.etag == "W/\"new\"");
    CHECK(response.last_modified.empty());
}

// open-astro#3761
TEST_CASE("HttpClient - a validator with a control byte or over the length cap is refused before anything is sent",
          "[util][http-client]") {
    LoopbackHttpServer server;
    const std::vector<std::string> bad = {"\"v1\"\r\nX-Injected: 1", std::string("\"v1\0\"", 5), "\"v1\"\n",
                                          std::string(alpacacore::util::kHttpMaxValidatorBytes + 1, 'a')};
    for (const std::string& value : bad) {
        HttpGetOptions etag;
        etag.if_none_match = value;
        (void)driver_error_of([&] { (void)client()->get_with(server.url(), kTimeout, etag); });
        HttpGetOptions modified;
        modified.if_modified_since = value;
        (void)driver_error_of([&] { (void)client()->head(server.url(), kTimeout, modified); });
    }
    CHECK(server.requests() == 0);
    // The longest allowed value is sent.
    HttpGetOptions longest;
    longest.if_none_match = std::string(alpacacore::util::kHttpMaxValidatorBytes, 'a');
    CHECK(client()->get_with(server.url(), kTimeout, longest).status == 200);
    CHECK(server.last_request().find("If-None-Match: " + longest.if_none_match + "\r\n") != std::string::npos);
}

// open-astro#3761
TEST_CASE("HttpClient - HEAD sends HEAD, reads no body and is not held to the body cap", "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_extra_headers(std::string("ETag: ") + kEtag + "\r\n");
    server.set_content_type("image/jpeg");
    server.set_body(std::string(kHttpMaxResponseBytes + 1, 'j'));  // declared: a GET would be refused at the cap
    const HttpResponse response = client()->head(server.url("/image.jpg"), kTimeout, HttpGetOptions{});
    CHECK(response.status == 200);
    CHECK(response.body.empty());
    CHECK(response.content_type == "image/jpeg");
    CHECK(response.etag == kEtag);
    CHECK(server.last_request().rfind("HEAD /image.jpg HTTP/1.1\r\n", 0) == 0);
    // A missing resource is a status, as for GET.
    server.set_status_line("404 Not Found");
    CHECK(client()->head(server.url("/gone.jpg"), kTimeout, HttpGetOptions{}).status == 404);
}

// open-astro#3761
TEST_CASE("HttpClient - an abort ends a call waiting on a stalled body or a silent server promptly",
          "[util][http-client]") {
    for (const auto mode : {LoopbackHttpServer::Mode::SlowBody, LoopbackHttpServer::Mode::Stall}) {
        LoopbackHttpServer server;
        server.set_mode(mode);
        server.set_body(std::string(64 * 1024, 'j'));
        HttpAbort abort;
        HttpGetOptions options;
        options.abort = &abort;
        std::atomic<std::int64_t> aborted_at{0};
        // Aborts once the server has the connection, so the call is in flight. Only atomics cross the threads.
        std::thread aborter([&server, &abort, &aborted_at] {
            const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            while (server.requests() == 0 && std::chrono::steady_clock::now() < give_up) {
                std::this_thread::yield();
            }
            aborted_at.store(std::chrono::steady_clock::now().time_since_epoch().count());
            abort.abort();
        });
        const bool aborted =
            aborted_by([&] { (void)client()->get_with(server.url(), std::chrono::seconds(30), options); });
        const auto returned = std::chrono::steady_clock::now();
        aborter.join();
        CHECK(aborted);
        CHECK(server.requests() == 1);
        const auto took =
            returned - std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(aborted_at.load()));
        // libcurl looks at the abort about once a second while it waits; the 30 s timeout never comes into it.
        CHECK(took < std::chrono::seconds(3));
    }
}

// open-astro#3761
TEST_CASE("HttpClient - a call whose abort is already set throws without connecting", "[util][http-client]") {
    LoopbackHttpServer server;
    HttpAbort abort;
    abort.abort();
    HttpGetOptions options;
    options.abort = &abort;
    CHECK(aborted_by([&] { (void)client()->get_with(server.url(), kTimeout, options); }));
    CHECK(aborted_by([&] { (void)client()->head(server.url(), kTimeout, options); }));
    CHECK(server.requests() == 0);
    // Cleared, the same abort lets the call through; an abort no one sets changes nothing.
    abort.reset();
    server.set_body("{}");
    CHECK(client()->get_with(server.url(), kTimeout, options).body == "{}");
}

// open-astro#3917
TEST_CASE("HttpClient - an abort with a condition of the caller ends calls while it holds", "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_body("{}");
    std::atomic<bool> ended{true};
    HttpAbort abort([&ended] { return ended.load(); });
    HttpGetOptions options;
    options.abort = &abort;
    CHECK(aborted_by([&] { (void)client()->get_with(server.url(), kTimeout, options); }));
    abort.reset();  // clears abort() only
    CHECK(abort.aborted());
    CHECK(server.requests() == 0);
    ended.store(false);
    CHECK(client()->get_with(server.url(), kTimeout, options).body == "{}");
    abort.abort();
    CHECK(abort.aborted());
}

// open-astro#3761
TEST_CASE("FakeHttpClient - head and the conditional headers are recorded, and an aborted call throws HttpAborted",
          "[util][http-client]") {
    alpacacore::test::FakeHttpClient fake{[] { return std::string("body"); }};
    HttpGetOptions options;
    options.if_none_match = kEtag;
    options.if_modified_since = kLastModified;
    (void)fake.head("http://x/image.jpg", kTimeout, options);
    (void)fake.get_with("http://x/image.jpg", kTimeout, options);
    const auto requests = fake.requests();
    REQUIRE(requests.size() == 2);
    CHECK(requests[0].method == "HEAD");
    CHECK(requests[1].method == "GET");
    for (const auto& r : requests) {
        CHECK(r.if_none_match == kEtag);
        CHECK(r.if_modified_since == kLastModified);
    }
    HttpAbort abort;
    abort.abort();
    options.abort = &abort;
    CHECK(aborted_by([&] { (void)fake.get_with("http://x/", kTimeout, options); }));
    alpacacore::test::LockedHttpClient locked(fake.client());
    CHECK(aborted_by([&] { (void)locked.head("http://x/", kTimeout, options); }));
}
