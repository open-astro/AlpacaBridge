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

// util::HttpClient and the name lookup (issue #3918): a resolver that never answers must not hold a call past its
// timeout or its abort. This is its own executable because it defines getaddrinfo(), which libcurl's calls then reach.
// Every name here is answered in this process: no DNS query leaves the host.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <dlfcn.h>
#include <netdb.h>
#include <sys/socket.h>

#include <chrono>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include "catch2_compat.h"
#include "loopback_http_server.h"

namespace {

using alpacacore::test::LoopbackHttpServer;
using GetAddrInfo = int (*)(const char*, const char*, const addrinfo*, addrinfo**);

constexpr std::string_view kSilentName = "silent.test";   // no answer until the case lets the lookup go
constexpr std::string_view kTwoAddressName = "two.test";  // ::1, where nothing listens, then 127.0.0.1
constexpr std::string_view kUnknownName = "unknown.test";  // no such host

// The lookups of kSilentName.
class SilentResolver {
public:
    int hold() {
        std::unique_lock<std::mutex> lock(mutex_);
        ++running_;
        cv_.notify_all();
        cv_.wait_for(lock, std::chrono::seconds(20), [this] { return released_; });
        --running_;
        cv_.notify_all();
        return EAI_AGAIN;
    }
    bool wait_running() {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, std::chrono::seconds(10), [this] { return running_ > 0; });
    }
    // Lets every lookup go and waits for them, so none runs into the next case or the process's exit.
    void release() {
        std::unique_lock<std::mutex> lock(mutex_);
        released_ = true;
        cv_.notify_all();
        cv_.wait(lock, [this] { return running_ == 0; });
        released_ = false;
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    int running_ = 0;
    bool released_ = false;
};

SilentResolver& silent_resolver() {
    static auto* resolver = new SilentResolver();  // never destroyed: a lookup's thread may outlive main()
    return *resolver;
}

struct ReleaseLookups {
    ~ReleaseLookups() { silent_resolver().release(); }
};

int real_getaddrinfo(const char* node, const char* service, const addrinfo* hints, addrinfo** result) {
    static const auto real = reinterpret_cast<GetAddrInfo>(::dlsym(RTLD_NEXT, "getaddrinfo"));
    return real(node, service, hints, result);
}

int two_addresses(const char* service, const addrinfo* hints, addrinfo** result) {
    addrinfo wanted = hints != nullptr ? *hints : addrinfo{};
    wanted.ai_family = AF_INET6;
    if (const int error = real_getaddrinfo("::1", service, &wanted, result); error != 0) return error;
    addrinfo* last = *result;
    while (last->ai_next != nullptr) last = last->ai_next;
    wanted.ai_family = AF_INET;
    return real_getaddrinfo("127.0.0.1", service, &wanted, &last->ai_next);
}

std::shared_ptr<alpacacore::util::HttpClient> client() {
    return alpacacore::util::make_curl_http_client("AlpacaBridge-test/1.0");
}

const std::string kSilentUrl = "http://" + std::string(kSilentName) + "/";

// Far above the bound each case sets and far below the 20 s a silent lookup lasts.
constexpr std::chrono::seconds kInTime{5};

std::chrono::steady_clock::duration since(std::chrono::steady_clock::time_point start) {
    return std::chrono::steady_clock::now() - start;
}

}  // namespace

// Replaces libc's for the whole executable, libcurl included.
extern "C" int getaddrinfo(const char* node, const char* service, const addrinfo* hints, addrinfo** result) {
    if (node != nullptr && node == kSilentName) return silent_resolver().hold();
    if (node != nullptr && node == kUnknownName) return EAI_NONAME;
    if (node != nullptr && node == kTwoAddressName) return two_addresses(service, hints, result);
    return real_getaddrinfo(node, service, hints, result);
}

TEST_CASE("HttpClient - a call whose name lookup gets no answer ends at its timeout", "[util][http-client]") {
    const ReleaseLookups release;
    auto start = std::chrono::steady_clock::now();
    CHECK_THROWS_AS(client()->get(kSilentUrl, std::chrono::milliseconds(300)), alpacacore::AlpacaException);
    CHECK(since(start) < kInTime);
    start = std::chrono::steady_clock::now();
    CHECK_THROWS_AS(client()->put_form(kSilentUrl, "A=1", std::chrono::milliseconds(300)), alpacacore::AlpacaException);
    CHECK(since(start) < kInTime);
}

TEST_CASE("HttpClient - a redirect to a name whose lookup gets no answer ends at the call's timeout",
          "[util][http-client]") {
    const ReleaseLookups release;
    LoopbackHttpServer server;
    server.set_status_line("302 Found");
    server.set_extra_headers("Location: " + kSilentUrl + "\r\n");
    const auto start = std::chrono::steady_clock::now();
    CHECK_THROWS_AS(client()->get(server.url(), std::chrono::milliseconds(500)), alpacacore::AlpacaException);
    CHECK(since(start) < kInTime);
}

TEST_CASE("HttpClient - an abort ends a call whose name lookup gets no answer", "[util][http-client]") {
    const ReleaseLookups release;
    alpacacore::util::HttpAbort abort;
    alpacacore::util::HttpGetOptions options;
    options.abort = &abort;
    std::chrono::steady_clock::time_point asked;
    std::thread aborter([&] {
        CHECK(silent_resolver().wait_running());
        asked = std::chrono::steady_clock::now();
        abort.abort();
    });
    CHECK_THROWS_AS(client()->get_with(kSilentUrl, std::chrono::seconds(15), options), alpacacore::util::HttpAborted);
    const auto ended = std::chrono::steady_clock::now();
    aborter.join();
    CHECK(ended - asked < kInTime);
}

TEST_CASE("HttpClient - a name with an IPv6 and an IPv4 address reaches the one that answers", "[util][http-client]") {
    LoopbackHttpServer server;
    server.set_body("here");
    std::string url = server.url("/");
    url.replace(url.find("127.0.0.1"), std::strlen("127.0.0.1"), kTwoAddressName);
    CHECK(client()->get(url, std::chrono::seconds(5)).body == "here");
}

// #3922: with no address there is no server the command can have reached.
TEST_CASE("HttpClient - a name with no address is HttpNotSent", "[util][http-client]") {
    CHECK_THROWS_AS(client()->put_form("http://" + std::string(kUnknownName) + "/", "A=1", std::chrono::seconds(5)),
                    alpacacore::util::HttpNotSent);
}
