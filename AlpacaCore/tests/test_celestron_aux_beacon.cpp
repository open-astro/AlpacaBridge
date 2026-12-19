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

// The SkyPortal adapter beacon listener against loopback senders. Senders broadcast to 127.255.255.255 (the
// loopback broadcast route), so every socket bound to the port gets a copy, as on the adapter's subnet, and nothing
// leaves the host. Each case takes a free port of its own, so parallel test processes never hear each other. The
// window is wire timing (decision 0005 rule 6, steady_clock), so the cases wait real, bounded time.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/celestron/celestron_aux_beacon.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::require_alpaca_error;
using alpacacore::vendor::celestron::AuxBeacon;
using alpacacore::vendor::celestron::listen_for_aux_beacons;
using std::chrono::milliseconds;

// The payload the Gen4 adapter sent on 2026-11-20, byte for byte.
const std::string kCapturedBeacon =
    R"({ "manufacturer":"Celestron" , "ssid":"Celestron-AFFC" , "ip":"1.2.3.4" , "module":"Telit WE310G4" , "Count":2016 })";

std::string beacon_from(const std::string& ip, const std::string& ssid) {
    return R"({ "manufacturer":"Celestron" , "ssid":")" + ssid + R"(" , "ip":")" + ip +
           R"(" , "module":"Telit WE310G4" , "Count":7 })";
}

class Socket {
public:
    Socket() : fd_(::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)) {}
    ~Socket() {
        if (fd_ >= 0) ::close(fd_);
    }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;
    int fd() const { return fd_; }

private:
    int fd_;
};

bool bind_to(int fd, const char* address, int port) {
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(static_cast<std::uint16_t>(port));
    ::inet_pton(AF_INET, address, &local.sin_addr);
    return ::bind(fd, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) == 0;
}

int bound_port(int fd) {
    sockaddr_in local{};
    socklen_t size = sizeof(local);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&local), &size) != 0) return -1;
    return ntohs(local.sin_port);
}

// A free UDP port, held by `holder` with SO_REUSEADDR (as another beacon listener would hold it). The option is set
// after the bind: with it set before, the kernel can give the same free port to the holder of a parallel test process,
// and each case then hears the other's beacons.
int hold_free_port(Socket& holder) {
    const int on = 1;
    if (!bind_to(holder.fd(), "0.0.0.0", 0)) return -1;
    if (::setsockopt(holder.fd(), SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) != 0) return -1;
    return bound_port(holder.fd());
}

// A free UDP port that stays held, with SO_REUSEADDR, for the case's whole life. A port probed and released could be
// handed by the kernel to any socket bound to port 0 without SO_REUSEADDR (a sender here, or one in a parallel test
// process) before the listener binds it, and the listener's bind then fails with EADDRINUSE.
struct HeldPort {
    Socket holder;
    int port = hold_free_port(holder);
};

// Broadcasts its datagrams from `source` (a 127/8 address) every 50 ms until destroyed, so a datagram lands after
// the listener has bound whatever the scheduling, as the adapter's 2 s beacon does.
class BeaconSender {
public:
    // `quiet_for`: how long the sender waits before its first datagram (an adapter whose next beacon is late).
    BeaconSender(std::string source, int port, std::vector<std::string> datagrams, milliseconds quiet_for = {})
        : source_(std::move(source)), port_(port), datagrams_(std::move(datagrams)), quiet_for_(quiet_for) {
        const int on = 1;
        ::setsockopt(socket_.fd(), SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
        ok_ = bind_to(socket_.fd(), source_.c_str(), 0);
        thread_ = std::thread([this] { run(); });
    }
    ~BeaconSender() {
        stop_.store(true);
        thread_.join();
    }
    BeaconSender(const BeaconSender&) = delete;
    BeaconSender& operator=(const BeaconSender&) = delete;
    bool ok() const { return ok_; }
    int sent() const { return sent_.load(); }

private:
    void run() {
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_port = htons(static_cast<std::uint16_t>(port_));
        ::inet_pton(AF_INET, "127.255.255.255", &to.sin_addr);
        // Real time, in 10 ms steps so a stopping sender is noticed: the quiet spell is wire timing.
        for (const auto loud = std::chrono::steady_clock::now() + quiet_for_;
             !stop_.load() && std::chrono::steady_clock::now() < loud;)
            std::this_thread::sleep_for(milliseconds(10));
        while (!stop_.load()) {
            for (const auto& datagram : datagrams_) {
                if (::sendto(socket_.fd(), datagram.data(), datagram.size(), 0, reinterpret_cast<const sockaddr*>(&to),
                             sizeof(to)) == static_cast<ssize_t>(datagram.size())) {
                    sent_.fetch_add(1);
                }
            }
            // Real time: this paces a loopback sender, it waits for no driver timer.
            std::this_thread::sleep_for(milliseconds(50));
        }
    }

    Socket socket_;
    std::string source_;
    int port_;
    std::vector<std::string> datagrams_;
    milliseconds quiet_for_;
    bool ok_ = false;
    std::atomic<bool> stop_{false};
    std::atomic<int> sent_{0};
    std::thread thread_;
};

std::vector<std::string> ips_of(const std::vector<AuxBeacon>& beacons) {
    std::vector<std::string> ips;
    for (const auto& beacon : beacons) ips.push_back(beacon.ip);
    return ips;
}

namespace logging = alpacacore::logging;

class BeaconLogCapture {
public:
    explicit BeaconLogCapture(std::string_view prefix) {
        logging::set_log_level(logging::LogLevel::Debug);
        logging::set_log_sink([this, prefix](logging::LogLevel, std::string_view component, std::string_view message) {
            if (component != "Celestron" || !message.starts_with(prefix)) return;
            std::lock_guard lock(mutex_);
            lines_.emplace_back(message);
        });
    }
    ~BeaconLogCapture() {
        logging::set_log_sink(previous_sink_);
        logging::set_log_level(previous_level_);
    }
    BeaconLogCapture(const BeaconLogCapture&) = delete;
    BeaconLogCapture& operator=(const BeaconLogCapture&) = delete;

    std::vector<std::string> lines() const {
        std::lock_guard lock(mutex_);
        return lines_;
    }

private:
    mutable std::mutex mutex_;
    std::vector<std::string> lines_;
    logging::LogSink previous_sink_ = logging::get_log_sink();
    logging::LogLevel previous_level_ = logging::get_log_level();
};

}  // namespace

TEST_CASE("Celestron SkyPortal beacon - escapes control bytes and backslashes in the debug log",
          "[celestron][beacon]") {
    BeaconLogCapture capture("SkyPortal beacon from 127.0.0.10:");
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    const std::string payload = R"({"manufacturer":"Celestron",)"
                                "\n\t"
                                R"("ssid":"Celestron-AFFC","path":"a\b"})";
    BeaconSender adapter("127.0.0.10", port, {payload});
    REQUIRE(adapter.ok());

    const auto found = listen_for_aux_beacons(milliseconds(400), port);

    REQUIRE(ips_of(found) == std::vector<std::string>{"127.0.0.10"});
    CHECK(found.front().ssid == "Celestron-AFFC");
    const std::string expected = R"(SkyPortal beacon from 127.0.0.10: {"manufacturer":"Celestron",\x0a\x09)"
                                 R"("ssid":"Celestron-AFFC","path":"a\x5cb"})";
    CHECK(capture.lines() == std::vector<std::string>{expected});
}

TEST_CASE("Celestron SkyPortal beacon - finds one adapter and parses its beacon", "[celestron][beacon]") {
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    BeaconSender adapter("127.0.0.2", port, {kCapturedBeacon});
    REQUIRE(adapter.ok());
    const auto started = std::chrono::steady_clock::now();

    const auto found = listen_for_aux_beacons(milliseconds(400), port);

    // A steady stream of beacons does not stretch the window.
    CHECK(std::chrono::steady_clock::now() - started < milliseconds(900));
    REQUIRE(found.size() == 1);  // heard several times, listed once
    CHECK(found[0].ip == "127.0.0.2");
    CHECK(found[0].ssid == "Celestron-AFFC");
    CHECK(found[0].module == "Telit WE310G4");
    CHECK(adapter.sent() > 1);
}

TEST_CASE("Celestron SkyPortal beacon - the address is the datagram's source, not the payload's ip field",
          "[celestron][beacon]") {
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    BeaconSender adapter("127.0.0.3", port, {beacon_from("10.9.8.7", "Celestron-0001")});
    REQUIRE(adapter.ok());

    const auto found = listen_for_aux_beacons(milliseconds(400), port);

    CHECK(ips_of(found) == std::vector<std::string>{"127.0.0.3"});
}

TEST_CASE("Celestron SkyPortal beacon - an empty window returns nothing within its bound", "[celestron][beacon]") {
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    const auto started = std::chrono::steady_clock::now();

    const auto found = listen_for_aux_beacons(milliseconds(300), port);

    const auto elapsed = std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - started);
    CHECK(found.empty());
    CHECK(elapsed >= milliseconds(300));
    CHECK(elapsed < milliseconds(800));
}

TEST_CASE("Celestron SkyPortal beacon - two adapters are both listed", "[celestron][beacon]") {
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    // Both factory-default adapters claim 1.2.3.4 in their payload; only the source address tells them apart.
    BeaconSender first("127.0.0.4", port, {beacon_from("1.2.3.4", "Celestron-AAAA")});
    BeaconSender second("127.0.0.5", port, {beacon_from("1.2.3.4", "Celestron-BBBB")});
    REQUIRE(first.ok());
    REQUIRE(second.ok());

    const auto found = listen_for_aux_beacons(milliseconds(400), port);

    REQUIRE(found.size() == 2);
    CHECK((ips_of(found) == std::vector<std::string>{"127.0.0.4", "127.0.0.5"} ||
           ips_of(found) == std::vector<std::string>{"127.0.0.5", "127.0.0.4"}));
    for (const auto& beacon : found) {
        CHECK(beacon.ssid == (beacon.ip == "127.0.0.4" ? "Celestron-AAAA" : "Celestron-BBBB"));
    }
}

TEST_CASE("Celestron SkyPortal beacon - garbage datagrams are ignored", "[celestron][beacon]") {
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    BeaconSender noise("127.0.0.6", port,
                       {
                           std::string(),                                           // empty datagram
                           std::string("\x3b\x03\x20\x11\x01\xcb", 6),              // an AUX frame
                           "not json at all",                                       //
                           R"({ "manufacturer":"Sky-Watcher" , "ip":"1.2.3.4" })",  // another vendor
                           R"({ "manufacturer":"Celest)",                           // truncated
                           R"({ "manufacturer" "Celestron" })",                     // no colon
                           R"({ "ssid":"Celestron-AFFC" })",                        // no manufacturer
                           R"({ "vendor":"x", "note":"manufacturer:Celestron" })",  // the word, not the field
                           std::string(2000, 'C'),                                  // oversize
                       });
    REQUIRE(noise.ok());
    BeaconSender adapter("127.0.0.7", port, {kCapturedBeacon});
    REQUIRE(adapter.ok());

    const auto found = listen_for_aux_beacons(milliseconds(400), port);

    CHECK(ips_of(found) == std::vector<std::string>{"127.0.0.7"});
    CHECK(noise.sent() > 9);
}

// Issue #2542: past the 16-adapter cap a new adapter's beacons are skipped, and the summary line counts them as
// ignored instead of dropping them from the tally.
TEST_CASE("Celestron SkyPortal beacon - adapters past the cap of 16 are counted as ignored", "[celestron][beacon]") {
    // The 17th adapter quiet past one 400 ms window stands in for a sender thread a busy host starves (#3218).
    const milliseconds last_quiet_for = GENERATE(milliseconds(0), milliseconds(450));
    INFO("17th adapter quiet for " << last_quiet_for.count() << " ms");
    BeaconLogCapture capture("SkyPortal beacon listen on");
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    std::vector<std::unique_ptr<BeaconSender>> adapters;
    for (int host = 1; host <= 17; ++host) {
        const std::string source = "127.0.1." + std::to_string(host);
        adapters.push_back(std::make_unique<BeaconSender>(
            source, port, std::vector<std::string>{beacon_from("1.2.3.4", "Celestron-0001")},
            host == 17 ? last_quiet_for : milliseconds(0)));
        REQUIRE(adapters.back()->ok());
    }

    // Listen again until the 17th adapter has been heard, not for one fixed window: a sender thread the scheduler
    // starves for a whole window leaves nothing past the cap to count (#3218). Each listen logs one summary.
    std::vector<AuxBeacon> found;
    std::vector<std::string> lines;
    std::size_t listens = 1;
    for (; listens <= 10; ++listens) {
        found = listen_for_aux_beacons(milliseconds(400), port);
        lines = capture.lines();
        REQUIRE(lines.size() == listens);
        if (found.size() == 16 && lines.back().find("16 adapter(s), 0 other") == std::string::npos) break;
    }
    INFO("listens: " << std::min<std::size_t>(listens, 10));

    CHECK(found.size() == 16);
    INFO("summary: " << lines.back());
    CHECK(lines.back().find("16 adapter(s), ") != std::string::npos);
    CHECK(lines.back().find("16 adapter(s), 0 other") == std::string::npos);
}

TEST_CASE("Celestron SkyPortal beacon - another listener on the port is no obstacle", "[celestron][beacon]") {
    Socket other_listener;
    const int port = hold_free_port(other_listener);
    REQUIRE(port > 0);
    BeaconSender adapter("127.0.0.8", port, {kCapturedBeacon});
    REQUIRE(adapter.ok());

    const auto found = listen_for_aux_beacons(milliseconds(400), port);

    CHECK(ips_of(found) == std::vector<std::string>{"127.0.0.8"});
}

TEST_CASE("Celestron SkyPortal beacon - a port held without SO_REUSEADDR is a driver error naming it",
          "[celestron][beacon]") {
    Socket exclusive;
    REQUIRE(bind_to(exclusive.fd(), "0.0.0.0", 0));
    const int port = bound_port(exclusive.fd());
    REQUIRE(port > 0);

    try {
        (void)listen_for_aux_beacons(milliseconds(100), port);
        FAIL("listening on a held port must throw");
    } catch (const alpacacore::AlpacaException& error) {
        CHECK(error.error_code() == AlpacaError::DriverException);
        CHECK(std::string(error.what()).find(std::to_string(port)) != std::string::npos);
    }
}

TEST_CASE("Celestron SkyPortal beacon - a socket open failure reports the port", "[celestron][beacon]") {
    using alpacacore::vendor::celestron::detail::BeaconSocketOps;
    const BeaconSocketOps ops{.open_socket =
                                  [](int, int, int) {
                                      errno = EMFILE;
                                      return -1;
                                  },
                              .format_address = ::inet_ntop};
    const auto error = alpacacore::test::alpaca_error_message(
        [&] { (void)alpacacore::vendor::celestron::detail::listen_for_aux_beacons(milliseconds(400), 12345, ops); },
        AlpacaError::DriverException);
    CHECK(error.find("cannot open a socket for UDP port 12345") != std::string::npos);
}

TEST_CASE("Celestron SkyPortal beacon - datagrams without a printable source address are ignored",
          "[celestron][beacon]") {
    using alpacacore::vendor::celestron::detail::BeaconSocketOps;
    BeaconLogCapture capture("SkyPortal beacon listen on");
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    BeaconSender adapter("127.0.0.11", port, {kCapturedBeacon});
    REQUIRE(adapter.ok());
    const BeaconSocketOps ops{
        .open_socket = ::socket,
        .format_address = [](int, const void*, char*, socklen_t) -> const char* { return nullptr; }};

    const auto found = alpacacore::vendor::celestron::detail::listen_for_aux_beacons(milliseconds(400), port, ops);

    CHECK(found.empty());
    const auto lines = capture.lines();
    REQUIRE(lines.size() == 1);
    CHECK(lines.front().find("0 adapter(s), ") != std::string::npos);
    CHECK(lines.front().find("0 adapter(s), 0 other") == std::string::npos);
}

// A receive that outlasts the window ends the listen. The address conversion of the first beacon holds the listener for
// a whole window, so the deadline, set before that datagram arrived, has passed when the listener looks at it again.
// Falsified by: celestron_aux_beacon.cpp poll_ms() returning the negative remainder instead of 0, (poll() then waits
// with no timeout and "Find adapter" never returns while an adapter is heard).
TEST_CASE("Celestron SkyPortal beacon - a listen whose window ends while it handles a beacon returns",
          "[celestron][beacon]") {
    using alpacacore::vendor::celestron::detail::BeaconSocketOps;
    static constexpr milliseconds kWindow{400};
    static std::chrono::steady_clock::time_point first;  // the seam takes plain function pointers
    first = {};
    const HeldPort held;
    const int port = held.port;
    REQUIRE(port > 0);
    BeaconSender adapter("127.0.0.12", port, {kCapturedBeacon});
    REQUIRE(adapter.ok());
    const BeaconSocketOps ops{.open_socket = ::socket,
                              .format_address = [](int family, const void* source, char* text, socklen_t size) {
                                  const auto now = std::chrono::steady_clock::now();
                                  if (first == std::chrono::steady_clock::time_point{}) {
                                      first = now;
                                      // Real time: the window is wire timing on steady_clock (decision 0005 rule 6).
                                      std::this_thread::sleep_until(now + kWindow + milliseconds(10));
                                  } else if (now - first > std::chrono::seconds(5)) {
                                      throw std::runtime_error("the listener outlived its window");
                                  }
                                  return ::inet_ntop(family, source, text, size);
                              }};

    std::vector<AuxBeacon> found;
    REQUIRE_NOTHROW(found = alpacacore::vendor::celestron::detail::listen_for_aux_beacons(kWindow, port, ops));

    CHECK(ips_of(found) == std::vector<std::string>{"127.0.0.12"});
}

TEST_CASE("Celestron SkyPortal beacon - a bad window or port is an invalid value", "[celestron][beacon]") {
    require_alpaca_error([] { (void)listen_for_aux_beacons(milliseconds(0)); }, AlpacaError::InvalidValue);
    require_alpaca_error([] { (void)listen_for_aux_beacons(milliseconds(10001)); }, AlpacaError::InvalidValue);
    require_alpaca_error([] { (void)listen_for_aux_beacons(milliseconds(100), 0); }, AlpacaError::InvalidValue);
    require_alpaca_error([] { (void)listen_for_aux_beacons(milliseconds(100), 65536); }, AlpacaError::InvalidValue);
}

// The web UI's "Find adapter" reaches the listener only through the catalog hook (AlpacaHTTP names no vendor header).
// The adapter stays quiet for 4 s, as when a beacon is lost (gaps of 4 s and 6 s were captured), so a window shorter
// than the 5 s the capture asks for hears nothing. This case listens on the real beacon port, 55555.
TEST_CASE("Celestron SkyPortal beacon - the catalog's Find adapter hook listens 5 s on the beacon port",
          "[celestron][beacon]") {
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_factories(catalog);
    BeaconSender adapter("127.0.0.9", alpacacore::vendor::celestron::kAuxBeaconPort, {kCapturedBeacon},
                         milliseconds(4000));
    REQUIRE(adapter.ok());
    const auto started = std::chrono::steady_clock::now();

    const auto found = catalog.find_network_adapters("celestron");

    const auto elapsed = std::chrono::steady_clock::now() - started;
    REQUIRE(found.has_value());
    // A real adapter on a network this host has joined (the rig's dongle) is heard too, so look for the sender.
    const auto sender = std::find_if(found->begin(), found->end(), [](const auto& a) { return a.host == "127.0.0.9"; });
    REQUIRE(sender != found->end());
    CHECK(sender->ssid == "Celestron-AFFC");
    CHECK(sender->module == "Telit WE310G4");
    CHECK(elapsed >= milliseconds(5000));
    CHECK(elapsed < milliseconds(6500));
    CHECK_FALSE(catalog.find_network_adapters("zwo").has_value());
}
