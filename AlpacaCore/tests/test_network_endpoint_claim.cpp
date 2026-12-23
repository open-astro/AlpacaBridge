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

// util::NetworkEndpointClaim, the process-wide TCP endpoint claim the ZWO AM mount and the Rainbow Astro mount wrappers
// share (decision 0013 section 3): which kinds share an endpoint, how a SharedLink waits for a probe (until it
// releases, the 1500 ms bound or the caller's deadline, or a cancel), and that the destructor releases. One registry
// for every caller, so a ZWO claim and a Rainbow Astro claim on one address exclude each other. Vendor-free: the
// addresses are made up and nothing is opened.

#include <alpacacore/util/network_endpoint_claim.h>
#include <alpacacore/util/tcp_connect.h>
#include <arpa/inet.h>
#include <netinet/in.h>

#include <atomic>
#include <chrono>
#include <optional>
#include <string>
#include <thread>

#include "catch2_compat.h"

namespace {

using alpacacore::util::NetworkEndpointClaim;
using Kind = NetworkEndpointClaim::Kind;
using Result = NetworkEndpointClaim::Result;
using namespace std::chrono_literals;

// A made-up endpoint per case (TEST-NET-1), so no case sees another's holder.
sockaddr_in endpoint(int port, const char* host = "192.0.2.10") {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<std::uint16_t>(port));
    REQUIRE(::inet_pton(AF_INET, host, &address.sin_addr) == 1);
    return address;
}

}  // namespace

// Falsified by: network_endpoint_claim.h claim() admitting a second holder when the first is an ExclusiveLink, or
// the destructor not erasing its holder (the endpoint would stay held after the claim went).
TEST_CASE("NetworkEndpointClaim - an exclusive link holds the endpoint against every kind until it goes",
          "[network_endpoint_claim][unit]") {
    const auto address = endpoint(7101);
    std::optional<NetworkEndpointClaim> rainbow;
    rainbow.emplace("RainbowAstro");
    REQUIRE(rainbow->claim(address, Kind::ExclusiveLink) == Result::Acquired);

    NetworkEndpointClaim zwo("ZWO");  // another vendor's wrapper: the same registry
    CHECK(zwo.claim(address, Kind::ExclusiveLink) == Result::Held);
    NetworkEndpointClaim shared("ZWO");
    CHECK(shared.claim(address, Kind::SharedLink) == Result::Held);
    NetworkEndpointClaim probe("ZWO");
    CHECK(probe.claim(address, Kind::Probe) == Result::Held);

    // Another port or another address is another endpoint.
    NetworkEndpointClaim other_port("ZWO");
    CHECK(other_port.claim(endpoint(7102), Kind::ExclusiveLink) == Result::Acquired);
    NetworkEndpointClaim other_host("ZWO");
    CHECK(other_host.claim(endpoint(7101, "192.0.2.11"), Kind::ExclusiveLink) == Result::Acquired);

    rainbow.reset();
    NetworkEndpointClaim next("ZWO");
    CHECK(next.claim(address, Kind::ExclusiveLink) == Result::Acquired);
}

// Falsified by: network_endpoint_claim.h claim() refusing a SharedLink beside another SharedLink, or admitting an
// ExclusiveLink or a Probe beside one.
TEST_CASE("NetworkEndpointClaim - shared links share, and hold the endpoint against the other kinds",
          "[network_endpoint_claim][unit]") {
    const auto address = endpoint(7103);
    NetworkEndpointClaim first("ZWO");
    REQUIRE(first.claim(address, Kind::SharedLink) == Result::Acquired);
    NetworkEndpointClaim second("ZWO");
    CHECK(second.claim(address, Kind::SharedLink) == Result::Acquired);
    NetworkEndpointClaim exclusive("RainbowAstro");
    CHECK(exclusive.claim(address, Kind::ExclusiveLink) == Result::Held);
    NetworkEndpointClaim probe("ZWO");
    CHECK(probe.claim(address, Kind::Probe) == Result::Held);
}

// Falsified by: network_endpoint_claim.h claim() refusing a SharedLink at once while a Probe holds the endpoint (no
// wait), waiting past `latest`, or not checking `cancelled` while it waits.
TEST_CASE("NetworkEndpointClaim - a shared link waits for a probe to release, up to its deadline or a cancel",
          "[network_endpoint_claim][unit]") {
    const auto address = endpoint(7104);
    std::optional<NetworkEndpointClaim> probe;
    probe.emplace("ZWO");
    REQUIRE(probe->claim(address, Kind::Probe) == Result::Acquired);

    SECTION("the probe releases: the link is admitted") {
        std::thread release([&] {
            std::this_thread::sleep_for(100ms);  // real time: the claim's own wait is on the steady clock
            probe.reset();
        });
        NetworkEndpointClaim link("ZWO");
        const auto started = std::chrono::steady_clock::now();
        CHECK(link.claim(address, Kind::SharedLink) == Result::Acquired);
        CHECK(std::chrono::steady_clock::now() - started < 1400ms);
        release.join();
    }
    SECTION("the caller's deadline passes first: TimedOut") {
        NetworkEndpointClaim link("ZWO");
        const auto started = std::chrono::steady_clock::now();
        CHECK(link.claim(address, Kind::SharedLink, nullptr, started + 120ms) == Result::TimedOut);
        const auto waited = std::chrono::steady_clock::now() - started;
        CHECK(waited >= 120ms);
        CHECK(waited < 1400ms);
    }
    SECTION("a cancel ends the wait") {
        std::atomic<bool> cancelled{false};
        std::thread cancel([&] {
            std::this_thread::sleep_for(100ms);
            cancelled.store(true);
        });
        NetworkEndpointClaim link("ZWO");
        CHECK(link.claim(address, Kind::SharedLink, &cancelled) == Result::Cancelled);
        cancel.join();
    }
    SECTION("a claim cancelled before it starts takes nothing") {
        const std::atomic<bool> cancelled{true};
        NetworkEndpointClaim link("ZWO");
        CHECK(link.claim(endpoint(7105), Kind::ExclusiveLink, &cancelled) == Result::Cancelled);
        NetworkEndpointClaim after("ZWO");
        CHECK(after.claim(endpoint(7105), Kind::ExclusiveLink) == Result::Acquired);
    }
}

// Falsified by: network_endpoint_claim.h resolve_ipv4_endpoint() returning "" on a failed lookup (the claim would key
// an uninitialised address).
TEST_CASE("NetworkEndpointClaim - resolve_ipv4_endpoint fills the address or returns the lookup's error",
          "[network_endpoint_claim][unit]") {
    const auto deadline = alpacacore::util::TcpDeadline::in(1000);
    sockaddr_in address{};
    CHECK(alpacacore::util::resolve_ipv4_endpoint("127.0.0.1", 7100, address, deadline).empty());
    CHECK(address.sin_family == AF_INET);
    CHECK(ntohs(address.sin_port) == 7100);
    CHECK(address.sin_addr.s_addr == htonl(INADDR_LOOPBACK));
    sockaddr_in bad{};
    CHECK(alpacacore::util::resolve_ipv4_endpoint("127.0.0.1", 0, bad, deadline) == "the TCP port is outside 1-65535");
}
