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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/single_link.h>

#include <array>
#include <atomic>
#include <string>
#include <thread>

#include "catch2_compat.h"
#include "fake_mount_server.h"

#ifdef ALPACACORE_ENABLE_IOPTRON
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#endif

TEST_CASE("SingleLink - only the holder gives the link up", "[util][single-link][unit]") {
    int first = 0;
    int second = 0;
    alpacacore::util::SingleLink<int> link;
    CHECK(link.holder() == nullptr);
    link.hold(&first);
    CHECK(link.holder() == &first);
    link.release(&second);
    CHECK(link.holder() == &first);
    link.release(&first);
    CHECK(link.holder() == nullptr);
}

namespace {

// Two entries whose Connects arrive together: one gets the link, and the other is refused and holds nothing.
template <typename Wrapper, typename Info>
[[maybe_unused]] void one_of_two_connects_wins(Info info, const std::string& refusal) {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    for (int round = 0; round < 50; ++round) {
        CAPTURE(round);
        std::array<Wrapper, 2> wrappers;
        std::array<bool, 2> connected{};
        std::array<std::string, 2> refused;
        std::atomic<int> ready{0};
        const auto connect = [&](std::size_t i) {
            ready.fetch_add(1);
            while (ready.load() < 2) std::this_thread::yield();
            try {
                connected[i] = wrappers[i].connect(info);
            } catch (const alpacacore::AlpacaException& e) {
                refused[i] = e.what();
            }
        };
        std::thread other(connect, 1);
        connect(0);
        other.join();
        REQUIRE(connected[0] != connected[1]);
        const std::size_t winner = connected[0] ? 0 : 1;
        CHECK(refused[1 - winner] == refusal);
        CHECK(wrappers[winner].is_connected());
        CHECK_FALSE(wrappers[1 - winner].is_connected());
        CHECK(Wrapper::link_holder_for_testing() == &wrappers[winner]);
    }
    CHECK(Wrapper::link_holder_for_testing() == nullptr);  // each round's wrappers released it
}

}  // namespace

#ifdef ALPACACORE_ENABLE_IOPTRON
TEST_CASE("iOptron mount - of two entries that connect together one gets the link", "[ioptron][single-link][unit]") {
    namespace io = alpacacore::vendor::ioptron;
    io::ConnectionInfo info;
    info.type = io::ConnectionType::Network;
    one_of_two_connects_wins<io::iOptronProtocolWrapper>(
        info, "Only one iOptron mount per bridge: another iOptron mount is connected");
}
#endif

#ifdef ALPACACORE_ENABLE_CELESTRON
TEST_CASE("Celestron mount - of two entries that connect together one gets the link",
          "[celestron][single-link][unit]") {
    namespace cel = alpacacore::vendor::celestron;
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    one_of_two_connects_wins<cel::CelestronProtocolWrapper>(
        info, "Only one Celestron mount per bridge: another Celestron mount is connected");
}
#endif

#ifdef ALPACACORE_ENABLE_SYNSCAN
TEST_CASE("SynScan mount - of two entries that connect together one gets the link", "[synscan][single-link][unit]") {
    namespace syn = alpacacore::vendor::synscan;
    syn::ConnectionInfo info;
    info.type = syn::ConnectionType::Network;
    one_of_two_connects_wins<syn::SynScanProtocolWrapper>(
        info, "Only one SynScan mount per bridge: another SynScan mount is connected");
}
#endif
