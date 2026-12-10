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

// The seven mount drivers over the shared bounded TCP connect (#2712). A Disconnect recorded against a Connect whose
// TCP connect is still pending reaches util::connect_tcp() through AsyncConnectable's cancel flag: Connecting reads
// false within 1 s and the Connect fails with "<device> connection cancelled by Disconnect". Before, the Disconnect
// waited out the wrapper's connect timeout (7 s; 3 s for the CGX). The pending connect is a SilentListener: a loopback
// listener whose accept queue is full, so the kernel drops the SYN and the connect waits, as one to a mount that is
// off the network does. The wrappers that gave no reason for a network Connect that timed out get a case that the
// Connect error now names the host, the port and the module's "no answer within N ms".

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include "catch2_compat.h"
#include "fake_mount_server.h"

#ifdef ALPACACORE_ENABLE_BISQUE
#include <alpacacore/vendor/bisque/bisque_protocol_wrapper.h>
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
#include <alpacacore/vendor/celestron/celestron_cgx_telescope_driver.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_ZWO
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>
#endif

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using alpacacore::test::SilentListener;

// Example site values only.
[[maybe_unused]] constexpr double kLatitude = -33.856784;
[[maybe_unused]] constexpr double kLongitude = 151.215297;
[[maybe_unused]] constexpr double kElevation = 42.0;

struct Cancelled {
    Clock::duration connecting_after_disconnect{};
    bool ended = false;
    std::string error;
};

// Connect, let the connect thread reach the pending TCP connect, then Disconnect: how long Connecting stayed true
// after the Disconnect, and the Connect error. The wait before the Disconnect only has to outlast the thread start
// and the lock the connect takes; the TCP connect it then waits in lasts the wrapper's whole timeout (3 s or more).
[[maybe_unused]] Cancelled cancel_pending_connect(alpacacore::TelescopeDriver& driver) {
    driver.connect();
    std::this_thread::sleep_for(300ms);
    REQUIRE(driver.get_connecting());
    const auto start = Clock::now();
    driver.disconnect();
    Cancelled out;
    while (Clock::now() - start < 10s) {
        if (!driver.get_connecting()) {
            out.ended = true;
            break;
        }
        std::this_thread::sleep_for(5ms);
    }
    out.connecting_after_disconnect = Clock::now() - start;
    out.error = driver.get_last_connect_error();
    return out;
}

[[maybe_unused]] void require_cancelled(alpacacore::TelescopeDriver& driver, const std::string& device) {
    const Cancelled c = cancel_pending_connect(driver);
    INFO("error: " << c.error << ", Connecting true for "
                   << std::chrono::duration_cast<std::chrono::milliseconds>(c.connecting_after_disconnect).count()
                   << " ms after the Disconnect");
    CHECK(c.ended);
    CHECK(c.connecting_after_disconnect < 1s);
    CHECK(c.error == device + " connection cancelled by Disconnect");
    CHECK_FALSE(driver.get_connected());
}

struct Thrown {
    std::string message;
    Clock::duration took{};
};

[[maybe_unused]] Thrown connect_thrown(alpacacore::TelescopeDriver& driver) {
    Thrown t;
    const auto start = Clock::now();
    try {
        driver.set_connected(true);
    } catch (const std::exception& e) {
        t.message = e.what();
    }
    t.took = Clock::now() - start;
    return t;
}

// A synchronous Connect to a mount that never answers fails at the wrapper's timeout, naming the host, the port and
// the module's reason.
[[maybe_unused]] void require_no_answer_reason(alpacacore::TelescopeDriver& driver, int port, int timeout_ms) {
    const Thrown t = connect_thrown(driver);
    INFO("message: " << t.message);
    CHECK(t.took >= std::chrono::milliseconds(timeout_ms - 100));
    CHECK(t.took < std::chrono::milliseconds(timeout_ms + 1500));
    CHECK(t.message.find("127.0.0.1") != std::string::npos);
    CHECK(t.message.find(std::to_string(port)) != std::string::npos);
    CHECK(t.message.find("no answer within " + std::to_string(timeout_ms) + " ms") != std::string::npos);
    CHECK_FALSE(driver.get_connected());
}

}  // namespace

#ifdef ALPACACORE_ENABLE_BISQUE
namespace {
alpacacore::vendor::bisque::ConnectionInfo bisque_endpoint(int port) {
    alpacacore::vendor::bisque::ConnectionInfo info;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}
}  // namespace

// Falsified by: bisque_telescope_driver.cpp set_connected() not passing connect_cancel() to the wrapper's connect
// (the Disconnect waits out the 7000 ms connect timeout)
TEST_CASE("Mount connect cancel - Bisque: a Disconnect ends a pending TCP connect", "[bisque][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope_with_site(0, bisque_endpoint(silent.port()),
                                                                                kLatitude, kLongitude, kElevation);
    require_cancelled(*driver, "Bisque mount");
}

// Falsified by: bisque_protocol_wrapper.cpp connect() not keeping the util::connect_tcp() reason (Connect failed with
// "Failed to connect to TheSkyX at host:port" alone)
TEST_CASE("Mount connect cancel - Bisque: a mount that never answers fails Connect with the reason",
          "[bisque][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope_with_site(0, bisque_endpoint(silent.port()),
                                                                                kLatitude, kLongitude, kElevation);
    require_no_answer_reason(*driver, silent.port(), 7000);
}
#endif  // ALPACACORE_ENABLE_BISQUE

#ifdef ALPACACORE_ENABLE_CELESTRON
namespace {
namespace cel = alpacacore::vendor::celestron;

cel::ConnectionInfo celestron_endpoint(int port) {
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return info;
}

std::unique_ptr<alpacacore::TelescopeDriver> celestron_driver(int port) {
    return cel::create_celestron_telescope_with_site(0, celestron_endpoint(port), kLatitude, kLongitude, kElevation,
                                                     false);
}

std::unique_ptr<alpacacore::TelescopeDriver> cgx_driver(int port) {
    cel::CelestronCgxConnectionInfo info;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.site_latitude_degrees = kLatitude;
    info.site_longitude_degrees = kLongitude;
    info.site_elevation_meters = kElevation;
    return cel::create_celestron_cgx_telescope(0, info);
}
}  // namespace

// Falsified by: celestron_telescope_driver.cpp set_connected() not passing connect_cancel() to the wrapper's connect
// (the Disconnect waits out the 7000 ms connect timeout)
TEST_CASE("Mount connect cancel - Celestron NexStar: a Disconnect ends a pending TCP connect",
          "[celestron][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = celestron_driver(silent.port());
    require_cancelled(*driver, "Celestron mount");
}

// Falsified by: celestron_protocol_wrapper.cpp connect_network() not keeping the util::connect_tcp() reason in
// last_connect_error_ (Connect failed with "Failed to connect to Celestron mount" alone)
TEST_CASE("Mount connect cancel - Celestron NexStar: a mount that never answers fails Connect with the reason",
          "[celestron][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = celestron_driver(silent.port());
    require_no_answer_reason(*driver, silent.port(), 7000);
}

// Falsified by: celestron_cgx_telescope_driver.cpp set_connected() not passing connect_cancel() to connect_tcp() (the
// Disconnect waits out the 3000 ms connect timeout)
TEST_CASE("Mount connect cancel - Celestron CGX: a Disconnect ends a pending TCP connect",
          "[celestron][cgx][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = cgx_driver(silent.port());
    require_cancelled(*driver, "Celestron CGX mount");
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp connect_tcp() reporting its own "timed out" text instead of the
// util::connect_tcp() reason
TEST_CASE("Mount connect cancel - Celestron CGX: an adapter that never answers fails Connect with the reason",
          "[celestron][cgx][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = cgx_driver(silent.port());
    require_no_answer_reason(*driver, silent.port(), 3000);
}
#endif  // ALPACACORE_ENABLE_CELESTRON

#ifdef ALPACACORE_ENABLE_IOPTRON
namespace {
namespace iop = alpacacore::vendor::ioptron;

std::unique_ptr<alpacacore::TelescopeDriver> ioptron_driver(int port) {
    iop::ConnectionInfo info;
    info.type = iop::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return iop::create_ioptron_telescope_with_site(0, info, kLatitude, kLongitude, kElevation, false);
}
}  // namespace

// Falsified by: ioptron_telescope_driver.cpp set_connected() not passing connect_cancel() to the wrapper's connect
// (the Disconnect waits out the 7000 ms connect timeout)
TEST_CASE("Mount connect cancel - iOptron: a Disconnect ends a pending TCP connect", "[ioptron][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = ioptron_driver(silent.port());
    require_cancelled(*driver, "iOptron mount");
}

// Falsified by: ioptron_protocol_wrapper.cpp connect_network() not keeping the util::connect_tcp() reason in
// last_connect_error_ (Connect failed with "Failed to connect to iOptron mount" alone)
TEST_CASE("Mount connect cancel - iOptron: a mount that never answers fails Connect with the reason",
          "[ioptron][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = ioptron_driver(silent.port());
    require_no_answer_reason(*driver, silent.port(), 7000);
}

// Falsified by: ioptron_protocol_wrapper.cpp probe_ioptron_network() polling without the deadline, or refusing a
// mount that answers (the probe reads the model code over the connect util::connect_tcp() made)
TEST_CASE("Mount connect cancel - iOptron: the network probe reads the model and gives up on a silent host",
          "[ioptron][network][issue2712]") {
    alpacacore::test::FakeMountServer server([](const std::string& chunk) {
        return chunk.find(":MountInfo#") != std::string::npos ? std::string("0036") : std::string();
    });
    REQUIRE(server.ok());
    CHECK(iop::probe_ioptron_network_host("127.0.0.1", server.port()) == "0036");

    SilentListener silent;
    REQUIRE(silent.ok());
    const auto start = Clock::now();
    CHECK(iop::probe_ioptron_network_host("127.0.0.1", silent.port()).empty());
    const auto took = Clock::now() - start;
    CHECK(took >= 2400ms);
    CHECK(took < 4000ms);
}

TEST_CASE("iOptron network discovery rejects malformed model replies", "[ioptron][network][issue2712]") {
    using alpacacore::test::FakeMountServer;
    const auto reply = GENERATE(std::string("A036"), std::string("\r0036"), std::string("003\n6"));
    CAPTURE(reply);
    FakeMountServer server([&reply](const std::string& chunk) {
        return chunk.find(":MountInfo#") != std::string::npos ? reply : std::string();
    });
    REQUIRE(server.ok());
    CHECK(iop::probe_ioptron_network_host("127.0.0.1", server.port()).empty());
}
#endif  // ALPACACORE_ENABLE_IOPTRON

#ifdef ALPACACORE_ENABLE_ONSTEP
// Falsified by: onstep_telescope_driver.cpp set_connected() not passing connect_cancel() to acquire() (the Disconnect
// waits out the response timeout the connect is bounded by)
TEST_CASE("Mount connect cancel - OnStep: a Disconnect ends a pending TCP connect", "[onstep][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    alpacacore::vendor::onstep::ConnectionInfo info;
    info.type = alpacacore::vendor::onstep::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = silent.port();
    info.response_timeout_ms = 7000;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope_with_site(0, info, kLatitude, kLongitude,
                                                                                kElevation, false);
    require_cancelled(*driver, "OnStep mount");
}
#endif  // ALPACACORE_ENABLE_ONSTEP

#ifdef ALPACACORE_ENABLE_SYNSCAN
namespace {
namespace syn = alpacacore::vendor::synscan;

std::unique_ptr<alpacacore::TelescopeDriver> synscan_driver(int port) {
    syn::ConnectionInfo info;
    info.type = syn::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    return syn::create_synscan_telescope_with_site(0, info, syn::SynScanVersion::V4, kLatitude, kLongitude, kElevation,
                                                   false);
}
}  // namespace

// Falsified by: synscan_telescope_driver.cpp set_connected() not passing connect_cancel() to the wrapper's connect
// (the Disconnect waits out the 7000 ms connect timeout)
TEST_CASE("Mount connect cancel - SynScan: a Disconnect ends a pending TCP connect", "[synscan][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = synscan_driver(silent.port());
    require_cancelled(*driver, "SynScan mount");
}

// Falsified by: synscan_protocol_wrapper.cpp connect_network() not keeping the util::connect_tcp() reason in
// last_connect_error_ (Connect failed with "Failed to connect to SynScan mount" alone)
TEST_CASE("Mount connect cancel - SynScan: a mount that never answers fails Connect with the reason",
          "[synscan][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    auto driver = synscan_driver(silent.port());
    require_no_answer_reason(*driver, silent.port(), 7000);
}
#endif  // ALPACACORE_ENABLE_SYNSCAN

#ifdef ALPACACORE_ENABLE_ZWO
// Falsified by: zwo_telescope_driver.cpp set_connected() not passing connect_cancel() to the wrapper's connect (the
// Disconnect waits out the 7000 ms connect timeout: closing_ is not set on that path)
TEST_CASE("Mount connect cancel - ZWO: a Disconnect ends a pending TCP connect", "[zwo][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    alpacacore::vendor::zwo::ConnectionInfo info;
    info.type = alpacacore::vendor::zwo::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = silent.port();
    auto driver =
        alpacacore::vendor::zwo::create_zwo_telescope_with_site(0, info, kLatitude, kLongitude, kElevation, false);
    require_cancelled(*driver, "ZWO mount");
}

// The sync gate (record_disconnect_if_connect_in_flight()) over a real driver: ZWO's set_connected(false) checks it
// before it takes its transition lock, so a synchronous Connected=false during the pending connect returns at once and
// cancels it. The other mount drivers take their transition lock first, so their sync disconnect waits for the connect.
// Falsified by: async_connectable.h record_disconnect_if_connect_in_flight() not setting connect_cancel_ (the connect
// waits out its 7000 ms timeout)
TEST_CASE("Mount connect cancel - ZWO: a synchronous Connected=false ends a pending TCP connect",
          "[zwo][network][issue2712]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    alpacacore::vendor::zwo::ConnectionInfo info;
    info.type = alpacacore::vendor::zwo::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = silent.port();
    auto driver =
        alpacacore::vendor::zwo::create_zwo_telescope_with_site(0, info, kLatitude, kLongitude, kElevation, false);
    driver->connect();
    std::this_thread::sleep_for(300ms);
    REQUIRE(driver->get_connecting());
    const auto start = Clock::now();
    driver->set_connected(false);
    CHECK(Clock::now() - start < 500ms);  // recorded, nothing torn down
    while (driver->get_connecting() && Clock::now() - start < 10s) std::this_thread::sleep_for(5ms);
    const auto took = Clock::now() - start;
    INFO("Connecting true for " << std::chrono::duration_cast<std::chrono::milliseconds>(took).count() << " ms");
    CHECK(took < 1s);
    CHECK(driver->get_last_connect_error() == "ZWO mount connection cancelled by Disconnect");
    CHECK_FALSE(driver->get_connected());
}
#endif  // ALPACACORE_ENABLE_ZWO
