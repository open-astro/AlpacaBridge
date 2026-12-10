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

// SynScan telescope: auto-detect resolves at connect time, not at construction
// (issue #659). The persisted device is constructed at server start-up, when
// the hardware is often not there yet; the scan now runs inside the connect,
// its refusal is the connect error the client sees, and the resolved
// endpoint is reused on the next connect. Cases live in
// deferred_connect_cases.h; this file supplies the fake and the seam.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#include <termios.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "catch2_compat.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_synscan_handset.h"
#include "pty_responder.h"

namespace {

using Info = alpacacore::vendor::synscan::ConnectionInfo;

using Fake = alpacacore::test::FakeMountServer;

// Enough of the hand controller for connect: the echo test, the firmware
// query and a parseable position pair.
std::string synscan_responder(const std::string& chunk) {
    if (chunk.empty()) return "0#";
    switch (chunk[0]) {
        case 'K':
            return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
        case 'V':
            return "042A00#";
        case 'e':
        case 'E':
        case 'z':
        case 'Z':
            return "12AB0500,20000500#";
        case 'h':
            return alpacacore::test::synscan_time_reply();
        case 'w':
            return alpacacore::test::synscan_site_reply();
        default:
            return "0#";
    }
}

Info endpoint(int port) {
    Info info;
    info.type = alpacacore::vendor::synscan::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = 200;
    return info;
}

Info spawn(std::unique_ptr<Fake>& fake) {
    auto next = std::make_unique<Fake>(synscan_responder);
    REQUIRE(next->ok());
    fake = std::move(next);
    return endpoint(fake->port());
}

alpacacore::test::DeferredFactory<Info> make_driver() {
    return [](alpacacore::util::ConnectionResolver<Info> resolver) -> std::unique_ptr<alpacacore::AlpacaDriver> {
        return alpacacore::vendor::synscan::create_synscan_telescope_deferred(
            0, std::move(resolver), alpacacore::vendor::synscan::SynScanVersion::V4);
    };
}

}  // namespace

TEST_CASE("SynScan telescope auto-detect - a failed scan refuses the connect, not construction",
          "[synscan][telescope][unit]") {
    alpacacore::test::check_deferred_connect_refused<Info>(make_driver(), "nothing answered the auto-detect probe");
}

TEST_CASE("SynScan telescope auto-detect - resolves at connect and reuses the endpoint", "[synscan][telescope][unit]") {
    std::unique_ptr<Fake> fake;
    alpacacore::test::check_deferred_connect_reuses_endpoint<Info>(make_driver(), [&fake] { return spawn(fake); });
}

TEST_CASE("SynScan telescope auto-detect - re-scans when the resolved endpoint dies", "[synscan][telescope][unit]") {
    std::unique_ptr<Fake> fake;
    alpacacore::test::check_deferred_connect_re_resolves<Info>(make_driver(), [&fake] { return spawn(fake); });
}

TEST_CASE("SynScan telescope auto-detect - a port that opens but does not echo is stale and re-scans",
          "[synscan][telescope][unit]") {
    // The identity gate (review of #660, round 6). connect() succeeds on any
    // open port, so a resolved endpoint another device now owns still opens;
    // only the echo test tells a handset from a port with nothing listening,
    // and its failure is what turns a reused endpoint into a fresh scan. This
    // fake accepts the TCP connect and answers every query except the echo,
    // so the shared re-resolve case (whose old fake is GONE, refused connect)
    // never reaches it.
    auto silent = std::make_unique<Fake>([](const std::string& chunk) -> std::string {
        if (!chunk.empty() && chunk[0] == 'K') return "";  // no echo, ever
        return synscan_responder(chunk);
    });
    REQUIRE(silent->ok());
    int calls = 0;
    Info current = endpoint(silent->port());
    auto driver = make_driver()([&calls, &current]() -> Info {
        ++calls;
        return current;
    });

    // First connect: the scan resolves the silent endpoint, the TCP connect
    // succeeds, the echo gate refuses with the client-facing message. The
    // endpoint is now "resolved" (the post-scan failure propagates unchanged).
    REQUIRE_THROWS_WITH(driver->set_connected(true),
                        Catch::Matchers::ContainsSubstring("did not answer the echo test"));
    CHECK(calls == 1);
    CHECK_FALSE(driver->get_connected());

    // Second connect: the retry of the resolved endpoint opens again and again
    // fails the echo. That is StaleEndpoint, so the helper scans once more and
    // reaches the handset that now answers. With a plain AlpacaException from
    // the gate (the pre-#660 shape) no re-scan happens and this connect fails.
    std::unique_ptr<Fake> echoing;
    current = spawn(echoing);
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(calls == 2);
    CHECK(driver->get_connected());
    REQUIRE(alpacacore::test::settle_connected(*driver, false));
}

TEST_CASE("SynScan telescope auto-detect - the echo failure names the TCP host and port",
          "[synscan][telescope][unit]") {
    Fake silent([](const std::string& chunk) -> std::string {
        if (!chunk.empty() && chunk[0] == 'K') return "";
        return synscan_responder(chunk);
    });
    REQUIRE(silent.ok());
    const Info info = endpoint(silent.port());
    auto driver = make_driver()([info]() -> Info { return info; });
    REQUIRE_THROWS_WITH(
        driver->set_connected(true),
        Catch::Matchers::ContainsSubstring("echo test on 127.0.0.1:" + std::to_string(info.tcp_port) + " - check"));
}

TEST_CASE("SynScan telescope auto-detect - a network endpoint with no host fails with the bare message",
          "[synscan][telescope][unit]") {
    Info info = endpoint(4030);
    info.host.clear();
    auto driver = make_driver()([info]() -> Info { return info; });
    REQUIRE_THROWS_WITH(driver->set_connected(true), "Failed to connect to SynScan mount");
}

TEST_CASE("SynScan telescope auto-detect - the production factory constructs with no hardware",
          "[synscan][telescope][unit]") {
    {
        // Construction must not scan: a scan at start-up is the #659 bug. The
        // resolver runs only inside Connected=true, which this case never issues.
        std::unique_ptr<alpacacore::AlpacaDriver> driver;
        REQUIRE_NOTHROW(driver = alpacacore::vendor::synscan::create_synscan_telescope_auto(
                            0, 0, alpacacore::vendor::synscan::SynScanVersion::V4));
        REQUIRE(driver != nullptr);
        CHECK_FALSE(driver->get_connected());
    }
}

TEST_CASE("SynScan catalog applies configured alignment, optics and site elevation", "[synscan][catalog][unit]") {
    using namespace alpacacore;
    using namespace alpacacore::catalog;

    Fake handset([](const std::string& command) {
        if (command == "m") return std::string("\x05#", 2);  // AZ-EQ6, with geometry selected in config
        return synscan_responder(command);
    });
    REQUIRE(handset.ok());
    const Info info = endpoint(handset.port());
    DeviceConfig config;
    config.set("connectionType", std::string{"network"});
    config.set("host", info.host);
    config.set("tcpPort", static_cast<std::int64_t>(info.tcp_port));
    config.set("responseTimeoutMs", static_cast<std::int64_t>(info.response_timeout_ms));
    config.set("alignmentMode", std::string{"altaz"});
    config.set("apertureDiameter", 0.25);
    config.set("focalLength", 1.5);
    config.set("siteElevation", 225.0);

    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    auto driver = catalog.create(DeviceKey{"synscan", DeviceType::Telescope}, config, 0);
    auto& telescope = dynamic_cast<TelescopeDriver&>(*driver);
    REQUIRE_NOTHROW(telescope.set_connected(true));
    CHECK(telescope.get_alignment_mode() == AlignmentMode::AltAz);
    CHECK(telescope.get_aperture_diameter() == 0.25);
    CHECK(telescope.get_focal_length() == 1.5);
    CHECK(telescope.get_site_elevation() == 225.0);
}

namespace {

alpacacore::catalog::DeviceConfig network_config(const Info& info) {
    alpacacore::catalog::DeviceConfig config;
    config.set("connectionType", std::string{"network"});
    config.set("host", info.host);
    config.set("tcpPort", static_cast<std::int64_t>(info.tcp_port));
    config.set("responseTimeoutMs", static_cast<std::int64_t>(info.response_timeout_ms));
    return config;
}

std::unique_ptr<alpacacore::AlpacaDriver> create_synscan(const alpacacore::catalog::DeviceConfig& config) {
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    alpacacore::catalog::register_builtin_factories(catalog);
    return catalog.create(alpacacore::catalog::DeviceKey{"synscan", alpacacore::DeviceType::Telescope}, config, 0);
}

}  // namespace

TEST_CASE("SynScan catalog maps synscanVersion v3 to the 16-bit position read in any spelling",
          "[synscan][catalog][unit]") {
    using namespace alpacacore;
    using namespace alpacacore::catalog;
    for (const char* spelling : {"V3", "3"}) {
        INFO(spelling);
        std::mutex mutex;
        std::string position_reads;
        Fake handset([&](const std::string& command) {
            if (command == "e" || command == "E") {
                std::lock_guard<std::mutex> lock(mutex);
                position_reads += command;
            }
            return synscan_responder(command);
        });
        REQUIRE(handset.ok());
        DeviceConfig config = network_config(endpoint(handset.port()));
        config.set("synscanVersion", std::string{spelling});
        auto driver = create_synscan(config);
        auto& telescope = dynamic_cast<TelescopeDriver&>(*driver);
        REQUIRE_NOTHROW(telescope.set_connected(true));
        (void)telescope.get_right_ascension();
        {
            std::lock_guard<std::mutex> lock(mutex);
            CHECK(position_reads.find('E') != std::string::npos);
            CHECK(position_reads.find('e') == std::string::npos);
        }
        REQUIRE(alpacacore::test::settle_connected(telescope, false));
    }
}

TEST_CASE("SynScan catalog maps alignmentMode equatorial to a German polar mount on an AZ-EQ mount",
          "[synscan][catalog][unit]") {
    using namespace alpacacore;
    using namespace alpacacore::catalog;
    Fake handset([](const std::string& command) {
        if (command == "m") return std::string("\x05#", 2);  // AZ-EQ6: the geometry comes from the config
        return synscan_responder(command);
    });
    REQUIRE(handset.ok());
    DeviceConfig config = network_config(endpoint(handset.port()));
    config.set("alignmentMode", std::string{"equatorial"});
    auto driver = create_synscan(config);
    auto& telescope = dynamic_cast<TelescopeDriver&>(*driver);
    REQUIRE_NOTHROW(telescope.set_connected(true));
    CHECK(telescope.get_alignment_mode() == AlignmentMode::GermanPolar);
}

TEST_CASE("SynScan catalog opens a serial connection on the configured port at the configured baud rate",
          "[synscan][catalog][unit]") {
    using namespace alpacacore;
    using namespace alpacacore::catalog;
    alpacacore::test::PtyResponder device(synscan_responder, "SynScan handset");
    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", device.slave_path());
    config.set("baudRate", std::int64_t{19200});
    auto driver = create_synscan(config);
    auto& telescope = dynamic_cast<TelescopeDriver&>(*driver);
    REQUIRE_NOTHROW(telescope.set_connected(true));
    CHECK(device.received().substr(0, 1) == "K");
    struct termios tty {};
    REQUIRE(tcgetattr(device.keepalive_fd(), &tty) == 0);  // the keep-alive fd shares the driver's termios
    CHECK(cfgetospeed(&tty) == B19200);
    REQUIRE(alpacacore::test::settle_connected(telescope, false));
}

TEST_CASE("SynScan catalog gives the echo test the configured response timeout", "[synscan][catalog][unit]") {
    using namespace alpacacore;
    using namespace alpacacore::catalog;
    Fake handset([](const std::string& command) {
        if (!command.empty() && command[0] == 'K') std::this_thread::sleep_for(std::chrono::milliseconds(300));
        return synscan_responder(command);
    });
    REQUIRE(handset.ok());
    Info info = endpoint(handset.port());
    info.response_timeout_ms = 2000;
    auto driver = create_synscan(network_config(info));
    auto& telescope = dynamic_cast<TelescopeDriver&>(*driver);
    REQUIRE_NOTHROW(telescope.set_connected(true));
    REQUIRE(alpacacore::test::settle_connected(telescope, false));
}

TEST_CASE("SynScan catalog leaves the site elevation unset when the config has none", "[synscan][catalog][unit]") {
    using namespace alpacacore;
    using namespace alpacacore::catalog;
    Fake handset(synscan_responder);
    REQUIRE(handset.ok());
    auto driver = create_synscan(network_config(endpoint(handset.port())));
    auto& telescope = dynamic_cast<TelescopeDriver&>(*driver);
    REQUIRE_NOTHROW(telescope.set_connected(true));
    CHECK(alpacacore::test::error_code_of([&] { (void)telescope.get_site_elevation(); }) ==
          static_cast<int>(AlpacaError::InvalidOperation));
    REQUIRE(alpacacore::test::settle_connected(telescope, false));
}
