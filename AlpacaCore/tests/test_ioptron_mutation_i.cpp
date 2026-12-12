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

// Issue #3149, iOptron: cases that kill Mull survivors of the final full run in the mount wrapper's reply parsers
// (the :GAL# digit checks, the signed-field sign skip) and the iEFW connect gate. Each case names the mutants it
// falsifies.

#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/ioptron/ioptron_filterwheel_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_pty_write.h"

namespace {

namespace ioptron = alpacacore::vendor::ioptron;
namespace detail = alpacacore::vendor::ioptron::detail;
namespace err = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// An iEFW-15 on a pty that holds its first :DeviceInfo# reply until release().
class GatedIefw {
public:
    GatedIefw() : pty_("GatedIefw") {
        reader_ = std::thread([this] { run(); });
    }
    ~GatedIefw() {
        release();
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }
    GatedIefw(const GatedIefw&) = delete;
    GatedIefw& operator=(const GatedIefw&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }
    void release() { released_.store(true); }
    int handshakes() const { return handshakes_.load(); }

private:
    void run() {
        std::string pending;
        char buf[64];
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (poll(&pfd, 1, 20) <= 0) continue;
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) continue;
            for (ssize_t i = 0; i < n; ++i) {
                if (pending.empty() && buf[i] != ':') continue;
                pending += buf[i];
                if (buf[i] == '#') {
                    handle(pending);
                    pending.clear();
                }
            }
        }
    }

    void handle(const std::string& cmd) {
        char reply[40] = {};
        if (cmd == ":DeviceInfo#") {
            const int n = ++handshakes_;
            if (n == 1) {
                while (!released_.load() && !stop_.load()) std::this_thread::sleep_for(1ms);
            }
            std::snprintf(reply, sizeof(reply), "%06d%02d%04d#", 0, 99, 100);
        } else if (cmd == ":FW1#") {
            std::snprintf(reply, sizeof(reply), "IEFW-FAKE-01#");
        } else if (cmd == ":WP#") {
            std::snprintf(reply, sizeof(reply), "00#");
        } else if (cmd.rfind(":WF", 0) == 0) {
            std::snprintf(reply, sizeof(reply), "+00000#");
        } else {
            return;
        }
        alpacacore::test::pty_write_bounded(pty_.master_fd(), std::string(reply), stop_);
    }

    alpacacore::test::PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> released_{false};
    std::atomic<int> handshakes_{0};
};

}  // namespace

// Falsified by: ioptron_protocol_wrapper.cpp:1883 the tens digit check read as a digit (`digit(response[1])` -> 1);
// :1884 the units digit check read as a digit (`digit(response[2])` -> 1). '/' and ' ' sit below '0', so the
// mutants' magnitude is under 90 and the reply would read as a limit.
TEST_CASE("iOptron wrapper - an altitude limit with a non-digit in either digit place is refused",
          "[ioptron][telescope][unit][mutation]") {
    for (const char* reply : {"+/5", "-/0", "+ 5", "+5/", "-0 ", "+3/"}) {
        INFO(reply);
        std::string message;
        CHECK(error_code_of([&] { (void)detail::parse_altitude_limit(reply); }, &message) == err::DriverException);
        CHECK(message == "Invalid altitude limit response");
    }
    CHECK(detail::parse_altitude_limit("+15") == 15);
    CHECK(detail::parse_altitude_limit("-05") == -5);
}

// Falsified by: ioptron_protocol_wrapper.cpp:772 the sign skip taken for any first character but '+' (`==` -> `!=`):
// a field with no sign then loses its first digit.
TEST_CASE("iOptron wrapper - a signed field without a sign keeps its first digit",
          "[ioptron][telescope][unit][mutation]") {
    ioptron::SiteInfo site;
    detail::apply_gut_site_fields(site,
                                  "1060"
                                  "0"
                                  "000000000000");
    CHECK(site.timezone_offset_minutes == 1060);
    detail::apply_gut_site_fields(site,
                                  "+060"
                                  "0"
                                  "000000000000");
    CHECK(site.timezone_offset_minutes == 60);

    // Altitude 1000000.00 arcsec unsigned; azimuth 0.
    const auto altaz = detail::parse_alt_az(
        "100000000"
        "000000000");
    CHECK(altaz.altitude_degrees == 100000000.0 / 100.0 / 3600.0);
}

// Falsified by: ioptron_filterwheel_driver.cpp:134 the connect gate's connected_.load() read as false
// (`consume_pending_disconnect(connected_.load())` -> `consume_pending_disconnect(0)`): a connect task that finds the
// wheel already connected then eats the Disconnect recorded against it, and the wheel stays connected. The connect
// task is held deterministically behind a synchronous connect that owns the transition lock while its handshake
// reply is withheld; that connect then succeeds, so the task's connect is a no-op that must leave the flag for the
// task tail's deferred disconnect.
TEST_CASE("iEFW filter wheel - a Disconnect recorded against a no-op connect task still disconnects",
          "[ioptron][filterwheel][unit][mutation]") {
    GatedIefw fake;
    auto driver = ioptron::create_iefw_filterwheel(0, fake.slave_path());

    std::atomic<bool> sync_failed{false};
    std::thread sync([&] {
        try {
            driver->set_connected(true);
        } catch (const std::exception&) {
            sync_failed.store(true);
        }
    });
    // The synchronous connect holds the transition lock while its handshake waits on the fake.
    REQUIRE(wait_until([&] { return fake.handshakes() == 1; }, 5s));

    driver->connect();     // the connect task parks behind the transition lock
    driver->disconnect();  // recorded against the in-flight connect
    fake.release();        // the synchronous connect completes: the task's connect is now a no-op
    sync.join();
    REQUIRE_FALSE(sync_failed.load());

    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 10s));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.handshakes() == 1);
}
