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

// Serial-port ownership of the SynScan wrapper (issue #1202), over a pty
// handset: the connected link holds its port through SerialLink, a connect to
// a port another device holds is refused with the holder's name, and a port
// another program retunes cannot hang a command or disconnect.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_synscan_handset.h"
#include "fake_usb_serial_tree.h"
#include "mount_serial_ownership_cases.h"
#include "pty_responder.h"
#include "send_fault_guard.h"

namespace {

using alpacacore::vendor::synscan::ConnectionInfo;
using alpacacore::vendor::synscan::ConnectionType;
using alpacacore::vendor::synscan::SynScanProtocolWrapper;
namespace cases = alpacacore::test::mount_serial;

ConnectionInfo serial_info(const std::string& path) {
    ConnectionInfo info;
    info.type = ConnectionType::Serial;
    info.port_path = path;
    info.baud_rate = 9600;
    return info;
}

// A handset over TCP that answers from a table and records every command; a command not in the table gets "#".
struct RecordingHandset {
    std::mutex mutex;
    std::vector<std::string> commands;
    std::function<std::string(const std::string&)> answer = [](const std::string&) { return std::string("#"); };
    alpacacore::test::FakeMountServer server{[this](const std::string& chunk) {
        std::function<std::string(const std::string&)> reply;
        {
            std::lock_guard<std::mutex> lock(mutex);
            commands.push_back(chunk);
            reply = answer;
        }
        return reply(chunk);
    }};

    std::vector<std::string> sent() {
        std::lock_guard<std::mutex> lock(mutex);
        return commands;
    }
    void set_answer(std::function<std::string(const std::string&)> fn) {
        std::lock_guard<std::mutex> lock(mutex);
        answer = std::move(fn);
        commands.clear();
    }
    ConnectionInfo info() const {
        ConnectionInfo info;
        info.type = ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = server.port();
        info.response_timeout_ms = 300;
        return info;
    }
};

// Connects the shared wrapper for one case and disconnects it after, pass or fail.
struct WrapperSession {
    explicit WrapperSession(const ConnectionInfo& info) { REQUIRE(SynScanProtocolWrapper::instance().connect(info)); }
    ~WrapperSession() { SynScanProtocolWrapper::instance().disconnect(); }
    WrapperSession(const WrapperSession&) = delete;
    WrapperSession& operator=(const WrapperSession&) = delete;
};

// A pty handset for the auto-detect probe: the echo, then @p version as the whole reply to V. A connect after the probe
// also reads the model, clock, site, GOTO state, position, pier side and tracking mode, which it answers at once.
std::unique_ptr<alpacacore::test::PtyResponder> probe_handset(std::string version) {
    return std::make_unique<alpacacore::test::PtyResponder>(
        [version = std::move(version)](const std::string& chunk) {
            if (chunk == "V") return version;
            if (chunk == "m") return std::string("\x32#");  // an EQ mount
            if (chunk == "h") return alpacacore::test::synscan_time_reply();
            if (chunk == "w") return alpacacore::test::synscan_site_reply();
            if (chunk == "L") return std::string("0#");  // no GOTO in progress
            if (chunk == "e" || chunk == "z") return std::string("12AB0500,20000500#");
            if (chunk == "p") return std::string("E#");     // pointing east
            if (chunk == "t") return std::string("\x01#");  // tracking mode 1
            return alpacacore::test::answer_handset_echo(chunk);
        },
        "SynScan handset");
}

std::string bytes(std::initializer_list<int> values) {
    std::string out;
    for (const int v : values) out.push_back(static_cast<char>(v));
    return out;
}

}  // namespace

TEST_CASE("SynScan serial - a connect refuses a port another device holds", "[synscan][serial][issue1202]") {
    alpacacore::test::PtyResponder device(alpacacore::test::answer_handset_echo, "SynScan handset");
    cases::driver_refuses_held_port(device, [&] {
        return alpacacore::vendor::synscan::create_synscan_telescope(0, serial_info(device.slave_path()),
                                                                     alpacacore::vendor::synscan::SynScanVersion::Auto);
    });
}

TEST_CASE("SynScan serial - the link holds its port and releases it on disconnect", "[synscan][serial][issue1202]") {
    alpacacore::test::PtyResponder device(alpacacore::test::answer_handset_echo, "SynScan handset");
    cases::wrapper_holds_and_releases_port(SynScanProtocolWrapper::instance(), serial_info(device.slave_path()),
                                           device.slave_path());
}

TEST_CASE("SynScan serial - a command on a retuned port times out and the line settings come back",
          "[synscan][serial][issue1202]") {
    alpacacore::test::PtyResponder device(alpacacore::test::answer_handset_echo, "SynScan handset");
    auto& wrapper = SynScanProtocolWrapper::instance();
    cases::retuned_port_times_out_and_recovers(wrapper, serial_info(device.slave_path()), device,
                                               [&] { (void)wrapper.send_command("V", true, 300); });
}

TEST_CASE("SynScan wrapper - a connect without a port or host is refused, and a second connect throws",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    ConnectionInfo no_port;
    no_port.type = ConnectionType::Serial;
    CHECK_FALSE(wrapper.connect(no_port));
    CHECK(wrapper.last_connect_error().empty());  // refused before any open
    ConnectionInfo no_host;
    no_host.type = ConnectionType::Network;
    CHECK_FALSE(wrapper.connect(no_host));
    CHECK(wrapper.last_connect_error().empty());

    RecordingHandset handset;
    WrapperSession session(handset.info());
    try {
        (void)wrapper.connect(handset.info());
        FAIL("a second connect on a live wrapper did not throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()).find("Only one SynScan mount per bridge") != std::string::npos);
    }
    CHECK(wrapper.is_connected());
}

TEST_CASE("SynScan wrapper - a refused connect leaves the wrapper free for the next one", "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    REQUIRE_FALSE(wrapper.connect(serial_info("/dev/synscan-no-such-port")));
    CHECK_FALSE(wrapper.is_connected());

    RecordingHandset handset;
    WrapperSession session(handset.info());  // a refused connect that left it connected would throw here
    CHECK(wrapper.is_connected());
}

TEST_CASE("SynScan wrapper - a tracking mode outside 0-3 is clamped and an axis outside 0-1 is refused",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    handset.set_answer([](const std::string&) { return std::string("#"); });
    wrapper.set_tracking_mode(-1);
    wrapper.set_tracking_mode(7);
    CHECK(handset.sent() == std::vector<std::string>{bytes({'T', 0}), bytes({'T', 3})});

    handset.set_answer([](const std::string&) { return std::string("#"); });
    CHECK_THROWS_AS(wrapper.move_axis_fixed_rate(2, 1), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.move_axis_fixed_rate(-1, 1), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.move_axis_variable_rate(2, 0.1), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.move_axis_variable_rate(-1, 0.1), alpacacore::AlpacaException);
    CHECK(handset.sent().empty());  // nothing reached the wire
}

TEST_CASE("SynScan wrapper - a fixed-rate move sends its direction and rate, a variable rate is clamped to the wire",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    handset.set_answer([](const std::string&) { return std::string("#"); });
    wrapper.move_axis_fixed_rate(0, 4);    // RA positive, rate 4
    wrapper.move_axis_fixed_rate(1, -12);  // Dec negative, rate capped at 9
    // 0.00001 deg/s is 0.036"/s, 0.144 quarter-arcseconds: rounds to 0 and goes out as the slowest rate, 1.
    wrapper.move_axis_variable_rate(0, 0.00001);
    // 10 deg/s is 144000 quarter-arcseconds: past the 16-bit field, so it goes out as 65535.
    wrapper.move_axis_variable_rate(1, -10.0);
    CHECK(handset.sent() ==
          std::vector<std::string>{bytes({'P', 2, 16, 36, 4, 0, 0, 0}), bytes({'P', 2, 17, 37, 9, 0, 0, 0}),
                                   bytes({'P', 3, 16, 6, 0, 1, 0, 0}), bytes({'P', 3, 17, 7, 0xFF, 0xFF, 0, 0})});
}

TEST_CASE("SynScan wrapper - a west longitude and a zone west of UTC read back negative and write as 256 less",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    handset.set_answer([](const std::string& chunk) {
        if (chunk == "w") return bytes({33, 30, 0, 1, 70, 15, 0, 1}) + "#";    // 33 deg 30' S, 70 deg 15' W
        if (chunk == "h") return bytes({22, 5, 9, 11, 29, 26, 251, 0}) + "#";  // 22:05:09 29 Nov 2026, UTC-5
        return std::string("#");
    });
    const auto site = wrapper.get_location();
    CHECK(site.latitude_degrees == -33.5);
    CHECK(site.longitude_degrees == -70.25);
    const auto time = wrapper.get_time();
    CHECK(time.hour == 22);
    CHECK(time.day == 29);
    CHECK(time.timezone_offset_minutes == -300);

    handset.set_answer([](const std::string&) { return std::string("#"); });
    alpacacore::vendor::synscan::TimeInfo west;
    west.hour = 1;
    west.minute = 2;
    west.second = 3;
    west.month = 4;
    west.day = 5;
    west.year = 26;
    west.timezone_offset_minutes = -300;
    west.dst_enabled = true;
    wrapper.set_time(west);
    CHECK(handset.sent() == std::vector<std::string>{bytes({'H', 1, 2, 3, 4, 5, 26, 251, 1})});
}

TEST_CASE("SynScan wrapper - a reply past the read cap throws and a raw command goes out as given",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    handset.set_answer([](const std::string& chunk) {
        if (chunk == "V") return std::string(70000, '0');  // no '#' within the 65536-byte cap
        return std::string("raw#");
    });
    try {
        (void)wrapper.send_command("V", true, 2000);
        FAIL("a runaway reply did not throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "SynScan response too long");
    }
    wrapper.disconnect();  // the rest of the runaway reply is still queued: start a fresh session
    REQUIRE(wrapper.connect(handset.info()));
    handset.set_answer([](const std::string&) { return std::string("raw#"); });
    CHECK(wrapper.send_raw_command(bytes({'P', 1, 16, 254, 0, 0, 0, 2}), true, 0) == "raw");
    CHECK(handset.sent() == std::vector<std::string>{bytes({'P', 1, 16, 254, 0, 0, 0, 2})});
}

TEST_CASE("SynScan wrapper - a reply of exactly the read cap with no terminator inside it throws",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    handset.set_answer([](const std::string&) { return std::string(65536, '0') + "#"; });  // the '#' is byte 65537
    try {
        (void)wrapper.send_command("V", true, 2000);
        FAIL("a reply past the cap did not throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "SynScan response too long");
    }
}

TEST_CASE("SynScan wrapper - an expired echo read retries before taking another queued token",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    auto info = handset.info();
    info.response_timeout_ms = 0;
    WrapperSession session(info);
    // Queue the mismatch and the matching byte together as the echo goes out (what is there before it is dropped,
    // #3710). A zero-time read can still take queued bytes, but the budget for reading past the mismatch is already
    // spent. Fail the retry to tell the two apart.
    handset.set_answer([](const std::string& command) { return command == "V" ? "042A00#" : ""; });
    REQUIRE(wrapper.send_command("V", true, 1000) == "042A00");  // the server has the connection: push() reaches it
    int attempts = 0;
    alpacacore::test::SendFaultGuard<SynScanProtocolWrapper> retry(EHOSTUNREACH, [&](const std::string& command) {
        if (command != "KB") return false;
        if (++attempts == 1) handset.server.push("X#B#");
        return attempts == 2;
    });
    retry.arm();
    CHECK_FALSE(wrapper.echo_test());
    CHECK(retry.failed() == 1);
}

TEST_CASE("SynScan wrapper - a peer closing during a binary reply releases the link and records the hangup",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    handset.server.hang_up_on("h", false);
    alpacacore::test::require_alpaca_error([&] { (void)wrapper.get_time(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault().find("network link lost (hangup)") != std::string::npos);
}

TEST_CASE("SynScan wrapper - a binary reply is drained by one byte whatever it is", "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    const std::string payload = bytes({12, 34, 56, 10, 25, 26, 0, 0});
    for (const char drain : {'X', '\n'}) {  // not a '#': a line feed is the drain byte, not framing to skip
        INFO("drain byte " << static_cast<int>(drain));
        handset.set_answer([&](const std::string&) { return payload + drain; });
        const auto start = std::chrono::steady_clock::now();
        CHECK(wrapper.get_time().minute == 34);
        // The drain takes the byte at once; waiting for a '#' that never comes would take a whole 200 ms read slice.
        CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(150));
    }
}

// A reply byte that starts past the response timeout is still taken for one read slice: 100 ms over serial, 200 ms
// over TCP. The handset answers 150 ms past the 300 ms timeout.
TEST_CASE("SynScan wrapper - a late byte is waited for 200 ms over TCP", "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    handset.set_answer([](const std::string&) {
        std::this_thread::sleep_for(std::chrono::milliseconds(450));
        return std::string("#");
    });
    CHECK_NOTHROW(wrapper.send_command("Late", true, 300));
}

TEST_CASE("SynScan wrapper - a late byte is waited for 100 ms over serial", "[synscan][wrapper][serial][unit]") {
    alpacacore::test::PtyResponder device(
        [](const std::string&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(450));
            return std::string("#");
        },
        "SynScan handset");
    WrapperSession session(serial_info(device.slave_path()));
    CHECK_THROWS_AS(SynScanProtocolWrapper::instance().send_command("Late", true, 300), alpacacore::AlpacaException);
}

// A peer that never reads fills the socket buffers; the send then gives up after SO_SNDTIMEO (200 ms) plus the 2 s
// partial-send retry budget. A peer reset at 8 s stands in for "never": it ends a send that has no timeout.
TEST_CASE("SynScan wrapper - a send to a peer that stopped reading gives up in a few seconds",
          "[synscan][wrapper][network][unit]") {
    const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(listener >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    REQUIRE(::bind(listener, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    REQUIRE(::listen(listener, 1) == 0);
    socklen_t len = sizeof(addr);
    REQUIRE(::getsockname(listener, reinterpret_cast<sockaddr*>(&addr), &len) == 0);
    ConnectionInfo info;
    info.type = ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = ntohs(addr.sin_port);

    WrapperSession session(info);
    const int peer = ::accept(listener, nullptr, nullptr);
    REQUIRE(peer >= 0);
    std::atomic<bool> done{false};
    std::thread reset([&] {
        for (int i = 0; i < 800 && !done.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        ::close(peer);
    });
    const auto start = std::chrono::steady_clock::now();
    CHECK_THROWS_AS(
        SynScanProtocolWrapper::instance().send_command(std::string(std::size_t{32} << 20, 'x'), true, 1000),
        alpacacore::AlpacaException);
    const auto took = std::chrono::steady_clock::now() - start;
    done = true;
    reset.join();
    CHECK(took < std::chrono::seconds(4));
    ::close(listener);
}

TEST_CASE("SynScan wrapper - a version reply reads as three hex pairs and a short or blank one reads 0.0.0",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    auto version_of = [&](const std::string& reply) {
        handset.set_answer([reply](const std::string&) { return reply + "#"; });
        return wrapper.get_handset_firmware_version();
    };
    CHECK(version_of("030900") == "3.9.0");
    CHECK(version_of("042A") == "0.0.0");    // under six bytes: no version
    CHECK(version_of("      ") == "0.0.0");  // six bytes that hold no hex digit at all
}

TEST_CASE("SynScan wrapper - a connect clears an interrupt left raised by the last session",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    REQUIRE(wrapper.connect(handset.info()));
    wrapper.set_interrupt(true);
    wrapper.disconnect();
    WrapperSession session(handset.info());
    handset.set_answer([](const std::string&) { return std::string("042A00#"); });
    CHECK(wrapper.send_command("V", true, 300) == "042A00");
}

TEST_CASE("SynScan wrapper - a network disconnect closes the socket so the peer sees the end of the stream",
          "[synscan][wrapper][unit]") {
    const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(listener >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    REQUIRE(::bind(listener, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    REQUIRE(::listen(listener, 1) == 0);
    socklen_t len = sizeof(addr);
    REQUIRE(::getsockname(listener, reinterpret_cast<sockaddr*>(&addr), &len) == 0);
    ConnectionInfo info;
    info.type = ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = ntohs(addr.sin_port);

    WrapperSession session(info);
    const int peer = ::accept(listener, nullptr, nullptr);
    REQUIRE(peer >= 0);
    SynScanProtocolWrapper::instance().disconnect();
    struct pollfd pfd {};
    pfd.fd = peer;
    pfd.events = POLLIN;
    CHECK(::poll(&pfd, 1, 1000) == 1);
    char byte = 0;
    CHECK(::recv(peer, &byte, 1, MSG_DONTWAIT) == 0);  // end of stream, not "would block"
    ::close(peer);
    ::close(listener);
}

TEST_CASE("SynScan wrapper - a blind command whose reply drain is interrupted does not throw",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    wrapper.set_interrupt(true);
    CHECK_NOTHROW(wrapper.send_command_blind(bytes({'P', 2, 16, 36, 4, 0, 0, 0})));
    wrapper.set_interrupt(false);
}

// #3371: a disconnect that interrupts a fixed-length reply ends the read as a closing link, not as a silent mount.
// Falsified by: synscan_protocol_wrapper.cpp read_response() dropping `if (r.outcome == Cancelled) throw_interrupted()`
// from its binary read (the exchange fails with "Timeout waiting for SynScan response").
TEST_CASE("SynScan wrapper - a fixed-length reply that a disconnect interrupts reports the closing link",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    handset.set_answer([](const std::string&) { return std::string(); });
    WrapperSession session(handset.info());
    wrapper.set_interrupt(true);
    std::string message;
    const int code = alpacacore::test::error_code_of([&] { (void)wrapper.get_tracking_mode(); }, &message);
    wrapper.set_interrupt(false);
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(message.find("the link is closing") != std::string::npos);
}

TEST_CASE("SynScan wrapper - a variable rate of exactly 1e-6 goes out as the slowest rate and zero sends both stops",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    wrapper.move_axis_variable_rate(0, 1e-6);
    CHECK(handset.sent() == std::vector<std::string>{bytes({'P', 3, 16, 6, 0, 1, 0, 0})});

    handset.set_answer([](const std::string&) { return std::string("#"); });
    wrapper.move_axis_variable_rate(0, 0.0);
    CHECK(handset.sent() ==
          std::vector<std::string>{bytes({'P', 3, 16, 6, 0, 0, 0, 0}), bytes({'P', 3, 16, 7, 0, 0, 0, 0}),
                                   bytes({'P', 2, 16, 36, 0, 0, 0, 0}), bytes({'P', 2, 16, 37, 0, 0, 0, 0})});
}

TEST_CASE("SynScan wrapper - a malformed position reply is retried once and then refused", "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    const std::vector<std::pair<std::string, std::string>> cases = {{"e", "34AB0500,12CE0500#"},
                                                                    {"z", "8A4FDA00,0D527400#"}};
    for (const auto& [command, valid] : cases) {
        INFO(command);
        const auto read = [&] { return command == "e" ? wrapper.get_ra_dec_raw(true) : wrapper.get_alt_az_raw(true); };
        auto calls = std::make_shared<std::atomic<int>>(0);
        handset.set_answer([calls, valid = valid](const std::string&) {
            return calls->fetch_add(1) == 0 ? std::string("garbage#") : valid;
        });
        const auto pair = read();  // the second reply is good
        CHECK(pair.first != 0);
        CHECK(handset.sent() == std::vector<std::string>{command, command});

        handset.set_answer([](const std::string&) { return std::string("garbage#"); });
        try {
            (void)read();
            FAIL("a position reply that never parsed was accepted");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(std::string(e.what()).find("Invalid SynScan") == 0);
        }
        CHECK(handset.sent() == std::vector<std::string>{command, command});  // two tries, not three
    }
}

TEST_CASE("SynScan wrapper - a northern site and the largest positive zone byte read back as sent",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;
    WrapperSession session(handset.info());
    handset.set_answer([](const std::string& chunk) {
        if (chunk == "w") return bytes({51, 28, 40, 0, 0, 0, 5, 1}) + "#";  // 51 deg 28' 40" N, 0 deg 0' 5" W
        if (chunk == "h") return bytes({1, 2, 3, 4, 5, 26, 127, 0}) + "#";
        return std::string("#");
    });
    CHECK(wrapper.get_location().latitude_degrees == Catch::Approx(51.0 + 28.0 / 60.0 + 40.0 / 3600.0));
    CHECK(wrapper.get_time().timezone_offset_minutes == 127 * 60);
}

TEST_CASE("SynScan wrapper - a serial connect drops bytes queued on the port before it opened",
          "[synscan][wrapper][serial][unit]") {
    alpacacore::test::PtyResponder device(
        [](const std::string& chunk) { return chunk == "V" ? std::string("042A00#") : std::string(); },
        "SynScan handset");
    device.push("stale#");
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // let the line discipline queue it
    WrapperSession session(serial_info(device.slave_path()));
    CHECK(SynScanProtocolWrapper::instance().get_handset_firmware_version() == "4.42.0");
}

TEST_CASE("SynScan wrapper - an echo test stops reading past stale tokens once the response timeout is spent",
          "[synscan][wrapper][unit]") {
    auto& wrapper = SynScanProtocolWrapper::instance();
    RecordingHandset handset;  // response timeout 300 ms
    WrapperSession session(handset.info());
    auto calls = std::make_shared<std::atomic<int>>(0);
    // The first echo is wrong; the retry's is right and prompt.
    handset.set_answer([calls](const std::string&) { return std::string(calls->fetch_add(1) == 0 ? "X#" : "B#"); });
    // An empty token lands after the 300 ms the echo has, with the real echo right behind it. Both are late: the test
    // must give up and retry (a second K) rather than read on and accept the late echo.
    std::thread late([&] {
        while (handset.sent().empty()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        std::this_thread::sleep_for(std::chrono::milliseconds(380));
        handset.server.push("#B#");
    });
    const bool ok = wrapper.echo_test();
    late.join();
    CHECK(ok);
    // The retry took the queued echo, so it can return before the server logs its K.
    for (int i = 0; i < 100 && handset.sent().size() < 2; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(handset.sent() == std::vector<std::string>{"KB", "KB"});
}

TEST_CASE("SynScan wrapper - each listed baud rate sets the line, any other falls back to 9600",
          "[synscan][wrapper][serial][unit]") {
    alpacacore::test::PtyResponder device(alpacacore::test::answer_handset_echo, "SynScan handset");
    const std::vector<std::pair<int, speed_t>> rates = {
        {19200, B19200}, {38400, B38400}, {57600, B57600}, {115200, B115200}, {4800, B9600}};
    auto& wrapper = SynScanProtocolWrapper::instance();
    for (const auto& [rate, speed] : rates) {
        INFO(rate);
        ConnectionInfo info = serial_info(device.slave_path());
        info.baud_rate = rate;
        WrapperSession session(info);
        struct termios tty {};
        REQUIRE(tcgetattr(device.keepalive_fd(), &tty) == 0);  // the keep-alive fd shares the wrapper's termios
        CHECK(cfgetospeed(&tty) == speed);
    }
    CHECK_FALSE(wrapper.is_connected());
}

TEST_CASE("SynScan scan - by-id and raw nodes in order, held ports listed or skipped, non-handsets left out",
          "[synscan][wrapper][serial][scan]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeUsbSerialTree tree;
    auto found = probe_handset("042A00#");               // by-id, and again as a raw node (probed once)
    auto not_hex = probe_handset("0G2A00#");             // six bytes, not hex: a handset of unknown firmware
    auto nexstar = probe_handset(bytes({4, 42}) + "#");  // a NexStar's binary version: listed, firmware unknown
    auto short_reply = probe_handset("#");               // answers V with one byte: not a handset
    auto no_echo = probe_handset("042A00#");             // pulled on the echo
    no_echo->unplug_on([](const std::string& chunk) { return !chunk.empty() && chunk[0] == 'K'; });
    // The echo is answered, then its output is stopped, so the V write times out.
    std::unique_ptr<alpacacore::test::PtyResponder> stalled;
    stalled = std::make_unique<alpacacore::test::PtyResponder>(
        [&stalled](const std::string& chunk) {
            if (!chunk.empty() && chunk[0] == 'K') (void)::tcflow(stalled->keepalive_fd(), TCOOFF);
            return alpacacore::test::answer_handset_echo(chunk);
        },
        "SynScan handset");
    auto sibling = probe_handset("042A00#");    // the connected SynScan mount holds it
    auto other = probe_handset("042A00#");      // another kind of device holds it
    auto found_raw = probe_handset("030900#");  // a raw node whose sysfs descriptor is a Prolific
    auto raw_other = probe_handset("042A00#");  // a raw node another device holds
    auto unrelated = probe_handset("042A00#");  // would answer if the scan ignored its USB descriptor
    auto raw_plain = probe_handset("042A00#");  // a raw node with no USB descriptor

    tree.add_by_id_link("usb-Prolific_Technology_Inc._USB-Serial_A-if00-port0", found->slave_path());
    tree.add_by_id_link("usb-FTDI_FT232R_B-if00-port0", not_hex->slave_path());
    tree.add_by_id_link("usb-Silicon_Labs_CP2102_C-if00-port0", nexstar->slave_path());
    tree.add_by_id_link("usb-067b_2303_D-if00-port0", short_reply->slave_path());
    tree.add_by_id_link("usb-Prolific_PL2303_E-if00-port0", no_echo->slave_path());
    tree.add_by_id_link("usb-Prolific_USB_Serial_F-if00-port0", stalled->slave_path());
    tree.add_by_id_link("usb-Prolific_USB_Serial_G-if00-port0", sibling->slave_path());
    tree.add_by_id_link("usb-Prolific_USB_Serial_H-if00-port0", other->slave_path());
    tree.add_by_id_link("usb-Prolific_USB_Serial_I-if00-port0", (tree.dev() / "gone").string());  // unplugged
    tree.add_by_id_link("usb-Prolific_USB_Serial_K-if00-port0",
                        tree.add_port("notatty", "067b", "Prolific Technology Inc.", "USB-Serial Controller"));
    tree.add_by_id_link("usb-Arduino_Uno_J-if00-port0", found_raw->slave_path());  // not a candidate name
    tree.add_linked_port("ttyUSB0", found->slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller");
    tree.add_linked_port("ttyUSB1", found_raw->slave_path(), "067b", "Prolific Technology Inc.",
                         "USB-Serial Controller");
    tree.add_linked_port("ttyUSB2", raw_other->slave_path(), "067b", "Prolific Technology Inc.",
                         "USB-Serial Controller");
    tree.add_linked_port("ttyUSB4", unrelated->slave_path(), "2341", "Arduino", "Uno");
    std::filesystem::create_symlink(raw_plain->slave_path(), tree.dev() / "ttyUSB3");

    WrapperSession holder(serial_info(sibling->slave_path()));
    auto claim = alpacacore::util::SerialPortClaim::acquire(other->slave_path(),
                                                            alpacacore::util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim.held());
    auto raw_claim = alpacacore::util::SerialPortClaim::acquire(
        raw_other->slave_path(), alpacacore::util::SerialClaimKind::Link, "Other device");
    REQUIRE(raw_claim.held());

    using alpacacore::logging::LogLevel;
    const std::string prefix = "Found SynScan mount on " + sibling->slave_path() + " (HC firmware ";
    std::atomic<bool> logged_sibling{false};
    const alpacacore::test::CaseLogSink sink(
        LogLevel::Debug, [&](LogLevel level, std::string_view tag, std::string_view message) {
            if (level == LogLevel::Debug && tag == "SynScan" && message.starts_with(prefix)) logged_sibling = true;
        });
    const auto ports = sc::enumerate_synscan_ports(tree.roots());
    (void)::tcflow(stalled->keepalive_fd(), TCOON);

    REQUIRE(ports.size() == 5);
    CHECK(ports[0].port_path == not_hex->slave_path());
    CHECK(ports[0].firmware_version == "unknown");
    CHECK(ports[1].port_path == found->slave_path());
    CHECK(ports[1].device_id == "usb-Prolific_Technology_Inc._USB-Serial_A-if00-port0");
    CHECK(ports[1].firmware_version == "04.42.00");
    CHECK(ports[2].port_path == sibling->slave_path());
    CHECK_FALSE(logged_sibling.load());
    CHECK(ports[2].firmware_version.empty());  // listed, never probed
    CHECK(ports[3].port_path == nexstar->slave_path());
    CHECK(ports[3].firmware_version == "unknown");
    CHECK(ports[4].port_path == found_raw->slave_path());
    CHECK(ports[4].device_id.empty());
    CHECK(ports[4].firmware_version == "03.09.00");
    CHECK(found->received() == "KBV");  // the raw node of the same port was not probed again
    CHECK(short_reply->received() == "KBV");
    CHECK(stalled->received() == "KB");  // the V never left the stopped line
    CHECK(sibling->received().empty());
    CHECK(other->received().empty());
    CHECK(raw_other->received().empty());
    CHECK(raw_plain->received().empty());
    CHECK(unrelated->received().empty());
    CHECK(found_raw->received() == "KBV");  // not through its non-candidate by-id link
}

namespace {

const alpacacore::vendor::synscan::SynScanPortInfo* find_port(
    const std::vector<alpacacore::vendor::synscan::SynScanPortInfo>& ports, const std::string& path) {
    for (const auto& port : ports) {
        if (port.port_path == path) return &port;
    }
    return nullptr;
}

}  // namespace

TEST_CASE("SynScan scan - a cooked line or stray bytes or an odd version reply still finds the handset",
          "[synscan][wrapper][serial][scan]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeUsbSerialTree tree;
    auto cooked = probe_handset("042A00#");  // its line is left in canonical mode: the probe must make it raw
    struct termios tty {};
    REQUIRE(tcgetattr(cooked->keepalive_fd(), &tty) == 0);
    tty.c_lflag |= ICANON;
    REQUIRE(tcsetattr(cooked->keepalive_fd(), TCSANOW, &tty) == 0);
    auto stray_before_echo = probe_handset("042A00#");
    stray_before_echo->push("xy");
    // The echo reply carries trailing bytes that belong to neither the echo nor the version.
    alpacacore::test::PtyResponder stray_after_echo(
        [](const std::string& chunk) {
            if (chunk == "V") return std::string("042A00#");
            return chunk == "KB" ? std::string("B#xy") : alpacacore::test::answer_handset_echo(chunk);
        },
        "SynScan handset");
    auto line_break = probe_handset("04\r\n2A00#");  // CR LF inside the reply is kept, so it is not 7 hex digits
    auto two_bytes = probe_handset("A#");            // too short for a version, long enough to be a handset
    const std::string label = "usb-Prolific_USB_Serial_";
    tree.add_by_id_link(label + "A-if00-port0", cooked->slave_path());
    tree.add_by_id_link(label + "B-if00-port0", stray_before_echo->slave_path());
    tree.add_by_id_link(label + "C-if00-port0", stray_after_echo.slave_path());
    tree.add_by_id_link(label + "D-if00-port0", line_break->slave_path());
    tree.add_by_id_link(label + "E-if00-port0", two_bytes->slave_path());

    const auto ports = sc::enumerate_synscan_ports(tree.roots());

    REQUIRE(ports.size() == 5);
    for (const auto* handset : {cooked.get(), stray_before_echo.get(), &stray_after_echo}) {
        const auto* port = find_port(ports, handset->slave_path());
        REQUIRE(port != nullptr);
        CHECK(port->firmware_version == "04.42.00");
    }
    for (const auto* handset : {line_break.get(), two_bytes.get()}) {
        const auto* port = find_port(ports, handset->slave_path());
        REQUIRE(port != nullptr);
        CHECK(port->firmware_version == "unknown");
    }
}

TEST_CASE("SynScan scan - a handset above ttyUSB9 answers and an unplugged handset is omitted",
          "[synscan][wrapper][serial][scan]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeUsbSerialTree tree;
    auto first = probe_handset("042A00#");
    auto pulled = probe_handset("042A00#");  // pulled on the echo
    pulled->unplug_on([](const std::string& chunk) { return !chunk.empty() && chunk[0] == 'K'; });
    auto beyond = probe_handset("042A00#");
    // No by-id links: only the raw-node scan can find these.
    tree.add_linked_port("ttyUSB0", first->slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller");
    tree.add_linked_port("ttyUSB1", pulled->slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller");
    tree.add_linked_port("ttyUSB10", beyond->slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller");

    using alpacacore::logging::LogLevel;
    const std::string found = "Found SynScan mount on " + beyond->slave_path();
    const std::string details = found + " (HC firmware 04.42.00)";
    std::atomic<int> info_lines{0};
    std::atomic<bool> logged_version{false};
    const alpacacore::test::CaseLogSink sink(LogLevel::Debug,
                                             [&](LogLevel level, std::string_view tag, std::string_view message) {
                                                 if (tag != "SynScan" || (message != found && message != details))
                                                     return;
                                                 if (level == LogLevel::Info) ++info_lines;
                                                 if (level == LogLevel::Debug && message == details)
                                                     logged_version = true;
                                             });
    const auto ports = sc::enumerate_synscan_ports(tree.roots());

    CHECK(info_lines.load() == 1);
    CHECK(logged_version.load());
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].port_path == first->slave_path());
    CHECK(ports[0].firmware_version == "04.42.00");
    CHECK(ports[1].port_path == beyond->slave_path());
    CHECK(beyond->received() == "KBV");
}

TEST_CASE("SynScan auto-detect - resolves the mount at its index, refuses none and an index past the scan",
          "[synscan][wrapper][serial][scan]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::ScopedSerialScan scan(sc::set_synscan_scan_for_testing,
                                            [roots = tree.roots()] { return sc::enumerate_synscan_ports(roots); });
    try {
        (void)sc::resolve_synscan_serial_auto(0);
        FAIL("an empty scan resolved a mount");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == alpacacore::util::serial_auto_detect_failed_message("SynScan mount"));
    }

    auto handset = probe_handset("042A00#");
    tree.add_by_id_link("usb-Prolific_USB-Serial-if00-port0", handset->slave_path());
    for (const int index : {1, -1}) {
        INFO(index);
        try {
            (void)sc::resolve_synscan_serial_auto(index);
            FAIL("an index outside the scan resolved a mount");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(std::string(e.what()) == "Mount index " + std::to_string(index) + " out of range (found 1 mount(s))");
        }
    }
    const auto conn = sc::resolve_synscan_serial_auto(0);
    CHECK(conn.type == ConnectionType::Serial);
    CHECK(conn.port_path == handset->slave_path());
}

TEST_CASE("SynScan auto factory - Connect scans for the configured mount index", "[synscan][serial][scan]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::ScopedSerialScan scan(sc::set_synscan_scan_for_testing,
                                            [roots = tree.roots()] { return sc::enumerate_synscan_ports(roots); });
    auto handset = probe_handset("042A00#");
    tree.add_by_id_link("usb-Prolific_USB-Serial-if00-port0", handset->slave_path());

    auto driver = sc::create_synscan_telescope_auto(0, 1);
    CHECK(handset->received().empty());
    std::string message;
    REQUIRE(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) != 0);
    CHECK(message.find("Mount index 1 out of range (found 1 mount(s))") != std::string::npos);
    CHECK(handset->received() == "KBV");
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("SynScan catalog - an empty connectionType scans for the handset", "[synscan][catalog][serial][scan]") {
    namespace cat = alpacacore::catalog;
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::ScopedSerialScan scan(sc::set_synscan_scan_for_testing,
                                            [roots = tree.roots()] { return sc::enumerate_synscan_ports(roots); });
    auto handset = probe_handset("042A00#");
    tree.add_by_id_link("usb-Prolific_USB-Serial-if00-port0", handset->slave_path());
    cat::DeviceCatalog catalog;
    cat::register_builtin_schemas(catalog);
    cat::register_builtin_factories(catalog);
    cat::DeviceConfig config;
    config.set("connectionType", std::string{});

    auto driver = catalog.create(cat::DeviceKey{"synscan", alpacacore::DeviceType::Telescope}, config, 0);

    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(handset->received().substr(0, 3) == "KBV");
    REQUIRE(alpacacore::test::settle_connected(*driver, false));
}
