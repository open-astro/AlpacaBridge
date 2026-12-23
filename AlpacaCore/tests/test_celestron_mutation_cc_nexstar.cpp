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

// CelestronProtocolWrapper (NexStar hand controller) and its serial probe cases from the #3274 Mull survivor triage
// (group CC): the probe's line settings and flushes, connect and disconnect bookkeeping, the TCP socket options and
// read slice, the reply length cap and the bytes of the pass-through frames.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_pty_write.h"
#include "fake_usb_serial_tree.h"
#include "pty_responder.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace cel = alpacacore::vendor::celestron;
using std::chrono::milliseconds;

// A NexStar hand controller for the scan's probe: `K` gets `echo`, `V` gets `version`.
class Handset {
public:
    Handset(std::string echo, std::string version)
        : echo_(std::move(echo)),
          version_(std::move(version)),
          device_([this](const std::string& chunk) { return answer(chunk); }, "Celestron CC handset") {}

    std::string slave_path() const { return device_.slave_path(); }
    int keepalive_fd() const { return device_.keepalive_fd(); }
    void push(const std::string& bytes) { device_.push(bytes); }

private:
    std::string answer(const std::string& chunk) const {
        if (chunk.size() >= 2 && chunk[0] == 'K') return echo_;
        if (chunk == "V") return version_;
        return "";
    }

    const std::string echo_;
    const std::string version_;
    alpacacore::test::PtyResponder device_;
};

// The NexStar wrapper (a process singleton) connected to a pty that answers every chunk with the reply set last.
class Wire {
public:
    explicit Wire(int response_timeout_ms = 500)
        : device_([this](const std::string&) { return reply_now(); }, "Celestron CC wire") {
        wrapper.disconnect();
        cel::ConnectionInfo info;
        info.type = cel::ConnectionType::Serial;
        info.port_path = device_.slave_path();
        info.response_timeout_ms = response_timeout_ms;
        REQUIRE(wrapper.connect(info));
    }
    ~Wire() { wrapper.disconnect(); }
    Wire(const Wire&) = delete;
    Wire& operator=(const Wire&) = delete;

    void reply(std::string bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        reply_ = std::move(bytes);
    }
    // What the handset received since the last call.
    std::string take() {
        const std::string all = device_.received();
        std::string fresh = all.substr(seen_);
        seen_ = all.size();
        return fresh;
    }

    cel::CelestronProtocolWrapper& wrapper = cel::CelestronProtocolWrapper::instance();

private:
    std::string reply_now() {
        std::lock_guard<std::mutex> lock(mutex_);
        return reply_;
    }

    std::mutex mutex_;
    std::string reply_ = "#";
    std::size_t seen_ = 0;
    alpacacore::test::PtyResponder device_;
};

// A pass-through frame: P, length, device, command, three data bytes and the reply length.
std::string pass_through(int length, int device, int command, int a = 0, int b = 0, int c = 0, int reply = 0) {
    return std::string{'P',
                       static_cast<char>(length),
                       static_cast<char>(device),
                       static_cast<char>(command),
                       static_cast<char>(a),
                       static_cast<char>(b),
                       static_cast<char>(c),
                       static_cast<char>(reply)};
}

cel::ConnectionInfo network(int port, int response_timeout_ms = 500) {
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = response_timeout_ms;
    return info;
}

// Restores the real send() however a case ends.
struct ScopedSend {
    explicit ScopedSend(alpacacore::util::SendFn fn) : old(alpacacore::util::send_syscall_for_testing().exchange(fn)) {}
    ~ScopedSend() { alpacacore::util::send_syscall_for_testing().store(old); }
    ScopedSend(const ScopedSend&) = delete;
    ScopedSend& operator=(const ScopedSend&) = delete;
    alpacacore::util::SendFn old;
};

std::atomic<long> g_rcv_usec{-1};
std::atomic<long> g_snd_usec{-1};

long timeout_usec(int fd, int option) {
    timeval value{};
    socklen_t size = sizeof(value);
    if (::getsockopt(fd, SOL_SOCKET, option, &value, &size) != 0) return -2;
    return static_cast<long>(value.tv_sec) * 1000000L + static_cast<long>(value.tv_usec);
}

}  // namespace

// Falsified by: celestron_protocol_wrapper.cpp probe_nexstar_port() not configuring the line (9600 baud), not
// flushing stale input before the echo or before the version query, or skipping CR/LF bytes in the binary replies
// (firmware 4.10's minor byte is a line feed).
TEST_CASE("Celestron scan - the probe sets 9600 baud, flushes stale input and keeps a line-feed version byte",
          "[celestron][telescope][unit][fake][scan][mutation]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Handset stale("B#", std::string{'\x05', '\x10', '#'});      // stale bytes wait in its input before the probe
    Handset chatty("B#ZZZ", std::string{'\x05', '\x10', '#'});  // more bytes right behind its echo
    Handset line_feed("B#", std::string{'\x04', '\x0a', '#'});  // firmware 4.10
    Handset unrelated("B#", std::string{'\x05', '\x10', '#'});
    struct termios tty {};
    REQUIRE(::tcgetattr(stale.keepalive_fd(), &tty) == 0);
    ::cfsetispeed(&tty, B38400);
    ::cfsetospeed(&tty, B38400);
    REQUIRE(::tcsetattr(stale.keepalive_fd(), TCSANOW, &tty) == 0);
    stale.push("Z#");
    tree.add_by_id_link("usb-Prolific_A-if00-port0", stale.slave_path());
    tree.add_by_id_link("usb-Prolific_B-if00-port0", chatty.slave_path());
    tree.add_by_id_link("usb-Prolific_C-if00-port0", line_feed.slave_path());

    // The raw USB port would echo correctly if the scan ignored its unrelated descriptor.
    tree.add_linked_port("ttyUSB0", unrelated.slave_path(), "1234", "Other", "Weather station");
    std::atomic<int> discoveries{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message.starts_with("Found NexStar mount on ")) ++discoveries;
    });
    const auto ports = cel::enumerate_celestron_ports(tree.roots());
    CHECK(discoveries.load() == 3);

    REQUIRE(ports.size() == 3);
    CHECK(ports[0].port_path == stale.slave_path());
    CHECK(ports[0].firmware_version == "5.16");
    CHECK(ports[1].firmware_version == "5.16");
    CHECK(ports[2].firmware_version == "4.10");
    REQUIRE(::tcgetattr(stale.keepalive_fd(), &tty) == 0);
    CHECK(::cfgetispeed(&tty) == B9600);
    CHECK(::cfgetospeed(&tty) == B9600);
}

// Falsified by: celestron_protocol_wrapper.cpp connect() going on past an empty port or host (it then refuses the
// held link as a second mount), not clearing the last connect error, or not clearing the last loss reason.
TEST_CASE("Celestron NexStar wrapper - connect checks its target first and starts with no stale error or fault",
          "[celestron][telescope][protocol][unit][mutation]") {
    auto& wrapper = cel::CelestronProtocolWrapper::instance();
    {
        Wire wire;
        cel::ConnectionInfo serial;
        serial.type = cel::ConnectionType::Serial;
        CHECK_FALSE(wrapper.connect(serial));
        cel::ConnectionInfo empty_host;
        empty_host.type = cel::ConnectionType::Network;
        CHECK_FALSE(wrapper.connect(empty_host));
        CHECK(wrapper.is_connected());
    }

    cel::ConnectionInfo missing;
    missing.type = cel::ConnectionType::Serial;
    missing.port_path = "/nonexistent/celestron-cc-port";
    CHECK_FALSE(wrapper.connect(missing));
    CHECK_FALSE(wrapper.last_connect_error().empty());

    alpacacore::test::PtyResponder first([](const std::string&) { return std::string("#"); }, "Celestron CC first");
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Serial;
    info.port_path = first.slave_path();
    info.response_timeout_ms = 500;
    REQUIRE(wrapper.connect(info));
    CHECK(wrapper.last_connect_error().empty());

    first.unplug();
    alpacacore::test::require_alpaca_error([&] { (void)wrapper.send_command("x"); }, AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_fault().empty());

    alpacacore::test::PtyResponder second([](const std::string&) { return std::string("#"); }, "Celestron CC second");
    info.port_path = second.slave_path();
    REQUIRE(wrapper.connect(info));
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_fault().empty());
    wrapper.disconnect();
}

// Falsified by: celestron_protocol_wrapper.cpp disconnect_locked() not closing the TCP socket, or disconnect_network()
// closing only an invalid fd.
TEST_CASE("Celestron NexStar wrapper - a disconnect closes the TCP connection",
          "[celestron][telescope][protocol][tcp][mutation]") {
    alpacacore::test::ScopedTestFdAlias saved_input(STDIN_FILENO, STDERR_FILENO);
    // Accept only after the client connects. A blocking accept on another thread can reserve descriptor zero.
    const int listener = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    REQUIRE(listener >= 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t size = sizeof(address);
    REQUIRE(::bind(listener, reinterpret_cast<sockaddr*>(&address), size) == 0);
    REQUIRE(::listen(listener, 1) == 0);
    REQUIRE(::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &size) == 0);

    auto& wrapper = cel::CelestronProtocolWrapper::instance();
    wrapper.disconnect();
    REQUIRE(::close(STDIN_FILENO) == 0);  // give the client's socket descriptor zero
    REQUIRE(wrapper.connect(network(ntohs(address.sin_port))));
    CHECK(::fcntl(STDIN_FILENO, F_GETFD) >= 0);
    pollfd incoming{listener, POLLIN, 0};
    REQUIRE(::poll(&incoming, 1, 1000) == 1);
    const int peer = ::accept4(listener, nullptr, nullptr, SOCK_CLOEXEC);
    REQUIRE(peer >= 0);
    wrapper.disconnect();

    CHECK(::fcntl(STDIN_FILENO, F_GETFD) == -1);
    pollfd closed{peer, POLLIN, 0};
    const int ready = ::poll(&closed, 1, 1000);  // real time, bounded: the FIN is already on its way
    char byte = 0;
    const ssize_t got = ready > 0 ? ::recv(peer, &byte, 1, MSG_DONTWAIT) : -1;
    CHECK(ready == 1);
    CHECK(got == 0);
    ::close(peer);
    ::close(listener);
}

// Falsified by: celestron_protocol_wrapper.cpp configure_network_timeouts() setting another receive or send timeout
// than 200 ms, or none.
TEST_CASE("Celestron NexStar wrapper - the TCP socket has 200 ms send and receive timeouts",
          "[celestron][telescope][protocol][tcp][mutation]") {
    // The kernel keeps a socket timeout in clock ticks: what it reads back for 200 ms on this host.
    const int reference = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    REQUIRE(reference >= 0);
    timeval wanted{};
    wanted.tv_usec = 200000;
    REQUIRE(::setsockopt(reference, SOL_SOCKET, SO_RCVTIMEO, &wanted, sizeof(wanted)) == 0);
    const long expected = timeout_usec(reference, SO_RCVTIMEO);
    ::close(reference);
    CHECK(expected > 0);

    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    auto& wrapper = cel::CelestronProtocolWrapper::instance();
    wrapper.disconnect();
    REQUIRE(wrapper.connect(network(server.port())));
    g_rcv_usec.store(-1);
    g_snd_usec.store(-1);
    {
        ScopedSend spy([](int fd, const void* data, std::size_t length, int flags) -> ssize_t {
            g_rcv_usec.store(timeout_usec(fd, SO_RCVTIMEO));
            g_snd_usec.store(timeout_usec(fd, SO_SNDTIMEO));
            return ::send(fd, data, length, flags);
        });
        CHECK(wrapper.send_command("x") == "0");
    }
    wrapper.disconnect();
    CHECK(g_rcv_usec.load() == expected);
    CHECK(g_snd_usec.load() == expected);
}

// Falsified by: celestron_protocol_wrapper.cpp fail_link_if_gone_locked() taking every failed TCP send for a lost
// link, not only a hangup errno.
TEST_CASE("Celestron NexStar wrapper - a TCP send that fails without a hangup keeps the link",
          "[celestron][telescope][protocol][tcp][mutation]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    auto& wrapper = cel::CelestronProtocolWrapper::instance();
    wrapper.disconnect();
    REQUIRE(wrapper.connect(network(server.port())));
    int code = -1;
    {
        ScopedSend full([](int, const void*, std::size_t, int) -> ssize_t {
            errno = ENOBUFS;
            return -1;
        });
        code = alpacacore::test::error_code_of([&] { (void)wrapper.send_command("x"); });
    }
    CHECK(code != -1);
    CHECK(code != AlpacaError::NotConnected);
    CHECK(wrapper.link_alive());
    CHECK(wrapper.is_connected());
    CHECK(wrapper.send_command("x") == "0");
    wrapper.disconnect();
}

// Falsified by: celestron_protocol_wrapper.cpp read_slice() giving TCP the 100 ms serial slice: the wait for a
// binary reply's terminator is one 200 ms socket read slice.
TEST_CASE("Celestron NexStar wrapper - a binary reply's terminator is awaited for one 200 ms TCP slice",
          "[celestron][telescope][protocol][tcp][mutation]") {
    alpacacore::test::FakeMountServer server([](const std::string& chunk) {
        return chunk == "m" ? std::string("\x17") : std::string("#");  // no terminator after the model byte
    });
    REQUIRE(server.ok());
    auto& wrapper = cel::CelestronProtocolWrapper::instance();
    wrapper.disconnect();
    REQUIRE(wrapper.connect(network(server.port(), 50)));
    const auto started = std::chrono::steady_clock::now();
    CHECK(wrapper.get_model_id() == 0x17);
    CHECK(std::chrono::steady_clock::now() - started >= milliseconds(180));
    wrapper.disconnect();
}

// Falsified by: celestron_protocol_wrapper.cpp read_response() capping a reply at more than 65536 bytes, or
// send_command_blind() rethrowing every drain error, not only a lost link's (the blind command's own oversized reply).
TEST_CASE("Celestron NexStar wrapper - a reply that reaches 65536 bytes without its terminator is too long",
          "[celestron][telescope][protocol][tcp][mutation]") {
    alpacacore::test::FakeMountServer server([](const std::string& chunk) {
        const std::string oversized = std::string(65536, 'a') + "#";
        return chunk == "Q" || chunk == "B" ? oversized : std::string("#");
    });
    REQUIRE(server.ok());
    auto& wrapper = cel::CelestronProtocolWrapper::instance();
    wrapper.disconnect();
    REQUIRE(wrapper.connect(network(server.port(), 5000)));
    std::string message;
    (void)alpacacore::test::error_code_of([&] { (void)wrapper.send_command("Q"); }, &message);
    CHECK(message == "Celestron response too long");
    wrapper.disconnect();

    // The same oversized reply is optional for a blind command and does not mean the link was lost. It answers the
    // blind command itself: the input is dropped before every send, so a reply queued earlier never reaches the drain.
    REQUIRE(wrapper.connect(network(server.port(), 5000)));
    CHECK_NOTHROW(wrapper.send_command_blind("B"));
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
    CHECK(wrapper.send_command("x").empty());  // what the drain left is dropped before the next send
    wrapper.disconnect();
}

// Falsified by: celestron_protocol_wrapper.cpp drain_hash_terminator() reading up to a terminator, or skipping CR/LF,
// instead of discarding the one byte after a binary payload: a reply with no '#' then waits out its deadline.
TEST_CASE("Celestron NexStar wrapper - only the one byte after a binary payload is drained",
          "[celestron][telescope][protocol][unit][mutation]") {
    Wire wire(1500);  // a drain that waits for a terminator runs to this deadline
    for (const std::string& tail : {std::string("Q"), std::string("\n")}) {
        CAPTURE(tail);
        wire.reply("\x17" + tail);
        const auto started = std::chrono::steady_clock::now();
        CHECK(wire.wrapper.get_model_id() == 0x17);
        CHECK(std::chrono::steady_clock::now() - started < milliseconds(600));
    }
}

// Falsified by: celestron_protocol_wrapper.cpp get_time() reading a time-zone byte of 127 as negative, or
// get_location() getting the minutes, the seconds or the east/west sign wrong.
TEST_CASE("Celestron NexStar wrapper - time zone 127 and the site's minutes, seconds and hemispheres",
          "[celestron][telescope][protocol][unit][mutation]") {
    Wire wire;
    wire.reply(std::string{1, 2, 3, 4, 5, 26, 127, 0, '#'});
    const auto time = wire.wrapper.get_time();
    CHECK(time.hour == 1);
    CHECK(time.minute == 2);
    CHECK(time.second == 3);
    CHECK(time.month == 4);
    CHECK(time.day == 5);
    CHECK(time.year == 26);
    CHECK(time.timezone_offset_minutes == 127 * 60);
    CHECK_FALSE(time.dst_enabled);

    const double latitude = 33.0 + 20.0 / 60.0 + 36.0 / 3600.0;
    const double longitude = 117.0 + 30.0 / 60.0 + 45.0 / 3600.0;
    wire.reply(std::string{33, 20, 36, 0, 117, 30, 45, 0, '#'});
    auto site = wire.wrapper.get_location();
    CHECK(std::abs(site.latitude_degrees - latitude) < 1e-9);
    CHECK(std::abs(site.longitude_degrees - longitude) < 1e-9);
    wire.reply(std::string{33, 20, 36, 1, 117, 30, 45, 1, '#'});
    site = wire.wrapper.get_location();
    CHECK(std::abs(site.latitude_degrees + latitude) < 1e-9);
    CHECK(std::abs(site.longitude_degrees + longitude) < 1e-9);
}

// Falsified by: celestron_protocol_wrapper.cpp move_axis_variable_rate() taking 1e-6 deg/s for a stop or sending one
// zero-rate direction only; is_level_done(), is_slew_done(), set_autoguide_rate() or mc_set_position() addressing the
// other axis or getting a data byte wrong (the percent scale, the 255 cap, the position's three bytes).
TEST_CASE("Celestron NexStar wrapper - the motion, status and guide-rate pass-through frames byte for byte",
          "[celestron][telescope][protocol][unit][mutation]") {
    Wire wire;
    auto& w = wire.wrapper;
    w.move_axis_variable_rate(0, 1e-6);
    CHECK(wire.take() == pass_through(3, 16, 6, 0, 1));
    w.move_axis_variable_rate(1, 0.0);
    CHECK(wire.take() ==
          pass_through(3, 17, 6) + pass_through(3, 17, 7) + pass_through(2, 17, 36) + pass_through(2, 17, 37));
    w.set_autoguide_rate(0, 50.0);
    CHECK(wire.take() == pass_through(2, 0x10, 0x46, 128));
    w.set_autoguide_rate(1, 100.0);
    CHECK(wire.take() == pass_through(2, 0x11, 0x46, 255));
    w.mc_set_position(0, 0x123456);
    CHECK(wire.take() == pass_through(3, 0x10, 0x04, 0x12, 0x34, 0x56));
    wire.reply("\xff#");
    CHECK(w.is_level_done(0));
    CHECK(wire.take() == pass_through(1, 16, 0x12, 0, 0, 0, 1));
    CHECK(w.is_slew_done(0));
    CHECK(wire.take() == pass_through(1, 0x10, 0x13, 0, 0, 0, 1));
}

// Falsified by: celestron_protocol_wrapper.cpp mc_goto_fast() or goto_ra_dec_raw() not checking the GOTO's '#'.
TEST_CASE("Celestron NexStar wrapper - a GOTO answered with anything but a bare # is not confirmed",
          "[celestron][telescope][protocol][unit][mutation]") {
    Wire wire;
    wire.reply("x#");
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { wire.wrapper.mc_goto_fast(0, 0x400000); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message.find("GOTO not confirmed") != std::string::npos);
    CHECK(alpacacore::test::error_code_of([&] { wire.wrapper.goto_ra_dec_raw(0x4000, 0x2000, false); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message.find("GOTO not confirmed") != std::string::npos);
}

// Falsified by: celestron_protocol_wrapper.cpp get_device_firmware() not reading the major or the minor byte.
TEST_CASE("Celestron NexStar wrapper - a bus probe reads each device's major and minor version bytes",
          "[celestron][telescope][protocol][unit][mutation]") {
    Wire wire;
    wire.reply("\x07\x0b#");
    const auto devices = wire.wrapper.probe_bus();
    REQUIRE(devices.size() == 14);
    for (const auto& device : devices) {
        CAPTURE(device.address);
        CHECK(device.firmware_version == "7.11");
    }
}
