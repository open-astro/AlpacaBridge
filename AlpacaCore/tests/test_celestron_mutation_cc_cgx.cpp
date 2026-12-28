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

// CelestronCgxProtocol cases from the #3274 Mull survivor triage (group CC): the line settings, the transport named in
// every error, the TCP re-send and axis-status rules at their boundaries, the endpoint claim and the I/O seam's
// partial writes and poll results. The TCP retry point and the backlog drain are wire timing (steady_clock), so the
// TCP cases wait real, bounded time.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/tcp_connect.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "cgx_tcp_input.h"
#include "driver_rig.h"
#include "fake_celestron_aux_tcp_adapter.h"
#include "fake_celestron_cgx_mount.h"
#include "fake_pty_write.h"
#include "fake_usb_serial_tree.h"
#include "pty_responder.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakeCelestronAuxTcpAdapter;
using alpacacore::test::FakeCelestronCgxMount;
using alpacacore::test::require_alpaca_error;
using alpacacore::vendor::celestron::AuxFrame;
using alpacacore::vendor::celestron::AuxLinkSpeed;
using alpacacore::vendor::celestron::CelestronCgxProtocol;
using alpacacore::vendor::celestron::CgxAxis;
using alpacacore::vendor::celestron::detail::cgx_posix_io;
using alpacacore::vendor::celestron::detail::CgxIoOps;
using Fault = FakeCelestronAuxTcpAdapter::Fault;
using std::chrono::milliseconds;

constexpr std::uint8_t kRa = 0x10;
constexpr std::uint8_t kDec = 0x11;

AuxFrame request(std::uint8_t destination, std::uint8_t command, std::vector<std::uint8_t> payload = {}) {
    return AuxFrame{.source = 0x00, .destination = destination, .command = command, .payload = std::move(payload)};
}

void connect(CelestronCgxProtocol& protocol, const FakeCelestronAuxTcpAdapter& adapter) {
    REQUIRE(adapter.ok());
    protocol.connect_tcp("127.0.0.1", adapter.port());
}

// The error `call` throws: its code and its whole text.
struct Thrown {
    int code = -1;
    std::string text;
};

Thrown thrown_by(const std::function<void()>& call) {
    Thrown result;
    result.code = alpacacore::test::error_code_of(call, &result.text);
    return result;
}

milliseconds since(std::chrono::steady_clock::time_point started) {
    return std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - started);
}

// A silent pty whose line settings a case reads and sets through the keep-alive slave fd.
struct SilentPort {
    alpacacore::test::PtyResponder device{[](const std::string&) { return std::string(); }, "CGX silent port"};

    // Cooked, 7E2 with hardware flow control and no CLOCAL at 38400 baud: nothing a raw 8N1 line keeps.
    void cook() const {
        struct termios tty {};
        REQUIRE(::tcgetattr(device.keepalive_fd(), &tty) == 0);
        tty.c_iflag |= ICRNL | IXON;
        tty.c_oflag |= OPOST;
        tty.c_lflag |= ICANON | ECHO | ISIG | IEXTEN;
        tty.c_cflag = (tty.c_cflag & ~(CSIZE | CLOCAL)) | CS7 | CSTOPB | CRTSCTS;
        ::cfsetispeed(&tty, B38400);
        ::cfsetospeed(&tty, B38400);
        REQUIRE(::tcsetattr(device.keepalive_fd(), TCSANOW, &tty) == 0);
    }

    struct termios settings() const {
        struct termios tty {};
        REQUIRE(::tcgetattr(device.keepalive_fd(), &tty) == 0);
        return tty;
    }
};

}  // namespace

// Falsified by: celestron_cgx_protocol_wrapper.cpp configure_aux_serial() without cfmakeraw(), setting the parity,
// stop-bit and flow-control bits instead of clearing them, or masking CS8 | CREAD | CLOCAL instead of setting them.
TEST_CASE("Celestron CGX AUX link - connect sets the port raw 8N1 with CLOCAL at the chosen speed",
          "[celestron][cgx][protocol][integration][mutation]") {
    SilentPort port;
    const bool fast = GENERATE(false, true);
    CAPTURE(fast);
    port.cook();
    CelestronCgxProtocol protocol("test CGX");
    protocol.connect_serial(port.device.slave_path(), fast ? AuxLinkSpeed::Baud115200 : AuxLinkSpeed::Baud9600);
    const auto tty = port.settings();
    CHECK((tty.c_lflag & (ICANON | ECHO | ISIG | IEXTEN)) == 0);
    CHECK((tty.c_oflag & OPOST) == 0);
    CHECK((tty.c_iflag & (ICRNL | IXON)) == 0);
    CHECK((tty.c_cflag & CSIZE) == CS8);
    CHECK((tty.c_cflag & (PARENB | CSTOPB | CRTSCTS)) == 0);
    CHECK((tty.c_cflag & (CREAD | CLOCAL)) == (CREAD | CLOCAL));
    CHECK(::cfgetispeed(&tty) == (fast ? B115200 : B9600));
    CHECK(::cfgetospeed(&tty) == (fast ? B115200 : B9600));
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp connect_serial() comparing the path as given, not its canonical
// form, with the held link's key: a reconnect through a symlink reopens the port and starts a new session.
TEST_CASE("Celestron CGX AUX link - a reconnect through a symlink to the held port keeps its session",
          "[celestron][cgx][protocol][integration][mutation]") {
    alpacacore::test::ScopedTestFdAlias saved_input(STDIN_FILENO, STDERR_FILENO);
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    alpacacore::test::FakeUsbSerialTree tree;
    const auto link = tree.dev() / "cgx-mount";
    std::filesystem::create_symlink(mount.slave_path(), link);
    CelestronCgxProtocol protocol("test CGX");
    REQUIRE(::close(STDIN_FILENO) == 0);  // descriptor zero is a valid serial link
    protocol.connect_serial(link.string());
    REQUIRE(::isatty(STDIN_FILENO));
    const auto session = protocol.session_generation();
    protocol.connect_serial(link.string());
    CHECK(protocol.is_connected());
    CHECK(protocol.session_generation() == session);
    CHECK(protocol.get_axis_position(CgxAxis::RightAscension) == mount.axis_position(kRa));
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp connect_serial() going on past an empty path (the held link is
// closed), or disconnect_locked() leaving is_healthy() true.
TEST_CASE("Celestron CGX AUX link - an empty path leaves a held link alone and a disconnect is never healthy",
          "[celestron][cgx][protocol][integration][mutation]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    CelestronCgxProtocol protocol("test CGX");
    protocol.connect_serial(mount.slave_path());
    const auto refused = thrown_by([&] { protocol.connect_serial(""); });
    CHECK(refused.code == AlpacaError::DriverException);
    CHECK(refused.text == "Celestron CGX USB: a serial port path is required");
    CHECK(protocol.is_connected());
    CHECK(protocol.is_healthy());
    protocol.disconnect();
    CHECK_FALSE(protocol.is_healthy());

    FakeCelestronAuxTcpAdapter adapter;
    connect(protocol, adapter);
    CHECK(protocol.is_healthy());
    protocol.disconnect();
    CHECK_FALSE(protocol.is_healthy());
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp require_empty_ack(), decode_axis_completion() or decode_position()
// accepting a bad reply, an operation not checking its ACK, or an operation naming TCP for a USB link.
TEST_CASE("Celestron CGX AUX wrapper - a reply with the wrong payload fails each operation, naming USB",
          "[celestron][cgx][protocol][integration][mutation]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    CelestronCgxProtocol protocol("test CGX");
    protocol.connect_serial(mount.slave_path());
    const auto ra = CgxAxis::RightAscension;
    struct Case {
        std::uint8_t command;
        std::vector<std::uint8_t> payload;
        std::function<void()> call;
        std::string text;
    };
    const std::vector<Case> cases = {
        {0x01,
         {1, 2},
         [&] { (void)protocol.get_axis_position(ra); },
         "MC_GET_POSITION returned a payload that is not 24 bits"},
        {0x04,
         {1},
         [&] { protocol.set_axis_position(ra, 0x123456); },
         "MC_SET_POSITION returned an unexpected payload"},
        {0x02, {1}, [&] { protocol.goto_axis_fast(ra, 0x123456); }, "MC_GOTO_FAST returned an unexpected payload"},
        {0x17, {1}, [&] { protocol.goto_axis_slow(ra, 0x123456); }, "MC_GOTO_SLOW returned an unexpected payload"},
        {0x13,
         {5},
         [&] { (void)protocol.is_axis_slew_done(ra); },
         "MC_SLEW_DONE returned an invalid completion status"},
        {0x0b, {1}, [&] { protocol.start_axis_home(ra); }, "MC_LEVEL_START returned an unexpected payload"},
        {0x12,
         {5},
         [&] { (void)protocol.is_axis_home_done(ra); },
         "MC_LEVEL_DONE returned an invalid completion status"},
        {0x26, {1}, [&] { protocol.pulse_guide_axis(ra, 50, 10); }, "MC_AUX_GUIDE returned an unexpected payload"},
        {0x27, {2}, [&] { (void)protocol.is_aux_guide_active(ra); }, "MC_AUX_GUIDE_ACTIVE returned an invalid status"},
    };
    for (const auto& item : cases) {
        CAPTURE(item.text);
        mount.ack_next_with_payload(kRa, item.command, item.payload);
        const auto failure = thrown_by(item.call);
        CHECK(failure.code == AlpacaError::DriverException);
        CHECK(failure.text == "Celestron CGX USB: " + item.text);
    }
    CHECK(protocol.is_healthy());  // a reply that decodes is in step, whatever its payload
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp naming USB in an operation's payload error on a TCP link.
TEST_CASE("Celestron CGX AUX wrapper - a reply with the wrong payload fails each operation, naming TCP",
          "[celestron][cgx][protocol][tcp][mutation]") {
    FakeCelestronAuxTcpAdapter adapter;
    const auto ra = CgxAxis::RightAscension;
    struct Case {
        std::uint8_t command;
        std::vector<std::uint8_t> payload;
        std::function<void(CelestronCgxProtocol&)> call;
        std::string text;
    };
    const std::vector<Case> cases = {
        {0x01,
         {1, 2},
         [&](auto& p) { (void)p.get_axis_position(ra); },
         "MC_GET_POSITION returned a payload that is not 24 bits"},
        {0x04,
         {1},
         [&](auto& p) { p.set_axis_position(ra, 0x000100); },
         "MC_SET_POSITION returned an unexpected payload"},
        {0x02, {1}, [&](auto& p) { p.goto_axis_fast(ra, 0x000100); }, "MC_GOTO_FAST returned an unexpected payload"},
        {0x13,
         {5},
         [&](auto& p) { (void)p.is_axis_slew_done(ra); },
         "MC_SLEW_DONE returned an invalid completion status"},
        {0x0b, {1}, [&](auto& p) { p.start_axis_home(ra); }, "MC_LEVEL_START returned an unexpected payload"},
        {0x12,
         {5},
         [&](auto& p) { (void)p.is_axis_home_done(ra); },
         "MC_LEVEL_DONE returned an invalid completion status"},
        {0x26, {1}, [&](auto& p) { p.pulse_guide_axis(ra, 50, 10); }, "MC_AUX_GUIDE returned an unexpected payload"},
        {0x27,
         {2},
         [&](auto& p) { (void)p.is_aux_guide_active(ra); },
         "MC_AUX_GUIDE_ACTIVE returned an invalid status"},
    };
    // The bad reply goes out just ahead of the real one and is taken for it; the next exchange's pre-send drain
    // drops the real one.
    for (const auto& item : cases)
        adapter.inject_before_reply(kRa, item.command, 1,
                                    FakeCelestronAuxTcpAdapter::frame(kRa, 0x20, item.command, item.payload));
    CelestronCgxProtocol protocol("test CGX");
    connect(protocol, adapter);
    for (const auto& item : cases) {
        CAPTURE(item.text);
        const auto failure = thrown_by([&] { item.call(protocol); });
        CHECK(failure.code == AlpacaError::DriverException);
        CHECK(failure.text == "Celestron CGX TCP: " + item.text);
    }
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp naming the other transport in a desynchronized stream's refusal,
// an unframeable request's error, a closed link's NotConnected or a reply timeout.
TEST_CASE("Celestron CGX AUX link - a refusal, a timeout and a closed link name their transport",
          "[celestron][cgx][protocol][tcp][mutation]") {
    const std::string desync = "AUX response timed out previously; reconnect before issuing another command";
    const AuxFrame unframeable{
        .source = 0x00, .destination = kRa, .command = 0x01, .payload = std::vector<std::uint8_t>(30, 0)};
    SECTION("USB") {
        FakeCelestronCgxMount mount;
        REQUIRE(mount.ok());
        CelestronCgxProtocol protocol("test CGX");
        protocol.connect_serial(mount.slave_path());
        const auto invalid = thrown_by([&] { (void)protocol.exchange(unframeable); });
        CHECK(invalid.text.starts_with("Celestron CGX USB: invalid AUX request: "));
        mount.set_muted(true);
        const auto timeout = thrown_by([&] { (void)protocol.exchange(request(kRa, 0x01), milliseconds(20)); });
        CHECK(timeout.text == "Celestron CGX USB: AUX transaction timed out");
        mount.set_muted(false);
        const auto refused = thrown_by([&] { (void)protocol.exchange(request(kRa, 0x01)); });
        CHECK(refused.code == AlpacaError::DriverException);
        CHECK(refused.text == "Celestron CGX USB: " + desync);
        protocol.disconnect();
        const auto closed = thrown_by([&] { protocol.send_stop(CgxAxis::RightAscension); });
        CHECK(closed.code == AlpacaError::NotConnected);
        CHECK(closed.text == "Celestron CGX USB is not connected");
    }
    SECTION("TCP") {
        FakeCelestronAuxTcpAdapter adapter;
        CelestronCgxProtocol protocol("test CGX");
        connect(protocol, adapter);
        const auto invalid = thrown_by([&] { (void)protocol.exchange(unframeable); });
        CHECK(invalid.text.starts_with("Celestron CGX TCP: invalid AUX request: "));
        adapter.set_muted(true);
        // 100 ms: no re-send, which would come 300 ms after the request.
        const auto timeout = thrown_by([&] { (void)protocol.exchange(request(kRa, 0x01), milliseconds(100)); });
        CHECK(timeout.text == "Celestron CGX TCP: AUX transaction timed out");
        adapter.set_muted(false);
        const auto refused = thrown_by([&] { (void)protocol.exchange(request(kRa, 0x01)); });
        CHECK(refused.code == AlpacaError::DriverException);
        CHECK(refused.text == "Celestron CGX TCP: " + desync);
        protocol.disconnect();
        const auto closed = thrown_by([&] { (void)protocol.exchange(request(kRa, 0x01)); });
        CHECK(closed.code == AlpacaError::NotConnected);
        CHECK(closed.text == "Celestron CGX TCP is not connected");
        const auto stop = thrown_by([&] { protocol.send_stop(CgxAxis::RightAscension); });
        CHECK(stop.code == AlpacaError::NotConnected);
        CHECK(stop.text == "Celestron CGX TCP is not connected");
    }
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp wait_for_locked() or read_frame_locked() naming the other
// transport when the deadline passes at a write wait, after a ready poll, or after a read; or when poll() fails.
TEST_CASE("Celestron CGX AUX link - every way an exchange runs out of time or poll fails names its transport",
          "[celestron][cgx][protocol][tcp][mutation]") {
    const bool tcp = GENERATE(false, true);
    CAPTURE(tcp);
    const std::string prefix = tcp ? "Celestron CGX TCP: " : "Celestron CGX USB: ";
    std::atomic<bool> armed{false};
    enum class Seam { WriteThenStall, ReadyLate, ReadLate, PollFails };
    const Seam seam = GENERATE(Seam::WriteThenStall, Seam::ReadyLate, Seam::ReadLate, Seam::PollFails);
    CAPTURE(static_cast<int>(seam));
    CgxIoOps io = cgx_posix_io();
    if (seam == Seam::WriteThenStall) {
        // USB: one byte goes out, then the write stalls past the deadline, so the next transmit wait starts late.
        io.write = [&](int fd, const void* data, std::size_t size) -> ssize_t {
            if (!armed.load()) return ::write(fd, data, size);
            const auto count = ::write(fd, data, 1);
            (void)::poll(nullptr, 0, 60);
            return count;
        };
        // TCP: the pre-send drain stalls past the deadline, so the transmit wait starts late.
        io.receive = [&](int fd, void* data, std::size_t size, int flags) -> ssize_t {
            if (armed.load() && flags == MSG_DONTWAIT) (void)::poll(nullptr, 0, 60);
            return ::recv(fd, data, size, flags);
        };
    } else if (seam == Seam::ReadyLate) {
        io.poll = [&](pollfd* fds, nfds_t count, int timeout) {
            if (!armed.load()) return ::poll(fds, count, timeout);
            (void)::poll(nullptr, 0, timeout + 30);
            fds->revents = fds->events;
            return 1;
        };
    } else if (seam == Seam::ReadLate) {
        io.read = [&](int fd, void* data, std::size_t size) {
            if (armed.load()) (void)::poll(nullptr, 0, 60);
            return ::read(fd, data, size);
        };
        io.receive = [&](int fd, void* data, std::size_t size, int flags) -> ssize_t {
            if (armed.load() && flags == 0) (void)::poll(nullptr, 0, 60);
            return ::recv(fd, data, size, flags);
        };
    } else {
        io.poll = [&](pollfd* fds, nfds_t count, int timeout) {
            if (!armed.load()) return ::poll(fds, count, timeout);
            errno = ENOMEM;
            return -1;
        };
    }
    FakeCelestronCgxMount mount;
    FakeCelestronAuxTcpAdapter adapter;
    REQUIRE(mount.ok());
    CelestronCgxProtocol protocol("test CGX", io);
    if (tcp) {
        connect(protocol, adapter);
    } else {
        protocol.connect_serial(mount.slave_path());
    }
    armed.store(true);
    const auto failure = thrown_by([&] { (void)protocol.exchange(request(kRa, 0x01), milliseconds(30)); });
    armed.store(false);
    CHECK(failure.code == AlpacaError::DriverException);
    if (seam == Seam::PollFails) {
        CHECK(failure.text.starts_with(prefix + (tcp ? "socket poll failed: " : "serial poll failed: ")));
    } else {
        CHECK(failure.text == prefix + "AUX transaction timed out");
    }
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp resendable() taking a query that carries a payload, await_reply_
// locked() re-sending any TCP request, or confirmable() taking a LEVEL_START that carries a payload.
TEST_CASE("Celestron CGX AUX TCP - a lost reply to a request outside the re-send and status rules just times out",
          "[celestron][cgx][protocol][tcp][mutation]") {
    FakeCelestronAuxTcpAdapter adapter;
    CelestronCgxProtocol protocol("test CGX");
    connect(protocol, adapter);
    // Leave the adapter time to record an unexpected re-send or status read after 300 ms.
    adapter.script(kRa, 0x01, 1, Fault::Drop);
    require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x01, {0x00}), milliseconds(1000)); },
                         AlpacaError::DriverException);
    CHECK(adapter.count(kRa, 0x01) == 1);
    protocol.resync();

    adapter.script(kRa, 0x24, 1, Fault::Drop);  // a move, not the stop (MC_MOVE_POS 0)
    require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x24, {0x05}), milliseconds(1000)); },
                         AlpacaError::DriverException);
    CHECK(adapter.count(kRa, 0x24) == 1);
    protocol.resync();

    adapter.script(kRa, 0x0b, 1, Fault::Drop);
    require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x0b, {0x01}), milliseconds(1000)); },
                         AlpacaError::DriverException);
    CHECK(adapter.count(kRa, 0x0b) == 1);
    CHECK(adapter.count(kRa, 0x12) == 0);
    CHECK(adapter.count(kRa, 0x01) == 1);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp took_effect_locked() taking a GOTO two counts closer (not more) as
// progress, or refusing a finished GOTO exactly two counts from its target.
TEST_CASE("Celestron CGX AUX TCP - a lost GOTO reply is settled at the two-count tolerance",
          "[celestron][cgx][protocol][tcp][mutation]") {
    constexpr std::uint32_t kTarget = 0x200000;
    FakeCelestronAuxTcpAdapter adapter;
    std::atomic<bool> moved{false};
    std::uint32_t after_done = 0;
    // On the position read that follows SLEW_DONE, the axis is at `after_done`.
    adapter.set_before_request([&] {
        if (!moved.load() && adapter.count(kRa, 0x13) == 1) {
            adapter.set_position(kRa, after_done);
            moved.store(true);
        }
    });
    CelestronCgxProtocol protocol("test CGX");
    connect(protocol, adapter);
    adapter.script(kRa, 0x02, 1, Fault::DropReply);
    SECTION("two counts closer and still going is not progress") {
        adapter.set_position(kRa, kTarget - 16);
        adapter.set_goto_duration(std::chrono::hours(1));  // going: SLEW_DONE reads busy
        after_done = kTarget - 14;
        const auto failure = thrown_by([&] { protocol.goto_axis_fast(CgxAxis::RightAscension, kTarget); });
        CHECK(failure.code == AlpacaError::DriverException);
        CHECK(failure.text.find("did not take effect") != std::string::npos);
    }
    SECTION("finished two counts from the target took effect") {
        adapter.set_position(kRa, kTarget - 3);
        after_done = kTarget - 2;
        CHECK_NOTHROW(protocol.goto_axis_fast(CgxAxis::RightAscension, kTarget));
        CHECK(protocol.recovered_retries() == 1);
    }
    adapter.set_before_request(nullptr);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp took_effect_locked() refusing a label read back two counts off,
// skipping the stop's SLEW_DONE read, or refusing a stop whose two reads are two counts apart.
TEST_CASE("Celestron CGX AUX TCP - a lost label or stop reply is settled at the two-count tolerance",
          "[celestron][cgx][protocol][tcp][mutation]") {
    FakeCelestronAuxTcpAdapter adapter;
    std::function<void()> on_request;
    std::mutex hook_mutex;
    adapter.set_before_request([&] {
        std::lock_guard<std::mutex> lock(hook_mutex);
        if (on_request) on_request();
    });
    CelestronCgxProtocol protocol("test CGX");
    connect(protocol, adapter);
    const auto set_hook = [&](std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(hook_mutex);
        on_request = std::move(hook);
    };
    SECTION("a label read back two counts off took effect") {
        adapter.script(kRa, 0x04, 1, Fault::DropReply);
        bool moved = false;
        set_hook([&] {
            if (!moved && adapter.count(kRa, 0x04) == 1) {
                adapter.set_position(kRa, 0x123458);
                moved = true;
            }
        });
        CHECK_NOTHROW(protocol.set_axis_position(CgxAxis::RightAscension, 0x123456));
    }
    SECTION("a stop is still only once SLEW_DONE says so") {
        adapter.set_stop_settle_reads(1);
        adapter.script(kRa, 0x24, 1, Fault::DropReply);
        const auto failure = thrown_by([&] { (void)protocol.exchange(request(kRa, 0x24, {0x00})); });
        CHECK(failure.code == AlpacaError::DriverException);
        CHECK(adapter.count(kRa, 0x13) == 1);
    }
    SECTION("a stop whose two reads are two counts apart took effect") {
        adapter.set_position(kRa, 0x300000);
        adapter.script(kRa, 0x24, 1, Fault::DropReply);
        bool moved = false;
        set_hook([&] {
            if (!moved && adapter.count(kRa, 0x13) == 1) {
                adapter.set_position(kRa, 0x300002);
                moved = true;
            }
        });
        CHECK_NOTHROW((void)protocol.exchange(request(kRa, 0x24, {0x00})));
        CHECK(adapter.count(kRa, 0x13) == 1);
    }
    set_hook(nullptr);
    adapter.set_before_request(nullptr);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp drain_stragglers_locked() not counting the straggler that matches
// the request (any of the three address and command checks, the count, or the loop bound), so a recovered query
// waits out the whole 300 ms after its re-send.
TEST_CASE("Celestron CGX AUX TCP - a recovered query returns once the other copy's reply is in",
          "[celestron][cgx][protocol][tcp][mutation]") {
    FakeCelestronAuxTcpAdapter adapter;
    adapter.set_position(kRa, 0x000321);
    adapter.script(kRa, 0x01, 1, Fault::HoldUntilNext);  // the re-send releases both replies
    CelestronCgxProtocol protocol("test CGX");
    connect(protocol, adapter);
    const auto started = std::chrono::steady_clock::now();
    CHECK(protocol.get_axis_position(CgxAxis::RightAscension) == 0x000321);
    CHECK(since(started) < milliseconds(590));  // a miscounted reply waits at least 600 ms
    CHECK(protocol.recovered_retries() == 1);
    CHECK(adapter.count(kRa, 0x01) == 2);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp take_report_locked() leaving the stream in step or the session
// unchanged when a recovery's drain meets a motor fault report.
TEST_CASE("Celestron CGX AUX TCP - a motor fault report met by a recovery keeps the stream out of step",
          "[celestron][cgx][protocol][tcp][mutation]") {
    FakeCelestronAuxTcpAdapter adapter;
    alpacacore::test::CgxTcpInput input;
    CelestronCgxProtocol protocol("test CGX", input.observe());
    connect(protocol, adapter);
    adapter.script(kRa, 0x01, 1, Fault::Drop);
    require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x01), milliseconds(100)); },
                         AlpacaError::DriverException);
    input.inject(adapter, FakeCelestronAuxTcpAdapter::frame(kRa, 0x20, 0x51, {0x01}));
    const auto session = protocol.session_generation();
    const auto fault = thrown_by([&] { protocol.resync(); });
    CHECK(fault.code == AlpacaError::DriverException);
    CHECK(fault.text.find("motion limit or motor error") != std::string::npos);
    CHECK(protocol.session_generation() != session);
    const auto refused = thrown_by([&] { (void)protocol.exchange(request(kRa, 0x01)); });
    CHECK(refused.text ==
          "Celestron CGX TCP: AUX response timed out previously; reconnect before issuing another command");
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp ~CelestronCgxProtocol() not disconnecting (the endpoint stays
// claimed), disconnect_locked() keeping the endpoint name (a second close frees another link's claim),
// connect_tcp() not starting a new session, or connect_serial() keeping the TCP session's recovered-reply count.
TEST_CASE("Celestron CGX AUX TCP - the endpoint claim, the session and the counters follow each connect and close",
          "[celestron][cgx][protocol][tcp][mutation]") {
    FakeCelestronAuxTcpAdapter adapter;
    {
        CelestronCgxProtocol gone("first CGX");
        connect(gone, adapter);
    }
    CelestronCgxProtocol first("first CGX");
    CHECK(first.session_generation() == 0);
    connect(first, adapter);  // the destroyed link released the endpoint
    CHECK(first.session_generation() != 0);
    adapter.script(kRa, 0x01, 1, Fault::Drop);
    CHECK(first.get_axis_position(CgxAxis::RightAscension) == 0);  // recovered by the re-send
    CHECK(first.recovered_retries() == 1);
    first.disconnect();

    CelestronCgxProtocol second("second CGX");
    connect(second, adapter);
    first.disconnect();  // a second close of a closed link releases nothing
    CelestronCgxProtocol third("third CGX");
    const auto refused = thrown_by([&] { third.connect_tcp("127.0.0.1", adapter.port(), milliseconds(500)); });
    CHECK(refused.code == AlpacaError::InvalidOperation);
    CHECK(refused.text.find("in use by second CGX") != std::string::npos);

    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    first.connect_serial(mount.slave_path());
    CHECK(first.recovered_retries() == 0);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp connect_tcp() refusing port 1 or 65535, keying the endpoint
// claim on anything but the looked-up IPv4 address (two loopback addresses on one port collide).
TEST_CASE("Celestron CGX AUX TCP - the port bounds, the endpoint key and a host name's addresses",
          "[celestron][cgx][protocol][tcp][mutation]") {
    CelestronCgxProtocol protocol("test CGX");
    // The timeout check follows the port check. Both boundary values must reach it without opening a socket.
    for (const int port : {1, 65535}) {
        CAPTURE(port);
        const auto refused = thrown_by([&] { protocol.connect_tcp("127.0.0.1", port, milliseconds(0)); });
        CHECK(refused.code == AlpacaError::InvalidValue);
        CHECK(refused.text == "Celestron CGX TCP: the connect timeout must be between 1 and 5000 ms");
    }

    FakeCelestronAuxTcpAdapter adapter;
    connect(protocol, adapter);
    CelestronCgxProtocol other("other CGX");
    // Nothing listens on 127.0.0.2: refused at the connect, never at the claim.
    const auto refused = thrown_by([&] { other.connect_tcp("127.0.0.2", adapter.port(), milliseconds(500)); });
    CHECK(refused.code == AlpacaError::DriverException);
    CHECK(refused.text.starts_with("Celestron CGX TCP: cannot connect to the adapter at 127.0.0.2 port " +
                                   std::to_string(adapter.port()) + ": "));
    protocol.disconnect();

    const auto addresses = alpacacore::util::lookup_tcp_host("localhost", adapter.port(), AF_UNSPEC,
                                                             alpacacore::util::TcpDeadline::in(3000));
    REQUIRE_FALSE(addresses.addresses.empty());
    if (addresses.addresses.front().storage.ss_family == AF_INET) {
        WARN("localhost resolves to IPv4 first, so the adapter does not exercise retry on a later address");
    }
    const std::atomic<bool> cancel{false};
    other.connect_tcp("localhost", adapter.port(), milliseconds(3000), &cancel);
    CHECK(other.get_axis_position(CgxAxis::RightAscension) == 0);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp drain_backlog_locked() polling another fd (the drain runs to its
// 2 s bound) or a short fixed poll instead of the 200 ms quiet window; discard_input_locked() keeping the backlog
// (a stale fault report in it fails the first exchange); or drain_input_locked() keeping a torn frame, which the
// next reply completes into a false one.
TEST_CASE("Celestron CGX AUX TCP - the startup drain waits out a quiet window and stale input never answers",
          "[celestron][cgx][protocol][tcp][mutation]") {
    FakeCelestronAuxTcpAdapter adapter;
    adapter.set_position(kRa, 0x000321);
    adapter.set_startup_backlog(FakeCelestronAuxTcpAdapter::frame(kRa, 0x20, 0x51, {0x01}), milliseconds(0));
    alpacacore::test::CgxTcpInput input;
    CelestronCgxProtocol protocol("test CGX", input.observe());
    const auto started = std::chrono::steady_clock::now();
    connect(protocol, adapter);
    const auto took = since(started);
    CHECK(took >= milliseconds(190));
    CHECK(took < milliseconds(1500));
    CHECK(protocol.get_axis_position(CgxAxis::RightAscension) == 0x000321);
    CHECK(protocol.is_healthy());

    // A torn position reply that the next reply's first two bytes would complete into a valid frame (0x44443b).
    input.inject(adapter, {0x3b, 0x06, kRa, 0x20, 0x01, 0x44, 0x44});
    CHECK(protocol.get_axis_position(CgxAxis::RightAscension) == 0x000321);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp send_stop() sending from the other transport's source or not
// sending MC_MOVE_POS(0) or the zero rate.
TEST_CASE("Celestron CGX AUX link - a send-only stop goes out from the transport's own source",
          "[celestron][cgx][protocol][tcp][mutation]") {
    SECTION("USB") {
        FakeCelestronCgxMount mount;
        REQUIRE(mount.ok());
        CelestronCgxProtocol protocol("test CGX");
        protocol.connect_serial(mount.slave_path());
        protocol.send_stop(CgxAxis::Declination);
        REQUIRE(alpacacore::test::wait_until([&] { return mount.count_command(kDec, 0x06) > 0; }, milliseconds(1000)));
        std::vector<AuxFrame> stops;
        for (const auto& frame : mount.requests())
            if (frame.destination == kDec && (frame.command == 0x24 || frame.command == 0x06)) stops.push_back(frame);
        REQUIRE(stops.size() == 2);
        CHECK(stops[0].command == 0x24);
        CHECK(stops[0].payload == std::vector<std::uint8_t>{0x00});
        CHECK(stops[1].command == 0x06);
        CHECK(stops[1].payload == std::vector<std::uint8_t>{0x00, 0x00, 0x00});
        for (const auto& frame : stops) CHECK(frame.source == 0x00);
    }
    SECTION("TCP") {
        alpacacore::test::ScopedTestFdAlias saved_input(STDIN_FILENO, STDERR_FILENO);
        FakeCelestronAuxTcpAdapter adapter;
        CelestronCgxProtocol protocol("test CGX");
        REQUIRE(::close(STDIN_FILENO) == 0);  // give the client's socket descriptor zero
        connect(protocol, adapter);
        REQUIRE(::fcntl(STDIN_FILENO, F_GETFD) >= 0);
        CHECK(protocol.is_connected());
        protocol.resync();
        CHECK(protocol.get_axis_position(CgxAxis::RightAscension) == 0);
        protocol.send_stop(CgxAxis::Declination);
        REQUIRE(alpacacore::test::wait_until([&] { return adapter.count(kDec, 0x06) > 0; }, milliseconds(1000)));
        CHECK(adapter.count(kDec, 0x24) == 1);
        CHECK(adapter.count(kDec, 0x06) == 1);
        for (const auto& frame : adapter.received()) CHECK(frame.source == 0x20);
        protocol.disconnect();
        CHECK(::fcntl(STDIN_FILENO, F_GETFD) == -1);
    }
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp write_frame_locked() asking for more bytes than are left (the
// frame size or the sum), counting a short write backwards, or taking a zero-byte write for an error.
TEST_CASE("Celestron CGX AUX link - a request written a byte at a time goes out whole",
          "[celestron][cgx][protocol][integration][mutation]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    std::atomic<bool> armed{false};
    std::vector<std::size_t> asked;
    bool zero_first = false;
    CgxIoOps io = cgx_posix_io();
    io.write = [&](int fd, const void* data, std::size_t size) -> ssize_t {
        if (!armed.load()) return ::write(fd, data, size);
        asked.push_back(size);
        if (zero_first && asked.size() == 1) {
            errno = 0;
            return 0;
        }
        return ::write(fd, data, 1);
    };
    CelestronCgxProtocol protocol("test CGX", io);
    protocol.connect_serial(mount.slave_path());
    zero_first = GENERATE(false, true);
    CAPTURE(zero_first);
    armed.store(true);
    const auto position = protocol.get_axis_position(CgxAxis::RightAscension);
    armed.store(false);
    CHECK(position == mount.axis_position(kRa));
    // A position query is 6 bytes on the wire: 3b 03 00 10 01 checksum.
    const std::vector<std::size_t> expected =
        zero_first ? std::vector<std::size_t>{6, 6, 5, 4, 3, 2, 1} : std::vector<std::size_t>{6, 5, 4, 3, 2, 1};
    CHECK(asked == expected);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp buffered_frame_locked() refusing a 32-byte frame (the largest
// one), resync() keeping a torn frame over USB, or pulse_guide_axis() refusing the full -100 or +100 percent.
TEST_CASE("Celestron CGX AUX link - the largest frame, a torn frame before a recovery and a full-rate guide pulse",
          "[celestron][cgx][protocol][integration][mutation]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    CelestronCgxProtocol protocol("test CGX");
    protocol.connect_serial(mount.slave_path());
    mount.ack_next_with_payload(kRa, 0x01, std::vector<std::uint8_t>(26, 0x11));
    CHECK(protocol.exchange(request(kRa, 0x01)).payload.size() == 26);

    mount.write_unsolicited({0x3b, 0x06, kRa, 0x00, 0x01});  // a torn reply in the input
    mount.set_muted(true);
    require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x01), milliseconds(50)); },
                         AlpacaError::DriverException);
    mount.set_muted(false);
    protocol.resync();
    CHECK(protocol.get_axis_position(CgxAxis::RightAscension) == mount.axis_position(kRa));

    CHECK_NOTHROW(protocol.pulse_guide_axis(CgxAxis::RightAscension, -100, 10));
    CHECK_NOTHROW(protocol.pulse_guide_axis(CgxAxis::Declination, 100, 10));
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp wait_for_locked() reading past a USB hangup when input is also
// ready, losing a TCP link whose socket holds a reply beside the hangup, returning on a TCP hangup with nothing to
// read, or returning from a poll that reported none of the events it waited for.
TEST_CASE("Celestron CGX AUX link - what a poll's hangup and event bits mean on each transport",
          "[celestron][cgx][protocol][tcp][mutation]") {
    std::atomic<int> mode{0};  // 0 real poll; 1 ready plus POLLHUP; 2 POLLHUP alone; 3 ready with no event
    std::atomic<int> writes{0};
    CgxIoOps io = cgx_posix_io();
    io.poll = [&](pollfd* fds, nfds_t count, int timeout) {
        const int current = mode.load();
        if (current == 3) {
            (void)::poll(nullptr, 0, 1);
            fds->revents = 0;
            return 1;
        }
        const int ready = ::poll(fds, count, timeout);
        if (ready > 0 && current == 1) fds->revents |= POLLHUP;
        if (ready > 0 && current == 2) fds->revents = POLLHUP;
        return ready;
    };
    io.write = [&](int fd, const void* data, std::size_t size) {
        ++writes;
        return ::write(fd, data, size);
    };
    SECTION("USB: a hangup with input ready is a lost link") {
        FakeCelestronCgxMount mount;
        REQUIRE(mount.ok());
        CelestronCgxProtocol protocol("test CGX", io);
        protocol.connect_serial(mount.slave_path());
        mode.store(1);
        require_alpaca_error([&] { (void)protocol.get_axis_position(CgxAxis::RightAscension); },
                             AlpacaError::NotConnected);
        CHECK_FALSE(protocol.link_alive());
        CHECK(protocol.link_fault().find("(hangup)") != std::string::npos);
    }
    SECTION("USB: a poll with none of its events never lets a request out") {
        FakeCelestronCgxMount mount;
        REQUIRE(mount.ok());
        CelestronCgxProtocol protocol("test CGX", io);
        protocol.connect_serial(mount.slave_path());
        writes.store(0);
        mode.store(3);
        require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x01), milliseconds(30)); },
                             AlpacaError::DriverException);
        CHECK(writes.load() == 0);
    }
    SECTION("TCP: a reply beside a hangup is still read") {
        FakeCelestronAuxTcpAdapter adapter;
        adapter.set_position(kRa, 0x000321);
        CelestronCgxProtocol protocol("test CGX", io);
        connect(protocol, adapter);
        mode.store(1);
        CHECK(protocol.get_axis_position(CgxAxis::RightAscension) == 0x000321);
        CHECK(protocol.link_alive());
    }
    SECTION("TCP: a hangup with nothing ready is a lost link") {
        FakeCelestronAuxTcpAdapter adapter;
        CelestronCgxProtocol protocol("test CGX", io);
        connect(protocol, adapter);
        mode.store(2);
        require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x01), milliseconds(200)); },
                             AlpacaError::NotConnected);
        CHECK(protocol.link_fault().find("TCP link lost (hangup)") != std::string::npos);
    }
    SECTION("TCP: the adapter closing instead of answering a move is a lost link at once") {
        // A move is neither re-sent nor settled by the axis status, so only the end of file can end the wait early.
        FakeCelestronAuxTcpAdapter adapter;
        adapter.script(kRa, 0x24, 1, Fault::Close);
        CelestronCgxProtocol protocol("test CGX", io);
        connect(protocol, adapter);
        require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x24, {0x05}), milliseconds(500)); },
                             AlpacaError::NotConnected);
        CHECK(protocol.link_fault().find("the adapter closed the connection") != std::string::npos);
    }
    mode.store(0);
}

// Falsified by: celestron_cgx_protocol_wrapper.cpp wait_for_locked() polling a fixed slice instead of the time left:
// a short exchange's timeout lands a whole slice after its deadline.
TEST_CASE("Celestron CGX AUX link - a reply timeout ends at its deadline, not a poll slice later",
          "[celestron][cgx][protocol][integration][mutation]") {
    FakeCelestronCgxMount mount;
    REQUIRE(mount.ok());
    CelestronCgxProtocol protocol("test CGX");
    protocol.connect_serial(mount.slave_path());
    mount.set_muted(true);
    const auto started = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i) {
        require_alpaca_error([&] { (void)protocol.exchange(request(kRa, 0x01), milliseconds(5)); },
                             AlpacaError::DriverException);
        protocol.resync();
    }
    CHECK(since(started) < milliseconds(500));  // 20 timeouts of 5 ms; a 42 ms poll slice would take 840 ms
}
