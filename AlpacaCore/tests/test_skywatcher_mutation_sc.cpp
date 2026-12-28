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

// The Sky-Watcher protocol wrapper, catalog factory and schema against the
// mutants a Mull run left alive (#3673). Each case names the line it
// pins. The wire runs through the wrapper's own seams (#2889) wherever the
// fakes cannot make an OS call fail or a wait end at a chosen instant: a UDP
// board answered from a script on a fake clock (ScriptedUdp), and a serial
// board whose read, write and poll calls a case can replace (SeamedSerial).

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_pty_write.h"
#include "fake_skywatcher_mount.h"
#include "fake_skywatcher_serial_board.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "signal_storm.h"

namespace sw = alpacacore::vendor::skywatcher;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::logging::LogLevel;
using alpacacore::test::CaseLog;
using alpacacore::test::CaseWatchdog;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeMountProfile;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::FakeSkyWatcherSerialBoard;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

namespace {

// The sockets this process holds, by inode ("socket:[123]"), from /proc/self/fd.
std::vector<std::string> open_sockets() {
    std::vector<std::string> out;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator("/proc/self/fd", ec)) {
        std::error_code link_ec;
        const auto target = std::filesystem::read_symlink(entry.path(), link_ec).string();
        if (!link_ec && target.rfind("socket:", 0) == 0) out.push_back(target);
    }
    return out;
}

std::string socket_name(int fd) {
    struct stat st {};
    if (::fstat(fd, &st) != 0) return "";
    return "socket:[" + std::to_string(st.st_ino) + "]";
}

bool socket_open(const std::string& name) {
    for (const auto& s : open_sockets()) {
        if (s == name) return true;
    }
    return false;
}

// Bytes waiting to be read on a tty fd.
int queued_input(int fd) {
    int n = 0;
    return ::ioctl(fd, FIONREAD, &n) == 0 ? n : -1;
}

// Has the serial board's next reply land in the line's input queue with nobody reading it: the frame goes in on the
// keep-alive slave and the board answers it with @p reply. The bytes stay until a reader takes or flushes them.
void queue_board_reply(FakeSkyWatcherSerialBoard& board, const std::string& frame, std::size_t reply_size) {
    const int before = queued_input(board.keepalive_fd());
    REQUIRE(::write(board.keepalive_fd(), frame.data(), frame.size()) == static_cast<ssize_t>(frame.size()));
    REQUIRE(
        wait_until([&] { return queued_input(board.keepalive_fd()) >= before + static_cast<int>(reply_size) + 1; }));
}

void queue_stale_reply(FakeSkyWatcherSerialBoard& board, const std::string& reply) {
    board.answer_next('e', reply);
    queue_board_reply(board, ":e1\r", reply.size());
}

// ── A UDP board on the wrapper's seams ────────────────────────────────────────────────────────────────────────────

// The wrapper sends through the UdpSend seam and receives through SkyWatcherOsCalls::recv, and its receive waits run
// on SkyWatcherOsCalls::now. Here a sent frame is recorded and answered by `answer` into an inbox, and a blocking
// receive takes the first datagram due within its SO_RCVTIMEO (read back from the real socket) or else moves the fake
// clock on by that timeout and reports EAGAIN, so a timed-out exchange costs no real time. The socket is real
// (connect() needs one) and is connected to a loopback port nothing reads. Single-threaded: the case drives the
// wrapper from its own thread.
struct ScriptedUdp {
    using Clock = std::chrono::steady_clock;
    struct Datagram {
        std::string bytes;
        std::chrono::milliseconds latency{0};
        int error = 0;  // nonzero: the receive fails with this errno instead
    };

    Clock::time_point now = Clock::time_point{} + 1h;
    std::vector<std::string> sent;          // each frame without its CR
    std::vector<std::string> send_sockets;  // the socket each frame went out on
    std::deque<std::pair<Clock::time_point, Datagram>> inbox;
    std::vector<std::chrono::microseconds> waits;  // the SO_RCVTIMEO of each blocking receive
    bool unbounded_wait = false;                   // a blocking receive with no timeout at all
    int recvs = 0;
    bool silent = false;
    std::uint32_t counts = 0x800000;
    // Runs before a send: return a negative value (errno set) to fail it, or anything else to let it through.
    std::function<std::ptrdiff_t(int fd, const std::string& frame)> on_send;
    // Runs before each receive with its flags and, for a blocking one, its SO_RCVTIMEO: a value is the receive's
    // result, nullopt receives normally.
    std::function<std::optional<Datagram>(int flags, std::chrono::microseconds wait)> on_recv;
    // The reply to a frame; the default board answers every command the wrapper sends.
    std::function<std::vector<Datagram>(const std::string& frame)> answer;

    std::vector<Datagram> board_answer(const std::string& frame) const {
        if (silent || frame.size() < 3) return {};
        switch (frame[1]) {
            case 'e':
                return {{"=032732\r"}};
            case 'j':
                return {{"=" + sw::SkyWatcherProtocolWrapper::encode_u24(counts) + "\r"}};
            case 'f':
                return {{"=101\r"}};
            case 'a':
            case 'b':
                return {{"=" + sw::SkyWatcherProtocolWrapper::encode_u24(0x123456) + "\r"}};
            default:
                return {{"=\r"}};
        }
    }

    int count_sent(std::string_view frame) const {
        int n = 0;
        for (const auto& f : sent) n += f == frame ? 1 : 0;
        return n;
    }

    std::ptrdiff_t send(int fd, const char* data, std::size_t size) {
        const std::string frame(data, size);
        if (on_send) {
            const std::ptrdiff_t r = on_send(fd, frame);
            if (r < 0) return r;
        }
        sent.push_back(frame.empty() || frame.back() != '\r' ? frame : frame.substr(0, frame.size() - 1));
        send_sockets.push_back(socket_name(fd));
        const auto replies = answer ? answer(frame) : board_answer(frame);
        for (const auto& reply : replies) inbox.emplace_back(now + reply.latency, reply);
        errno = 0;
        return static_cast<std::ptrdiff_t>(size);
    }

    static std::ptrdiff_t deliver(const Datagram& d, char* buf, std::size_t len) {
        if (d.error != 0) {
            errno = d.error;
            return -1;
        }
        const std::size_t n = std::min(len, d.bytes.size());
        std::copy_n(d.bytes.data(), n, buf);
        return static_cast<std::ptrdiff_t>(n);
    }

    std::ptrdiff_t recv(int fd, char* buf, std::size_t len, int flags) {
        ++recvs;
        const bool blocking = (flags & MSG_DONTWAIT) == 0;
        timeval tv{};
        if (blocking) {
            socklen_t tv_len = sizeof(tv);
            ::getsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, &tv_len);
        }
        const auto wait = std::chrono::seconds(tv.tv_sec) + std::chrono::microseconds(tv.tv_usec);
        if (on_recv) {
            if (auto scripted = on_recv(flags, wait)) {
                // A blocking receive that is answered still takes a moment, so a wait loop moves on.
                if (blocking) now += 1ms;
                return deliver(*scripted, buf, len);
            }
        }
        if (!blocking) {
            if (!inbox.empty() && inbox.front().first <= now) {
                const Datagram d = inbox.front().second;
                inbox.pop_front();
                return deliver(d, buf, len);
            }
            errno = EAGAIN;
            return -1;
        }
        waits.push_back(wait);
        if (wait == std::chrono::microseconds::zero()) unbounded_wait = true;  // a real recv() would never return
        if (!inbox.empty() && inbox.front().first <= now + wait) {
            now = std::max(now, inbox.front().first);
            const Datagram d = inbox.front().second;
            inbox.pop_front();
            return deliver(d, buf, len);
        }
        now += wait;
        errno = EAGAIN;
        return -1;
    }

    sw::SkyWatcherOsCalls os() {
        sw::SkyWatcherOsCalls calls;
        calls.recv = [this](int fd, char* buf, std::size_t len, int flags) { return recv(fd, buf, len, flags); };
        calls.now = [this] { return now; };
        return calls;
    }

    std::unique_ptr<sw::SkyWatcherProtocolWrapper> make_wrapper() {
        return std::make_unique<sw::SkyWatcherProtocolWrapper>(
            sw::SkyWatcherProtocolWrapper::SerialRead{}, sw::SkyWatcherProtocolWrapper::SerialWrite{},
            [this](int fd, const char* data, std::size_t size) { return send(fd, data, size); }, os());
    }

    static sw::ConnectionInfo info(int timeout_ms = 250) {
        sw::ConnectionInfo i;
        i.type = sw::ConnectionType::Network;
        i.host = "127.0.0.1";
        i.udp_port = 9;  // the datagram socket is connect()ed there; nothing is ever sent on the wire
        i.response_timeout_ms = timeout_ms;
        return i;
    }
};

// A ScriptedUdp with its wrapper, connected.
struct UdpRig {
    CaseWatchdog watchdog{20s};  // a mutant that stops a fake-clock wait from moving on spins instead of failing
    ScriptedUdp board;
    std::unique_ptr<sw::SkyWatcherProtocolWrapper> proto = board.make_wrapper();

    explicit UdpRig(int timeout_ms = 250) {
        REQUIRE(proto->connect(ScriptedUdp::info(timeout_ms)));
        board.sent.clear();
        board.send_sockets.clear();
        board.waits.clear();
    }
    // One exchange the silent board leaves unanswered: the link is dirty after it.
    void time_out_once() {
        board.silent = true;
        CHECK(error_code_of([&] { (void)proto->inquire_position(sw::kAxisRa); }) == AlpacaError::DriverException);
        board.silent = false;
        board.sent.clear();
    }
};

// ── A serial board behind replaceable read, write and poll calls ─────────────────────────────────────────────────

struct SeamedSerial {
    FakeSkyWatcherSerialBoard board;
    // Each runs in place of the real call while set.
    std::function<std::ptrdiff_t(int fd, const char* data, std::size_t len)> write_hook;
    std::function<std::ptrdiff_t(int fd, char* buf, std::size_t len)> read_hook;
    std::function<int(int fd, short events, int timeout_ms)> poll_hook;
    std::atomic<int> writes{0};
    std::vector<std::size_t> write_lens;  // the length each write call asked for
    std::string written;                  // the bytes the real write calls took
    std::vector<int> poll_fds;
    std::vector<int> read_budgets;  // the timeout of each POLLIN poll
    std::unique_ptr<sw::SkyWatcherProtocolWrapper> proto;
    sw::ConnectionInfo info;

    explicit SeamedSerial(int timeout_ms = 300, FakeMountProfile profile = FakeMountProfile::wave_100i())
        : board(std::move(profile)) {
        sw::SkyWatcherOsCalls os;
        os.poll = [this](int fd, short events, int timeout_ms) {
            poll_fds.push_back(fd);
            if (events == POLLIN) read_budgets.push_back(timeout_ms);
            if (poll_hook) return poll_hook(fd, events, timeout_ms);
            return real_poll(fd, events, timeout_ms);
        };
        proto = std::make_unique<sw::SkyWatcherProtocolWrapper>(
            [this](int fd, char* buf, std::size_t len) -> std::ptrdiff_t {
                return read_hook ? read_hook(fd, buf, len) : ::read(fd, buf, len);
            },
            [this](int fd, const char* data, std::size_t len) -> std::ptrdiff_t {
                ++writes;
                write_lens.push_back(len);
                if (write_hook) return write_hook(fd, data, len);
                return real_write(fd, data, len);
            },
            sw::SkyWatcherProtocolWrapper::UdpSend{}, os);
        info.type = sw::ConnectionType::Serial;
        info.port_path = board.slave_path();
        info.baud_rate = 9600;
        info.response_timeout_ms = timeout_ms;
        REQUIRE(proto->connect(info));
    }
    ~SeamedSerial() { proto.reset(); }

    std::ptrdiff_t real_write(int fd, const char* data, std::size_t len) {
        const ssize_t n = ::write(fd, data, len);
        if (n > 0) written.append(data, static_cast<std::size_t>(n));
        return n;
    }
    static int real_poll(int fd, short events, int timeout_ms) {
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = events;
        return ::poll(&pfd, 1, timeout_ms);
    }
    // One exchange the muted board leaves unanswered, its wait cut short: the link is dirty after it.
    void time_out_once() {
        board.set_muted(true);
        poll_hook = [](int fd, short events, int timeout_ms) {
            return real_poll(fd, events, events == POLLIN ? std::min(timeout_ms, 5) : timeout_ms);
        };
        CHECK(error_code_of([&] { (void)proto->inquire_position(sw::kAxisRa); }) == AlpacaError::DriverException);
        poll_hook = nullptr;
        board.set_muted(false);
    }
};

}  // namespace

// ── Reply decoding ──────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher wrapper - lowercase hex digits decode like uppercase ones", "[skywatcher][mutation][unit]") {
    // skywatcher_protocol_wrapper.cpp:96: 'a' and 'f' are the range's ends, and their values are 10 and 15.
    CHECK(sw::SkyWatcherProtocolWrapper::decode_u24("abcdef") == 0xefcdabu);
    CHECK(sw::SkyWatcherProtocolWrapper::decode_u24("0a0f00") == 0x000f0au);
    CHECK(sw::SkyWatcherProtocolWrapper::decode_u24("ABCDEF") == 0xefcdabu);
}

TEST_CASE("Sky-Watcher wrapper - a version reply with a zero byte or a two-digit minor decodes",
          "[skywatcher][mutation][unit]") {
    // :122 a zero major or minor byte is a value, not a decode failure; :140 a minor of 10 or more has no pad.
    CHECK(sw::detail::version_from_datagram("=000000\r") == "0.00");
    CHECK(sw::detail::version_from_datagram("=030000\r") == "3.00");
    CHECK(sw::detail::version_from_datagram("=030A00\r") == "3.10");
    CHECK(sw::detail::version_from_datagram("=030900\r") == "3.09");
    // :224 a datagram shorter than "=" and six digits is no reply at all, not an unreadable version.
    CHECK(sw::detail::version_from_datagram("=03\r").empty());
}

TEST_CASE("Sky-Watcher wrapper - a datagram of only line ends is empty text", "[skywatcher][mutation][unit]") {
    // :217 the trim stops at an empty view instead of reading past it.
    CHECK(sw::detail::datagram_text("\r\n").empty());
    CHECK(sw::detail::datagram_text("").empty());
    CHECK(sw::detail::datagram_text("=1\r\n\r") == "=1");
}

TEST_CASE("Sky-Watcher wrapper - an OK reply must have exactly the expected data length",
          "[skywatcher][mutation][unit]") {
    // :231 only a negative length means any length; zero means a bare "=".
    CHECK(sw::detail::is_ok_reply("=", 0));
    CHECK_FALSE(sw::detail::is_ok_reply("=12", 0));
    CHECK(sw::detail::is_ok_reply("=12", -1));
    CHECK(sw::detail::is_ok_reply("=12", 2));
    CHECK_FALSE(sw::detail::is_ok_reply("!0", -1));
}

TEST_CASE("Sky-Watcher wrapper - each status bit decodes on its own", "[skywatcher][mutation][unit]") {
    // :1870, :1873, :1875 every flag is false on "000" and only its own bit sets it.
    const auto none = sw::detail::parse_axis_status("000");
    CHECK_FALSE(none.speed_mode);
    CHECK_FALSE(none.ccw);
    CHECK_FALSE(none.fast);
    CHECK_FALSE(none.running);
    CHECK_FALSE(none.blocked);
    CHECK_FALSE(none.init_done);
    CHECK_FALSE(none.level_switch_on);
    const auto ccw = sw::detail::parse_axis_status("200");
    CHECK(ccw.ccw);
    CHECK_FALSE(ccw.speed_mode);
    CHECK_FALSE(ccw.fast);
    const auto blocked = sw::detail::parse_axis_status("020");
    CHECK(blocked.blocked);
    CHECK_FALSE(blocked.running);
    const auto level = sw::detail::parse_axis_status("002");
    CHECK(level.level_switch_on);
    CHECK_FALSE(level.init_done);
    const auto all = sw::detail::parse_axis_status("777");
    CHECK(all.ccw);
    CHECK(all.blocked);
    CHECK(all.level_switch_on);
}

// ── The serial probe ────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher wrapper - the probe sets its own rate on a line another program left at 115200",
          "[skywatcher][mutation][serial][probe]") {
    // :365 the probe's open configures the line at 9600, whatever rate the tty was left at.
    FakeSkyWatcherSerialBoard board;
    board.set_line_baud(115200);
    board.answer_only_at_baud(9600);
    CHECK(sw::probe_skywatcher_port(board.slave_path(), 9600) == "033A44");
}

TEST_CASE("Sky-Watcher wrapper - the probe returns as soon as the reply's CR arrives",
          "[skywatcher][mutation][serial][probe]") {
    // :416 the CR ends the read; a read that dropped it would run to its 1.5 s deadline.
    FakeSkyWatcherSerialBoard board;
    const auto start = std::chrono::steady_clock::now();
    CHECK(sw::probe_skywatcher_port(board.slave_path(), 9600) == "033A44");
    CHECK(std::chrono::steady_clock::now() - start < 1000ms);
}

TEST_CASE("Sky-Watcher wrapper - a probe reply one digit short is no version",
          "[skywatcher][mutation][serial][probe]") {
    // :420 the CR is not part of the reply, :423 "=" and five digits is too short.
    FakeSkyWatcherSerialBoard board;
    board.set_version_reply("03273");
    CHECK(sw::probe_skywatcher_port(board.slave_path(), 9600).empty());
    CHECK(board.count_frames('e') == 1);
}

TEST_CASE("Sky-Watcher wrapper - bytes left on the line before a 115200 probe are flushed and not read",
          "[skywatcher][mutation][serial][probe]") {
    FakeSkyWatcherSerialBoard board;
    SECTION("before the hand-controller echo test") {
        // :384 a stale "B#" would read as a SynScan handset's echo and skip the port.
        queue_stale_reply(board, "B#");
        CHECK(sw::probe_skywatcher_port(board.slave_path(), 115200) == "033A44");
    }
    SECTION("before the version probe") {
        // :403 a stale refusal that lands after the echo test would be read as the probe's answer.
        sw::SkyWatcherOsCalls os;
        os.probe_set_baud = [&](int) {
            queue_stale_reply(board, "!0");
            return true;
        };
        CHECK(sw::probe_skywatcher_port(board.slave_path(), 115200, os) == "033A44");
    }
}

// ── The serial scan ─────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher wrapper - a raw node with no USB descriptor is skipped",
          "[skywatcher][mutation][serial][probe]") {
    CaseWatchdog watchdog(60s);
    // :462 a node sysfs says nothing about is not a candidate, and is not read as one.
    alpacacore::test::FakeUsbSerialTree tree;
    std::ofstream(tree.dev() / "ttyUSB3").put('\0');
    CHECK(sw::enumerate_skywatcher_ports(tree.roots()).empty());
}

// ── Wi-Fi discovery ─────────────────────────────────────────────────────────────────────────────────────────────────

namespace {

// A motor controller's Wi-Fi module on a loopback port: answers each ":e1" with the EQM-35 Pro version after
// `delay`, to the address it came from. Bound to `bind_host` ("0.0.0.0" also hears broadcasts), or kept silent.
class UdpResponder {
public:
    explicit UdpResponder(const char* bind_host = "127.0.0.1", std::chrono::milliseconds delay = 0ms,
                          bool silent = false)
        : delay_(delay) {
        REQUIRE(socket_.fd >= 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = 0;
        REQUIRE(::inet_pton(AF_INET, bind_host, &addr.sin_addr) == 1);
        REQUIRE(::bind(socket_.fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
        socklen_t len = sizeof(addr);
        REQUIRE(::getsockname(socket_.fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0);
        port_ = ntohs(addr.sin_port);
        if (!silent) thread_ = std::thread([this] { serve(); });
    }
    ~UdpResponder() {
        stop_.store(true);
        if (thread_.joinable()) thread_.join();
    }
    UdpResponder(const UdpResponder&) = delete;
    UdpResponder& operator=(const UdpResponder&) = delete;
    int port() const { return port_; }

private:
    void serve() {
        while (!stop_.load()) {
            pollfd pfd{};
            pfd.fd = socket_.fd;
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, 10) <= 0) continue;
            char buf[64];
            sockaddr_in from{};
            socklen_t from_len = sizeof(from);
            const ssize_t n =
                ::recvfrom(socket_.fd, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&from), &from_len);
            if (n != 4 || std::string(buf, 4) != ":e1\r") continue;
            if (delay_ > 0ms) std::this_thread::sleep_for(delay_);
            const char reply[] = "=032732\r";
            ::sendto(socket_.fd, reply, sizeof(reply) - 1, 0, reinterpret_cast<sockaddr*>(&from), from_len);
        }
    }

    struct Socket {
        int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
        ~Socket() {
            if (fd >= 0) ::close(fd);
        }
    } socket_;
    int port_ = 0;
    std::chrono::milliseconds delay_;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

sw::SkyWatcherDiscoveryTargets targets_at(int port, std::string ap_host, std::vector<std::string> broadcast) {
    sw::SkyWatcherDiscoveryTargets t;
    t.ap_host = std::move(ap_host);
    t.port = port;
    t.broadcast = std::move(broadcast);
    return t;
}

bool lists_host(const std::vector<sw::SkyWatcherHostInfo>& hosts, const std::string& host) {
    for (const auto& h : hosts) {
        if (h.host == host && h.firmware_version == "3.39") return true;
    }
    return false;
}

}  // namespace

TEST_CASE("Sky-Watcher wrapper - discovery waits half a second for a silent AP address and no longer",
          "[skywatcher][mutation][discovery]") {
    // :503 - :505 the AP probe's receive timeout is 500 ms: set, and neither zero (no timeout) nor longer.
    // :515 the wait seam runs once for it.
    CaseWatchdog watchdog(20s);
    UdpResponder ap("127.0.0.1", 0ms, /*silent=*/true);
    auto targets = targets_at(ap.port(), "127.0.0.1", {});
    int ap_waits = 0;
    targets.on_receive_wait = [&](bool ap_probe) { ap_waits += ap_probe ? 1 : 0; };
    const auto start = std::chrono::steady_clock::now();
    const auto hosts = sw::discover_skywatcher_hosts(10, targets);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    CHECK_FALSE(lists_host(hosts, "127.0.0.1"));
    CHECK(ap_waits == 1);
    CHECK(elapsed >= 450ms);
    CHECK(elapsed < 5s);
}

TEST_CASE("Sky-Watcher wrapper - discovery lists an AP address that answers inside its window",
          "[skywatcher][mutation][discovery]") {
    // :504 a reply 150 ms after the probe is inside the 500 ms wait; :516, :595 the answer is read and listed.
    CaseWatchdog watchdog(20s);
    UdpResponder ap("127.0.0.1", 150ms);
    const auto hosts = sw::discover_skywatcher_hosts(10, targets_at(ap.port(), "127.0.0.1", {}));
    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.0.1");
    CHECK(hosts[0].udp_port == ap.port());
    CHECK(hosts[0].firmware_version == "3.39");
}

// #4069: a signal does not end the wait for the answer.
TEST_CASE("Sky-Watcher wrapper - discovery finds an AP address while signals interrupt its wait (#4069)",
          "[skywatcher][mutation][discovery]") {
    CaseWatchdog watchdog(20s);
    UdpResponder ap("127.0.0.1", 150ms);
    const alpacacore::test::SignalStorm signals;
    const auto hosts = sw::discover_skywatcher_hosts(10, targets_at(ap.port(), "127.0.0.1", {}));
    CHECK(lists_host(hosts, "127.0.0.1"));
}

TEST_CASE("Sky-Watcher wrapper - discovery broadcasts and ends its window on time",
          "[skywatcher][mutation][discovery]") {
    // :530, :531 the broadcast socket may send to a broadcast address; :581 a responder is listed;
    // :533 each wait is 200 ms, so a 200 ms window ends well before a second has passed.
    CaseWatchdog watchdog(20s);
    UdpResponder any("0.0.0.0");
    const auto start = std::chrono::steady_clock::now();
    const auto hosts =
        sw::discover_skywatcher_hosts(200, targets_at(any.port(), "255.255.255.255", {"127.255.255.255"}));
    const auto elapsed = std::chrono::steady_clock::now() - start;
    CHECK(lists_host(hosts, "127.0.0.1"));
    CHECK(elapsed < 1000ms);
}

TEST_CASE("Sky-Watcher wrapper - discovery broadcasts on a local interface without explicit targets",
          "[skywatcher][mutation][discovery]") {
    // :540 - :542 each broadcast-capable IPv4 interface's broadcast address is a target. The host's own broadcast
    // reaches a local socket bound to the wildcard address, so the reply comes from one of the host's addresses.
    std::vector<std::string> local;
    ifaddrs* ifaddr = nullptr;
    REQUIRE(::getifaddrs(&ifaddr) == 0);
    for (ifaddrs* ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next) {
        if (!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET) continue;
        if (!(ifa->ifa_flags & IFF_BROADCAST) || !ifa->ifa_broadaddr || !(ifa->ifa_flags & IFF_UP)) continue;
        char buf[INET_ADDRSTRLEN] = {};
        ::inet_ntop(AF_INET, &reinterpret_cast<sockaddr_in*>(ifa->ifa_addr)->sin_addr, buf, sizeof(buf));
        local.emplace_back(buf);
    }
    ::freeifaddrs(ifaddr);
    if (local.empty()) {
        WARN("no broadcast-capable IPv4 interface on this host; nothing to check");
        return;
    }
    CaseWatchdog watchdog(20s);
    UdpResponder any("0.0.0.0");
    const auto hosts = sw::discover_skywatcher_hosts(200, targets_at(any.port(), "255.255.255.255", {}));
    bool found = false;
    for (const auto& address : local) found = found || lists_host(hosts, address);
    CHECK(found);
}

TEST_CASE("Sky-Watcher wrapper - discovery closes the AP probe's socket on every path",
          "[skywatcher][mutation][discovery]") {
    // :499 an address that does not parse, :509 a probe the socket may not send, :517 a probe that was answered.
    CaseWatchdog watchdog(20s);
    UdpResponder ap("127.0.0.1");
    const auto before = open_sockets().size();
    CHECK(sw::discover_skywatcher_hosts(10, targets_at(ap.port(), "not-an-address", {})).empty());
    CHECK(open_sockets().size() == before);
    CHECK(sw::discover_skywatcher_hosts(10, targets_at(ap.port(), "255.255.255.255", {})).empty());
    CHECK(open_sockets().size() == before);
    CHECK(sw::discover_skywatcher_hosts(10, targets_at(ap.port(), "127.0.0.1", {})).size() == 1);
    CHECK(open_sockets().size() == before);
}

// ── Connect, disconnect and the transport's own resources ─────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher wrapper - an exchange before any connect is refused as not connected",
          "[skywatcher][mutation][unit]") {
    // :741 a wrapper that never connected refuses at once: it neither touches a transport nor stamps a loss.
    sw::SkyWatcherProtocolWrapper proto;
    std::string message;
    CHECK(error_code_of([&] { (void)proto.inquire_position(sw::kAxisRa); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Not connected to Sky-Watcher motor controller");
    CHECK_FALSE(proto.consume_link_lost_at().has_value());
}

TEST_CASE("Sky-Watcher wrapper - a good connect clears the last connect's failure", "[skywatcher][mutation][udp]") {
    CaseWatchdog watchdog(60s);
    // :620
    ScriptedUdp board;
    auto proto = board.make_wrapper();
    auto no_host = ScriptedUdp::info();
    no_host.host.clear();
    CHECK_FALSE(proto->connect(no_host));
    CHECK(proto->connect_failure() == "no host is set");
    REQUIRE(proto->connect(ScriptedUdp::info()));
    CHECK(proto->connect_failure().empty());
}

TEST_CASE("Sky-Watcher wrapper - a response timeout of zero means the 1 s default", "[skywatcher][mutation][udp]") {
    CaseWatchdog watchdog(60s);
    // :633 zero is "unset", not a zero-length wait that would fail every exchange.
    ScriptedUdp board;
    auto proto = board.make_wrapper();
    REQUIRE(proto->connect(ScriptedUdp::info(0)));
    REQUIRE_FALSE(board.waits.empty());
    CHECK(board.waits.front() == std::chrono::microseconds(1000ms));
    CHECK(proto->inquire_position(sw::kAxisRa) == 0x800000u);
}

TEST_CASE("Sky-Watcher wrapper - the network socket is closed by disconnect and by the destructor",
          "[skywatcher][mutation][udp]") {
    CaseWatchdog watchdog(60s);
    ScriptedUdp board;
    SECTION("disconnect") {
        // :984, :985
        auto proto = board.make_wrapper();
        REQUIRE(proto->connect(ScriptedUdp::info()));
        const std::string socket = board.send_sockets.back();
        REQUIRE(socket_open(socket));
        proto->disconnect();
        CHECK_FALSE(socket_open(socket));
    }
    SECTION("the destructor") {
        // :612 a wrapper destroyed while connected releases its link.
        auto proto = board.make_wrapper();
        REQUIRE(proto->connect(ScriptedUdp::info()));
        const std::string socket = board.send_sockets.back();
        REQUIRE(socket_open(socket));
        proto.reset();
        CHECK_FALSE(socket_open(socket));
    }
}

TEST_CASE("Sky-Watcher wrapper - a refused network connect leaves no socket open", "[skywatcher][mutation][udp]") {
    CaseWatchdog watchdog(60s);
    // :1124 a host name that does not resolve, :1135 an address connect() refuses (broadcast without SO_BROADCAST).
    ScriptedUdp board;
    auto proto = board.make_wrapper();
    const auto before = open_sockets().size();
    auto unresolved = ScriptedUdp::info();
    unresolved.host = "skywatcher.invalid";
    CHECK_FALSE(proto->connect(unresolved));
    CHECK(open_sockets().size() == before);
    auto broadcast = ScriptedUdp::info();
    broadcast.host = "255.255.255.255";
    CHECK_FALSE(proto->connect(broadcast));
    CHECK(open_sockets().size() == before);
}

TEST_CASE("Sky-Watcher wrapper - a connect probe that fails hard is a refused connect and not a lost link",
          "[skywatcher][mutation][udp]") {
    CaseWatchdog watchdog(60s);
    // :1007 before the link is up, an unusable socket refuses the connect and stamps no loss.
    ScriptedUdp board;
    board.on_recv = [](int flags, auto) -> std::optional<ScriptedUdp::Datagram> {
        if ((flags & MSG_DONTWAIT) != 0) return std::nullopt;
        return ScriptedUdp::Datagram{"", 0ms, ENOTCONN};
    };
    auto proto = board.make_wrapper();
    CHECK_FALSE(proto->connect(ScriptedUdp::info()));
    CHECK(proto->connect_failure() == "the mount did not reply to the handshake");
    CHECK_FALSE(proto->consume_link_lost_at().has_value());
    CHECK_FALSE(proto->link_alive());
}

TEST_CASE("Sky-Watcher wrapper - a lost-at stamp a caller notes is the one a relink reads",
          "[skywatcher][mutation][unit]") {
    // :929, :1690 the first stamp wins and is read once.
    sw::SkyWatcherProtocolWrapper proto;
    const auto at = std::chrono::steady_clock::now() - 5s;
    proto.note_link_lost_at(at);
    proto.note_link_lost_at(at + 1s);
    const auto stamped = proto.consume_link_lost_at();
    REQUIRE(stamped.has_value());
    CHECK(*stamped == at);
    CHECK_FALSE(proto.consume_link_lost_at().has_value());
}

TEST_CASE("Sky-Watcher wrapper - finishing a lost close leaves a healthy link alone", "[skywatcher][mutation][udp]") {
    // :922 only a pending loss is closed.
    UdpRig rig;
    rig.proto->finish_lost_close();
    CHECK(rig.proto->is_connected());
    CHECK(rig.proto->link_alive());
    CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
}

// ── link_alive() ────────────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher wrapper - a pulled adapter closes a second session on the same wrapper",
          "[skywatcher][mutation][serial][connected]") {
    // :702 the node check judges the session it ran on, the second one included; :710 a node that no longer
    // exists (ENOENT) is the loss; :730 the close runs when nothing holds the link.
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherProtocolWrapper proto;
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.response_timeout_ms = 300;
    REQUIRE(proto.connect(info));
    proto.disconnect();
    REQUIRE(proto.connect(info));
    REQUIRE(proto.link_alive());
    board.sever_link();
    CHECK_FALSE(proto.link_alive());
    CHECK_FALSE(proto.is_connected());
    CHECK(proto.consume_link_lost_at().has_value());
}

TEST_CASE("Sky-Watcher wrapper - a port path that cannot be looked up for another reason is not a pulled adapter",
          "[skywatcher][mutation][serial][connected]") {
    // :710 only ENOENT and ENOTDIR say the node is gone; a symlink loop (ELOOP) on the configured path says nothing
    // about the adapter behind the open fd.
    FakeSkyWatcherSerialBoard board;
    auto pattern = (std::filesystem::temp_directory_path() / "skywatcher-sc-XXXXXX").string();
    REQUIRE(::mkdtemp(pattern.data()) != nullptr);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() {
            std::error_code ec;
            std::filesystem::remove_all(path, ec);
        }
    } cleanup{pattern};
    const auto port = cleanup.path / "mount";
    std::filesystem::create_symlink(board.slave_path(), port);
    sw::SkyWatcherProtocolWrapper proto;
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = port.string();
    REQUIRE(proto.connect(info));
    std::filesystem::remove(port);
    std::filesystem::create_symlink(port, port);  // the path now loops
    CHECK(proto.link_alive());
    CHECK(proto.is_connected());
    proto.disconnect();
}

TEST_CASE("Sky-Watcher wrapper - a node lost while an exchange holds the link is not closed under it",
          "[skywatcher][mutation][serial][connected]") {
    // :730 link_alive() closes only when it got the I/O lock.
    CaseWatchdog watchdog(30s);
    SeamedSerial s(300);
    alpacacore::test::Latch inside;
    std::atomic<bool> hold{true};
    s.poll_hook = [&](int fd, short events, int timeout_ms) {
        if (events == POLLIN && hold.load()) return 1;
        return SeamedSerial::real_poll(fd, events, timeout_ms);
    };
    s.read_hook = [&](int fd, char* buf, std::size_t len) -> std::ptrdiff_t {
        if (hold.exchange(false)) {
            inside.block();
            errno = EAGAIN;
            return -1;
        }
        return ::read(fd, buf, len);
    };
    std::atomic<int> code{-2};
    std::jthread exchange(
        [&] { code = alpacacore::test::worker_code_of([&] { (void)s.proto->inquire_position(1); }); });
    alpacacore::test::ReleaseLatchOnExit release{inside};
    REQUIRE(inside.wait_entered());
    CaseLog log;
    s.board.sever_link();
    CHECK_FALSE(s.proto->link_alive());
    CHECK(log.count("has gone away; link closed") == 0);
    inside.release();
    exchange.join();
    CHECK(code.load() == AlpacaError::NotConnected);
    CHECK_FALSE(s.proto->is_connected());
}

TEST_CASE("Sky-Watcher wrapper - a loss verdict reports the session that a relink or a disconnect left",
          "[skywatcher][mutation][serial][connected]") {
    // :727 after a node-gone verdict whose session is gone, link_alive() answers for what is there now.
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard old_board;
    FakeSkyWatcherSerialBoard new_board;
    sw::ConnectionInfo old_info;
    old_info.type = sw::ConnectionType::Serial;
    old_info.port_path = old_board.slave_path();
    old_info.response_timeout_ms = 100;
    sw::ConnectionInfo new_info = old_info;
    new_info.port_path = new_board.slave_path();
    sw::SkyWatcherProtocolWrapper proto;
    proto.set_task_clock(clock);
    REQUIRE(proto.connect(old_info));
    old_board.sever_link();
    SECTION("a relink: alive") {
        proto.set_link_loss_hook_for_test([&](auto point) {
            if (point == sw::SkyWatcherProtocolWrapper::LinkLossPoint::AfterNodeCheck) REQUIRE(proto.connect(new_info));
        });
        const bool alive = proto.link_alive();
        proto.set_link_loss_hook_for_test({});
        CHECK(alive);
    }
    SECTION("a disconnect: not alive") {
        proto.set_link_loss_hook_for_test([&](auto point) {
            if (point == sw::SkyWatcherProtocolWrapper::LinkLossPoint::AfterNodeCheck) proto.disconnect();
        });
        const bool alive = proto.link_alive();
        proto.set_link_loss_hook_for_test({});
        CHECK_FALSE(alive);
    }
    proto.disconnect();
}

namespace {

// A UDP link whose fault has stood for the whole staleness bound: the next link_alive() reaches the loss.
struct StaleRig {
    FakeTaskClock clock;
    UdpRig rig;
    StaleRig() {
        rig.proto->set_task_clock(clock);
        for (int i = 0; i < 3; ++i) rig.time_out_once();
        REQUIRE(rig.proto->link_faulted());
        clock.advance(alpacacore::util::kLinkStalenessBound);
    }
};

}  // namespace

TEST_CASE("Sky-Watcher wrapper - a stale fault closes the link at once when nothing holds it",
          "[skywatcher][mutation][udp][connected]") {
    // :909 the loss closes the transport there and then.
    StaleRig s;
    const std::string socket = s.rig.board.send_sockets.back();
    CHECK_FALSE(s.rig.proto->link_alive());
    CHECK_FALSE(s.rig.proto->is_connected());
    CHECK_FALSE(socket_open(socket));
    CHECK(s.rig.proto->link_fault().find("consecutive failures") != std::string::npos);
}

TEST_CASE("Sky-Watcher wrapper - a stale verdict whose session was disconnected reads not alive",
          "[skywatcher][mutation][udp][connected]") {
    // :699
    StaleRig s;
    s.rig.proto->set_link_loss_hook_for_test([&](auto point) {
        if (point == sw::SkyWatcherProtocolWrapper::LinkLossPoint::AfterStaleVerdict) s.rig.proto->disconnect();
    });
    const bool alive = s.rig.proto->link_alive();
    s.rig.proto->set_link_loss_hook_for_test({});
    CHECK_FALSE(alive);
}

TEST_CASE("Sky-Watcher wrapper - a network session after a serial one watches no serial node",
          "[skywatcher][mutation][udp][connected]") {
    // :970 disconnect forgets the serial node, so a later Wi-Fi link is not judged by it.
    ScriptedUdp udp;
    auto proto = udp.make_wrapper();
    {
        FakeSkyWatcherSerialBoard board;
        sw::ConnectionInfo serial;
        serial.type = sw::ConnectionType::Serial;
        serial.port_path = board.slave_path();
        REQUIRE(proto->connect(serial));
        proto->disconnect();
    }  // the board and its node are gone
    REQUIRE(proto->connect(ScriptedUdp::info()));
    CHECK(proto->link_alive());
    CHECK(proto->is_connected());
}

TEST_CASE("Sky-Watcher wrapper - a hard network error keeps the latched fault's text", "[skywatcher][mutation][udp]") {
    // :1012 the loss keeps why the link was faulted.
    UdpRig rig;
    for (int i = 0; i < 3; ++i) rig.time_out_once();
    REQUIRE(rig.proto->link_faulted());
    // The socket fails on the reply wait of the next ":j1", after the resync that the timeouts left owing.
    const std::size_t armed = rig.board.sent.size();
    rig.board.on_recv = [&](int flags, auto) -> std::optional<ScriptedUdp::Datagram> {
        if ((flags & MSG_DONTWAIT) != 0 || rig.board.sent.size() <= armed || rig.board.sent.back() != ":j1") {
            return std::nullopt;
        }
        return ScriptedUdp::Datagram{"", 0ms, EBADF};
    };
    CHECK(error_code_of([&] { (void)rig.proto->inquire_position(1); }) == AlpacaError::NotConnected);
    CHECK_FALSE(rig.proto->is_connected());
    CHECK(rig.proto->link_fault().find("consecutive failures") != std::string::npos);
}

// ── The UDP exchange ────────────────────────────────────────────────────────────────────────────────────────────────

namespace {

// settle_drain()'s 50 ms receive timeout, as the socket reports it back: the kernel keeps it in jiffies, so it can
// come back a little longer. The resync's is 100 ms, the reply wait's the response timeout.
bool settle_wait(std::chrono::microseconds wait) { return wait >= 40ms && wait <= 60ms; }

// The board leaves the first `n` frames of `frame` unanswered.
void drop_replies(ScriptedUdp& board, std::string frame, int n) {
    auto left = std::make_shared<int>(n);
    board.answer = [&board, frame = std::move(frame), left](const std::string& f) {
        if (f == frame && *left > 0) {
            --*left;
            return std::vector<ScriptedUdp::Datagram>{};
        }
        return board.board_answer(f);
    };
}

}  // namespace

TEST_CASE("Sky-Watcher wrapper - a UDP command is sent three times and no more", "[skywatcher][mutation][udp]") {
    // :1420 kUdpRetries attempts, counted from the first.
    UdpRig rig;
    SECTION("two replies lost: the third send is answered") {
        drop_replies(rig.board, ":j1\r", 2);
        CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
        CHECK(rig.board.count_sent(":j1") == 3);
    }
    SECTION("three replies lost: no fourth send") {
        drop_replies(rig.board, ":j1\r", 3);
        CHECK(error_code_of([&] { (void)rig.proto->inquire_position(sw::kAxisRa); }) == AlpacaError::DriverException);
        CHECK(rig.board.count_sent(":j1") == 3);
    }
}

TEST_CASE("Sky-Watcher wrapper - a stale datagram waiting before a UDP send is drained and not taken as the reply",
          "[skywatcher][mutation][udp]") {
    // :1423, :1513
    UdpRig rig;
    bool stale = true;
    rig.board.on_recv = [&](int, auto) -> std::optional<ScriptedUdp::Datagram> {
        if (!std::exchange(stale, false)) return std::nullopt;
        return ScriptedUdp::Datagram{"=563412\r"};
    };
    CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
    CHECK(rig.board.waits.size() == 1);  // Only the reply may block.
}

TEST_CASE("Sky-Watcher wrapper - a dirty UDP link waits out the settle window before its resync",
          "[skywatcher][mutation][udp]") {
    // :1434 the 300 ms settle, :1576 waited on the socket, then :1439 one resync and the link is clean again.
    UdpRig rig;
    rig.time_out_once();
    const auto start = rig.board.now;
    std::optional<ScriptedUdp::Clock::time_point> resync_at;
    rig.board.on_send = [&](int, const std::string& frame) -> std::ptrdiff_t {
        if (frame == ":e1\r" && !resync_at) resync_at = rig.board.now;
        return 0;
    };
    for (int i = 0; i < 3; ++i) CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
    REQUIRE(resync_at.has_value());
    CHECK(*resync_at - start >= 300ms);
    CHECK(rig.board.count_sent(":e1") == 1);
}

TEST_CASE("Sky-Watcher wrapper - an empty UDP frame is sent and waited on like any other",
          "[skywatcher][mutation][udp]") {
    UdpRig rig;
    std::string message;
    SECTION("a plain send") {
        // :1441 a zero-byte send is a send, not a failure.
        CHECK(error_code_of([&] { (void)rig.proto->send_raw_command(""); }, &message) == AlpacaError::DriverException);
    }
    SECTION("the resend after a rebuilt socket") {
        // :1449
        bool failed = false;
        rig.board.on_send = [&](int, const std::string& frame) -> std::ptrdiff_t {
            if (frame.empty() && !std::exchange(failed, true)) {
                errno = ENETUNREACH;
                return -1;
            }
            return 0;
        };
        CHECK(error_code_of([&] { (void)rig.proto->send_raw_command(""); }, &message) == AlpacaError::DriverException);
        CHECK(failed);
    }
    CHECK(message.find("Timeout waiting for motor controller reply") != std::string::npos);
}

TEST_CASE("Sky-Watcher wrapper - a UDP socket the kernel invalidated is rebuilt and the frame resent once",
          "[skywatcher][mutation][udp]") {
    UdpRig rig;
    std::string stale_socket;
    rig.board.on_send = [&](int fd, const std::string& frame) -> std::ptrdiff_t {
        if (frame != ":j1\r") return 0;
        if (stale_socket.empty()) stale_socket = socket_name(fd);
        if (socket_name(fd) == stale_socket) {
            errno = ENETUNREACH;
            return -1;
        }
        return 0;
    };
    // :1448 the socket is rebuilt, :1449 the frame is resent on it at once (no resync in this exchange).
    CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
    CHECK(rig.board.sent == std::vector<std::string>{":j1"});
    REQUIRE(rig.board.send_sockets.size() == 1);
    CHECK(rig.board.send_sockets[0] != stale_socket);
    // :1525, :1526 the invalidated socket is closed.
    CHECK_FALSE(socket_open(stale_socket));
    // :1442 the failed send left the link dirty: the next command resyncs first.
    rig.board.sent.clear();
    CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
    CHECK(rig.board.sent == std::vector<std::string>{":e1", ":j1"});
}

TEST_CASE("Sky-Watcher wrapper - a UDP send on an unusable socket loses the link at once",
          "[skywatcher][mutation][udp]") {
    // :1453 a send that fails with no rebuild to try is the socket error, reported there and then.
    UdpRig rig;
    rig.board.on_send = [](int, const std::string&) -> std::ptrdiff_t {
        errno = EBADF;
        return -1;
    };
    std::string message;
    CHECK(error_code_of([&] { (void)rig.proto->inquire_position(sw::kAxisRa); }, &message) ==
          AlpacaError::NotConnected);
    CHECK(message.find("UDP send failed") != std::string::npos);
    CHECK_FALSE(rig.proto->is_connected());
}

TEST_CASE("Sky-Watcher wrapper - every UDP reply wait is bounded by what is left of the timeout",
          "[skywatcher][mutation][udp]") {
    // :1459 a wait with nothing left is not made: the board's only answer is of the wrong shape and lands exactly
    // at the deadline, so the wait loop comes round once more with no time left. :1463 a whole second is one
    // second, never zero (no timeout at all) or more.
    UdpRig rig(1000);
    rig.board.answer = [](const std::string& f) {
        if (f == ":j1\r") return std::vector<ScriptedUdp::Datagram>{{"=\r", 1000ms}};
        return std::vector<ScriptedUdp::Datagram>{};
    };
    CHECK(error_code_of([&] { (void)rig.proto->inquire_position(sw::kAxisRa); }) == AlpacaError::DriverException);
    REQUIRE_FALSE(rig.board.waits.empty());
    CHECK(rig.board.waits.front() == std::chrono::microseconds(1000ms));
    CHECK_FALSE(rig.board.unbounded_wait);
    for (const auto wait : rig.board.waits) CHECK(wait <= std::chrono::microseconds(1000ms));
}

TEST_CASE("Sky-Watcher wrapper - what a UDP exchange that times out heard decides whether it counts as silence",
          "[skywatcher][mutation][udp]") {
    UdpRig rig;
    bool latches = false;
    SECTION("a reply of the wrong shape is the board talking") {
        // :1471
        rig.board.answer = [&](const std::string& f) {
            if (f == ":j1\r") return std::vector<ScriptedUdp::Datagram>{{"=\r"}};
            return rig.board.board_answer(f);
        };
        latches = false;
    }
    SECTION("a refused send and two unanswered resyncs count as three silent exchanges") {
        rig.board.on_send = [](int, const std::string&) -> std::ptrdiff_t {
            errno = ECONNREFUSED;
            return -1;
        };
        latches = true;
    }
    SECTION("an empty datagram is not") {
        // :1470
        rig.board.answer = [&](const std::string& f) {
            if (f == ":j1\r") return std::vector<ScriptedUdp::Datagram>{{""}};
            return rig.board.board_answer(f);
        };
        latches = true;
    }
    SECTION("an empty datagram drained before the send is not") {
        // :1514 the drain stops at it
        rig.board.silent = true;
        // The callback outlives this section. Alternate empty datagrams with an empty queue.
        rig.board.on_recv = [drains = 0](int flags, auto) mutable -> std::optional<ScriptedUdp::Datagram> {
            if ((flags & MSG_DONTWAIT) == 0 || ++drains % 2 == 0) return std::nullopt;
            return ScriptedUdp::Datagram{""};
        };
        latches = true;
    }
    SECTION("an empty datagram during the settle window is not") {
        // :1576
        rig.board.silent = true;
        rig.board.on_recv = [&](int flags, auto wait) -> std::optional<ScriptedUdp::Datagram> {
            if ((flags & MSG_DONTWAIT) != 0 || !settle_wait(wait)) return std::nullopt;
            return ScriptedUdp::Datagram{""};
        };
        latches = true;
    }
    SECTION("a late datagram during the settle window is the board talking") {
        // :1577
        rig.board.silent = true;
        rig.board.on_recv = [&](int flags, auto wait) -> std::optional<ScriptedUdp::Datagram> {
            if ((flags & MSG_DONTWAIT) != 0 || !settle_wait(wait)) return std::nullopt;
            return ScriptedUdp::Datagram{"=123456\r"};
        };
        latches = false;
    }
    for (int i = 0; i < 3; ++i) {
        CHECK(error_code_of([&] { (void)rig.proto->inquire_position(sw::kAxisRa); }) == AlpacaError::DriverException);
    }
    CHECK(rig.proto->link_faulted() == latches);
}

TEST_CASE("Sky-Watcher wrapper - a raw UDP command skips a datagram that is not a reply",
          "[skywatcher][mutation][udp]") {
    // :1485
    UdpRig rig;
    rig.board.answer = [&](const std::string& f) {
        if (f == ":j1\r") return std::vector<ScriptedUdp::Datagram>{{"XYZ\r"}, {"=000080\r"}};
        return rig.board.board_answer(f);
    };
    CHECK(rig.proto->send_raw_command(":j1\r") == "=000080");
}

// #4069: a signal does not end the wait for the reply, and the command is not sent again.
TEST_CASE("Sky-Watcher wrapper - a UDP receive that a signal interrupts waits on for the reply (#4069)",
          "[skywatcher][mutation][udp]") {
    UdpRig rig;
    bool interrupted = false;
    rig.board.on_recv = [&](int flags, auto) -> std::optional<ScriptedUdp::Datagram> {
        if ((flags & MSG_DONTWAIT) != 0 || std::exchange(interrupted, true)) return std::nullopt;
        return ScriptedUdp::Datagram{"", 0ms, EINTR};
    };
    CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
    CHECK(interrupted);
    CHECK(rig.board.sent.size() == 1);
}

TEST_CASE("Sky-Watcher wrapper - a UDP board that only interrupts times out on schedule (#4069)",
          "[skywatcher][mutation][udp]") {
    UdpRig rig;
    rig.board.on_recv = [&](int flags, auto) -> std::optional<ScriptedUdp::Datagram> {
        if ((flags & MSG_DONTWAIT) != 0) return std::nullopt;
        return ScriptedUdp::Datagram{"", 0ms, EINTR};
    };
    const auto start = rig.board.now;
    CHECK(error_code_of([&] { (void)rig.proto->inquire_position(sw::kAxisRa); }) == AlpacaError::DriverException);
    CHECK(rig.board.now - start >= 250ms);
    CHECK(rig.board.now - start < 5s);
}

TEST_CASE("Sky-Watcher wrapper - a refused UDP receive fails the command and the next one resyncs",
          "[skywatcher][mutation][udp]") {
    // :1493 only EAGAIN, EWOULDBLOCK and EINTR are a timeout; :1497 an error leaves the link dirty.
    UdpRig rig;
    bool refused = false;
    rig.board.on_recv = [&](int flags, auto) -> std::optional<ScriptedUdp::Datagram> {
        if ((flags & MSG_DONTWAIT) != 0 || rig.board.sent.empty() || std::exchange(refused, true)) {
            return std::nullopt;
        }
        return ScriptedUdp::Datagram{"", 0ms, ECONNREFUSED};
    };
    std::string message;
    CHECK(error_code_of([&] { (void)rig.proto->inquire_position(sw::kAxisRa); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message.find("UDP receive failed") != std::string::npos);
    CHECK(rig.proto->is_connected());
    rig.board.sent.clear();
    CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
    CHECK(rig.board.sent == std::vector<std::string>{":e1", ":j1"});
}

TEST_CASE("Sky-Watcher wrapper - a UDP resync waits for the board's own version and not any datagram",
          "[skywatcher][mutation][udp]") {
    // :1558 a stale datagram during the resync is skipped; the ":e1" answer behind it aligns the stream.
    UdpRig rig;
    rig.time_out_once();
    bool stale = true;
    rig.board.on_recv = [&](int flags, auto) -> std::optional<ScriptedUdp::Datagram> {
        if ((flags & MSG_DONTWAIT) != 0 || rig.board.sent.empty() || rig.board.sent.back() != ":e1" ||
            !std::exchange(stale, false)) {
            return std::nullopt;
        }
        return ScriptedUdp::Datagram{"=AAAAAA\r"};
    };
    rig.board.sent.clear();
    CHECK(rig.proto->inquire_position(sw::kAxisRa) == 0x800000u);
    CHECK_FALSE(stale);
}

TEST_CASE("Sky-Watcher wrapper - a raw command waits the device's response timeout", "[skywatcher][mutation][udp]") {
    // :1819 no override means the configured timeout.
    UdpRig rig(1000);
    rig.board.answer = [&](const std::string& f) {
        if (f == ":j1\r") return std::vector<ScriptedUdp::Datagram>{{"=000080\r", 100ms}};
        return rig.board.board_answer(f);
    };
    CHECK(rig.proto->send_raw_command(":j1\r") == "=000080");
    CHECK(rig.board.count_sent(":j1") == 1);
}

// ── The serial exchange ─────────────────────────────────────────────────────────────────────────────────────────────

TEST_CASE("Sky-Watcher wrapper - a serial frame is written whole and in order also across short writes",
          "[skywatcher][mutation][serial]") {
    SeamedSerial s;
    s.board.set_counts(1, 0x812345);
    SECTION("one write") {
        // :1214 the first byte written is the ':' (the fake board would answer a frame without it).
        CHECK(s.proto->inquire_position(1) == 0x812345u);
        CHECK(s.written == ":j1\r");
    }
    SECTION("one byte per write") {
        // :1224 each retry asks for what is left, :1227 and counts what went out.
        s.write_hook = [&](int fd, const char* data, std::size_t) { return s.real_write(fd, data, 1); };
        CHECK(s.proto->inquire_position(1) == 0x812345u);
        CHECK(s.written == ":j1\r");
        CHECK(s.write_lens == std::vector<std::size_t>{4, 3, 2, 1});
    }
}

TEST_CASE("Sky-Watcher wrapper - a serial write that takes nothing is a hard error whatever errno says",
          "[skywatcher][mutation][serial]") {
    // :1230, :1233 only a negative return is EINTR or EAGAIN; zero bytes is EIO, the link's loss errno.
    SeamedSerial s;
    int stale_errno = 0;
    SECTION("EINTR") { stale_errno = EINTR; }
    SECTION("EAGAIN") { stale_errno = EAGAIN; }
    s.write_hook = [&](int, const char*, std::size_t) -> std::ptrdiff_t {
        errno = stale_errno;
        return 0;
    };
    CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::NotConnected);
    CHECK(s.writes.load() == 1);
}

TEST_CASE("Sky-Watcher wrapper - a stalled serial write polls its own fd and paces its retries",
          "[skywatcher][mutation][serial]") {
    // :1198 POLLOUT is asked of the serial fd; :1241, :1246 a writable fd that still refuses is retried 1 ms apart.
    SeamedSerial s(1000);
    int fd = -1;
    int refusals = 30;
    s.write_hook = [&](int f, const char* data, std::size_t len) -> std::ptrdiff_t {
        fd = f;
        if (refusals-- > 0) {
            errno = EAGAIN;
            return -1;
        }
        return s.real_write(f, data, len);
    };
    s.poll_hook = [](int f, short events, int timeout_ms) {
        return events == POLLOUT ? 1 : SeamedSerial::real_poll(f, events, timeout_ms);
    };
    const auto start = std::chrono::steady_clock::now();
    CHECK(s.proto->inquire_position(1) == 0x800000u);
    CHECK(std::chrono::steady_clock::now() - start >= 25ms);
    REQUIRE(fd >= 0);
    for (const int polled : s.poll_fds) CHECK(polled == fd);
}

TEST_CASE("Sky-Watcher wrapper - a write that never fits waits on the fd until its deadline and gives up once",
          "[skywatcher][mutation][serial]") {
    CaseWatchdog watchdog(60s);
    // :1201 with the real poll() on a tty whose output queue is full: one wait, not a retry loop.
    alpacacore::test::PtyPair pty("SkyWatcherFullQueue");
    std::atomic<int> writes{0};
    sw::SkyWatcherProtocolWrapper proto({}, [&](int fd, const char* data, std::size_t len) -> std::ptrdiff_t {
        if (writes++ == 0) {
            // Fill until the queue stays full: the pty moves queued bytes on to the master's side for a moment
            // after the first EAGAIN, so fill again until a write after a pause takes nothing either.
            const std::string block(4096, 'x');
            for (bool took = true; took;) {
                took = false;
                while (::write(fd, block.data(), block.size()) > 0) took = true;
                std::this_thread::sleep_for(5ms);
                if (::write(fd, block.data(), block.size()) > 0) took = true;
            }
            errno = EAGAIN;
            return -1;
        }
        return ::write(fd, data, len);
    });
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = pty.slave_path();
    info.response_timeout_ms = 200;
    REQUIRE(proto.connect(info));
    CHECK(error_code_of([&] { (void)proto.inquire_position(1); }) == AlpacaError::DriverException);
    CHECK(writes.load() <= 3);
    proto.disconnect();
}

namespace {

// The timeout of the first POLLIN wait the next exchange makes: 200 ms or less is the settle, more is the reply wait.
int first_read_wait(SeamedSerial& s) {
    s.read_budgets.clear();
    CHECK(s.proto->inquire_position(1) == 0x800000u);
    return s.read_budgets.empty() ? -1 : s.read_budgets.front();
}

}  // namespace

TEST_CASE("Sky-Watcher wrapper - a serial link is settled once after a failed exchange and then not again",
          "[skywatcher][mutation][serial]") {
    SeamedSerial s(400);
    SECTION("after a timeout") {
        // :1316 the settle clears the mark.
        s.time_out_once();
    }
    SECTION("after an overlong reply") {
        // :1373
        s.board.answer_next('j', "=" + std::string(40, '0'));
        CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::DriverException);
    }
    SECTION("after a write cut off by its deadline") {
        // :1332
        s.write_hook = [](int, const char*, std::size_t) -> std::ptrdiff_t {
            errno = EAGAIN;
            return -1;
        };
        s.poll_hook = [](int fd, short events, int timeout_ms) {
            return events == POLLOUT ? 0 : SeamedSerial::real_poll(fd, events, timeout_ms);
        };
        CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::DriverException);
        s.write_hook = nullptr;
        s.poll_hook = nullptr;
    }
    const int settle = first_read_wait(s);
    CHECK(settle > 0);
    CHECK(settle <= 200);
    CHECK(first_read_wait(s) > 200);
}

namespace {

// SeamedSerial with the link dirty, and the settle that the next exchange runs (every POLLIN wait before its write)
// answered by `settle_poll` and `settle_read`.
struct SettleRig {
    SeamedSerial s{1000};
    bool settling = false;
    int settle_polls = 0;
    int settle_reads = 0;
    std::function<int(int call)> settle_poll;
    std::function<std::ptrdiff_t(char* buf)> settle_read;

    SettleRig() {
        s.time_out_once();
        s.poll_hook = [this](int fd, short events, int timeout_ms) {
            if (settling && events == POLLIN && settle_poll) return settle_poll(++settle_polls);
            return SeamedSerial::real_poll(fd, events, timeout_ms);
        };
        s.read_hook = [this](int fd, char* buf, std::size_t len) -> std::ptrdiff_t {
            if (settling && settle_read) {
                ++settle_reads;
                return settle_read(buf);
            }
            return ::read(fd, buf, len);
        };
        s.write_hook = [this](int fd, const char* data, std::size_t len) {
            settling = false;
            return s.real_write(fd, data, len);
        };
    }
    std::uint32_t inquire() {
        settling = true;
        return s.proto->inquire_position(1);
    }
};

// Interrupt a real serial poll through the end of its budget. A single wake scheduled for the
// last fraction of a millisecond can miss that interval under load. Instead, let the wrapper
// recompute the remaining time after each EINTR and record any poll with no time left.
struct InterruptedPoll {
    int calls = 0;
    bool expired = false;

    int operator()(int budget_ms) {
        if (++calls == 1 && budget_ms > 5) std::this_thread::sleep_for(std::chrono::milliseconds(budget_ms - 5));
        if (budget_ms <= 0) {
            expired = true;
            return 0;
        }
        errno = EINTR;
        return -1;
    }
};

}  // namespace

TEST_CASE("Sky-Watcher wrapper - a signal during the serial settle re-polls the rest of the window",
          "[skywatcher][mutation][serial]") {
    // :1270 EINTR alone continues the settle; a quiet poll after it ends it, whatever errno still holds.
    SettleRig r;
    r.settle_poll = [](int call) {
        if (call == 1) {
            errno = EINTR;
            return -1;
        }
        return 0;
    };
    CHECK(r.inquire() == 0x800000u);
    CHECK(r.settle_polls == 2);
}

TEST_CASE("Sky-Watcher wrapper - a settle that reads nothing from a readable fd paces itself",
          "[skywatcher][mutation][serial]") {
    // :1291 1 ms apart, so the 200 ms window holds about 200 reads, not a busy loop.
    SettleRig r;
    r.settle_poll = [](int) { return 1; };
    r.settle_read = [](char*) -> std::ptrdiff_t {
        errno = EAGAIN;
        return -1;
    };
    CHECK(r.inquire() == 0x800000u);
    CHECK(r.settle_reads > 0);
    CHECK(r.settle_reads < 1000);
}

TEST_CASE("Sky-Watcher wrapper - a serial settle ends when its window has no whole millisecond left",
          "[skywatcher][mutation][serial]") {
    // :1263 a signal near the deadline must not cause a zero-length poll.
    SettleRig r;
    InterruptedPoll poll;
    r.settle_poll = [&](int) { return poll(r.s.read_budgets.back()); };
    CHECK(r.inquire() == 0x800000u);
    CHECK(poll.calls > 0);
    CHECK_FALSE(poll.expired);
}

TEST_CASE("Sky-Watcher wrapper - a serial settle flushes what it did not read", "[skywatcher][mutation][serial]") {
    // :1295 a reply already queued when the settle's poll gives up is flushed, not read as the next answer.
    SettleRig r;
    r.s.board.set_counts(1, 0x111111);
    queue_board_reply(r.s.board, ":j1\r", 7);
    r.s.board.set_counts(1, 0x222222);
    r.settle_poll = [](int) { return 0; };
    CHECK(r.inquire() == 0x222222u);
}

TEST_CASE("Sky-Watcher wrapper - a late reply absorbed by the settle shows the board is answering",
          "[skywatcher][mutation][serial]") {
    // :1280, :1281, :1284 each exchange times out, but the reply it missed lands in the next one's settle, so the
    // board is slow, not silent, and the link fault never latches. Real reads: the wrapper has no read seam here.
    sw::SkyWatcherProtocolWrapper proto;
    FakeSkyWatcherSerialBoard board;
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.response_timeout_ms = 100;
    REQUIRE(proto.connect(info));
    board.set_reply_latency(200);
    for (int i = 0; i < 4; ++i) {
        CHECK(error_code_of([&] { (void)proto.inquire_position(1); }) == AlpacaError::DriverException);
    }
    CHECK_FALSE(proto.link_faulted());
    board.set_reply_latency(0);
    proto.disconnect();
}

TEST_CASE("Sky-Watcher wrapper - a serial reply cut short by the timeout shows the board is answering",
          "[skywatcher][mutation][serial]") {
    // :1367
    SeamedSerial s(100);
    s.board.set_muted(true);
    bool fresh = false;
    s.write_hook = [&](int fd, const char* data, std::size_t len) {
        fresh = true;
        return s.real_write(fd, data, len);
    };
    s.poll_hook = [&](int fd, short events, int timeout_ms) {
        if (events == POLLIN && fresh) return 1;
        return SeamedSerial::real_poll(fd, events, events == POLLIN ? std::min(timeout_ms, 5) : timeout_ms);
    };
    s.read_hook = [&](int fd, char* buf, std::size_t len) -> std::ptrdiff_t {
        if (std::exchange(fresh, false)) {
            buf[0] = '=';
            return 1;
        }
        return ::read(fd, buf, len);
    };
    for (int i = 0; i < 3; ++i) {
        CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::DriverException);
    }
    CHECK_FALSE(s.proto->link_faulted());
}

TEST_CASE("Sky-Watcher wrapper - a serial read that returns nothing is not a read error",
          "[skywatcher][mutation][serial]") {
    // :1376 only a negative return carries an errno; zero bytes waits for the deadline.
    SeamedSerial s(50);
    s.poll_hook = [](int, short events, int) { return events == POLLIN ? 1 : 0; };
    s.read_hook = [](int, char*, std::size_t) -> std::ptrdiff_t {
        errno = EIO;
        return 0;
    };
    s.board.set_muted(true);
    CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::DriverException);
    CHECK(s.proto->is_connected());
}

TEST_CASE("Sky-Watcher wrapper - a serial reply of 32 data bytes is read whole", "[skywatcher][mutation][serial]") {
    // :1372 more than 32 is the overflow, 32 is not.
    SeamedSerial s;
    const std::string reply = "=" + std::string(31, '7');
    s.board.answer_next('j', reply);
    CHECK(s.proto->send_raw_command(":j1\r") == reply);
}

TEST_CASE("Sky-Watcher wrapper - a stop is sent three times before it is given up", "[skywatcher][mutation][serial]") {
    // :1300 kSerialIdempotentRetries attempts, counted from the first.
    SeamedSerial s(100);
    s.board.drop_next_frames('K', 2);
    CHECK_NOTHROW(s.proto->stop_motion(1));
    CHECK(s.board.count_frames('K') == 3);
}

TEST_CASE("Sky-Watcher wrapper - a pulled serial adapter is reported as removed", "[skywatcher][mutation][serial]") {
    std::string message;
    SECTION("before the write") {
        // :1311
        FakeSkyWatcherSerialBoard board;
        sw::SkyWatcherProtocolWrapper proto;
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Serial;
        info.port_path = board.slave_path();
        REQUIRE(proto.connect(info));
        board.sever_link();
        CHECK(error_code_of([&] { (void)proto.inquire_position(1); }, &message) == AlpacaError::NotConnected);
    }
    SECTION("during the reply wait") {
        // :1397
        SeamedSerial s(50);
        s.write_hook = [&](int, const char*, std::size_t len) -> std::ptrdiff_t {
            s.board.sever_link();
            return static_cast<std::ptrdiff_t>(len);
        };
        s.poll_hook = [](int, short, int) { return 0; };
        CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }, &message) == AlpacaError::NotConnected);
    }
    CHECK(message.find("Serial device removed") != std::string::npos);
}

TEST_CASE("Sky-Watcher wrapper - a serial failure on a removed node loses the link whatever its errno",
          "[skywatcher][mutation][serial]") {
    // :1047 the node check decides when the errno is not a loss errno.
    SeamedSerial s;
    s.write_hook = [&](int, const char*, std::size_t) -> std::ptrdiff_t {
        s.board.sever_link();
        errno = EPERM;
        return -1;
    };
    CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::NotConnected);
    CHECK_FALSE(s.proto->is_connected());
    CHECK(s.proto->consume_link_lost_at().has_value());
}

TEST_CASE("Sky-Watcher wrapper - serial write errors do not count as silence", "[skywatcher][mutation][serial]") {
    // :766 an exchange starts with no timeout recorded; only a reply wait that ran out counts toward the fault.
    SeamedSerial s;
    s.write_hook = [](int, const char*, std::size_t) -> std::ptrdiff_t {
        errno = EPERM;
        return -1;
    };
    for (int i = 0; i < 3; ++i) {
        CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::DriverException);
    }
    CHECK_FALSE(s.proto->link_faulted());
}

TEST_CASE("Sky-Watcher wrapper - silent exchanges are logged once each until the fault latches and then not at all",
          "[skywatcher][mutation][serial]") {
    // :817 - :824 a WARN per transient failure with its count, one ERROR at the latch, nothing after it.
    SeamedSerial s(100);
    CaseLog log;
    s.time_out_once();
    CHECK(log.count("exchange failed (transient, 1/3)", LogLevel::Warn) == 1);
    s.time_out_once();
    CHECK(log.count("exchange failed (transient, 2/3)", LogLevel::Warn) == 1);
    s.time_out_once();
    CHECK(log.count("link fault latched", LogLevel::Error) == 1);
    s.time_out_once();
    CHECK(log.count("exchange failed (transient") == 2);
    CHECK(log.count("link fault latched") == 1);
}

TEST_CASE("Sky-Watcher wrapper - a serial write ends at its deadline with no write after it",
          "[skywatcher][mutation][serial]") {
    // :1219 a write loop with no whole millisecond left gives up instead of trying once more.
    SeamedSerial s(100);
    InterruptedPoll poll;
    s.write_hook = [](int, const char*, std::size_t) -> std::ptrdiff_t {
        errno = EAGAIN;
        return -1;
    };
    s.poll_hook = [&](int fd, short events, int timeout_ms) {
        return events == POLLOUT ? poll(timeout_ms) : SeamedSerial::real_poll(fd, events, timeout_ms);
    };
    CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::DriverException);
    CHECK(poll.calls > 0);
    CHECK_FALSE(poll.expired);
}

TEST_CASE("Sky-Watcher wrapper - a serial reply wait ends when no whole millisecond is left",
          "[skywatcher][mutation][serial]") {
    // :1340 the last part-millisecond of the reply wait makes no zero-length poll.
    SeamedSerial s(100);
    s.board.set_muted(true);
    InterruptedPoll poll;
    s.poll_hook = [&](int fd, short events, int timeout_ms) {
        return events == POLLIN ? poll(timeout_ms) : SeamedSerial::real_poll(fd, events, timeout_ms);
    };
    CHECK(error_code_of([&] { (void)s.proto->inquire_position(1); }) == AlpacaError::DriverException);
    CHECK(poll.calls > 0);
    CHECK_FALSE(poll.expired);
}

TEST_CASE("Sky-Watcher wrapper - an OK reply with data to a command that takes none is resent",
          "[skywatcher][mutation][serial]") {
    // :1765 a zero expected length is checked too.
    SeamedSerial s;
    s.board.answer_next('F', "=123456");
    CHECK_NOTHROW(s.proto->initialization_done(1));
    CHECK(s.board.count_frames('F') == 2);
}

TEST_CASE("Sky-Watcher wrapper - the step-period readback is compared only inside its range and within its tolerances",
          "[skywatcher][mutation][serial]") {
    SeamedSerial s;
    CaseLog log;
    const auto warnings = [&] { return log.count("step period readback", LogLevel::Warn); };
    const auto readback = [&](std::uint32_t value) {
        s.board.answer_next('i', "=" + sw::SkyWatcherProtocolWrapper::encode_u24(value));
    };
    // :1918 the floor and the ceiling are themselves outside the compared range.
    s.proto->set_step_period(1, 168);
    s.proto->set_step_period(1, 0xFFFFF0);
    CHECK(s.board.count_frames('i') == 0);
    constexpr std::uint32_t kPreset = 5000;
    // :1946 a raw readback 3 above the preset is inside the tolerance of 4.
    readback(kPreset + 3);
    s.proto->set_step_period(1, kPreset);
    // :1955 exactly 4 off is still inside it.
    readback(kPreset + 4);
    s.proto->set_step_period(1, kPreset);
    // :1954, :1955 a /16 readback one count above preset / 16 is inside its tolerance of one.
    readback(kPreset / 16 + 1);
    s.proto->set_step_period(1, kPreset);
    CHECK(s.board.count_frames('i') == 3);
    CHECK(warnings() == 0);
    // And past both tolerances it warns.
    readback(kPreset + 40);
    s.proto->set_step_period(1, kPreset);
    CHECK(warnings() == 1);
}

// ── The catalog factory ─────────────────────────────────────────────────────────────────────────────────────────────

namespace {

struct SkyWatcherCatalog {
    alpacacore::catalog::DeviceCatalog catalog;
    const alpacacore::catalog::DeviceKey key{"skywatcher", alpacacore::DeviceType::Telescope};
    SkyWatcherCatalog() {
        alpacacore::catalog::register_builtin_schemas(catalog);
        alpacacore::catalog::register_builtin_factories(catalog);
    }
    std::unique_ptr<alpacacore::TelescopeDriver> create(const alpacacore::catalog::DeviceConfig& config) {
        auto driver = catalog.create(key, config, 0);
        auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(driver.get());
        REQUIRE(telescope != nullptr);
        driver.release();
        return std::unique_ptr<alpacacore::TelescopeDriver>(telescope);
    }
};

alpacacore::catalog::DeviceConfig sited_config(const std::string& type) {
    alpacacore::catalog::DeviceConfig config;
    config.set("connectionType", type);
    config.set("siteLatitude", 51.477833);
    config.set("siteLongitude", -0.0015);
    return config;
}

}  // namespace

TEST_CASE("Sky-Watcher catalog - an axis reads its worm count at connect only when its backlash is on with steps",
          "[skywatcher][mutation][catalog]") {
    // skywatcher_catalog.cpp:71 - :74 each axis's steps and switch reach the driver as configured.
    SkyWatcherCatalog c;
    FakeSkyWatcherMount mount(FakeMountProfile::eqm35_pro());
    REQUIRE(mount.ok());
    struct Row {
        const char* axis;
        std::int64_t steps;
        bool enabled;
        int worm_reads;
    };
    const std::vector<Row> rows{{"RA", 0, true, 0},     {"RA", 500, false, 0}, {"Dec", 0, true, 0},
                                {"Dec", 500, false, 0}, {"RA", 500, true, 1},  {"Dec", 500, true, 1}};
    for (const Row& row : rows) {
        INFO(row.axis << " steps " << row.steps << (row.enabled ? " on" : " off"));
        auto config = sited_config("network");
        config.set("host", std::string{"127.0.0.1"});
        config.set("udpPort", static_cast<std::int64_t>(mount.port()));
        config.set(std::string("backlashSteps") + row.axis, row.steps);
        config.set(std::string("backlashEnabled") + row.axis, row.enabled);
        auto telescope = c.create(config);
        const int before = mount.frames_seen('s');
        telescope->set_connected(true);
        REQUIRE(telescope->get_connected());
        CHECK(mount.frames_seen('s') - before == row.worm_reads);
        telescope->set_connected(false);
    }
}

TEST_CASE("Sky-Watcher catalog - a serial config reaches the wrapper with its port and rate and timeout",
          "[skywatcher][mutation][catalog]") {
    SkyWatcherCatalog c;
    SECTION("the port") {
        // skywatcher_catalog.cpp:90 a serial config is a serial connection.
        auto config = sited_config("serial");
        config.set("portPath", std::string{"/dev/ttyUSB_skywatcher_sc_absent"});
        auto telescope = c.create(config);
        std::string message;
        CHECK(error_code_of([&] { telescope->set_connected(true); }, &message) != 0);
        CHECK(message.find("ttyUSB_skywatcher_sc_absent") != std::string::npos);
    }
    SECTION("the rate") {
        // skywatcher_catalog.cpp:92
        FakeSkyWatcherSerialBoard board(FakeMountProfile::eqm35_pro());
        board.answer_only_at_baud(115200);
        auto config = sited_config("serial");
        config.set("portPath", board.slave_path());
        config.set("baudRate", std::int64_t{115200});
        config.set("responseTimeoutMs", std::int64_t{200});
        auto telescope = c.create(config);
        telescope->set_connected(true);
        CHECK(telescope->get_connected());
        telescope->set_connected(false);
    }
    SECTION("the timeout") {
        // skywatcher_catalog.cpp:94 a board slower than 42 ms is inside the configured second.
        FakeSkyWatcherSerialBoard board(FakeMountProfile::eqm35_pro());
        board.set_reply_latency(60);
        auto config = sited_config("serial");
        config.set("portPath", board.slave_path());
        config.set("responseTimeoutMs", std::int64_t{1000});
        auto telescope = c.create(config);
        telescope->set_connected(true);
        CHECK(telescope->get_connected());
        board.set_reply_latency(0);
        telescope->set_connected(false);
    }
}

TEST_CASE("Sky-Watcher catalog - lists the raw scan's USB tokens as its serial identity",
          "[skywatcher][mutation][catalog]") {
    // skywatcher_catalog.cpp:114 the attacheddevices listing reads the same tokens the raw-node scan matches.
    SkyWatcherCatalog c;
    const auto& identities = c.catalog.usb_serial_identities();
    const auto key = c.key;
    const auto identity =
        std::find_if(identities.begin(), identities.end(),
                     [&](const alpacacore::catalog::UsbSerialIdentity& row) { return row.key == key; });
    REQUIRE(identity != identities.end());
    CHECK(identity->tokens == sw::skywatcher_usb_tokens());
}
