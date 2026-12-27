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

// Cases for the Mull survivors in ioptron_protocol_wrapper.cpp (#3149, group W): the model-code table, the serial
// and network scans over fakes, and the wrapper's TCP and serial transport over loopback servers and ptys. Each case
// names the mutants it falsifies.

// Set under a sanitizer (gcc's predefined macro, or __has_feature on gcc 14+ and clang). The no-descriptor case
// below cannot run there: UBSan's vptr check needs a descriptor of its own (test_fake_pty_write.cpp, #586; #3625).
#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define ALPACACORE_TESTS_SANITIZED 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer) || __has_feature(undefined_behavior_sanitizer)
#define ALPACACORE_TESTS_SANITIZED 1
#endif
#endif

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "fake_mount_server.h"
#include "fake_pty_write.h"
#include "fake_usb_serial_tree.h"
#include "send_fault_guard.h"
#include "signal_storm.h"

namespace {

namespace ioptron = alpacacore::vendor::ioptron;
namespace err = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;
using Wrapper = ioptron::iOptronProtocolWrapper;

std::uint32_t ipv4(const char* text) {
    in_addr a{};
    inet_pton(AF_INET, text, &a);
    return ntohl(a.s_addr);
}

long open_descriptors() {
    return static_cast<long>(
        std::distance(std::filesystem::directory_iterator("/proc/self/fd"), std::filesystem::directory_iterator{}));
}

long elapsed_ms(std::chrono::microseconds us) {
    return static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(us).count());
}

// Sets the scan hooks for one case and clears them when it ends.
struct ScanHooks {
    explicit ScanHooks(ioptron::iOptronScanHooks hooks) {
        ioptron::set_ioptron_scan_hooks_for_testing(std::move(hooks));
    }
    ~ScanHooks() { ioptron::set_ioptron_scan_hooks_for_testing({}); }
    ScanHooks(const ScanHooks&) = delete;
    ScanHooks& operator=(const ScanHooks&) = delete;
};

// Hooks for a sweep over loopback only: no known address, no gateway, no subnet unless the case adds them.
ioptron::iOptronScanHooks loopback_hooks() {
    ioptron::iOptronScanHooks hooks;
    hooks.known_addresses.emplace();
    hooks.probe_ports.emplace();
    hooks.local_subnets = [] { return std::vector<ioptron::iOptronScanSubnet>{}; };
    hooks.route_table = "/nonexistent/3149-w-route";
    return hooks;
}

// A loopback mount that answers :MountInfo# with @p code.
alpacacore::test::FakeMountServer::Responder answers(std::string code) {
    return [code = std::move(code)](const std::string& chunk) {
        return chunk.find(":MountInfo#") != std::string::npos ? code : std::string();
    };
}

// A listener whose accept queue is full (listen(0) and one connection queued, never accepted): the kernel drops each
// further SYN, so a connect to it stays pending and never becomes writable.
class StalledListener {
public:
    StalledListener() {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (listen_fd_ < 0 || ::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
            ::listen(listen_fd_, 0) != 0) {
            return;
        }
        socklen_t len = sizeof(addr);
        ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len);
        port_ = ntohs(addr.sin_port);
        filler_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        ok_ = filler_fd_ >= 0 && ::connect(filler_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
    }
    ~StalledListener() {
        server_ = {};  // stops and joins before the descriptors close
        if (filler_fd_ >= 0) ::close(filler_fd_);
        if (listen_fd_ >= 0) ::close(listen_fd_);
    }
    StalledListener(const StalledListener&) = delete;
    StalledListener& operator=(const StalledListener&) = delete;
    bool ok() const { return ok_; }
    int port() const { return port_; }

    // After @p delay accepts the queued connection and each later one, and answers :MountInfo# with @p code. A connect
    // that waited meanwhile completes when the kernel sends its SYN again, about 1 s after the first one.
    void serve_after(std::chrono::milliseconds delay, std::string code) {
        server_ = std::jthread([fd = listen_fd_, delay, code = std::move(code)](const std::stop_token& stop) {
            std::this_thread::sleep_for(delay);
            while (!stop.stop_requested()) {
                pollfd waiting{fd, POLLIN, 0};
                if (::poll(&waiting, 1, 20) != 1) continue;
                const int client = ::accept(fd, nullptr, nullptr);
                if (client < 0) continue;
                // The queued connection stays silent and a reachability connect closes at once: neither gets an answer.
                pollfd request{client, POLLIN, 0};
                char buffer[64];
                if (::poll(&request, 1, 200) == 1 && ::recv(client, buffer, sizeof(buffer), 0) > 0) {
                    ::send(client, code.data(), code.size(), MSG_NOSIGNAL);
                }
                ::close(client);
            }
        });
    }

private:
    int listen_fd_ = -1;
    int filler_fd_ = -1;
    std::jthread server_;
    int port_ = 0;
    bool ok_ = false;
};

// A loopback mount that answers each '#'-terminated command from a prefix table (the first match), optionally after
// a delay, and records every command it read.
class ScriptedMount {
public:
    ScriptedMount() : state_(std::make_shared<State>()), server_(responder(state_)) {}

    bool ok() const { return server_.ok(); }
    int port() const { return server_.port(); }
    alpacacore::test::FakeMountServer& server() { return server_; }

    void reply(const std::string& prefix, std::string text, std::chrono::milliseconds delay = 0ms) {
        std::lock_guard<std::mutex> lock(state_->mutex);
        state_->replies[prefix] = {std::move(text), delay};
    }
    std::vector<std::string> commands() const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return state_->commands;
    }
    std::string wire() const {
        std::string all;
        for (const auto& c : commands()) all += c;
        return all;
    }

private:
    struct State {
        mutable std::mutex mutex;
        std::map<std::string, std::pair<std::string, std::chrono::milliseconds>> replies;
        std::vector<std::string> commands;
    };

    static alpacacore::test::FakeMountServer::Responder responder(std::shared_ptr<State> state) {
        return alpacacore::test::FakeMountServer::hash_terminated([state](const std::string& command) {
            std::string text;
            std::chrono::milliseconds delay{0};
            {
                std::lock_guard<std::mutex> lock(state->mutex);
                state->commands.push_back(command);
                for (const auto& [prefix, entry] : state->replies) {
                    if (command.rfind(prefix, 0) == 0) {
                        text = entry.first;
                        delay = entry.second;
                        break;
                    }
                }
            }
            if (delay.count() > 0) std::this_thread::sleep_for(delay);  // a mount that answers late
            return text;
        });
    }

    std::shared_ptr<State> state_;  // before server_, whose threads read it
    alpacacore::test::FakeMountServer server_;
};

ioptron::ConnectionInfo tcp_endpoint(int port, int response_timeout_ms = 1000) {
    ioptron::ConnectionInfo info;
    info.type = ioptron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = response_timeout_ms;
    return info;
}

ioptron::ConnectionInfo serial_endpoint(const std::string& path) {
    ioptron::ConnectionInfo info;
    info.type = ioptron::ConnectionType::Serial;
    info.port_path = path;
    info.baud_rate = 9600;
    info.response_timeout_ms = 1000;
    return info;
}

// The wrapper's own socket to the loopback server on @p server_port: the descriptor whose peer is that port.
int wrapper_socket_to(int server_port) {
    for (const auto& entry : std::filesystem::directory_iterator("/proc/self/fd")) {
        int fd = -1;
        try {
            fd = std::stoi(entry.path().filename().string());
        } catch (const std::exception&) {
            continue;
        }
        sockaddr_in peer{};
        socklen_t len = sizeof(peer);
        if (::getpeername(fd, reinterpret_cast<sockaddr*>(&peer), &len) == 0 && peer.sin_family == AF_INET &&
            ntohs(peer.sin_port) == server_port) {
            return fd;
        }
    }
    return -1;
}

int unread_bytes(int fd) {
    int n = -1;
    if (::ioctl(fd, FIONREAD, &n) != 0) return -1;
    return n;
}

}  // namespace

// --- Model codes --------------------------------------------------------------------------------------------------

// Falsified by: ioptron_protocol_wrapper.cpp:266-322 model_code_to_name() each `code == "00nn"` comparison forced
// false (the code maps to no name) or true (every later code maps to that name), and an unknown code given a name
TEST_CASE("iOptron wrapper - every model code in the v3 table maps to its own name and an unknown code to none",
          "[ioptron][telescope][unit][mutation]") {
    const std::vector<std::pair<const char*, const char*>> table{
        {"0010", "SkyHunter EQ"}, {"0011", "SkyHunter AA"}, {"0012", "HAE16 EQ"},     {"0013", "HAE16 AA"},
        {"0014", "HAE18 EQ"},     {"0015", "HEM15"},        {"0022", "HAE18 AA"},     {"0025", "HEM27"},
        {"0026", "CEM26"},        {"0027", "CEM26-EC"},     {"0028", "GEM28"},        {"0029", "GEM28-EC"},
        {"0030", "HEM27-EC"},     {"0031", "HAE29 EQ"},     {"0032", "HAE29-EC AA"},  {"0033", "HAE29 AA"},
        {"0034", "HAE29-EC AA"},  {"0035", "HAZ31"},        {"0036", "HAE29C EQ"},    {"0037", "HAE29C-EC EQ"},
        {"0038", "HAE29C AA"},    {"0039", "HAE29C-EC EQ"}, {"0040", "CEM40"},        {"0041", "CEM40-EC"},
        {"0043", "GEM45"},        {"0045", "HEM44-EC"},     {"0046", "HEM44A"},       {"0047", "HEM44A-EC"},
        {"0048", "HAE43 EQ"},     {"0049", "HAE43-EC EQ"},  {"0050", "HAE43 AA"},     {"0051", "HAE43-EC AA"},
        {"0052", "HAZ46"},        {"0053", "HAE43C EQ"},    {"0054", "HAE43C-EC EQ"}, {"0055", "HAE43C AA"},
        {"0056", "HAE43C-EC AA"}, {"0060", "CEM60"},        {"0061", "CEM60-EC"},     {"0062", "HAE69 EQ"},
        {"0063", "HAZ69-EC EQ"},  {"0064", "HAE69 AA"},     {"0065", "HAE69-EC AA"},  {"0066", "HAE69C EQ"},
        {"0067", "HAE69C-EC EQ"}, {"0068", "HAE69C AA"},    {"0069", "HAE69C-EC AA"}, {"0070", "CEM70"},
        {"0071", "CEM70-EC"},     {"0072", "CEM70-EC2"},    {"0073", "HAZ71"},        {"0120", "CEM120"},
        {"0121", "CEM120-EC"},    {"0122", "CEM120-EC2"},   {"5010", "Cube II AA"},   {"5035", "AZ Mount Pro"},
        {"5045", "iEQ45 Pro AA"},
    };
    for (const auto& [code, name] : table) {
        CAPTURE(code);
        CHECK(ioptron::model_code_to_name(code) == name);
    }
    for (const char* unknown : {"9999", "0000", "0042", ""}) {
        CAPTURE(unknown);
        CHECK(ioptron::model_code_to_name(unknown).empty());
    }
}

// Falsified by: rejecting a valid mount code or accepting a raw port without a matching descriptor.
TEST_CASE("iOptron mount serial scan keeps answering USB and ACM mounts with matching descriptors",
          "[ioptron][serial][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::PtyIoptronMount first("0036");
    alpacacore::test::PtyIoptronMount eleventh("0012");
    alpacacore::test::PtyIoptronMount acm("0045");
    alpacacore::test::PtyIoptronMount other_vendor;
    alpacacore::test::PtyIoptronMount missing_descriptor;
    tree.add_linked_port("ttyUSB0", first.slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller");
    tree.add_linked_port("ttyUSB10", eleventh.slave_path(), "067b", "Prolific Technology Inc.",
                         "USB-Serial Controller");
    tree.add_linked_port("ttyACM0", acm.slave_path(), "0403", "FTDI", "FT232R USB UART");
    tree.add_linked_port("ttyUSB3", other_vendor.slave_path(), "1a86", "", "USB2.0-Ser!");  // a CH340: not a mount's
    std::filesystem::create_symlink(missing_descriptor.slave_path(), tree.dev() / "ttyUSB5");
    tree.add_port("ttyUSB7", "067b", "Prolific Technology Inc.", "USB-Serial Controller");  // a plain file: no mount

    const auto ports = ioptron::enumerate_ioptron_ports(tree.roots());

    REQUIRE(ports.size() == 3);
    CHECK(ports[0].port_path == std::filesystem::canonical(first.slave_path()).string());
    CHECK(ports[0].device_id.empty());
    CHECK(ports[0].model_code == "0036");
    CHECK(ports[1].port_path == std::filesystem::canonical(eleventh.slave_path()).string());
    CHECK(ports[1].model_code == "0012");
    CHECK(ports[2].port_path == std::filesystem::canonical(acm.slave_path()).string());
    CHECK(ports[2].model_code == "0045");
    CHECK(other_vendor.model().commands().empty());  // never probed, though it would answer as a mount
    CHECK(missing_descriptor.model().commands().empty());
}

// --- The network sweep ---------------------------------------------------------------------------------------------

// Falsified by: ioptron_protocol_wrapper.cpp:476 start_scan_connect() not connecting (the known address is probed
// without the reachability connect); :515 the known host never parsed (0.0.0.0 reaches 127.0.0.1, not 127.0.0.2);
// :517 a valid descriptor dropped; :520 the known-address poll skipped; :522-:527 the poll list built short, from the
// wrong index, with the wrong fd or events, or polled empty; :529 the result loop starting at 1, never running or
// running one step; :535 a connected socket read as failed; :543 a found code dropped or an empty code kept; :549 the
// found mount not kept
TEST_CASE("iOptron network sweep - the known-address phase alone finds each answering mount in order",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeMountServer a(answers("0036"));
    alpacacore::test::FakeMountServer garbage(answers("ab12"));
    alpacacore::test::FakeMountServer b(answers("0045"));
    alpacacore::test::FakeMountServer other_ip(answers("0061"), ipv4("127.0.0.2"));
    REQUIRE(a.ok());
    REQUIRE(garbage.ok());
    REQUIRE(b.ok());
    REQUIRE(other_ip.ok());
    auto hooks = loopback_hooks();
    hooks.known_addresses = std::vector<std::pair<std::string, int>>{{"127.0.0.1", a.port()},
                                                                     {"127.0.0.1", garbage.port()},
                                                                     {"127.0.0.1", b.port()},
                                                                     {"127.0.0.2", other_ip.port()}};
    ScanHooks env(std::move(hooks));

    const auto hosts = ioptron::enumerate_ioptron_network_hosts();

    REQUIRE(hosts.size() == 3);
    CHECK(hosts[0].host == "127.0.0.1");
    CHECK(hosts[0].tcp_port == a.port());
    CHECK(hosts[0].model_code == "0036");
    CHECK(hosts[1].tcp_port == b.port());
    CHECK(hosts[1].model_code == "0045");
    CHECK(hosts[2].host == "127.0.0.2");
    CHECK(hosts[2].tcp_port == other_ip.port());
    CHECK(hosts[2].model_code == "0061");
    // The reachability connect, then the probe's own connection.
    CHECK(wait_until([&] { return a.accepted_connections() == 2; }, 5s));
}

// #4069: a signal does not end the wait of either phase for a connect that is still pending.
TEST_CASE("iOptron network sweep - signals do not end the wait for a pending connect (#4069)",
          "[ioptron][telescope][unit]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    StalledListener mount;
    REQUIRE(mount.ok());
    auto hooks = loopback_hooks();
    hooks.connect_wait = 20s;  // room for the SYN that the kernel sends again
    SECTION("known addresses") {
        hooks.known_addresses = std::vector<std::pair<std::string, int>>{{"127.0.0.1", mount.port()}};
    }
    SECTION("local subnet") {
        hooks.probe_ports = std::vector<int>{mount.port()};
        hooks.local_subnets = [] {
            return std::vector<ioptron::iOptronScanSubnet>{
                {ipv4("127.0.0.0"), ipv4("255.255.255.252"), ipv4("127.0.0.2"), "fake0"}};  // .1 only
        };
    }
    ScanHooks env(std::move(hooks));
    mount.serve_after(300ms, "0036");
    const alpacacore::test::SignalStorm signals;

    const auto hosts = ioptron::enumerate_ioptron_network_hosts();

    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].tcp_port == mount.port());
    CHECK(hosts[0].model_code == "0036");
}

// Falsified by: ioptron_protocol_wrapper.cpp:521 and :663 the poll lists sized 42 (the 43rd entry written past the
// end)
TEST_CASE("iOptron network sweep - more than 42 pending connects fit each poll list",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    auto hooks = loopback_hooks();
    // Port 1: nothing listens there, so each connect is pending until the refusal lands.
    hooks.known_addresses = std::vector<std::pair<std::string, int>>(43, {"127.0.0.1", 1});
    hooks.probe_ports = std::vector<int>{1};
    hooks.local_subnets = [] {
        return std::vector<ioptron::iOptronScanSubnet>{
            {ipv4("127.0.0.0"), ipv4("255.255.255.192"), ipv4("127.0.0.63"), "fake0"}};  // 61 hosts
    };
    ScanHooks env(std::move(hooks));
    CHECK(ioptron::enumerate_ioptron_network_hosts().empty());
}

// Falsified by: ioptron_protocol_wrapper.cpp:575 the host bits taken as 42; :620 the host loop starting at the
// network address, running to the broadcast address or counting down; :647 one candidate per batch; :655 the pending
// connect not kept; :664 and :672 the poll list or the result loop one step long; :666 polled for input; :696 the
// found mount not kept
TEST_CASE("iOptron network sweep - a subnet scan covers the hosts between its network and broadcast addresses",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeMountServer network(answers("0040"), ipv4("127.0.0.4"));
    alpacacore::test::FakeMountServer fifth(answers("0041"), ipv4("127.0.0.5"));
    alpacacore::test::FakeMountServer sixth(answers("0043"), ipv4("127.0.0.6"));
    alpacacore::test::FakeMountServer broadcast(answers("0045"), ipv4("127.0.0.7"));
    for (auto* s : {&network, &fifth, &sixth, &broadcast}) REQUIRE(s->ok());
    auto hooks = loopback_hooks();
    hooks.probe_ports = std::vector<int>{network.port(), fifth.port(), sixth.port(), broadcast.port()};
    hooks.local_subnets = [] {
        return std::vector<ioptron::iOptronScanSubnet>{
            {ipv4("127.0.0.4"), ipv4("255.255.255.252"), ipv4("127.0.0.9"), "fake0"}};
    };
    ScanHooks env(std::move(hooks));

    const auto hosts = ioptron::enumerate_ioptron_network_hosts();

    REQUIRE(hosts.size() == 2);
    CHECK(hosts[0].host == "127.0.0.5");
    CHECK(hosts[0].tcp_port == fifth.port());
    CHECK(hosts[0].model_code == "0041");
    CHECK(hosts[1].host == "127.0.0.6");
    CHECK(hosts[1].tcp_port == sixth.port());
    CHECK(hosts[1].model_code == "0043");
}

// Falsified by: ioptron_protocol_wrapper.cpp:604 a subnet of two host bits skipped (`<= 2`); :575 the host bits taken
// as 42 (a subnet too large to scan is scanned)
TEST_CASE("iOptron network sweep - a subnet of two host bits scans its one host and one too large is skipped",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeMountServer small(answers("0036"), ipv4("127.0.0.17"));
    alpacacore::test::FakeMountServer in_large(answers("0012"), ipv4("127.1.0.1"));
    REQUIRE(small.ok());
    REQUIRE(in_large.ok());
    auto hooks = loopback_hooks();
    hooks.probe_ports = std::vector<int>{small.port(), in_large.port()};
    hooks.local_subnets = [] {
        return std::vector<ioptron::iOptronScanSubnet>{
            {ipv4("127.0.0.16"), ipv4("255.255.255.253"), ipv4("127.0.0.30"), "fake0"},  // host bits 2: .17 only
            {ipv4("127.1.0.0"), ipv4("255.255.0.0"), ipv4("127.1.0.9"), "fake1"},        // past 255 host bits
        };
    };
    ScanHooks env(std::move(hooks));

    const auto hosts = ioptron::enumerate_ioptron_network_hosts();

    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.0.17");
    CHECK(hosts[0].tcp_port == small.port());
}

namespace {

// A /24 of loopback addresses with one mount at .200: with two probe ports its 506 candidates need two batches, and
// the mount is in the second.
ioptron::iOptronScanHooks slash24_hooks(int mount_port) {
    auto hooks = loopback_hooks();
    hooks.probe_ports = std::vector<int>{mount_port, 1};
    hooks.local_subnets = [] {
        return std::vector<ioptron::iOptronScanSubnet>{
            {ipv4("127.0.1.0"), ipv4("255.255.255.0"), ipv4("127.0.1.250"), "fake0"}};
    };
    return hooks;
}

}  // namespace

// Falsified by: ioptron_protocol_wrapper.cpp:608 a subnet of exactly 255 host bits skipped (`>=`); :639 the batch
// loop bounded by 42 candidates; :640 the batch start stepped back (one batch only); :663 the poll list sized 42
TEST_CASE("iOptron network sweep - a /24 subnet is scanned to its last batch", "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeMountServer mount(answers("0070"), ipv4("127.0.1.200"));
    REQUIRE(mount.ok());
    ScanHooks env(slash24_hooks(mount.port()));

    const auto hosts = ioptron::enumerate_ioptron_network_hosts();

    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.1.200");
    CHECK(hosts[0].model_code == "0070");
}

// Falsified by: ioptron_protocol_wrapper.cpp:641 the batch end computed as start - 256 (the whole subnet opened as
// one batch, which runs out of descriptors)
TEST_CASE("iOptron network sweep - a /24 scan holds one batch of sockets open at a time",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeMountServer mount(answers("0070"), ipv4("127.0.1.200"));
    REQUIRE(mount.ok());
    ScanHooks env(slash24_hooks(mount.port()));
    rlimit saved{};
    REQUIRE(::getrlimit(RLIMIT_NOFILE, &saved) == 0);
    // Room for one batch of 256 and the probe, not for all 506 candidates at once.
    const rlim_t wanted = static_cast<rlim_t>(open_descriptors() + 300);
    REQUIRE((saved.rlim_max == RLIM_INFINITY || saved.rlim_max >= wanted));
    std::vector<ioptron::iOptronNetworkHostInfo> hosts;
    {
        struct RestoreLimit {
            rlimit previous;
            ~RestoreLimit() { ::setrlimit(RLIMIT_NOFILE, &previous); }
        } restore{saved};
        rlimit limited = saved;
        limited.rlim_cur = wanted;
        REQUIRE(::setrlimit(RLIMIT_NOFILE, &limited) == 0);
        hosts = ioptron::enumerate_ioptron_network_hosts();
    }
    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.1.200");
}

// Falsified by: ioptron_protocol_wrapper.cpp:192, :201 and :207 get_interface_gateway() returning without fclose()
// (no header, the interface's default route, no default route): each sweep leaks the route table's descriptor
TEST_CASE("iOptron network sweep - reading the route table leaves no file open",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeMountServer gateway(answers("0036"));
    REQUIRE(gateway.ok());
    const auto route = std::filesystem::temp_directory_path() / ("3149-w-route-" + std::to_string(::getpid()));
    const std::string header = "Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\tWindow\tIRTT\n";
    struct Table {
        const char* what;
        std::string text;
        bool finds_gateway;
    };
    const std::vector<Table> tables{
        {"empty", "", false},
        {"no default route", header + "fake0\t0000007F\t00000000\t0001\t0\t0\t0\t00FFFFFF\t0\t0\t0\n", false},
        {"default route", header + "fake0\t00000000\t0100007F\t0003\t0\t0\t0\t00000000\t0\t0\t0\n", true},
    };
    for (const auto& table : tables) {
        CAPTURE(table.what);
        std::ofstream(route, std::ios::trunc) << table.text;
        auto hooks = loopback_hooks();
        hooks.probe_ports = std::vector<int>{gateway.port()};
        hooks.route_table = route.string();
        hooks.local_subnets = [] {
            return std::vector<ioptron::iOptronScanSubnet>{
                {ipv4("127.0.0.9"), ipv4("255.255.255.255"), ipv4("127.0.0.9"), "fake0"}};  // a /32: nothing to scan
        };
        ScanHooks env(std::move(hooks));
        const long before = open_descriptors();
        const auto hosts = ioptron::enumerate_ioptron_network_hosts();
        CHECK(hosts.size() == (table.finds_gateway ? 1U : 0U));
        // The fake's side of the probe connection closes on its own thread.
        CHECK(wait_until([&] { return open_descriptors() == before; }, 5s));
    }
    std::filesystem::remove(route);
}

// Falsified by: ioptron_protocol_wrapper.cpp:520 the known-address phase polling an empty list (a 2.5 s wait for
// nothing); :659 the subnet phase polling an empty batch (1.2 s each)
TEST_CASE("iOptron network sweep - with no descriptor to open it never waits on an empty poll",
          "[ioptron][telescope][unit][mutation]") {
#if defined(ALPACACORE_TESTS_SANITIZED)
    // With RLIMIT_NOFILE at 0 UBSan cannot read a vtable and reports a false "invalid vptr" (#3625). The case runs
    // for real in the unsanitized and optimized jobs.
    WARN("built with sanitizers; the no-descriptor sweep check is skipped (#3625)");
    SUCCEED("skipped under sanitizers");
    return;
#endif
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    ioptron::iOptronScanHooks hooks;  // the built-in known addresses and probe ports
    hooks.route_table = "/nonexistent/3149-w-route";
    hooks.local_subnets = [] {
        return std::vector<ioptron::iOptronScanSubnet>{
            {ipv4("127.0.0.0"), ipv4("255.255.255.252"), ipv4("127.0.0.2"), "fake0"}};
    };
    ScanHooks env(std::move(hooks));
    rlimit saved{};
    REQUIRE(::getrlimit(RLIMIT_NOFILE, &saved) == 0);
    bool limited = false;
    std::vector<ioptron::iOptronNetworkHostInfo> hosts;
    std::chrono::microseconds took{0};
    {
        struct RestoreLimit {
            rlimit previous;
            ~RestoreLimit() { ::setrlimit(RLIMIT_NOFILE, &previous); }
        } restore{saved};
        rlimit none = saved;
        none.rlim_cur = 0;
        limited = ::setrlimit(RLIMIT_NOFILE, &none) == 0;
        if (limited) took = alpacacore::test::timed([&] { hosts = ioptron::enumerate_ioptron_network_hosts(); });
    }
    REQUIRE(limited);
    CHECK(hosts.empty());
    CHECK(elapsed_ms(took) < 1000);
}

// Falsified by: ioptron_protocol_wrapper.cpp:530 a known address counted connected before its poll result is read;
// :531 any poll result read as writable: the connect that never completed is probed, a further 2.5 s
TEST_CASE("iOptron network sweep - a known address whose connect never completes is not probed",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    StalledListener stalled;
    REQUIRE(stalled.ok());
    auto hooks = loopback_hooks();
    hooks.known_addresses = std::vector<std::pair<std::string, int>>{{"127.0.0.1", stalled.port()}};
    ScanHooks env(std::move(hooks));
    std::vector<ioptron::iOptronNetworkHostInfo> hosts;
    const auto took = alpacacore::test::timed([&] { hosts = ioptron::enumerate_ioptron_network_hosts(); });
    CHECK(hosts.empty());
    CHECK(elapsed_ms(took) >= 2400);  // the 2.5 s known-address poll
    CHECK(elapsed_ms(took) < 4000);   // and no 2.5 s probe after it
}

// Falsified by: ioptron_protocol_wrapper.cpp:673 a candidate counted connected before its poll result is read; :674
// any poll result read as writable: the connect that never completed is probed, a further 2.5 s
TEST_CASE("iOptron network sweep - a subnet host whose connect never completes is not probed",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    StalledListener stalled;
    REQUIRE(stalled.ok());
    auto hooks = loopback_hooks();
    hooks.probe_ports = std::vector<int>{stalled.port()};
    hooks.local_subnets = [] {
        return std::vector<ioptron::iOptronScanSubnet>{
            {ipv4("127.0.0.0"), ipv4("255.255.255.252"), ipv4("127.0.0.2"), "fake0"}};  // scans 127.0.0.1
    };
    ScanHooks env(std::move(hooks));
    std::vector<ioptron::iOptronNetworkHostInfo> hosts;
    const auto took = alpacacore::test::timed([&] { hosts = ioptron::enumerate_ioptron_network_hosts(); });
    CHECK(hosts.empty());
    CHECK(elapsed_ms(took) >= 1100);  // the 1.2 s batch poll
    CHECK(elapsed_ms(took) < 2600);   // and no 2.5 s probe after it
}

// --- The wrapper over TCP ----------------------------------------------------------------------------------------

// Falsified by: ioptron_protocol_wrapper.cpp:771 and :777 an empty serial port or host passed on, which reaches the
// one-mount check and throws while another link is up
TEST_CASE("iOptron wrapper - an empty serial port or host is refused before the one-mount check",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(server.port())));
    ioptron::ConnectionInfo no_port;
    no_port.type = ioptron::ConnectionType::Serial;
    ioptron::ConnectionInfo no_host;
    no_host.type = ioptron::ConnectionType::Network;
    CHECK(error_code_of([&] { CHECK_FALSE(wrapper.connect(no_port)); }) == 0);
    CHECK(error_code_of([&] { CHECK_FALSE(wrapper.connect(no_host)); }) == 0);
    CHECK(wrapper.is_connected());
}

// Falsified by: ioptron_protocol_wrapper.cpp:877 disconnect_network() not called; :1119 the socket close skipped for
// a valid descriptor (`<`); :1120 close() not called
TEST_CASE("iOptron wrapper - a TCP disconnect closes its socket", "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    Wrapper wrapper;
    const long before = open_descriptors();
    REQUIRE(wrapper.connect(tcp_endpoint(server.port())));
    REQUIRE(wrapper.send_command(":GVER#", true, 1000) == "0");
    wrapper.disconnect();
    // The fake's side closes on its own thread once it reads the end of the stream.
    CHECK(wait_until([&] { return open_descriptors() == before; }, 5s));
}

// Falsified by: ioptron_protocol_wrapper.cpp:899 a '#' appended to a command that already ends with one, or an
// empty command's back() read (an assertion); :963 the same read for an empty blind command
TEST_CASE("iOptron wrapper - each command goes out with exactly one terminator",
          "[ioptron][telescope][unit][mutation]") {
    ScriptedMount mount;
    REQUIRE(mount.ok());
    mount.reply(":GVER", "V1#");
    mount.reply("#", "0#");
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(mount.port())));
    CHECK(wrapper.send_command(":GVER#") == "V1");
    CHECK(wrapper.send_command(":GVER") == "V1");
    CHECK(wrapper.send_command("") == "0");
    wrapper.send_command_blind("");
    CHECK(wait_until([&] { return mount.commands().size() >= 4; }, 5s));
    CHECK(mount.commands() == std::vector<std::string>{":GVER#", ":GVER#", "#", "#"});
}

// Falsified by: ioptron_protocol_wrapper.cpp:934 a zero reply timeout kept as zero (`<`); :950 the late-reply drain
// of a link with a zero reply timeout taken as zero (`<=`), so a late reply is read as the next command's
TEST_CASE("iOptron wrapper - a zero reply timeout means 5 s and a one-second drain of a late reply",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    ScriptedMount mount;
    REQUIRE(mount.ok());
    mount.reply(":C", "CCCC#", 300ms);
    mount.reply(":A", "AAAA#", 600ms);
    mount.reply(":B", "BBBB#");
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(mount.port(), 0)));
    CHECK(wrapper.send_command(":C#") == "CCCC");
    CHECK(error_code_of([&] { (void)wrapper.send_command(":A#", true, 100); }) == err::DriverException);
    CHECK(wrapper.send_command(":B#") == "BBBB");  // the late AAAA# was drained, not read as this reply
}

// Falsified by: ioptron_protocol_wrapper.cpp:1021 a hangup seen by drain_network_stale() ignored (`>=`, the errno
// check forced false or throw_link_lost() not called): a blind command to a peer that closed returns normally
TEST_CASE("iOptron wrapper - a peer close seen by a blind command's ack drain loses the TCP link",
          "[ioptron][telescope][unit][mutation]") {
    const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(listener >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    REQUIRE(::bind(listener, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    REQUIRE(::listen(listener, 1) == 0);
    socklen_t len = sizeof(addr);
    REQUIRE(::getsockname(listener, reinterpret_cast<sockaddr*>(&addr), &len) == 0);
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(ntohs(addr.sin_port))));
    const int peer = ::accept(listener, nullptr, nullptr);
    ::close(listener);
    REQUIRE(peer >= 0);
    ::close(peer);                       // an orderly close: a FIN, so the wrapper's next send still goes out
    std::this_thread::sleep_for(100ms);  // for the FIN to cross loopback to the wrapper's socket
    CHECK(error_code_of([&] { wrapper.send_command_blind(":ST1#"); }) == err::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
}

// Falsified by: ioptron_protocol_wrapper.cpp:1021 drain_network_stale() reading a quiet socket (result 0) with a
// stale hangup errno as a hangup (`<=` or `>=`)
TEST_CASE("iOptron wrapper - a stale hangup errno before a TCP command is not a lost link",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(server.port())));
    for (const int stale : {EPIPE, ECONNRESET}) {
        CAPTURE(stale);
        std::string reply;
        CHECK(error_code_of([&] {
                  errno = stale;  // as a failed call on this thread leaves it
                  reply = wrapper.send_command(":GVER#", true, 1000);
              }) == 0);
        CHECK(reply == "0");
        CHECK(wrapper.link_alive());
    }
}

// Falsified by: ioptron_protocol_wrapper.cpp:1139 a test send fault reported with errno 42 instead of its own (a
// hangup errno no longer loses the link)
TEST_CASE("iOptron wrapper - a send fault with a hangup errno loses the TCP link",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(server.port())));
    alpacacore::test::SendFaultGuard<Wrapper> fault(EPIPE,
                                                    [](const std::string& c) { return c.rfind(":GVER", 0) == 0; });
    fault.arm();
    CHECK(error_code_of([&] { (void)wrapper.send_command(":GVER#", true, 1000); }) == err::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
}

// Falsified by: ioptron_protocol_wrapper.cpp:1260 TCP_NODELAY set off; :1262-:1265 the receive or send timeout set
// to 1.2 s, 200001 us or not set; :1266 TCP_NODELAY not set
TEST_CASE("iOptron wrapper - its TCP link has no Nagle delay and a 200 ms send and receive timeout",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(server.port())));
    const int fd = wrapper_socket_to(server.port());
    REQUIRE(fd >= 0);

    // The kernel keeps a timeout in ticks, so compare with a socket given exactly 200 ms.
    const int reference = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(reference >= 0);
    timeval wanted{};
    wanted.tv_usec = 200000;
    ::setsockopt(reference, SOL_SOCKET, SO_SNDTIMEO, &wanted, sizeof(wanted));
    timeval expected{};
    socklen_t len = sizeof(expected);
    REQUIRE(::getsockopt(reference, SOL_SOCKET, SO_SNDTIMEO, &expected, &len) == 0);
    ::close(reference);

    for (const int option : {SO_SNDTIMEO, SO_RCVTIMEO}) {
        CAPTURE(option);
        timeval tv{};
        len = sizeof(tv);
        REQUIRE(::getsockopt(fd, SOL_SOCKET, option, &tv, &len) == 0);
        CHECK(tv.tv_sec == expected.tv_sec);
        CHECK(tv.tv_usec == expected.tv_usec);
    }
    int nodelay = 0;
    len = sizeof(nodelay);
    REQUIRE(::getsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, &len) == 0);
    CHECK(nodelay != 0);
}

// Falsified by: ioptron_protocol_wrapper.cpp:1029 flush_input() taking the serial branch over TCP; :1039 its read
// stopping at a '#'; :1042 CR/LF skipped instead of counted; :1043 up to 17 bytes drained; :1219 the TCP read slice
// taken as 100 ms; :1389 the public flush_input() not forwarding; :1609 slew_to_ra_dec() not flushing first
TEST_CASE("iOptron wrapper - flush_input over TCP drains up to 16 stale bytes after one read slice",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    ScriptedMount mount;
    REQUIRE(mount.ok());
    mount.reply(":GVER", "V1#");
    mount.reply(":MS1", "1");
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(mount.port())));
    REQUIRE(wrapper.send_command(":GVER#") == "V1");  // the fake has registered the connection it pushes to
    const int fd = wrapper_socket_to(mount.port());
    REQUIRE(fd >= 0);

    const auto stale_then_flush = [&](const std::string& bytes) {
        mount.server().push(bytes);
        REQUIRE(wait_until([&] { return unread_bytes(fd) == static_cast<int>(bytes.size()); }, 5s));
        wrapper.flush_input();
        return unread_bytes(fd);
    };
    CHECK(stale_then_flush(std::string(20, '1')) == 4);  // 16 drained
    wrapper.flush_input();
    REQUIRE(unread_bytes(fd) == 0);
    CHECK(stale_then_flush("\r\n\r\n\r\n\r\n\r\n\r\n\r\n\r\n\r\n\r\n") == 4);  // CR/LF count as stale bytes
    wrapper.flush_input();
    REQUIRE(unread_bytes(fd) == 0);
    CHECK(stale_then_flush("1#1#") == 0);  // a '#' does not end the drain

    // A quiet socket is waited on for one 200 ms read slice, and a GOTO flushes first.
    CHECK(elapsed_ms(alpacacore::test::timed([&] { wrapper.flush_input(); })) >= 180);
    ioptron::GotoReply reply{};
    CHECK(elapsed_ms(alpacacore::test::timed([&] { reply = wrapper.slew_to_ra_dec(); })) >= 180);
    CHECK(reply == ioptron::GotoReply::Accepted);
}

// --- Reply parsing ------------------------------------------------------------------------------------------------

// Falsified by: ioptron_protocol_wrapper.cpp:729 strip_status_prefix() not checking the first character (a reply
// with a non-status prefix parsed); :1301 a negative field's sign read twice (the Dec turns positive); :1420 the
// digit check of :GEP# forced to fail or skipped; :1421 pointing state 0 refused (`<=`)
TEST_CASE("iOptron wrapper - :GEP# parsing keeps a negative Dec and pointing state 0",
          "[ioptron][telescope][unit][mutation]") {
    ScriptedMount mount;
    REQUIRE(mount.ok());
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(mount.port())));

    mount.reply(":GEP",
                "-01000000000000000"
                "00#");  // Dec -10000 arcsec, RA 0, pier east, counterweight up
    const auto pos = wrapper.get_position();
    CHECK(std::fabs(pos.dec_degrees + 10000.0 / 3600.0) < 1e-9);
    CHECK(pos.ra_hours == 0.0);
    CHECK(pos.side_of_pier == 0);
    CHECK(pos.pointing_state == 0);

    std::string message;
    mount.reply(":GEP",
                "+0100A000000000000"
                "11#");
    CHECK(error_code_of([&] { (void)wrapper.get_position(); }, &message) == err::DriverException);
    CHECK(message.starts_with("Invalid position response from mount"));
    mount.reply(":GEP",
                "2+01000000000000000"
                "11#");  // '2' is no status digit: the prefix stays
    CHECK(error_code_of([&] { (void)wrapper.get_position(); }, &message) == err::DriverException);
    CHECK(message.starts_with("Invalid position response from mount"));
}

// Falsified by: ioptron_protocol_wrapper.cpp:1455 the :GAC# length check skipped or refusing 17 characters (`<=`);
// :1562 the :GPC# length check skipped; :1509 the :GLS# length check skipped (each short reply then slices past its
// end)
TEST_CASE("iOptron wrapper - short :GAC#, :GPC# and :GLS# replies are refused by their length checks",
          "[ioptron][telescope][unit][mutation]") {
    ScriptedMount mount;
    REQUIRE(mount.ok());
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(mount.port())));

    mount.reply(":GAC", "+0100000001000000#");  // 17 characters: the shortest accepted
    const auto altaz = wrapper.get_alt_az();
    CHECK(std::fabs(altaz.altitude_degrees - 10000.0 / 3600.0) < 1e-9);
    CHECK(std::fabs(altaz.azimuth_degrees - 10000.0 / 3600.0) < 1e-9);

    std::string message;
    mount.reply(":GAC", "+1#");
    CHECK(error_code_of([&] { (void)wrapper.get_alt_az(); }, &message) == err::DriverException);
    CHECK(message == "Invalid Alt/Az response from mount");
    mount.reply(":GPC", "1#");
    CHECK(error_code_of([&] { (void)wrapper.get_park_position(); }, &message) == err::DriverException);
    CHECK(message == "Invalid park position response from mount");
    mount.reply(":GLS", "+1#");
    CHECK(error_code_of([&] { (void)wrapper.get_site_location(); }, &message) == err::DriverException);
    CHECK(message == "Invalid site info response from mount");
}

// Falsified by: ioptron_protocol_wrapper.cpp:1529 GPS digit 9 read as 0 (`<`); :1532 the hemisphere forced north or
// inverted; :1538 the :GUT# fields not applied; :1551 a 17-character :GUT# reply refused (`<=`); :1555 the timezone
// set to 42; :1556 DST forced on or inverted
TEST_CASE("iOptron wrapper - site fields come from :GLS# and :GUT#", "[ioptron][telescope][unit][mutation]") {
    ScriptedMount mount;
    REQUIRE(mount.ok());
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(mount.port())));
    // Longitude 0, latitude 0 (stored +90 degrees), GPS digit 9, southern hemisphere.
    mount.reply(":GLS",
                "+00000000"
                "32400000"
                "9"
                "1"
                "0"
                "0"
                "0"
                "0"
                "#");
    mount.reply(":GUT",
                "+1201"
                "0000000000000#");

    const auto location = wrapper.get_site_location();
    CHECK(location.gps_status == 9);
    CHECK_FALSE(location.is_northern_hemisphere);
    CHECK(location.latitude_degrees == 0.0);

    const auto site = wrapper.get_site_info();
    CHECK(site.timezone_offset_minutes == 120);
    CHECK(site.dst_observed);
    CHECK_FALSE(site.is_northern_hemisphere);

    const auto from_reply = wrapper.get_site_info(
        "-0600"
        "000000000000");  // 17 characters: the UTC field is short
    CHECK(from_reply.timezone_offset_minutes == -60);
    CHECK_FALSE(from_reply.dst_observed);
}

// --- Commands and their argument ranges ------------------------------------------------------------------------

// Falsified by: ioptron_protocol_wrapper.cpp:1630-:1821, :1832 and :1904 the blind send of each command removed;
// :1723 a 99999 ms pulse refused (`>=`); :1808 a zero timezone sent as "-000" (`>`); :1826 tracking rate 0 refused
// (`<=`); :1889 and :1892 the guide-rate bounds 0.01, 0.10 and 0.99 refused
TEST_CASE("iOptron wrapper - each motion and site command goes out with its range edges accepted",
          "[ioptron][telescope][unit][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    ScriptedMount mount;
    REQUIRE(mount.ok());
    Wrapper wrapper;
    REQUIRE(wrapper.connect(tcp_endpoint(mount.port())));

    wrapper.stop_slewing();
    wrapper.start_tracking();
    wrapper.stop_tracking();
    wrapper.unpark();
    wrapper.go_to_home();
    wrapper.find_home();
    wrapper.set_hemisphere(true);
    wrapper.set_hemisphere(false);
    wrapper.set_utc_time(std::chrono::system_clock::time_point{std::chrono::seconds(946728001)});
    wrapper.set_timezone_offset(0);
    wrapper.set_dst_observed(true);
    wrapper.set_dst_observed(false);
    wrapper.set_tracking_rate(0);
    wrapper.set_guide_rates(0.01, 0.10);
    wrapper.set_guide_rates(0.90, 0.99);
    wrapper.pulse_guide(0, 99999);
    const std::vector<std::string> expected{
        ":Q#",      ":ST1#",  ":ST0#",  ":MP0#", ":MH#",     ":MSH#",    ":SHE1#",    ":SHE0#", ":SUT0000000001000#",
        ":SG+000#", ":SDS1#", ":SDS0#", ":RT0#", ":RG0110#", ":RG9099#", ":ZE99999#",
    };
    CHECK(wait_until([&] { return mount.commands().size() >= expected.size(); }, 5s));
    CHECK(mount.commands() == expected);
}

// Falsified by: ioptron_protocol_wrapper.cpp:1797 a :GUT# time of exactly the largest supported value refused (`>=`)
TEST_CASE("iOptron wrapper - the largest :GUT# time the clock can hold is accepted",
          "[ioptron][telescope][unit][mutation]") {
    const auto j2000 = std::chrono::system_clock::time_point{std::chrono::seconds(946728000)};
    const auto max_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::time_point::max() - j2000)
            .count();
    std::string digits = std::to_string(max_ms);
    REQUIRE(digits.size() <= 13);
    digits.insert(0, 13 - digits.size(), '0');
    CHECK(Wrapper::parse_utc_time("+0000" + digits) == j2000 + std::chrono::milliseconds(max_ms));
    std::string over = std::to_string(max_ms + 1);
    over.insert(0, 13 - over.size(), '0');
    CHECK_THROWS(Wrapper::parse_utc_time("+0000" + over));
}

// --- The wrapper over serial ---------------------------------------------------------------------------------

namespace {

std::atomic<unsigned long> drained_rdev{0};

bool record_drained_tty(int fd, int& pending) {
    struct stat st {};
    if (::fstat(fd, &st) == 0) drained_rdev.store(static_cast<unsigned long>(st.st_rdev));
    pending = 0;
    return true;
}

ssize_t refuse_write(int, const void*, std::size_t) {
    errno = EINVAL;  // a write that fails without the port being gone
    return -1;
}

struct ResetSerialSeams {
    ~ResetSerialSeams() {
        alpacacore::util::tty_outq_probe_for_testing().store(nullptr);
        alpacacore::util::tty_write_syscall_for_testing().store(nullptr);
    }
};

// Writes @p bytes from the mount's side and waits until the slave holds them unread.
void mount_sends(alpacacore::test::PtyPair& pty, const std::string& bytes) {
    REQUIRE(::write(pty.master_fd(), bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size()));
    REQUIRE(wait_until([&] { return unread_bytes(pty.keepalive_fd()) == static_cast<int>(bytes.size()); }, 5s));
}

}  // namespace

// Falsified by: ioptron_protocol_wrapper.cpp:1085 the drain and flush given fd 0 or 42 instead of the link's; :1096
// the bounded TX drain not run; :1097 unread input not discarded before the close
TEST_CASE("iOptron wrapper - a serial disconnect drains its own port and discards unread input",
          "[ioptron][serial][unit][mutation]") {
    alpacacore::test::PtyPair pty("ioptron-mutation-w-disconnect");
    Wrapper wrapper;
    ResetSerialSeams reset;
    REQUIRE(wrapper.connect(serial_endpoint(pty.slave_path())));
    mount_sends(pty, "11");
    drained_rdev.store(0);
    alpacacore::util::tty_outq_probe_for_testing().store(&record_drained_tty);
    wrapper.disconnect();
    alpacacore::util::tty_outq_probe_for_testing().store(nullptr);
    struct stat slave {};
    REQUIRE(::stat(pty.slave_path().c_str(), &slave) == 0);
    CHECK(drained_rdev.load() == static_cast<unsigned long>(slave.st_rdev));
    CHECK(unread_bytes(pty.keepalive_fd()) == 0);
}

// Falsified by: ioptron_protocol_wrapper.cpp:1031 tcflush() not called or given fd 42; :1389 the public
// flush_input() not forwarding
TEST_CASE("iOptron wrapper - flush_input discards unread serial input", "[ioptron][serial][unit][mutation]") {
    alpacacore::test::PtyPair pty("ioptron-mutation-w-flush");
    Wrapper wrapper;
    REQUIRE(wrapper.connect(serial_endpoint(pty.slave_path())));
    mount_sends(pty, "11");
    wrapper.flush_input();
    CHECK(unread_bytes(pty.keepalive_fd()) == 0);
    CHECK(wrapper.is_connected());
}

// Falsified by: ioptron_protocol_wrapper.cpp:1004 CR/LF skipped by the serial ack drain (it then waits out the
// 300 ms first-byte window instead of ending one 100 ms idle gap after the ack)
TEST_CASE("iOptron wrapper - a CR/LF ack ends a serial blind command's drain after one idle gap",
          "[ioptron][serial][unit][mutation]") {
    alpacacore::test::PtyPair pty("ioptron-mutation-w-crlf");
    Wrapper wrapper;
    REQUIRE(wrapper.connect(serial_endpoint(pty.slave_path())));
    mount_sends(pty, "\r\n");
    const auto took = alpacacore::test::timed([&] { wrapper.send_command_blind(":ST1#"); });
    CHECK(elapsed_ms(took) < 250);
    CHECK(unread_bytes(pty.keepalive_fd()) == 0);
}

// Falsified by: ioptron_protocol_wrapper.cpp:1180 a failed serial write always read as a lost port
TEST_CASE("iOptron wrapper - a serial write that fails on a live port stays a failed exchange",
          "[ioptron][serial][unit][mutation]") {
    alpacacore::test::PtyPair pty("ioptron-mutation-w-write");
    Wrapper wrapper;
    ResetSerialSeams reset;
    REQUIRE(wrapper.connect(serial_endpoint(pty.slave_path())));
    alpacacore::util::tty_write_syscall_for_testing().store(&refuse_write);
    CHECK(error_code_of([&] { (void)wrapper.send_command(":GVER#", true, 300); }) == err::DriverException);
    alpacacore::util::tty_write_syscall_for_testing().store(nullptr);
    CHECK(wrapper.link_alive());
    CHECK(wrapper.is_connected());
}
