// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// Discovery responder over real UDP on 127.0.0.1:32227 (#562): the exact v1
// probe, the tolerated trailing bytes, the advertised port for http_port 0,
// and sharing the port with another Alpaca process. Skips when 32227 cannot
// be bound on this host.

#include <alpacacore/util/logging.h>
#include <alpacahttp/config.h>
#include <alpacahttp/discovery.h>
#include <alpacahttp/server.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <future>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "test_assert.h"

namespace {

constexpr std::uint16_t kDiscoveryPort = 32227;

// Send one datagram to the responder on 127.0.0.1:<port> (default 32227) from a fresh
// ephemeral socket and wait up to `timeout_ms` for its reply. nullopt means
// no reply arrived in that time.
std::optional<std::string> send_probe(const std::string& payload, int timeout_ms, std::uint16_t port = kDiscoveryPort) {
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    EXPECT(fd >= 0);
    timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = static_cast<suseconds_t>(timeout_ms % 1000) * 1000;
    EXPECT(::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) == 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    const ssize_t sent =
        ::sendto(fd, payload.data(), payload.size(), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    EXPECT(sent == static_cast<ssize_t>(payload.size()));
    char buf[512];
    const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
    ::close(fd);
    if (n <= 0) {
        return std::nullopt;
    }
    return std::string(buf, static_cast<std::size_t>(n));
}

// Bind a second UDP socket to 32227 the way another Alpaca process would:
// SO_REUSEPORT, plus SO_REUSEADDR when `with_reuseaddr`. True if the bind
// succeeded; the socket is closed again either way.
bool bind_discovery_peer(bool with_reuseaddr) {
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    EXPECT(fd >= 0);
    int on = 1;
    if (with_reuseaddr) {
        EXPECT(::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) == 0);
    }
    EXPECT(::setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on)) == 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(kDiscoveryPort);
    addr.sin_addr.s_addr = INADDR_ANY;
    const int rc = ::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    ::close(fd);
    return rc == 0;
}

// True if this host lets a process listen on an ephemeral TCP port at all.
// The http_port 0 case skips only when it does not; a server that fails where
// this succeeds is a failure, not a skip.
bool host_can_listen_ephemeral() {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return false;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = 0;
    addr.sin_addr.s_addr = INADDR_ANY;
    const bool ok = ::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0 && ::listen(fd, 1) == 0;
    ::close(fd);
    return ok;
}

std::string port_reply(std::uint16_t port) { return "{\"AlpacaPort\":" + std::to_string(port) + "}"; }

struct BoundUdpPort {
    int socket;
    std::uint16_t port;
};

// Binds a free UDP port below Linux's default ephemeral range (32768 and up). A port from bind(0) that is closed again
// for the responder can go to any socket the kernel picks a port for: another test's, or a probe of this one, which
// then reads its own datagram back as the reply.
BoundUdpPort bind_loopback_udp() {
    constexpr int kFirst = 20000;
    constexpr int kCount = 12000;                    // up to 31999, short of kDiscoveryPort
    static int next = static_cast<int>(::getpid());  // tests that run at the same time start apart
    for (int tries = 0; tries < kCount; ++tries) {
        const auto port = static_cast<std::uint16_t>(kFirst + next++ % kCount);
        const int socket = ::socket(AF_INET, SOCK_DGRAM, 0);
        EXPECT(socket >= 0);
        sockaddr_in local{};
        local.sin_family = AF_INET;
        local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        local.sin_port = htons(port);
        if (::bind(socket, reinterpret_cast<sockaddr*>(&local), sizeof(local)) == 0) return {socket, port};
        EXPECT(::close(socket) == 0);
    }
    EXPECT(!"no free UDP port below the ephemeral range");
    return {-1, 0};
}

std::uint16_t available_udp_port() {
    const auto bound = bind_loopback_udp();
    EXPECT(::close(bound.socket) == 0);
    return bound.port;
}

class ExpectedLog {
public:
    explicit ExpectedLog(std::string_view expected) {
        using namespace alpacacore::logging;
        set_log_level(LogLevel::Info);
        set_log_sink([this, expected](LogLevel, std::string_view, std::string_view message) {
            if (message.find(expected) == std::string_view::npos) {
                return;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            received_ = true;
            cv_.notify_all();
        });
    }

    ~ExpectedLog() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }

    bool received() {
        std::unique_lock lock(mutex_);
        return cv_.wait_for(lock, std::chrono::seconds(5), [this] { return received_; });
    }

private:
    alpacacore::logging::LogLevel previous_level_ = alpacacore::logging::get_log_level();
    alpacacore::logging::LogSink previous_sink_ = alpacacore::logging::get_log_sink();
    std::mutex mutex_;
    std::condition_variable cv_;
    bool received_ = false;
};

std::optional<std::string> wait_for_reply(std::uint16_t port) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    std::optional<std::string> reply;
    do {
        reply = send_probe("alpacadiscovery1", 200, port);
    } while (!reply && std::chrono::steady_clock::now() < deadline);
    return reply;
}

// Start `discovery` and wait briefly for it to bind; false if it could not
// (32227 held by another process), so the caller skips.
bool start_and_wait(alpacahttp::Discovery& discovery) {
    discovery.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return discovery.is_running();
}

}  // namespace

int main() {
    std::cout << "Testing discovery...\n";

    alpacahttp::Config config;
    config.set_discovery_enabled(true);
    config.set_http_port(11111);
    config.set_server_name("TestServer");
    config.set_manufacturer("TestManufacturer");
    config.set_location("TestLocation");

    {
        // case: disabled discovery does not launch a listener
        alpacahttp::Config disabled = config;
        disabled.set_discovery_enabled(false);
        alpacahttp::Discovery discovery(disabled);
        discovery.start();
        EXPECT(!discovery.is_running());
    }

    {
        // case: discovery answers again after a transient bind failure
        const auto blocker = bind_loopback_udp();
        alpacahttp::Config retry = config;
        retry.set_discovery_port(blocker.port);
        ExpectedLog failed_bind("Failed to bind discovery socket");
        alpacahttp::Discovery discovery(retry);
        discovery.start();
        EXPECT(failed_bind.received());
        EXPECT(!discovery.is_running());
        EXPECT(::close(blocker.socket) == 0);

        discovery.start();
        EXPECT(wait_for_reply(blocker.port) == port_reply(11111));
    }

    {
        // case: a fatal discovery select error leaves the listener stopped
        alpacahttp::Config ephemeral = config;
        ephemeral.set_discovery_port(0);
        alpacahttp::Discovery::SocketCalls calls;
        calls.select = [](int, fd_set*, fd_set*, fd_set*, timeval*) {
            errno = EIO;
            return -1;
        };
        ExpectedLog failure("Discovery service stopped");
        alpacahttp::Discovery discovery(ephemeral, std::move(calls));
        discovery.start();
        EXPECT(failure.received());
        EXPECT(!discovery.is_running());
    }

    {
        // case: a discovery socket creation failure leaves the listener stopped
        alpacahttp::Discovery::SocketCalls calls;
        calls.create = [](int, int, int) {
            errno = EMFILE;
            return -1;
        };
        ExpectedLog failure("Failed to create discovery socket");
        alpacahttp::Discovery discovery(config, std::move(calls));
        discovery.start();
        EXPECT(failure.received());
        EXPECT(!discovery.is_running());
    }

    {
        // case: discovery can answer unicast when socket options fail
        alpacahttp::Config ephemeral = config;
        const auto port = available_udp_port();
        ephemeral.set_discovery_port(port);
        alpacahttp::Discovery::SocketCalls calls;
        calls.set_option = [](int, int, int, const void*, socklen_t) {
            errno = ENOPROTOOPT;
            return -1;
        };
        alpacahttp::Discovery discovery(ephemeral, std::move(calls));
        discovery.start();
        EXPECT(wait_for_reply(port) == port_reply(11111));
    }

    {
        // case: discovery retries an interrupted select
        alpacahttp::Config ephemeral = config;
        const auto port = available_udp_port();
        ephemeral.set_discovery_port(port);
        alpacahttp::Discovery::SocketCalls calls;
        calls.select = [interrupted = false](int socket, fd_set* read, fd_set* write, fd_set* errors,
                                             timeval* time) mutable {
            if (!std::exchange(interrupted, true)) {
                errno = EINTR;
                return -1;
            }
            return alpacahttp::util::socket_select(socket, read, write, errors, time);
        };
        alpacahttp::Discovery discovery(ephemeral, std::move(calls));
        discovery.start();
        EXPECT(wait_for_reply(port) == port_reply(11111));
    }

    {
        // case: discovery retries an interrupted or temporarily empty receive
        alpacahttp::Config ephemeral = config;
        const auto port = available_udp_port();
        ephemeral.set_discovery_port(port);
        alpacahttp::Discovery::SocketCalls calls;
        calls.receive = [attempt = 0](int socket, void* buffer, std::size_t size, int flags, sockaddr* address,
                                      socklen_t* length) mutable -> ssize_t {
            switch (attempt++) {
                case 0:
                    errno = EINTR;
                    return -1;
                case 1:
                    errno = EAGAIN;
                    return -1;
                default:
                    return ::recvfrom(socket, buffer, size, flags, address, length);
            }
        };
        alpacahttp::Discovery discovery(ephemeral, std::move(calls));
        discovery.start();
        EXPECT(wait_for_reply(port) == port_reply(11111));
    }

    {
        // case: a stop during a discovery receive ends the listener without another wait (#3371)
        alpacahttp::Config ephemeral = config;
        ephemeral.set_discovery_port(0);
        alpacahttp::Discovery* listener = nullptr;
        std::promise<void> receiving;
        int waits = 0;  // the listener's; read after stop() has joined it
        alpacahttp::Discovery::SocketCalls calls;
        calls.select = [&](int, fd_set*, fd_set*, fd_set*, timeval*) {
            ++waits;
            return 1;
        };
        calls.receive = [&](int, void*, std::size_t, int, sockaddr*, socklen_t*) -> ssize_t {
            if (waits == 1) {
                receiving.set_value();
            }
            while (listener->is_running()) {
                std::this_thread::yield();
            }
            errno = EAGAIN;  // the datagram is gone: back to the head of the loop
            return -1;
        };
        alpacahttp::Discovery discovery(ephemeral, std::move(calls));
        listener = &discovery;
        discovery.start();
        EXPECT(receiving.get_future().wait_for(std::chrono::seconds(30)) == std::future_status::ready);
        discovery.stop();
        EXPECT(waits == 1);
    }

    {
        // case: a fatal discovery receive error leaves the listener stopped
        alpacahttp::Config ephemeral = config;
        ephemeral.set_discovery_port(0);
        alpacahttp::Discovery::SocketCalls calls;
        calls.select = [](int, fd_set*, fd_set*, fd_set*, timeval*) { return 1; };
        calls.receive = [](int, void*, std::size_t, int, sockaddr*, socklen_t*) -> ssize_t {
            errno = EIO;
            return -1;
        };
        ExpectedLog failure("Discovery service stopped");
        alpacahttp::Discovery discovery(ephemeral, std::move(calls));
        discovery.start();
        EXPECT(failure.received());
        EXPECT(!discovery.is_running());
    }

    {
        // case: discovery answers later probes after a response send fails
        alpacahttp::Config ephemeral = config;
        const auto port = available_udp_port();
        ephemeral.set_discovery_port(port);
        alpacahttp::Discovery::SocketCalls calls;
        calls.send = [failed = false](int socket, const void* buffer, std::size_t size, int flags,
                                      const sockaddr* address, socklen_t length) mutable -> ssize_t {
            if (!std::exchange(failed, true)) {
                errno = EIO;
                return -1;
            }
            return ::sendto(socket, buffer, size, flags, address, length);
        };
        alpacahttp::Discovery discovery(ephemeral, std::move(calls));
        discovery.start();
        EXPECT(wait_for_reply(port) == port_reply(11111));
    }

    {
        alpacahttp::Discovery discovery(config);
        if (!start_and_wait(discovery)) {
            std::cerr << "Discovery test skipped: unable to bind discovery socket.\n";
            return 0;
        }

        // The v1 request is exactly the 16 ASCII bytes "alpacadiscovery1".
        auto reply = send_probe("alpacadiscovery1", 2000);
        EXPECT(reply.has_value());
        EXPECT(*reply == port_reply(11111));

        // A datagram that only contains the text is not a probe.
        EXPECT(!send_probe("xxalpacadiscovery1yy", 500).has_value());
        EXPECT(!send_probe("alpacadiscovery1yy", 500).has_value());
        EXPECT(!send_probe("xxalpacadiscovery1", 500).has_value());
        EXPECT(!send_probe("alpacadiscovery", 500).has_value());

        // Trailing CR, LF, NUL and space are tolerated, in any mix.
        reply = send_probe("alpacadiscovery1\n", 2000);
        EXPECT(reply.has_value());
        EXPECT(*reply == port_reply(11111));
        reply = send_probe(std::string("alpacadiscovery1\r\n\0 ", 20), 2000);
        EXPECT(reply.has_value());
        EXPECT(*reply == port_reply(11111));

        // While the responder holds 32227, another Alpaca process must be able
        // to share it. On Linux, SO_REUSEADDR on both sides already lets two
        // UDP sockets share a port, so the SO_REUSEADDR + SO_REUSEPORT peer
        // binds even against a responder without SO_REUSEPORT; the peer that
        // sets only SO_REUSEPORT is the one that needs it on the responder.
        // Done last: with two SO_REUSEPORT sockets bound, unicast probes are
        // shared out between them.
        EXPECT(bind_discovery_peer(true));
        EXPECT(bind_discovery_peer(false));

        discovery.stop();
        EXPECT(!discovery.is_running());
    }

    // #1509: the responder binds discovery.port, not a fixed 32227. A probe
    // to the configured port is answered; one to 32227 is not. The 32227 half
    // is skipped when another Alpaca process on this host already answers
    // there before the responder under test starts.
    {
        // case: the responder binds the configured discovery port and not 32227
        constexpr std::uint16_t kConfiguredPort = 40123;
        const bool port_32227_taken = send_probe("alpacadiscovery1", 300).has_value();
        alpacahttp::Config configured = config;
        configured.set_discovery_port(kConfiguredPort);
        alpacahttp::Discovery discovery(configured);
        if (!start_and_wait(discovery)) {
            std::cerr << "Discovery configured-port case skipped: unable to bind discovery socket.\n";
        } else {
            const auto reply = send_probe("alpacadiscovery1", 2000, kConfiguredPort);
            EXPECT(reply.has_value());
            EXPECT(*reply == port_reply(11111));
            if (!port_32227_taken) {
                EXPECT(!send_probe("alpacadiscovery1", 500, kDiscoveryPort).has_value());
            }
            discovery.stop();
        }
    }

    // http_port 0: the responder advertises the port the server actually
    // bound, and says nothing until it knows it.
    // Skips only when the host cannot listen on an ephemeral port; where it
    // can, a server that never reports its bound port fails the test.
    if (!host_can_listen_ephemeral()) {
        std::cerr << "Discovery http_port 0 case skipped: host cannot listen on an ephemeral port.\n";
    } else {
        alpacahttp::Config ephemeral = config;
        ephemeral.set_http_port(0);

        alpacahttp::Server server(ephemeral);
        server.start_async();
        std::uint16_t bound = 0;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (bound == 0 && std::chrono::steady_clock::now() < deadline) {
            bound = server.bound_port();
            if (bound == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
        EXPECT(bound != 0);

        alpacahttp::Discovery discovery(ephemeral);
        if (!start_and_wait(discovery)) {
            std::cerr << "Discovery http_port 0 case skipped: unable to bind discovery socket.\n";
        } else {
            // Port not known yet: no reply rather than AlpacaPort 0.
            EXPECT(!send_probe("alpacadiscovery1", 500).has_value());

            discovery.set_advertised_port(bound);
            auto reply = send_probe("alpacadiscovery1", 2000);
            EXPECT(reply.has_value());
            EXPECT(*reply == port_reply(bound));
            discovery.stop();
        }
        server.stop();
    }

    // open-astro#740: a datagram that is not an Alpaca probe is client
    // input, so the line it produces is DEBUG, not WARNING. The level is
    // lowered to Debug so the line is observable, and the sink captures
    // every level so the case can wait for the line before asserting.
    struct CapturedLine {
        alpacacore::logging::LogLevel level;
        std::string message;
    };
    std::vector<CapturedLine> captured;
    std::mutex captured_mutex;
    struct LoggingRestore {
        alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
        alpacacore::logging::LogSink sink = alpacacore::logging::get_log_sink();
        ~LoggingRestore() {
            alpacacore::logging::set_log_sink(sink);
            alpacacore::logging::set_log_level(level);
        }
    } logging_restore;
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Debug);
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            std::lock_guard<std::mutex> lock(captured_mutex);
            captured.push_back({level, std::string(message)});
        });

    alpacahttp::Discovery discovery(config);

    // Start discovery in background
    discovery.start();

    {
        // is_running() is set before the listener thread binds, so a datagram
        // sent on it alone can arrive at no socket. The thread logs this line
        // only after bind() and the multicast join, so wait for it instead.
        const std::string started = "Discovery service started on port ";
        bool listening = false;
        for (int i = 0; i < 100 && !listening && discovery.is_running(); ++i) {
            {
                std::lock_guard<std::mutex> lock(captured_mutex);
                for (const auto& line : captured) {
                    if (line.message.rfind(started, 0) == 0) {
                        listening = true;
                    }
                }
            }
            if (!listening) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }
        if (!discovery.is_running()) {
            std::cerr << "Discovery test skipped: unable to bind discovery socket.\n";
            return 0;
        }
        EXPECT(listening);

        const int fd = socket(AF_INET, SOCK_DGRAM, 0);
        EXPECT(fd >= 0);
        sockaddr_in target{};
        target.sin_family = AF_INET;
        target.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        target.sin_port = htons(32227);  // the Alpaca discovery port
        const char payload[] = "hello";
        EXPECT(sendto(fd, payload, std::strlen(payload), 0, reinterpret_cast<sockaddr*>(&target), sizeof(target)) ==
               static_cast<ssize_t>(std::strlen(payload)));
        close(fd);

        const std::string tag = "Discovery: Received non-Alpaca probe from ";
        bool seen = false;
        alpacacore::logging::LogLevel seen_level = alpacacore::logging::LogLevel::Warn;
        for (int i = 0; i < 50 && !seen; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            std::lock_guard<std::mutex> lock(captured_mutex);
            for (const auto& line : captured) {
                if (line.message.find(tag) != std::string::npos) {
                    seen = true;
                    seen_level = line.level;
                }
            }
        }
        EXPECT(seen);
        // Exactly DEBUG: INFO or ERROR would still put client input in the log.
        EXPECT(seen_level == alpacacore::logging::LogLevel::Debug);
    }

    // Stop discovery
    discovery.stop();

    {
        std::lock_guard<std::mutex> lock(captured_mutex);
        for (const auto& line : captured) {
            // The multicast join warning depends on the host's routes, not
            // on anything a client sent.
            if (line.message.rfind("Failed to join Alpaca multicast group", 0) == 0) {
                continue;
            }
            EXPECT(line.level != alpacacore::logging::LogLevel::Warn);
        }
    }

    EXPECT(!discovery.is_running());

    std::cout << "All discovery tests passed!\n";
    return 0;
}
