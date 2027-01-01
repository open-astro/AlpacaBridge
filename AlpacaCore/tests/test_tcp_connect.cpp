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

// util::connect_tcp (#2711): the bounded outbound TCP connect, against loopback listeners and injected resolvers.

#include <alpacacore/util/tcp_connect.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "catch2_compat.h"
#include "fake_mount_server.h"

using alpacacore::test::FakeMountServer;
using alpacacore::test::SilentListener;
using alpacacore::util::connect_tcp;
using alpacacore::util::TcpConnectResult;
using alpacacore::util::TcpLookup;

namespace {

using Clock = std::chrono::steady_clock;

struct Timed {
    TcpConnectResult result;
    Clock::duration took{};
};

template <typename F>
Timed timed(F&& f) {
    const auto start = Clock::now();
    Timed t{f(), {}};
    t.took = Clock::now() - start;
    return t;
}

void close_fd(const TcpConnectResult& r) {
    if (r.fd >= 0) ::close(r.fd);
}

// A resolver that blocks until the case releases it, as a resolver with no answering DNS server does.
struct HungResolver {
    struct State {
        std::mutex mutex;
        std::condition_variable cv;
        bool released = false;
    };
    std::shared_ptr<State> state = std::make_shared<State>();
    ~HungResolver() { release(); }
    void release() {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->released = true;
        state->cv.notify_all();
    }
    alpacacore::util::TcpResolver resolver() const {
        return [s = state](const std::string&, int, int) {
            std::unique_lock<std::mutex> lock(s->mutex);
            s->cv.wait(lock, [&] { return s->released; });
            return TcpLookup{{}, "host not found (released)"};
        };
    }
};

}  // namespace

// Falsified by: tcp_connect.h connect_tcp_address() leaving the socket non-blocking or not close-on-exec
TEST_CASE("TCP connect - a listener that answers gives a blocking, close-on-exec socket", "[util][tcp]") {
    FakeMountServer server;
    REQUIRE(server.ok());
    const auto t = timed([&] { return connect_tcp("127.0.0.1", server.port(), 2000); });
    INFO("error: " << t.result.error);
    REQUIRE(t.result.fd >= 0);
    CHECK(t.result.error.empty());
    CHECK((::fcntl(t.result.fd, F_GETFL) & O_NONBLOCK) == 0);
    CHECK((::fcntl(t.result.fd, F_GETFD) & FD_CLOEXEC) != 0);
    close_fd(t.result);
}

// Falsified by: tcp_connect.h lookup_tcp_host() refusing a host name (only literal addresses resolved)
TEST_CASE("TCP connect - a host name is looked up", "[util][tcp]") {
    FakeMountServer server;
    REQUIRE(server.ok());
    const auto t = timed([&] { return connect_tcp("localhost", server.port(), 2000, nullptr, {}, AF_INET); });
    INFO("error: " << t.result.error);
    CHECK(t.result.fd >= 0);
    close_fd(t.result);
}

// Falsified by: tcp_connect.h connect_tcp_address() waiting the deadline after a refusal, or dropping its errno text
TEST_CASE("TCP connect - a refusal fails at once with the reason", "[util][tcp]") {
    int port = 0;
    {
        FakeMountServer gone;  // its port, now closed
        REQUIRE(gone.ok());
        port = gone.port();
    }
    const auto t = timed([&] { return connect_tcp("127.0.0.1", port, 3000); });
    INFO("error: " << t.result.error);
    CHECK(t.result.fd == -1);
    CHECK(t.took < std::chrono::milliseconds(1000));
    CHECK(t.result.error.find("refused") != std::string::npos);
}

// Falsified by: tcp_connect.h connect_tcp_address() polling without the deadline (waits out the kernel TCP timeout)
TEST_CASE("TCP connect - a host that never answers fails at the deadline", "[util][tcp]") {
    SilentListener silent;
    REQUIRE(silent.ok());  // the accept queue filled: a connect to it gets no answer
    const auto t = timed([&] { return connect_tcp("127.0.0.1", silent.port(), 500); });
    INFO("error: " << t.result.error);
    CHECK(t.result.fd == -1);
    CHECK(t.took >= std::chrono::milliseconds(450));
    CHECK(t.took < std::chrono::milliseconds(1500));
    CHECK(t.result.error == "no answer within 500 ms");
}

// Falsified by: tcp_connect.h connect_tcp_address() without `&& errno != EINTR` (the first signal fails the connect
// with "Interrupted system call").
TEST_CASE("TCP connect - signals during a pending connect do not end it", "[util][tcp][issue3371]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    struct sigaction ignore_it {};
    ignore_it.sa_handler = [](int) {};  // no SA_RESTART
    struct sigaction previous {};
    REQUIRE(::sigaction(SIGUSR1, &ignore_it, &previous) == 0);
    std::atomic<bool> done{false};
    const pthread_t connecting = ::pthread_self();
    std::thread signaller([&] {
        while (!done.load()) {
            ::pthread_kill(connecting, SIGUSR1);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    const auto t = timed([&] { return connect_tcp("127.0.0.1", silent.port(), 500); });
    done.store(true);
    signaller.join();
    ::sigaction(SIGUSR1, &previous, nullptr);
    INFO("error: " << t.result.error);
    CHECK(t.result.fd == -1);
    CHECK(t.took >= std::chrono::milliseconds(450));
    CHECK(t.result.error == "no answer within 500 ms");
}

// Falsified by: tcp_connect.h connect_tcp_address() not checking the cancel flag between poll slices
TEST_CASE("TCP connect - a cancel ends a pending connect within 50 ms slices", "[util][tcp]") {
    SilentListener silent;
    REQUIRE(silent.ok());
    std::atomic<bool> cancel{false};
    std::thread canceller([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        cancel.store(true);
    });
    const auto t = timed([&] { return connect_tcp("127.0.0.1", silent.port(), 5000, &cancel); });
    canceller.join();
    INFO("error: " << t.result.error);
    CHECK(t.result.fd == -1);
    CHECK(t.took < std::chrono::milliseconds(1000));
    CHECK(t.result.error == "cancelled");
}

// Falsified by: tcp_connect.h lookup_tcp_host() dropping the resolver's reason
TEST_CASE("TCP connect - a host that is not found says so", "[util][tcp]") {
    const auto not_found = [](const std::string&, int, int) {
        return TcpLookup{{}, "host not found (Name or service not known)"};
    };
    const auto t = timed([&] { return connect_tcp("mount.invalid", 4030, 2000, nullptr, not_found); });
    CHECK(t.result.fd == -1);
    CHECK(t.result.error == "host not found (Name or service not known)");
}

// Falsified by: tcp_connect.h lookup_tcp_host() passing on a resolver result with no address and no error (a caller
// that reads addresses.front() on an empty error would read past the end)
TEST_CASE("TCP connect - a lookup with no address and no error is host not found", "[util][tcp]") {
    const auto empty = [](const std::string&, int, int) { return TcpLookup{}; };
    const auto lookup = alpacacore::util::lookup_tcp_host("mount.example", 4030, AF_INET,
                                                          alpacacore::util::TcpDeadline::in(2000), nullptr, empty);
    CHECK(lookup.addresses.empty());
    CHECK(lookup.error == "host not found (no address)");
}

// Falsified by: tcp_connect.h lookup_tcp_host() calling the resolver on the calling thread (a hung lookup holds the
// connect past its deadline)
TEST_CASE("TCP connect - a resolver that hangs fails at the deadline", "[util][tcp]") {
    HungResolver hung;
    const auto t = timed([&] { return connect_tcp("mount.example", 4030, 300, nullptr, hung.resolver()); });
    INFO("error: " << t.result.error);
    CHECK(t.result.fd == -1);
    CHECK(t.took < std::chrono::milliseconds(1000));
    CHECK(t.result.error == "host name lookup did not finish within 300 ms");
}

// Falsified by: tcp_connect.h lookup_tcp_host() not checking the cancel flag while the resolver runs
TEST_CASE("TCP connect - a cancel ends a pending host name lookup", "[util][tcp]") {
    HungResolver hung;
    std::atomic<bool> cancel{true};
    const auto t = timed([&] { return connect_tcp("mount.example", 4030, 5000, &cancel, hung.resolver()); });
    CHECK(t.result.fd == -1);
    CHECK(t.took < std::chrono::milliseconds(500));
    CHECK(t.result.error == "cancelled");
}

// open-astro#2896
TEST_CASE("TCP connect - a port outside 1-65535 is refused before any lookup", "[util][tcp]") {
    std::atomic<int> resolves{0};
    const auto count = [&resolves](const std::string&, int, int) {
        ++resolves;
        return TcpLookup{};
    };
    const auto lookup = alpacacore::util::lookup_tcp_host("mount.example", 0, AF_UNSPEC,
                                                          alpacacore::util::TcpDeadline::in(2000), nullptr, count);
    CHECK(lookup.error == "the TCP port is outside 1-65535");
    CHECK(resolves == 0);
}

TEST_CASE("TCP connect - an IPv6 literal needs no lookup and a connect the kernel refuses at once says why",
          "[util][tcp]") {
    std::atomic<int> resolves{0};
    const auto count = [&resolves](const std::string&, int, int) {
        ++resolves;
        return TcpLookup{};
    };
    const auto lookup = alpacacore::util::lookup_tcp_host("fe80::1", 4030, AF_UNSPEC,
                                                          alpacacore::util::TcpDeadline::in(2000), nullptr, count);
    REQUIRE(lookup.error.empty());
    REQUIRE(lookup.addresses.size() == 1);
    CHECK(lookup.addresses[0].storage.ss_family == AF_INET6);
    CHECK(lookup.addresses[0].length == sizeof(sockaddr_in6));
    CHECK(resolves == 0);
    // A link-local address with no scope: connect() fails at once (EINVAL), not as a pending connect.
    const auto result =
        alpacacore::util::connect_tcp_address(lookup.addresses[0], alpacacore::util::TcpDeadline::in(2000));
    CHECK(result.fd == -1);
    CHECK(result.error == alpacacore::util::errno_string(EINVAL));
}

namespace {

std::atomic<int> g_2896_sends{0};

ssize_t eintr_once_send(int fd, const void* buf, std::size_t len, int flags) {
    if (g_2896_sends.fetch_add(1) == 0) {
        errno = EINTR;
        return -1;
    }
    return ::send(fd, buf, len, flags);
}

// Two bytes, then one EAGAIN, then the rest: the backpressure a SO_SNDTIMEO socket gives after a partial send.
ssize_t partial_then_eagain_send(int fd, const void* buf, std::size_t len, int flags) {
    const int call = g_2896_sends.fetch_add(1);
    if (call == 0) return ::send(fd, buf, std::min<std::size_t>(len, 2), flags);
    if (call == 1) {
        errno = EAGAIN;
        return -1;
    }
    return ::send(fd, buf, len, flags);
}

ssize_t zero_send(int, const void*, std::size_t, int) { return 0; }

std::string drain(int fd) {
    std::string got;
    char buf[64];
    ssize_t n = 0;
    while ((n = ::recv(fd, buf, sizeof(buf), MSG_DONTWAIT)) > 0) got.append(buf, static_cast<std::size_t>(n));
    return got;
}

// send_all() over one end of a socket pair with @p send installed; returns its result and what the peer got.
std::pair<bool, std::string> send_through(alpacacore::util::SendFn send, int* err = nullptr) {
    int fds[2];
    REQUIRE(::socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, fds) == 0);
    g_2896_sends = 0;
    alpacacore::util::send_syscall_for_testing().store(send);
    errno = 0;
    const bool ok = alpacacore::util::send_all(fds[0], ":GR#", 4, MSG_NOSIGNAL);
    if (err != nullptr) *err = errno;
    alpacacore::util::send_syscall_for_testing().store(nullptr);
    std::string got = drain(fds[1]);
    ::close(fds[0]);
    ::close(fds[1]);
    return {ok, got};
}

}  // namespace

TEST_CASE("send_all - an interrupted send is sent again", "[util][tcp]") {
    const auto [ok, got] = send_through(eintr_once_send);
    CHECK(ok);
    CHECK(got == ":GR#");
    CHECK(g_2896_sends == 2);
}

TEST_CASE("send_all - backpressure after a partial send is retried within its budget", "[util][tcp]") {
    const auto [ok, got] = send_through(partial_then_eagain_send);
    CHECK(ok);
    CHECK(got == ":GR#");  // the half-sent command completes, framing intact
    CHECK(g_2896_sends == 3);
}

TEST_CASE("send_all - a send that returns 0 fails with EIO", "[util][tcp]") {
    int err = 0;
    const auto [ok, got] = send_through(zero_send, &err);
    CHECK_FALSE(ok);
    CHECK(err == EIO);
    CHECK(got.empty());
}

TEST_CASE("fcntl helpers - an fd that is not open is refused, not fed to F_SETFL", "[util][tcp]") {
    CHECK_FALSE(alpacacore::util::clear_nonblocking(-1));
    CHECK_FALSE(alpacacore::util::set_nonblocking(-1));
}
