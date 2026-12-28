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

#pragma once

// Minimal loopback TCP "mount" for the telescope [stress] tests (POSIX-only,
// like the rest of the test suite's socket helpers). The telescope protocol
// wrappers use vendor-specific handshakes: ZWO requires an AM-family :GVP#
// identity, for example. A responder must supply the driver's mandatory
// replies to reach the CONNECTED state on a hardware-free host. That is the
// seam the stress tests need: only a connected driver spawns its poll/pulse/GOTO/teardown
// threads, and those threads racing disconnect and destruction are exactly
// where the audited detached-thread bugs lived.
//
// The responder callback receives each received chunk verbatim and returns
// the bytes to send back (empty = no reply). Command framing/parsing is the
// caller's business; the default reply is not sufficient for every driver's
// handshake or operational thread path.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace alpacacore::test {

class FakeMountServer {
public:
    using Responder = std::function<std::string(const std::string& chunk)>;

    /// Adapt a command responder for a peer whose commands end with '#'. serve() dedicates one thread to each
    /// connection, so a partial command belongs to that connection and dies with it.
    static Responder hash_terminated(Responder respond) {
        return [respond = std::move(respond)](const std::string& chunk) {
            thread_local std::string pending;
            pending += chunk;
            std::string response;
            for (auto end = pending.find('#'); end != std::string::npos; end = pending.find('#')) {
                const std::string command = pending.substr(0, end + 1);
                pending.erase(0, end + 1);
                expect_more(pending.find('#') != std::string::npos);
                response += respond(command);
            }
            return response;
        };
    }

    /// Starts listening (port zero is ephemeral); address and port are in host byte order.
    explicit FakeMountServer(Responder responder = default_responder(), std::uint32_t bind_ipv4 = INADDR_LOOPBACK,
                             std::uint16_t bind_port = 0)
        : responder_(std::move(responder)) {
        // Non-blocking: accept_loop() calls accept() with conn_mutex_ held, so accept() must never wait for a client.
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
        if (listen_fd_ < 0) {
            return;
        }
        int one = 1;
        ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(bind_ipv4);
        addr.sin_port = htons(bind_port);
        if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
            ::listen(listen_fd_, 16) != 0) {
            ::close(listen_fd_);
            listen_fd_ = -1;
            return;
        }
        socklen_t len = sizeof(addr);
        if (::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0) {
            port_ = static_cast<int>(ntohs(addr.sin_port));
        }
        accept_thread_ = std::thread([this]() { accept_loop(); });
    }

    ~FakeMountServer() {
        stop_.store(true);
        if (listen_fd_ >= 0) {
            ::shutdown(listen_fd_, SHUT_RDWR);  // ends the accept thread's poll()
        }
        if (accept_thread_.joinable()) {
            accept_thread_.join();
        }
        if (listen_fd_ >= 0) {
            ::close(listen_fd_);  // after the join: another thread can get the number at once
        }
        // Unblock every handler recv() first: a still-connected wrapper can
        // legitimately outlive the test that owns this server — without the
        // shutdown() the matching handler would block in recv() forever and
        // the join below would hang.
        {
            std::lock_guard<std::mutex> lock(conn_mutex_);
            for (const int fd : conn_fds_) {
                ::shutdown(fd, SHUT_RDWR);
            }
        }
        // Swap the thread list out, then join WITHOUT the mutex — the
        // handlers take conn_mutex_ on exit to deregister their fd, so
        // joining under the lock would deadlock.
        std::vector<std::thread> threads;
        {
            std::lock_guard<std::mutex> lock(conn_mutex_);
            threads.swap(conn_threads_);
        }
        for (auto& t : threads) {
            if (t.joinable()) {
                t.join();
            }
        }
    }

    FakeMountServer(const FakeMountServer&) = delete;
    FakeMountServer& operator=(const FakeMountServer&) = delete;

    bool ok() const { return listen_fd_ >= 0 && port_ > 0; }
    int port() const { return port_; }
    /// Non-empty replies written to a socket so far.
    std::uint64_t replies_sent() const { return replies_sent_.load(); }
    unsigned accepted_connections() const { return accepted_connections_.load(); }

    /// Waits (real time, at most 2 s) until the responder has taken every byte a client sent so far. A client's
    /// call that ends on a command with no reply returns while the bytes are still on their way, so a fake that logs
    /// its commands calls this before it reads the log. It returns true at once on a responder's own thread. A timeout
    /// writes one line to stderr (#4129): most callers go on without the result, and then read an incomplete state.
    bool wait_received() const {
        const std::chrono::milliseconds bound = std::chrono::seconds(2);
        if (wait_received(bound)) return true;
        std::cerr << untaken_report(bound) << std::flush;
        return false;
    }
    /// The same with the caller's own bound, for a case that expects the timeout: no line.
    [[nodiscard]] bool wait_received(std::chrono::milliseconds bound) const {
        if (delivery_ != nullptr) return true;
        const auto deadline = std::chrono::steady_clock::now() + bound;
        while (!all_received()) {
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return true;
    }

    /// For a responder: the chunk it was given counts as taken from here on (it is logged, or its log entry waits on
    /// purpose), so wait_received() does not wait for a reply the fake holds. A responder that does not call it has
    /// taken the chunk when it returns. No effect while expect_more() says that the chunk holds another command.
    static void note_taken() {
        if (delivery_ != nullptr && !delivery_->more) delivery_->take();
    }

    /// For a responder that splits a chunk into commands: true before each command but the chunk's last one.
    static void expect_more(bool more) {
        if (delivery_ != nullptr) delivery_->more = more;
    }

    /// For a fake that does not own its server: it finds the server from the chunks it answers. The responder calls
    /// note() for each command, and a read of the fake's log calls wait_received() first.
    class Source {
    public:
        void note() {
            if (delivery_ == nullptr) return;  // not called through a server
            std::lock_guard<std::mutex> lock(mutex_);
            server_ = delivery_->server().self_;
        }
        /// FakeMountServer::wait_received() of the server that gave the last command; returns at once with no server.
        void wait_received() const {
            std::shared_ptr<const FakeMountServer> server;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                server = server_.lock();
            }
            if (server) static_cast<void>(server->wait_received());
        }

    private:
        mutable std::mutex mutex_;
        std::weak_ptr<const FakeMountServer> server_;
    };

    /// Sends bytes to every live connection unprompted (a mount that keeps talking).
    void push(const std::string& bytes) {
        std::lock_guard<std::mutex> lock(conn_mutex_);
        for (const int fd : conn_fds_) {
            (void)::send(fd, bytes.data(), bytes.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
        }
    }

    /// Resets every accepted connection (an RST, not a FIN, so the client's next send fails at once) and returns
    /// once each handler has closed its socket, or after 2 s. The listener stays open, so a reconnect is served.
    void reset_connections() {
        {
            std::lock_guard<std::mutex> lock(conn_mutex_);
            const linger abort_on_close{1, 0};
            for (const int fd : conn_fds_) {
                ::setsockopt(fd, SOL_SOCKET, SO_LINGER, &abort_on_close, sizeof(abort_on_close));
                ::shutdown(fd, SHUT_RD);  // wakes the handler's recv(); its close() then sends the RST
            }
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (std::chrono::steady_clock::now() < deadline) {
            {
                std::lock_guard<std::mutex> lock(conn_mutex_);
                if (conn_fds_.empty()) {
                    return;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    /// Closes every live connection from the mount's side with a RST and
    /// waits until each handler has closed its fd, so the driver's next write
    /// already fails. A plain close sends a FIN, and the first write after it
    /// still succeeds (it is what draws the RST), so a test that needs the
    /// write to fail depended on the RST winning a race with the driver's next
    /// send. A zero-linger close sends the RST itself, before this returns.
    /// The listener stays up. Returns false if a handler has not closed within
    /// `timeout`.
    bool drop_connections(std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)) {
        {
            std::lock_guard<std::mutex> lock(conn_mutex_);
            for (const int fd : conn_fds_) {
                const struct linger abortive = {1, 0};
                static_cast<void>(::setsockopt(fd, SOL_SOCKET, SO_LINGER, &abortive, sizeof(abortive)));
                ::shutdown(fd, SHUT_RDWR);
            }
        }
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            {
                std::lock_guard<std::mutex> lock(conn_mutex_);
                if (conn_fds_.empty()) {
                    return true;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
    }

    /// The controller hangs up mid-exchange: the next chunk that starts with `prefix` is taken and
    /// not answered, and its connection closes before replying. Use a reset for an abrupt link loss or a FIN
    /// for an orderly shutdown. Once; the listener stays up. Waits first until the responder has every byte sent so
    /// far, so a blind command still on its way does not share the chunk of the next one.
    void hang_up_on(const std::string& prefix, bool reset = true) {
        static_cast<void>(wait_received());
        std::lock_guard<std::mutex> lock(conn_mutex_);
        hang_up_prefix_ = prefix;
        reset_on_hang_up_ = reset;
    }

    /// Replies "0#" to anything: valid terminator for every '#'-framed
    /// protocol in the family, but not a valid identity or measurement.
    /// ZWO driver fixtures must answer :GVP# with a supported AM model
    /// and :GMA# with twelve hexadecimal characters, both hash-terminated.
    // Canned "0#" for everything, EXCEPT the SynScan/NexStar protocol echo
    // ("K" + byte -> byte + "#"): the SynScan driver's connect now gates on
    // that echo matching, so a fake that never answers it leaves the driver
    // permanently unconnected - and the concurrency stress tests, whose whole
    // point is to race worker threads on a CONNECTED driver, silently turn
    // into no-ops (review finding on PR #3). No other protocol served by this
    // fake sends a bare 'K' (iOptron and OnStep commands start with ':'), so
    // the echo branch is invisible to them.
    static Responder default_responder() {
        return [](const std::string& chunk) {
            if (chunk.size() >= 2 && chunk[0] == 'K') {
                return std::string(1, chunk[1]) + "#";
            }
            return std::string("0#");
        };
    }

private:
    // One chunk between the socket and the responder's log.
    class Delivery {
    public:
        explicit Delivery(FakeMountServer& server) : server_(server) { delivery_ = this; }
        ~Delivery() {
            take();
            delivery_ = nullptr;
        }
        Delivery(const Delivery&) = delete;
        Delivery& operator=(const Delivery&) = delete;
        const FakeMountServer& server() const { return server_; }
        void take() {
            if (taken_) return;
            taken_ = true;
            std::lock_guard<std::mutex> lock(server_.conn_mutex_);
            --server_.untaken_chunks_;
        }
        bool more = false;  // expect_more()

    private:
        FakeMountServer& server_;
        bool taken_ = false;
    };

    static bool readable(int fd) {
        struct pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLIN;
        return ::poll(&pfd, 1, 0) > 0;
    }

    bool all_received() const {
        std::lock_guard<std::mutex> lock(conn_mutex_);
        if (untaken_chunks_ != 0 || (listen_fd_ >= 0 && readable(listen_fd_))) return false;
        return std::all_of(conn_fds_.begin(), conn_fds_.end(), [](int fd) { return unread_bytes(fd) == 0; });
    }

    static int unread_bytes(int fd) {
        int unread = 0;
        return ::ioctl(fd, FIONREAD, &unread) != 0 ? 0 : unread;
    }

    // What all_received() still waits for, as one line.
    std::string untaken_report(std::chrono::milliseconds bound) const {
        std::lock_guard<std::mutex> lock(conn_mutex_);
        int unread = 0;
        for (const int fd : conn_fds_) unread += unread_bytes(fd);
        return "FakeMountServer (port " + std::to_string(port_) + "): wait_received() timed out after " +
               std::to_string(bound.count()) + " ms. Not taken by the responder: " + std::to_string(untaken_chunks_) +
               " chunk(s) read, " + std::to_string(unread) +
               " byte(s) unread. The state read next can be incomplete.\n";
    }

    // Reads the next chunk; the read and the count of untaken chunks are one step for all_received().
    ssize_t receive(int fd, char* buf, std::size_t size) {
        while (true) {
            struct pollfd pfd {};
            pfd.fd = fd;
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, -1) < 0 && errno != EINTR) return -1;
            std::lock_guard<std::mutex> lock(conn_mutex_);
            const ssize_t n = ::recv(fd, buf, size, MSG_DONTWAIT);
            if (n > 0) ++untaken_chunks_;
            if (n >= 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) return n;
        }
    }

    void accept_loop() {
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = listen_fd_;
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, -1) <= 0) continue;  // a signal ended the wait
            // Accepted and listed in one step: all_received() finds a new connection in the queue or in the list.
            std::lock_guard<std::mutex> lock(conn_mutex_);
            if (stop_.load()) return;
            const int fd = ::accept(listen_fd_, nullptr, nullptr);
            if (fd < 0) continue;
            int one = 1;
            ++accepted_connections_;
            ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
            conn_fds_.push_back(fd);
            conn_threads_.emplace_back([this, fd]() { serve(fd); });
        }
    }

    void serve(int fd) {
        char buf[1024];
        while (!stop_.load()) {
            const ssize_t n = receive(fd, buf, sizeof(buf));
            if (n <= 0) {
                break;  // peer disconnected (the storm churns connections)
            }
            Delivery delivery(*this);
            const std::string chunk(buf, static_cast<std::size_t>(n));
            bool hang_up = false;
            bool reset = false;
            {
                std::lock_guard<std::mutex> lock(conn_mutex_);
                if (!hang_up_prefix_.empty() && chunk.rfind(hang_up_prefix_, 0) == 0) {
                    hang_up_prefix_.clear();
                    hang_up = true;
                    reset = reset_on_hang_up_;
                }
            }
            if (hang_up) {
                if (reset) {
                    const struct linger abortive = {1, 0};
                    static_cast<void>(::setsockopt(fd, SOL_SOCKET, SO_LINGER, &abortive, sizeof(abortive)));
                }
                break;
            }
            const std::string reply = responder_(chunk);
            delivery.take();
            if (!reply.empty()) {
                static_cast<void>(::send(fd, reply.data(), reply.size(), MSG_NOSIGNAL));
                replies_sent_.fetch_add(1);
            }
        }
        // Deregister and close under one lock so the destructor can never
        // shutdown() a recycled fd number (the storm churns hundreds of short
        // connections), and an empty conn_fds_ means every fd is closed
        // (drop_connections() waits on that).
        std::lock_guard<std::mutex> lock(conn_mutex_);
        conn_fds_.erase(std::remove(conn_fds_.begin(), conn_fds_.end(), fd), conn_fds_.end());
        ::close(fd);
    }

    Responder responder_;
    // Owns nothing: it tells a Source that this server is gone.
    const std::shared_ptr<const FakeMountServer> self_{this, [](const FakeMountServer*) {}};
    int listen_fd_ = -1;
    int port_ = 0;
    std::atomic<bool> stop_{false};
    std::atomic<std::uint64_t> replies_sent_{0};
    std::atomic<unsigned> accepted_connections_{0};
    std::thread accept_thread_;
    mutable std::mutex conn_mutex_;
    int untaken_chunks_ = 0;  // under conn_mutex_: read from a socket, not yet logged by the responder
    static inline thread_local Delivery* delivery_ = nullptr;  // the chunk this handler thread is on
    std::vector<int> conn_fds_;
    std::vector<std::thread> conn_threads_;
    std::string hang_up_prefix_;    // under conn_mutex_
    bool reset_on_hang_up_ = true;  // under conn_mutex_
};

// A loopback listener that answers no new connect: its accept queue (backlog 0) is filled by connects that are never
// accepted, so the kernel drops the next SYN and a connect to it waits, as one to a controller that is off the
// network does. ok() is false when the queue could not be seen to fill.
class SilentListener {
public:
    SilentListener() {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t len = sizeof(addr);
        if (listen_fd_ < 0 || ::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
            ::listen(listen_fd_, 0) != 0 || ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) != 0) {
            return;
        }
        port_ = ntohs(addr.sin_port);
        for (int i = 0; i < 8 && !full_; ++i) {
            const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
            if (fd < 0) return;
            fillers_.push_back(fd);
            (void)::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
            struct pollfd pfd {};
            pfd.fd = fd;
            pfd.events = POLLOUT;
            full_ = ::poll(&pfd, 1, 300) == 0;  // this one got no answer: the queue is full
        }
    }
    ~SilentListener() {
        for (const int fd : fillers_) ::close(fd);
        if (listen_fd_ >= 0) ::close(listen_fd_);
    }
    SilentListener(const SilentListener&) = delete;
    SilentListener& operator=(const SilentListener&) = delete;
    bool ok() const { return full_; }
    int port() const { return port_; }

private:
    int listen_fd_ = -1;
    int port_ = 0;
    bool full_ = false;
    std::vector<int> fillers_;
};

}  // namespace alpacacore::test
