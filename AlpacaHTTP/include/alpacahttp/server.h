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

#pragma once

#include <alpacahttp/util/socket_utils.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <semaphore>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "config.h"
#include "request_collector.h"
#include "router.h"

namespace alpacahttp {

class Server {
public:
    explicit Server(const Config& config);
    ~Server();

    // Set shutdown callback (called when shutdown endpoint is requested)
    void set_shutdown_callback(std::function<void()> callback);
    // Set restart callback (called when restart endpoint is requested)
    void set_restart_callback(std::function<void()> callback);

    // Start the server (blocking)
    void start();

    // Start the server in background thread
    void start_async();

    // Stop the server. A later start serves again, and so does a restart from the web UI that this call overlaps: a
    // process that ends calls shut_down() instead.
    void stop();

    // Stop the server for good, for a process that is about to end (issue #3918): waits for a restart in progress,
    // lets no later one begin, and stop()s. From then on start() and start_async() do nothing. When it returns no
    // request can reach a driver, so the caller can destroy the drivers, whose motor stops go out then. Unlike stop(),
    // it does not wait for a client that takes a long response slowly: cut_slow_connections() ends that response. Call
    // it from any thread but a server's own: a shutdown callback runs on the thread this call joins. One caller at a
    // time, and no stop() on another thread meanwhile: the later call would return before the workers have ended.
    void shut_down();

    // Check if server is running. stop() clears running_ before it joins, so
    // a restart (stop then start on the Router's delayed thread) read false
    // for the whole join window; the embedder's wait loop exited on that and
    // the process ended with status 0, which Restart=on-failure does not
    // respawn (#713). restart_epoch_ bridges that window: it is odd while a
    // restart runs, and a running_ read counts only when the epoch is even and
    // unchanged on both sides of it, so the read cannot fall inside a restart
    // (two separate loads of running_ and a bool flag could). An epoch that
    // moved between the two loads means a restart ran at some instant inside
    // this read, when the answer was true, so the read returns true then
    // instead of retrying. It is view-only:
    // start(), start_async() and stop() keep testing the raw running_, so the
    // !running_ reap-only path and the idempotency early-returns are unchanged.
    // listener_failed_ drops it when the accept loop ended on its own.
    bool is_running() const {
        const std::uint64_t epoch = restart_epoch_.load();
        const bool running = running_.load() && !listener_failed_.load();
        return (epoch & 1U) != 0 || restart_epoch_.load() != epoch || running;
    }

    // Test-only: true from the moment a management restart claims the server
    // until handle_restart_request() has made its last write to it, so a test
    // can wait for the Router's delayed restart thread before stop() or destruction.
    bool restart_in_progress_for_test() const { return restart_requested_; }

    // The port actually bound, read back from the listening socket via
    // getsockname(). Differs from config's http_port() when that was 0 ("let
    // the OS pick an ephemeral port") -- callers that asked for an ephemeral
    // port need this to learn what was actually chosen. Returns 0 when not
    // currently listening. Not authoritative from another thread: see the
    // definition for the fd-reuse window it narrows but does not close.
    std::uint16_t bound_port() const;

    // Test-only (#562): the current listening descriptor, or -1 when there is
    // none, so a test can close it behind the server and drive the
    // descriptor-loss rebind in run_server().
    int listener_fd_for_test() const { return static_cast<int>(server_fd_.load()); }

#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
    // Install before stop() to schedule a restart between its stopped read and thread reap.
    void set_before_stopped_reap_for_test(std::function<void()> hook) { before_stopped_reap_ = std::move(hook); }

    // Test-only: shorten the per-response send deadline (120 s, or the
    // serialized header/body size at 64 KiB/s when longer), the send
    // no-progress bound (30 s when `stall` is above zero) and, when
    // `send_buffer_bytes` is above zero,
    // the SO_SNDBUF of each accepted socket, so a test can stall a send on a
    // body that fits no buffer without waiting out the production bound.
    // `min_bytes_per_second` scales `deadline` with the response size the way
    // production does (util::send_budget); 0 keeps `deadline` fixed. Set
    // before start().
    void set_send_limits_for_test(std::chrono::milliseconds deadline, int send_buffer_bytes,
                                  std::chrono::milliseconds stall = std::chrono::milliseconds(0),
                                  std::size_t min_bytes_per_second = 0) {
        send_deadline_ = deadline;
        send_stall_ = stall;
        send_buffer_bytes_ = send_buffer_bytes;
        send_min_bytes_per_second_ = min_bytes_per_second;
    }

    // Test-only: shorten the header-phase deadline of every request (10 s,
    // kHeaderDeadlineSeconds), so a test can trickle a request's headers past
    // it without waiting out the production bound (issue #1694). Set before
    // start().
    void set_header_deadline_for_test(std::chrono::milliseconds deadline) { header_deadline_ = deadline; }
    // Test-only: as above for the body-phase deadline (30 s, kBodyDeadlineSeconds).
    void set_body_deadline_for_test(std::chrono::milliseconds deadline) { body_deadline_ = deadline; }
    // Test-only: lower the memory that all large requests may hold together
    // while they arrive (16 MiB, kMaxCollectedBytes). Set before start().
    void set_collected_limit_for_test(std::size_t bytes) { collected_limit_ = bytes; }
#endif

    // Wait for server to stop
    void wait();

    // Test-only seam (open-astro#314): the router this server dispatches to,
    // so a test can install HostClock hooks and then observe what the RTC
    // probe thread does with them.
    //
    // Since open-astro#399 the router's clock seam replaces only the clock's
    // PROBES, in place -- the HostClock object is never destroyed -- so the
    // clock seam alone no longer has a rule about being called before start()
    // or before the router serves a request. That clearance is for the clock
    // seam only: the rest of the Router this returns (set_config_path(),
    // device registration, set_server_info()) is still not safe against a
    // live reactor. See the seam's own comment in router.h for what carries
    // over across a re-install.
    Router& router_for_test() { return router_; }

    // The system calls and the clock the server uses where a test must fail a
    // call or move time (issue #2897), one field per call with that call's own
    // signature. The defaults are the real functions and steady_clock, so
    // Server(config) makes exactly the calls it made before the table existed.
    // A test passes a table whose fields wrap the real ones. Calls no test
    // needs to fail stay direct: fcntl, shutdown, close, the wake pipe's drain
    // read, the reactor's non-blocking drain recv and every send. The response
    // send deadline and the RTC probe timer keep steady_clock, since
    // socket_send_allv and the condition variable measure against it.
    struct SystemCalls {
        std::function<int(int*)> pipe = ::pipe;
        std::function<int(int, int, int)> socket = ::socket;
        std::function<int(int, int, int, const void*, socklen_t)> setsockopt = ::setsockopt;
        std::function<int(int, int, int, void*, socklen_t*)> getsockopt = ::getsockopt;
        std::function<int(int, const sockaddr*, socklen_t)> bind = ::bind;
        std::function<int(int, int)> listen = ::listen;
        std::function<int(int, sockaddr*, socklen_t*)> getsockname = ::getsockname;
        std::function<int(util::SocketHandle, fd_set*, fd_set*, fd_set*, timeval*)> select = util::socket_select;
        std::function<int(int, sockaddr*, socklen_t*)> accept = ::accept;
        std::function<bool(util::SocketHandle, int)> set_timeouts = util::socket_set_timeouts;
        std::function<int(pollfd*, nfds_t, int)> poll = ::poll;
        std::function<int(util::SocketHandle, char*, int)> recv = util::socket_recv_nowait;
        std::function<ssize_t(int, const void*, std::size_t)> write = ::write;
        std::function<std::chrono::steady_clock::time_point()> now = std::chrono::steady_clock::now;
        std::function<void(std::chrono::milliseconds)> sleep_for = [](std::chrono::milliseconds duration) {
            std::this_thread::sleep_for(duration);
        };
    };

    // As above, making its system calls through `calls` (tests only).
    Server(const Config& config, SystemCalls calls);

private:
    // getsockname() port of a listening socket, 0 if `fd` is not one.
    std::uint16_t listening_port(util::SocketHandle fd) const;

    const SystemCalls calls_;
    Config config_;
    Router router_;
    std::atomic<bool> running_{false};
    // Set by shut_down() and never cleared: no start follows it. Written under queue_mutex_, so that stop() and
    // shut_down() agree on which of them calls cut_slow_connections().
    std::atomic<bool> final_stop_{false};
    // Set when the accept loop ended with running_ still set: a select error,
    // or a lost listener no rebind could replace. Nothing listens any more,
    // so is_running() reads false and the embedder exits 1 for systemd to
    // restart the service. running_ itself stays set, because the reactor,
    // the workers and the RTC timer still run and stop() must join them.
    // Cleared by start() and start_async().
    std::atomic<bool> listener_failed_{false};
    std::atomic<util::SocketHandle> server_fd_{util::kInvalidSocket};
    std::thread server_thread_;
    // Guards ownership of server_thread_ only (not the lifecycle phases).
    // stop() is re-entrant from another thread -- the restart endpoint's
    // delayed thread stops and restarts the server, and an embedder that also
    // calls stop() from its own thread can land in the middle of it (the
    // shutdown endpoint no longer stops when a callback is installed, #713,
    // but an embedder may still) -- so without this both callers could reach
    // join_server_thread() and join() the same std::thread. Concurrent join()
    // is UB, and in practice the second pthread_join throws std::system_error
    // that nothing catches, i.e. std::terminate(): the very failure #402 set
    // out to remove, moved onto the normal shutdown path. The lock is NEVER
    // held across the join itself -- the thread is moved out first -- so a
    // worker that calls stop() cannot deadlock against it.
    std::mutex server_thread_mutex_;
    // Set while one caller is inside owned.join(). Every other caller waits on
    // server_thread_cv_ until it clears, so join_server_thread() returns only
    // once the server thread is really gone -- for the loser as well as the
    // winner. Without that wait the loser returns while run_server() is still
    // unwinding, and ~Server() then tears the object down underneath it.
    bool server_thread_joining_{false};
    std::condition_variable server_thread_cv_;
    // Bumped every time start_async() installs a new server thread. A waiter
    // captures it before waiting and gives up if it moved: without that it
    // would re-read server_thread_ after waking and could adopt the NEXT
    // generation's thread -- the restart path does exactly that, and joining a
    // freshly started server hangs stop() forever.
    std::uint64_t server_thread_generation_{0};

    // One client connection. Owned by exactly one party at a time: the accept
    // loop (briefly, until it is parked), the reactor (while idle, and while a
    // request arrives), the ready queue, or a worker (while a request is being
    // served). Ownership moves with the unique_ptr, so a connection
    // can never be polled and served at the same time.
    struct Connection {
        util::SocketHandle fd{util::kInvalidSocket};
        std::string remote_address;
        // The /64 network of an IPv6 peer ("2001:db8::/64"), empty for IPv4.
        // The limits per client count it too, since one IPv6 host can use any
        // number of addresses of its network.
        std::string remote_network;
        // The request that is arriving, and any bytes past its end (a
        // pipelining client). A connection with a complete request here is
        // never parked: the reactor polls the socket and would not see it.
        RequestCollector request;
        // What `request` adds to collected_bytes_.
        std::size_t charged{0};
        std::uint64_t requests_served{0};
        std::chrono::steady_clock::time_point opened_at;
        // When the reactor gives up waiting on this connection: for the first
        // byte of the first request, for that of the next one (the keep-alive
        // idle gap), or for the rest of the headers or body once begun.
        std::chrono::steady_clock::time_point deadline;
        // Set by the reactor when the deadline passed: the worker that picks
        // it up closes it (gracefully, off the reactor thread) instead of
        // reading from it.
        bool close_only{false};
        // What the worker that serves it is doing; a worker never reads from the peer. SendingBounded is a response
        // begun after a final stop did, which ends within its grace by its own deadline. Guarded by queue_mutex_.
        enum class Phase : std::uint8_t { Handling, Sending, SendingBounded };
        Phase phase{Phase::Handling};
    };
    using ConnectionPtr = std::unique_ptr<Connection>;

    // Workers: fixed pool, each serves one request at a time. thread_pool_size
    // therefore bounds concurrent REQUESTS; idle connections cost no worker.
    std::vector<std::thread> worker_threads_;
    std::deque<ConnectionPtr> ready_queue_;
    std::mutex queue_mutex_;
    // One permit per queued connection, plus one per worker when they are
    // told to stop or a new generation starts. A worker blocks on the
    // semaphore, not on a condition variable, so the critical section is
    // confined to the pop and never spans the socket I/O that follows: the
    // static analyzer (unix.BlockInCriticalSection) cannot see a condition
    // variable's wait release its lock and would report every recv() the
    // worker does afterwards as blocking under queue_mutex_. Spurious
    // permits (a wake that finds the queue empty) are harmless; the worker
    // loops and acquires again.
    std::counting_semaphore<> ready_signal_{0};
    // Requests in progress per peer address and per IPv6 network, so one
    // address cannot hold every
    // worker, whatever holds them: a slow body, a slow handler or a client
    // that reads its response slowly. A queued connection whose address is at
    // its share stays queued, in order, and is never refused. Entries at zero
    // are erased, and a new worker generation starts from none. Guarded by
    // queue_mutex_.
    std::unordered_map<std::string, std::size_t> serving_per_client_;
    // Permits taken by a worker that found only connections it may not serve
    // yet. Each request that ends gives one back, and a stop gives all of them
    // back. Guarded by queue_mutex_.
    std::size_t withheld_permits_{0};
    bool shutdown_workers_{false};
    // The connections workers serve now, so a final stop can end the ones a slow peer holds (cut_slow_connections()).
    // Under queue_mutex_; serving_cv_ is notified when a phase changes or ready_queue_ or serving_ shrinks.
    std::vector<const Connection*> serving_;
    std::condition_variable serving_cv_;
    // Worker threads currently alive, including any that detached themselves
    // across a restart. Counted at SPAWN (before the thread has executed an
    // instruction), decremented by the thread on exit. stop() and each
    // generation bump release this many permits, so every live worker, not
    // just the current pool, gets its wake-and-exit; counting inside the
    // thread body instead would let a stop() that lands before a new thread
    // reaches its first instruction undercount, leave that thread with no
    // permit, and hang the join.
    std::atomic<std::size_t> worker_count_{0};
    // Held by run_server() while it spawns the reactor and the workers, and
    // by stop() for its whole teardown, so a stop() (a second restart on the
    // heels of a first, or start_async() followed at once by stop()) cannot
    // walk worker_threads_ while it is still being filled.
    std::mutex lifecycle_mutex_;
    // Bumped by every run_server(). A worker exits when the generation it
    // was spawned in is no longer current, so a worker that detached itself
    // (stop() called from inside a request handler on that worker) cannot
    // survive into the next generation as an extra thread once start()
    // clears shutdown_workers_ again. Guarded by queue_mutex_.
    std::uint64_t worker_generation_{0};

    // Reactor: one thread parks connections on a poll set, collects their
    // requests, and hands them to the ready queue once a request is complete. Woken through a
    // self-pipe when a worker parks a connection or stop() begins.
    std::thread reactor_thread_;
    // open-astro#314: the hardware-RTC probe refresh. Its own thread rather
    // than the reactor's, because the probe reads
    // /sys/class/rtc/rtcN/since_epoch and can block on a wedged I2C bus for
    // about a second, while the reactor must never block in anything but
    // poll() (.github/instructions/alpaca-http-conformance.instructions.md) --
    // a stalled reactor delays every parked keep-alive connection's next
    // request, which is the cost this change exists to avoid.
    //
    // open-astro#547 retasked this same thread to also tick the client-
    // silence motion watchdog, for the identical reason: Router::
    // run_motion_watchdogs()'s mount I/O (get_slewing()/abort_slew(), up to
    // the transport timeout) belongs off the reactor too, and a second timer
    // thread per concern would be a thread per device's worth of complexity
    // for no benefit (issue #234's keep-alive reactor lesson). The loop now
    // wakes every 1 s (the watchdog's cadence) rather than once per RTC
    // period, and refreshes the RTC probe only when that longer period has
    // separately elapsed -- see rtc_probe_loop()'s definition. Still wakes
    // immediately when stop() sets the flag.
    std::thread rtc_probe_thread_;
    std::mutex rtc_probe_mutex_;
    std::condition_variable rtc_probe_cv_;
    bool rtc_probe_stop_{false};
    // Threads stop() could not join because it was running ON them (a
    // handler that called stop() from its own worker; no current handler
    // does). Never detached: the next stop() from another thread, or the
    // destructor, joins them, so no server thread outlives the Server and
    // nothing can touch its members, the wake pipe included, after
    // destruction. Guarded by lifecycle_mutex_.
    std::vector<std::thread> orphaned_threads_;
    // Created once in the constructor and closed in the destructor after
    // every thread, orphaned ones included, has been joined; never replaced
    // while the Server is alive, since wake_reactor() reads the write end
    // from any thread with no lock. Leftover wake bytes from a previous run
    // cost one spurious poll() return.
    int reactor_wake_fds_[2]{-1, -1};
    std::mutex reactor_mutex_;
    std::vector<ConnectionPtr> reactor_incoming_;
    bool reactor_accepting_{false};

    // Connections alive in any owner. Bounded by Config::max_connections so
    // idle keep-alive clients cannot exhaust the process's descriptors; at
    // the bound the accept loop pauses and new clients wait in the listen
    // backlog.
    std::atomic<std::size_t> live_connections_{0};
    // Memory that requests hold past the free allowance of their connection
    // while they arrive or wait for a worker, over all connections.
    std::atomic<std::size_t> collected_bytes_{0};
    // Limit override for it; zero means kMaxCollectedBytes (server.cpp).
    std::size_t collected_limit_{0};
    // Open connections per peer address (Config::max_connections_per_ip) and
    // per IPv6 network (kNetworkConnectionFactor times that).
    // Incremented at accept and decremented in close_connection(), the single
    // close path, so it stays exact like live_connections_. Entries at zero
    // are erased.
    std::mutex per_ip_mutex_;
    std::unordered_map<std::string, std::size_t> per_ip_connections_;
    // Per-response send deadline override; zero means kSendDeadline
    // (server.cpp). Only the test hook sets it.
    std::chrono::milliseconds send_deadline_{0};
    // Send no-progress override; zero means kSocketTimeoutSeconds.
    std::chrono::milliseconds send_stall_{0};
    // Throughput floor that scales send_deadline_ with the response size
    // when the test hook set one; zero keeps the override fixed.
    std::size_t send_min_bytes_per_second_{0};
    int send_buffer_bytes_{0};
    // Header-phase deadline override; zero means kHeaderDeadlineSeconds
    // (server.cpp). Only the test hook sets it.
    std::chrono::milliseconds header_deadline_{0};
    // Body-phase deadline override; zero means kBodyDeadlineSeconds.
    std::chrono::milliseconds body_deadline_{0};

#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
    std::function<void()> before_stopped_reap_;
#endif

    void run_server();
    void reactor_loop();
    void rtc_probe_loop();
    void worker_thread(std::uint64_t generation);
    enum class ServeResult : std::uint8_t { KeepOpen, Close };
    ServeResult serve_one_request(Connection& conn);
    static bool is_servable(const Connection& conn);
    void arm_request_deadline(Connection& conn) const;
    bool charge_collected(Connection& conn);
    enum class Collected : std::uint8_t {
        Nothing,   // no byte was there
        Some,      // bytes, and the request is not complete
        Ready,     // the request is complete, or refused
        PeerGone,  // the peer closed or reset the connection
    };
    Collected collect_request(Connection& conn);
    void expire_request(Connection& conn);
    void send_error(Connection& conn, int status, const char* reason, const char* body);
    bool send_response(Connection& conn, const Response& response);
    void set_phase(Connection& conn, Connection::Phase phase);
    void cut_slow_connections();
    void park_connection(ConnectionPtr conn);
    void enqueue_ready(ConnectionPtr conn);
    bool may_serve_locked(const Connection& conn) const;
    ConnectionPtr take_ready_locked();
    void finish_serving(const Connection& conn, std::uint64_t generation);
    void close_connection(ConnectionPtr conn, bool graceful);
    void wake_reactor();
    void close_wake_pipe();
    void join_orphaned_threads(std::thread::id current_id);
    // Joins server_thread_ if it is joinable, keeping it as an orphan when it
    // IS the calling thread. Called from the end of stop(), and from stop()'s
    // and start_async()'s !running_ paths: a run_server() that returned early
    // (bind() failure, no wake pipe) leaves a joinable thread behind
    // with running_ already false, and destroying a joinable std::thread calls
    // std::terminate() (issue #402).
    // `only_if_stopped` is how stop()'s !running_ path asks for "reap a thread
    // that already returned, but never adopt a live one". The decision is made
    // under server_thread_mutex_, the same lock start_async() takes to install
    // a thread, so it cannot be raced by a restart.
    void join_server_thread(std::thread::id current_id, bool only_if_stopped = false);
    void reset_queues_for_start();
    // With a shutdown callback installed the callback owns the stop, and the
    // request is single-shot: shutdown_requested_ is cleared only by a start, so
    // an embedder whose callback declines to stop cannot shut down through the
    // endpoint again (the response still says "Shutdown initiated").
    void handle_shutdown_request();
    void handle_restart_request();

    std::function<void()> shutdown_callback_;
    std::mutex shutdown_mutex_;
    std::atomic<bool> shutdown_requested_{false};
    std::function<void()> restart_callback_;
    std::mutex restart_mutex_;
    std::atomic<bool> restart_requested_{false};
    // Odd from handle_restart_request()'s stop() until its start_async() has
    // returned, even otherwise; read only by is_running(). Its only writer is
    // the restart thread, which restart_requested_'s CAS keeps to one at a time.
    std::atomic<std::uint64_t> restart_epoch_{0};
};

} // namespace alpacahttp
