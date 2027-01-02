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

#include <alpacacore/camera_driver.h>
#include <alpacacore/device_registry.h>
#include <alpacacore/util/http_client.h>
#include <alpacahttp/server.h>
#include <alpacahttp/util/logging_adapter.h>
#include <alpacahttp/util/socket_utils.h>
#include <alpacahttp/version.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <functional>
#include <optional>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>

#include "thread_join.h"

namespace alpacahttp {

namespace {

// join_or_abandon() and its fallback-tracking container now live in
// http/thread_join.{h,cpp} (issue #561), so they can be exercised from tests
// via an injectable joiner/detacher and a process-wide test hook. All call
// sites below keep the exact one-arg call shape they had before the move.
using detail::join_or_abandon;

// A worker inside a remote camera's ImageArray waits for another computer, minutes when its download stalls: stop()
// ends those downloads and refuses new ones before it joins the workers, and a start allows them again (issue #3924).
void set_image_downloads_allowed(bool allowed) {
    const auto cameras =
        alpacacore::management::DeviceRegistry::instance().get_devices_by_type(alpacacore::DeviceType::Camera);
    for (const auto& device : cameras) {
        if (auto* camera = dynamic_cast<alpacacore::CameraDriver*>(device.get())) {
            camera->set_image_downloads_allowed(allowed);
        }
    }
}

// How long stop() lets a response finish leaving before it ends the connection. Every
// reply but an image fits the socket's send buffer, so it is gone in milliseconds and 2 s is ample even over a poor
// Wi-Fi link; an image on such a link needs minutes, which the process does not have (systemd kills it after 90 s, and
// the drivers' motor stops come after this).
constexpr std::chrono::seconds kStopGrace{2};

}  // namespace

Server::Server(const Config& config) : Server(config, SystemCalls{}) {}

Server::Server(const Config& config, SystemCalls calls)
    : calls_(std::move(calls)), config_(config), router_(Router::CatalogExtension{}, config.http_port()) {
    router_.set_shutdown_callback([this]() { handle_shutdown_request(); });
    router_.set_restart_callback([this]() { handle_restart_request(); });
    router_.set_server_info(config_.server_name(), config_.manufacturer(), alpacahttp::kVersion, config_.location(),
                            config_.profile_name());
    router_.set_config_path(config_.config_path());
    router_.set_sync_system_clock_from_clients(config_.sync_system_clock_from_clients());
    router_.set_motion_watchdog_interval(std::chrono::seconds(config_.motion_watchdog_seconds()));
    router_.set_allowed_hosts(config_.allowed_hosts());
    router_.set_host_check_enabled(config_.host_check_enabled());
    router_.set_discovery_port(config_.discovery_port());
    // Software update (docs/software-update.md): the helper unit writes its
    // transcript to a root-owned directory of its own, never the daemon's log
    // directory (software_update.h explains why), so the path is fixed.
    router_.set_software_update_manager(std::make_unique<util::SoftwareUpdateManager>(
        util::SoftwareUpdateSettings{alpacahttp::kVersion, config_.update_packages_url(), util::kDefaultPackageName,
                                     config_.update_release_notes_url(), config_.update_release_url()},
        std::make_unique<util::SystemSoftwareUpdateBackend>(util::kDefaultInstallerUnit, util::kUpdateLogPath,
                                                            util::kChannelDropInPath, util::kChannelLogPath)));
    // Suite install (docs/suite-install.md): its own helper unit and transcript, and the update's to stay clear of.
    router_.set_suite_install_manager(std::make_unique<util::SuiteInstallManager>(
        util::SuiteInstallSettings{config_.update_packages_url()},
        std::make_unique<util::SystemSoftwareUpdateBackend>(util::kSuiteInstallerUnit, util::kSuiteLogPath,
                                                            util::kChannelDropInPath, util::kChannelLogPath),
        std::make_unique<util::SystemSoftwareUpdateBackend>(util::kDefaultInstallerUnit, util::kUpdateLogPath,
                                                            util::kChannelDropInPath, util::kChannelLogPath),
        alpacacore::util::make_curl_http_client(std::string("AlpacaBridge/") + alpacahttp::kVersion)));
    // Remote access (docs/remote-access.md): three helper units with one transcript, and Tailscale's socket.
    util::TailscaleManager::Units tailscale_units;
    for (std::size_t i = 0; i < tailscale_units.size(); ++i) {
        tailscale_units.at(i) = std::make_unique<util::SystemSoftwareUpdateBackend>(
            util::kTailscaleUnits.at(i), util::kTailscaleLogPath, util::kChannelDropInPath, util::kChannelLogPath);
    }
    router_.set_tailscale_manager(std::make_unique<util::TailscaleManager>(
        util::TailscaleSettings{}, std::move(tailscale_units),
        std::bind_front(&util::read_tailscale_socket, std::string(util::kTailscaleSocketPath),
                        util::TailscaleManager::kSocketTimeout)));

    // The reactor's wake pipe lives as long as the Server. Non-blocking on
    // both ends: a wake is one byte, and a full pipe already means a wake is
    // pending.
    if (calls_.pipe(reactor_wake_fds_) == 0) {
        for (int pipe_fd : reactor_wake_fds_) {
            ::fcntl(pipe_fd, F_SETFL, ::fcntl(pipe_fd, F_GETFL) | O_NONBLOCK);
        }
    } else {
        util::log_error("Failed to create reactor wake pipe: " + util::socket_error_message(errno));
        reactor_wake_fds_[0] = -1;
        reactor_wake_fds_[1] = -1;
    }
}

void Server::set_shutdown_callback(std::function<void()> callback) {
    std::lock_guard<std::mutex> lock(shutdown_mutex_);
    shutdown_callback_ = std::move(callback);
}

void Server::set_restart_callback(std::function<void()> callback) {
    std::lock_guard<std::mutex> lock(restart_mutex_);
    restart_callback_ = std::move(callback);
}

Server::~Server() {
    shut_down();
    {
        // Anything stop() could not join because it ran on that thread.
        // Joined here, on whatever thread destroys the Server, so no server
        // thread survives the object. (Destroying the Server from inside one
        // of its own request handlers is not supported.)
        std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
        join_orphaned_threads(std::this_thread::get_id());
    }
    close_wake_pipe();
}

// Join every orphaned thread except the calling one. Caller holds
// lifecycle_mutex_.
void Server::join_orphaned_threads(std::thread::id current_id) {
    std::vector<std::thread> still_orphaned;
    // Every thread here is joinable: each push site moves a thread it has
    // just checked, and the swap below drops the ones this loop joined.
    for (auto& thread : orphaned_threads_) {
        if (thread.get_id() == current_id) {
            still_orphaned.push_back(std::move(thread));
            continue;
        }
        join_or_abandon(thread, "join_orphaned_threads");
    }
    orphaned_threads_.swap(still_orphaned);
}

// Prepare the queues for a (re)start. Both are expected to be empty: stop()
// joins the reactor, which closes what it held, and the workers, which drain
// ready_queue_. Anything still here is a connection nobody owns, so it is
// closed through close_connection rather than dropped, which is also what
// keeps live_connections_ exact. The counter itself is never reset: every
// connection is counted once at accept and once at close, whichever server
// generation each happens in, so a connection that outlives a restart (a
// worker detached because stop() was called on it) still balances.
void Server::reset_queues_for_start() {
    std::deque<ConnectionPtr> leftover_ready;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        shutdown_workers_ = false;
        leftover_ready.swap(ready_queue_);
    }
    std::vector<ConnectionPtr> leftover_incoming;
    {
        std::lock_guard<std::mutex> lock(reactor_mutex_);
        leftover_incoming.swap(reactor_incoming_);
    }
    for (auto& conn : leftover_ready) {
        close_connection(std::move(conn), true);
    }
    for (auto& conn : leftover_incoming) {
        close_connection(std::move(conn), true);
    }
}

void Server::start() {
    if (final_stop_ || running_) {
        return;
    }

    shutdown_requested_ = false;
    listener_failed_ = false;
    reset_queues_for_start();
    router_.set_stopping(false);
    set_image_downloads_allowed(true);
    running_ = true;
    run_server();
}

void Server::start_async() {
    if (final_stop_ || running_) {
        return;
    }

    // Same hazard as stop()'s !running_ path (issue #402): a previous
    // start_async() whose run_server() failed early left a joinable thread in
    // server_thread_, and assigning over a joinable std::thread also calls
    // std::terminate(). An embedder retrying on another port does exactly
    // this. The thread has already finished; the join just reaps it.
    join_server_thread(std::this_thread::get_id());

    shutdown_requested_ = false;
    listener_failed_ = false;
    reset_queues_for_start();
    router_.set_stopping(false);
    set_image_downloads_allowed(true);
    running_ = true;
    {
        // Same guard as join_server_thread(): the assignment is the other half
        // of server_thread_'s ownership, and assigning over a joinable thread
        // is std::terminate() too.
        std::unique_lock<std::mutex> guard(server_thread_mutex_);
        // Wait out any join that started in the gap since join_server_thread()
        // returned, so this assignment cannot land on a thread another caller
        // is mid-join on. NOTE this does not make concurrent start_async()
        // calls safe: two threads that both pass the `if (running_)` check
        // above will both arrive here and the second assigns over a joinable
        // thread, which is std::terminate(). No caller does that today --
        // handle_restart_request() is CAS-guarded -- and serialising
        // start_async() itself is out of this change's scope.
        server_thread_cv_.wait(guard, [this] { return !server_thread_joining_; });
        server_thread_ = std::thread(&Server::run_server, this);
        // New generation: any waiter still parked on the previous one must give
        // up rather than adopt this thread.
        ++server_thread_generation_;
        server_thread_cv_.notify_all();
    }
}

void Server::shut_down() {
    // The flag first: a restart that is already past its delay stops the server and then starts nothing. The join
    // second: once it returns, that restart is over and no later one can begin, so the stop() below is the last word.
    final_stop_ = true;
    router_.cancel_delayed_callback();
    stop();
}

// Workers of a stopping server serve what is queued, then exit. What can hold one is a response a slow peer is still
// taking (a camera frame, minutes on a slow link). It gets kStopGrace to end by itself; then its socket is shut down,
// which ends the send at once. A handler that runs is left alone: the driver call it makes has its own bound. A request
// that is still arriving holds no worker: the reactor closes it.
void Server::cut_slow_connections() {
    std::size_t cut = 0;
    {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        const auto sending = [](const Connection* conn) { return conn->phase == Connection::Phase::Sending; };
        serving_cv_.wait_for(lock, kStopGrace, [this, &sending] {
            return ready_queue_.empty() && std::none_of(serving_.begin(), serving_.end(), sending);
        });
        for (const Connection* conn : serving_) {
            if (sending(conn)) {
                ::shutdown(conn->fd, SHUT_RDWR);
                ++cut;
            }
        }
    }
    if (cut > 0) {
        util::log_info("Stopping: ended " + std::to_string(cut) + " response(s) a client was still reading");
    }
}

void Server::set_phase(Connection& conn, Connection::Phase phase) {
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        conn.phase = phase;
    }
    serving_cv_.notify_all();
}

void Server::stop() {
    if (!running_) {
        // Not "nothing to do". run_server() can return early with running_
        // already false -- a bind() that failed because
        // the port is in use or a previous instance has not released it, or a
        // missing reactor wake pipe -- and start_async() has by then created
        // the thread and stored it. Returning here without joining left a
        // joinable std::thread for ~Server() to destroy, which calls
        // std::terminate(): a port conflict became an abort at destruction
        // instead of a clean failure the caller could report, and the caller's
        // own is_running() check did not help, because it correctly returned
        // false and the crash came later (issue #402).
        //
        // only_if_stopped: reap a thread that already returned, never adopt a
        // live one. Between this `!running_` read and the lock inside, a
        // restart (handle_restart_request() stops then starts on a delayed
        // thread) can install a running server -- adopting it hangs this
        // caller forever, which for an embedder that also calls stop() is the
        // process never exiting.
#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
        if (before_stopped_reap_) {
            before_stopped_reap_();
        }
#endif
        join_server_thread(std::this_thread::get_id(), /*only_if_stopped=*/true);
        return;
    }

    util::log_info("Stopping HTTP server...");
    router_.set_stopping(true);
    set_image_downloads_allowed(false);
    running_ = false;
    const auto current_id = std::this_thread::get_id();
    // Phases 1 to 3 run under lifecycle_mutex_, serialized against
    // run_server()'s spawn phase: either that phase ran first and every
    // thread it made is in worker_threads_ and counted in worker_count_, or
    // it runs after this and sees running_ false and spawns nothing. The
    // mutex is released before phase 4 joins the server thread, which may be
    // about to take it for exactly that check.
    {
        std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);

        // 1. Reactor first. Once it stops accepting handoffs, a worker that
        //    finishes a request closes the connection instead of parking it, and
        //    the reactor closes every connection it was holding on its way out.
        //    Nothing is ever parked past this point, so stop() no longer has to
        //    wait out an idle gap: an idle client costs nothing here.
        {
            std::lock_guard<std::mutex> lock(reactor_mutex_);
            reactor_accepting_ = false;
        }
        wake_reactor();
        // Threads a previous stop() could not join because it ran on them.
        join_orphaned_threads(current_id);
        if (reactor_thread_.joinable()) {
            // The reactor runs no handler code, so it cannot be the caller;
            // the orphan branch is kept only so a future bug cannot deadlock.
            if (reactor_thread_.get_id() == current_id) {
                orphaned_threads_.push_back(std::move(reactor_thread_));
            } else {
                join_or_abandon(reactor_thread_, "stop (reactor_thread_)");
            }
        }

        // 2. Workers. Each finishes what is queued (every response from now on
        //    carries Connection: close, since running_ is false) and exits.
        std::size_t withheld = 0;
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            shutdown_workers_ = true;
            withheld = std::exchange(withheld_permits_, 0);
        }
        // One permit per live worker, including any detached one that is no
        // longer in worker_threads_, so none stays blocked on the semaphore,
        // and one per connection held back by its address's share, which a
        // stop no longer applies.
        ready_signal_.release(static_cast<std::ptrdiff_t>(worker_count_.load(std::memory_order_relaxed) + withheld));
        cut_slow_connections();
        // All joinable: run_server() emplaced them and only this loop, which
        // clears the vector after it, joins them.
        for (auto& thread : worker_threads_) {
            if (thread.get_id() == current_id) {
                // stop() was called from inside a request handler on this
                // worker (not a path any current handler takes: the management
                // restart/shutdown endpoints run it on the Router's delayed thread). It
                // cannot join itself. It finishes its request and exits on
                // the shutdown flag or the generation check; its handle is
                // kept, not detached, so the next stop() from another thread
                // or the destructor joins it.
                orphaned_threads_.push_back(std::move(thread));
                continue;
            }
            join_or_abandon(thread, "stop (worker_threads_)");
        }
        worker_threads_.clear();

        // 3. The timer thread last: it stops a MoveAxis whose client went
        //    silent and the driver's other leases (Router::
        //    run_motion_watchdogs()), so it runs until no request can reach a
        //    driver any more. A pass already in flight finishes before the
        //    flag is observed. That pass can be an RTC read (bounded by the
        //    bus timeout, #314) or, since #547, a client-silence watchdog tick
        //    inside get_slewing()/abort_slew()/move_axis() on every registered
        //    telescope, each bounded by that mount's own transport timeouts
        //    (Sky-Watcher's stop confirm alone is kAxisStopTimeout = 5 s per
        //    axis). The join below has no deadline of its own.
        {
            std::lock_guard<std::mutex> lock(rtc_probe_mutex_);
            rtc_probe_stop_ = true;
        }
        rtc_probe_cv_.notify_all();
        if (rtc_probe_thread_.joinable()) {
            if (rtc_probe_thread_.get_id() == current_id) {
                orphaned_threads_.push_back(std::move(rtc_probe_thread_));
            } else {
                join_or_abandon(rtc_probe_thread_, "stop (rtc_probe_thread_)");
            }
        }
    }

    // 4. Listener: shutdown before close so a blocked accept() wakes up.
    auto fd = server_fd_.exchange(util::kInvalidSocket);
    if (fd != util::kInvalidSocket) {
        util::socket_shutdown(fd);
        util::socket_close(fd);
    }

    join_server_thread(current_id);
    util::log_info("HTTP server stopped");
}

void Server::join_server_thread(std::thread::id current_id, bool only_if_stopped) {
    // See docs/decisions/0002-server-thread-ownership.md for the ownership protocol.
    // Take sole ownership of the thread under server_thread_mutex_, then act
    // on it with the lock released. Whoever wins the move joins; every other
    // caller finds server_thread_ empty and returns, so exactly one join()
    // ever runs on it. stop() is re-entrant from another thread (the restart
    // endpoint's delayed thread stops the server, and an embedder that also
    // calls stop() can run it at the same time), and concurrent join() on one
    // std::thread is UB -- in practice the second pthread_join throws
    // std::system_error that nothing catches, i.e. std::terminate().
    //
    // The join happens OUTSIDE the lock deliberately: it blocks until the
    // accept loop unwinds, and holding a lock that any other stop() caller
    // needs for that long is how this turns into a deadlock instead.
    // Take sole ownership of the thread, join it with the lock released, and
    // make every OTHER caller wait until that join has finished. Both halves
    // matter:
    //
    //  - Exactly one caller may join. stop() is re-entrant from another thread
    //    (the restart endpoint's delayed thread stops the server, and an
    //    embedder that also calls stop() can run it at the same time), and
    //    concurrent join() on one std::thread is UB -- in practice the second
    //    pthread_join throws std::system_error that nothing catches.
    //
    //  - Every caller must still return only once the thread is GONE, because
    //    ~Server() runs straight after stop() and tears down the wake pipe,
    //    the config and the connection maps that run_server() is still using.
    //    Simply returning when another caller won the move loses that: the
    //    loser's stop() returns while the accept loop is still unwinding.
    //
    // The join is outside the lock: it blocks until the accept loop unwinds,
    // and the waiters need the mutex free to sit on the condition variable.
    // No deadlock with the winner -- the caller that runs stop()'s phases
    // closes the listener before it ever reaches this point, so the join it
    // waits on can always complete.
    std::thread owned;
    {
        std::unique_lock<std::mutex> guard(server_thread_mutex_);
        // Wait on THIS generation, not just "no join in flight". The waiter
        // releases the mutex, so by the time it wakes the winner may already
        // have finished its join, returned from stop() and called
        // start_async() again -- the restart path (handle_restart_request()
        // stops and restarts, while an embedder that also calls stop() from
        // its own thread can land in between) does exactly that. Re-reading
        // server_thread_ blind would then adopt the NEW server's thread and
        // join it, hanging stop() forever while the restarted server runs on.
        const std::uint64_t generation = server_thread_generation_;
        while (server_thread_joining_ && server_thread_generation_ == generation) {
            server_thread_cv_.wait(guard);
#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
            // Lets a test hold a woken waiter until a restart has installed the
            // next generation's thread (the race this loop's condition guards).
            guard.unlock();
            detail::run_join_wake_hook();
            guard.lock();
#endif
        }
        if (only_if_stopped && running_) {
            // stop()'s !running_ path asked to reap a thread that had already
            // returned early (a failed bind, #402). By the time it won this
            // lock a restart may have installed a LIVE thread and set running_
            // -- start_async() sets running_ before it takes this lock, so
            // seeing it true here means server_thread_ is the new server's.
            // Joining that blocks until the restarted server stops, which
            // nothing is left to do: the embedder's stop() never returns.
            // Reading running_ under THIS lock is what makes the answer
            // independent of when the lock was won.
            return;
        }
        if (server_thread_generation_ != generation) {
            // A newer server thread exists, which means the one this call was
            // about has already been joined -- start_async() only installs a
            // new one after join_server_thread() has reaped the old. Not ours.
            return;
        }
        if (!server_thread_.joinable()) {
            // Either never started, or a join that has already COMPLETED
            // reaped it -- the wait above is what makes that distinction safe.
            return;
        }
        owned = std::move(server_thread_);
        server_thread_joining_ = true;
    }

    // Releases the join-in-flight flag on every exit from here down, whether
    // this function returns normally or an exception propagates out of it.
    // The flag is now set and server_thread_ is empty, so anything that let
    // this function leave without clearing it would strand every waiter
    // parked on server_thread_cv_ -- stop(), wait() and ~Server() included --
    // on a join that no longer has an owner. Correctness must not depend on
    // the code below staying throw-free.
    struct ReleaseJoiningFlag {
        Server* self;
        ~ReleaseJoiningFlag() {
            std::lock_guard<std::mutex> guard(self->server_thread_mutex_);
            self->server_thread_joining_ = false;
            // notify_all() INSIDE the lock, deliberately. A waiter only needs
            // the mutex to re-check the predicate, so notifying after the
            // unlock would let it return from stop() -- and the embedder run
            // ~Server() -- while this thread is still about to touch
            // server_thread_cv_. This is the last `this` access after the
            // protocol's own "the thread is gone, you may destroy me now"
            // signal, so it is the one that has to be inside. For the same
            // reason this release lives ONLY here: a second release after the
            // guard was declared would run before it and hand out that signal
            // while the guard still had `this` to dereference.
            self->server_thread_cv_.notify_all();
        }
    } release_joining_flag{this};

    if (owned.get_id() == current_id) {
        // Unreachable from stop() (run_server() never calls stop()); kept as
        // an orphan rather than a detach for the same reason as above.
        std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
        orphaned_threads_.push_back(std::move(owned));
    } else {
        // join_or_abandon() falls back to detach() rather than parking a
        // failed join in orphaned_threads_: a second join() attempt from
        // join_orphaned_threads() is not provably safe here (see its doc
        // comment above) since that call runs under lifecycle_mutex_, which
        // this very thread's spawn phase (run_server()) may still be
        // waiting on.
        join_or_abandon(owned, "join_server_thread");
    }

    // No explicit release here: ReleaseJoiningFlag's destructor does it, and
    // must be the last thing that touches `this`.
}

// Destructor only, after every thread has been joined. The pipe is never
// closed or replaced while the Server is alive: stop() may return with the
// accept loop still unwinding (blocking start() stopped from a handler), and
// an orphaned worker may still call wake_reactor() until it is joined, and
// either would otherwise write into a recycled descriptor.
void Server::close_wake_pipe() {
    for (int& pipe_fd : reactor_wake_fds_) {
        if (pipe_fd >= 0) {
            ::close(pipe_fd);
            pipe_fd = -1;
        }
    }
}

// Not authoritative from another thread: the SO_ACCEPTCONN check below
// narrows the fd-reuse window but does not close it. An fd number recycled
// into an unrelated LISTENING socket between that check and getsockname()
// still yields a stranger's port (#562). Fine for its test-only callers;
// anything that must know the port for sure reads it on the server thread,
// as run_server() does before it publishes the descriptor.
std::uint16_t Server::bound_port() const { return listening_port(server_fd_.load()); }

std::uint16_t Server::listening_port(util::SocketHandle fd) const {
    if (fd == util::kInvalidSocket) {
        return 0;
    }
    // fd can be closed and its number reused by an unrelated socket between
    // the caller's load and here (a concurrent stop() or rebind_listener())
    // -- the same hazard rebind_listener() guards when reclaiming the OLD fd
    // number, with the same check. Confirm it is still a listening socket
    // before trusting getsockname()'s answer, so a race reports 0 (unknown)
    // instead of a stranger's port.
    int acc = 0;
    socklen_t acc_len = sizeof(acc);
    if (calls_.getsockopt(fd, SOL_SOCKET, SO_ACCEPTCONN, &acc, &acc_len) != 0 || acc == 0) {
        return 0;
    }
    struct sockaddr_storage addr {};
    socklen_t len = sizeof(addr);
    if (calls_.getsockname(fd, reinterpret_cast<struct sockaddr*>(&addr), &len) != 0) {
        return 0;
    }
    if (addr.ss_family == AF_INET) {
        return ntohs(reinterpret_cast<const struct sockaddr_in*>(&addr)->sin_port);
    }
    if (addr.ss_family == AF_INET6) {
        return ntohs(reinterpret_cast<const struct sockaddr_in6*>(&addr)->sin6_port);
    }
    return 0;
}

void Server::wait() {
    // Routed through the same ownership handshake as join_server_thread(), so
    // a concurrent stop() and wait() cannot both join the one thread.
    join_server_thread(std::this_thread::get_id());
}

namespace {

// Pending-connection backlog for the listener. Kept comfortably above the
// worker pool: with keep-alive a burst of new clients can arrive while every
// worker is mid-request, and a backlog shorter than that burst turns into
// refused connections rather than a short wait.
constexpr int kListenBacklog = 64;

// Per-connection socket timeout: a peer that sends no first request, or stalls
// mid-response, is disconnected after this many seconds without progress.
// A response also has a finite size-scaled whole-response deadline.
constexpr int kSocketTimeoutSeconds = 30;

// Window for the one log line about connections refused by the per-IP cap.
constexpr int kPerIpRefusalLogSeconds = 60;

// accept() failures that last until something is freed. The waiting client
// stays in the backlog, so select() reports the listener ready again at once:
// the accept loop waits this long between two tries, and logs one line per
// kAcceptFailureLogSeconds.
constexpr auto kAcceptShortageWait = std::chrono::milliseconds(100);
constexpr int kAcceptFailureLogSeconds = 60;

bool is_resource_shortage(int err) { return err == EMFILE || err == ENFILE || err == ENOBUFS || err == ENOMEM; }

// Open connections one IPv6 /64 network may hold, as a multiple of
// Config::max_connections_per_ip: 128 of the 512 by default. Larger than the
// cap of one address because every IPv6 client of a home network usually
// shares one /64.
constexpr std::size_t kNetworkConnectionFactor = 4;

// Resolve the peer address once per connection so the router can
// discriminate clients that send no ClientID in the per-client Connected
// registry (issue #163).
std::string peer_address_string(const struct sockaddr_storage& peer) {
    char addr_buf[INET6_ADDRSTRLEN] = {0};
    if (peer.ss_family == AF_INET) {
        inet_ntop(AF_INET, &reinterpret_cast<const struct sockaddr_in*>(&peer)->sin_addr, addr_buf, sizeof(addr_buf));
    } else if (peer.ss_family == AF_INET6) {
        // On the dual-stack listener an IPv4 client arrives as a v4-mapped
        // IPv6 peer (::ffff:a.b.c.d); report the plain dotted form so the
        // registry key and logs keep the format the IPv4-only listener
        // produced.
        const struct in6_addr* a6 = &reinterpret_cast<const struct sockaddr_in6*>(&peer)->sin6_addr;
        if (IN6_IS_ADDR_V4MAPPED(a6)) {
            struct in_addr a4 {};
            std::memcpy(&a4, &a6->s6_addr[12], sizeof(a4));
            inet_ntop(AF_INET, &a4, addr_buf, sizeof(addr_buf));
        } else {
            inet_ntop(AF_INET6, a6, addr_buf, sizeof(addr_buf));
        }
    }
    return addr_buf;
}

// The /64 network of an IPv6 peer, the block a host picks its own addresses
// from; empty for an IPv4 peer, v4-mapped included.
std::string peer_network_string(const struct sockaddr_storage& peer) {
    if (peer.ss_family != AF_INET6) {
        return "";
    }
    struct in6_addr network = reinterpret_cast<const struct sockaddr_in6*>(&peer)->sin6_addr;
    if (IN6_IS_ADDR_V4MAPPED(&network)) {
        return "";
    }
    std::memset(&network.s6_addr[8], 0, 8);
    char buffer[INET6_ADDRSTRLEN] = {0};
    inet_ntop(AF_INET6, &network, buffer, sizeof(buffer));
    return std::string(buffer) + "/64";
}

// Create a bound, listening HTTP socket on `port`. Prefers a dual-stack IPv6
// socket (IPV6_V6ONLY off) so both ::1 and 127.0.0.1 connect directly; falls
// back to IPv4-only where IPv6 is unavailable.
//
// Why dual-stack: .NET clients (ConformU, NINA on Linux/macOS) connecting to
// "127.0.0.1" or "localhost" try ::1 first and only then 127.0.0.1. With an
// IPv4-only listener every request pays a refused IPv6 SYN before the real
// connect, and on a Raspberry Pi that fallback showed up in ConformU as a
// consistent ~100 ms on a handful of otherwise 1 ms members (captured with
// tcpdump on the HAE16 EQ validation, 2026-08-25).
util::SocketHandle create_listener(int port, const Server::SystemCalls& calls) {
    util::SocketHandle fd = calls.socket(AF_INET6, SOCK_STREAM, 0);
    if (fd != util::kInvalidSocket) {
        int opt = 1;
        calls.setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));
        int v6only = 0;
        if (calls.setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &v6only, sizeof(v6only)) != 0) {
            // Without a confirmed dual-stack socket, IPv4 clients could be
            // locked out on a host whose default is v6-only; fall back to the
            // IPv4 listener rather than guess.
            util::log_warning("IPV6_V6ONLY could not be cleared (" +
                              util::socket_error_message(util::socket_get_last_error()) +
                              "); falling back to an IPv4-only HTTP listener");
            util::socket_close(fd);
            fd = util::kInvalidSocket;
        }
        struct sockaddr_in6 address6 {};
        address6.sin6_family = AF_INET6;
        address6.sin6_addr = in6addr_any;
        address6.sin6_port = htons(static_cast<u_short>(port));
        if (fd != util::kInvalidSocket) {
            if (calls.bind(fd, reinterpret_cast<struct sockaddr*>(&address6), sizeof(address6)) == 0 &&
                calls.listen(fd, kListenBacklog) == 0) {
                return fd;
            }
            util::socket_close(fd);
            util::log_warning("Dual-stack HTTP listener unavailable, falling back to IPv4 only");
        }
    }

    fd = calls.socket(AF_INET, SOCK_STREAM, 0);
    if (fd == util::kInvalidSocket) {
        return util::kInvalidSocket;
    }
    int opt = 1;
    calls.setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));
    struct sockaddr_in address;
    std::memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(static_cast<u_short>(port));
    if (calls.bind(fd, reinterpret_cast<struct sockaddr*>(&address), sizeof(address)) < 0 ||
        calls.listen(fd, kListenBacklog) < 0) {
        util::socket_close(fd);
        return util::kInvalidSocket;
    }
    return fd;
}

}  // namespace

void Server::run_server() {
    util::ensure_winsock();
    // Always a valid port: Config holds it as a std::uint16_t.
    const int port = config_.http_port();

    util::SocketHandle server_fd = create_listener(port, calls_);
    if (server_fd == util::kInvalidSocket) {
        util::log_error("Failed to bind HTTP listener to port " + std::to_string(port));
        running_ = false;
        return;
    }

    // Resolve the port once, on this thread, before the descriptor is
    // published and anyone else can close it. With http_port 0 the OS picked
    // it; the rebind below and the startup log need that number, not the
    // configured 0 (#562, #564).
    const std::uint16_t resolved_port = port != 0 ? static_cast<std::uint16_t>(port) : listening_port(server_fd);
    if (resolved_port == 0) {
        util::log_error("Failed to read back the ephemeral HTTP port the listener bound");
        util::socket_close(server_fd);
        running_ = false;
        return;
    }

    // Store server_fd so we can close it from stop()
    server_fd_.store(server_fd);

    util::log_info("Server listening on port " + std::to_string(resolved_port));
    // Decision 0023 rule 4: with http_port 0 only now is the port known.
    router_.set_listen_port(resolved_port);

    // The listener fd can go bad underneath us without stop() being called (a
    // stray double-close elsewhere in the process can free and then re-close
    // our fd number). Observed once in the field: the accept loop broke
    // silently and the whole server shut down "successfully" mid ConformU
    // run. Recreate the listener instead of dying.
    // Empty until the first rebind. Not time_point::min(): now() - min()
    // overflows the signed tick count (UB, caught by UBSan).
    std::optional<std::chrono::steady_clock::time_point> last_rebind;
    auto rebind_listener = [&]() -> bool {
        // Backoff ACROSS rebind cycles too: if the fd-loss condition recurs
        // immediately after a successful rebind, sleep instead of spinning
        // select-fail -> rebind -> select-fail with continuous error logging.
        auto now = calls_.now();
        if (last_rebind && now - *last_rebind < std::chrono::seconds(2)) {
            calls_.sleep_for(std::chrono::seconds(1));
        }
        last_rebind = now;
        auto old = server_fd_.exchange(util::kInvalidSocket);
        if (old != util::kInvalidSocket) {
            // The fd number may have been recycled to an UNRELATED live socket
            // by whatever double-closed the listener. Close it only if it is
            // still a listening socket; otherwise leak the number rather than
            // sever an innocent connection.
            int acc = 0;
            socklen_t len = sizeof(acc);
            if (calls_.getsockopt(old, SOL_SOCKET, SO_ACCEPTCONN, &acc, &len) == 0 && acc != 0) {
                util::socket_close(old);
            }
        }
        for (int attempt = 0; attempt < 10 && running_; ++attempt) {
            // The resolved port, never the configured one: with http_port 0 a
            // fresh ephemeral bind would move the server to a port no client
            // or discovery reply knows. If it cannot be re-bound, recovery
            // fails as for any fixed port.
            util::SocketHandle fd = create_listener(resolved_port, calls_);
            if (fd != util::kInvalidSocket) {
                server_fd_.store(fd);
                server_fd = fd;
                util::log_error("HTTP listener recreated after descriptor loss");
                return true;
            }
            calls_.sleep_for(std::chrono::milliseconds(500));
        }
        return false;
    };

    // Self-pipe the reactor sleeps on alongside its idle connections, so a
    // worker parking a connection (or stop()) can wake it without a timeout
    // spin. Created by the constructor; refuse to run without it.
    if (reactor_wake_fds_[0] < 0 || reactor_wake_fds_[1] < 0) {
        util::log_error("Reactor wake pipe unavailable; cannot start HTTP server");
        running_ = false;
        auto listener = server_fd_.exchange(util::kInvalidSocket);
        if (listener != util::kInvalidSocket) {
            util::socket_close(listener);
        }
        return;
    }
    std::size_t pool_size = config_.thread_pool_size();
    {
        // Spawn phase, serialized against stop(): either stop() has not run
        // yet and will find every thread made here in worker_threads_ and
        // counted, or it already ran (start_async() followed at once by
        // stop()) and there is nothing to spawn for.
        std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
        if (!running_) {
            auto listener = server_fd_.exchange(util::kInvalidSocket);
            if (listener != util::kInvalidSocket) {
                util::socket_close(listener);
            }
            util::log_info("Server stopped");
            return;
        }
        {
            std::lock_guard<std::mutex> lock(reactor_mutex_);
            reactor_accepting_ = true;
        }
        reactor_thread_ = std::thread(&Server::reactor_loop, this);
        {
            std::lock_guard<std::mutex> lock(rtc_probe_mutex_);
            rtc_probe_stop_ = false;
        }
        rtc_probe_thread_ = std::thread(&Server::rtc_probe_loop, this);

        // Start worker thread pool for handling concurrent requests. A new
        // generation: any worker left over from the previous one (detached
        // because stop() was called on it) wakes, sees its generation is
        // stale, and exits instead of serving alongside these.
        std::uint64_t generation = 0;
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            generation = ++worker_generation_;
            // The shares are of this pool: a request a left-over worker is
            // still serving takes none of these workers.
            serving_per_client_.clear();
            withheld_permits_ = 0;
        }
        // One permit per worker still alive from a previous generation
        // (detached across a restart), so each wakes, sees its generation is
        // stale, and exits, however many there are. New workers can take
        // these permits as spurious wakes; an exiting stale worker passes on
        // the permit it took (worker_thread()).
        ready_signal_.release(static_cast<std::ptrdiff_t>(worker_count_.load(std::memory_order_relaxed)));
        worker_threads_.reserve(pool_size);
        for (size_t i = 0; i < pool_size; ++i) {
            // Counted before the thread exists, so a stop() that follows
            // this phase releases a permit for it even if it has not yet
            // executed an instruction.
            worker_count_.fetch_add(1, std::memory_order_relaxed);
            worker_threads_.emplace_back(&Server::worker_thread, this, generation);
        }
    }
    util::log_info("Started " + std::to_string(pool_size) + " worker threads for concurrent request handling");

    const std::size_t max_connections = config_.max_connections();
    const std::size_t max_per_ip = config_.max_connections_per_ip();
    std::chrono::steady_clock::time_point last_refusal_log{};
    std::size_t refused_since_log = 0;
    auto last_shortage_log = calls_.now() - std::chrono::seconds(kAcceptFailureLogSeconds);

    // Accept connections using select() to allow checking running_ flag periodically
    while (running_) {
        // At the connection bound, stop accepting rather than accept-and-
        // refuse: the kernel keeps completing handshakes into the listen
        // backlog, so a new client waits (an idle connection expires within
        // kKeepAliveIdleSeconds) instead of getting a reset. Polled rather
        // than signalled; the 20 ms adds nothing a client can notice.
        if (live_connections_.load(std::memory_order_relaxed) >= max_connections) {
            calls_.sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        // Use select() to wait for connections with a timeout, so we can check running_ periodically
        fd_set read_fds;
        FD_ZERO(&read_fds);
        FD_SET(server_fd, &read_fds);
        
        struct timeval timeout;
        timeout.tv_sec = 0;
        timeout.tv_usec = 500000;  // 500ms timeout

        int select_result = calls_.select(server_fd, &read_fds, nullptr, nullptr, &timeout);

        if (select_result < 0) {
            // Error in select
            int err = util::socket_get_last_error();
            if (util::socket_interrupted(err)) {
                // Interrupted by signal - continue
                continue;
            } else if (util::socket_bad_descriptor(err) || util::socket_not_socket(err)) {
                if (!running_) {
                    break;  // stop() closed the listener deliberately
                }
                util::log_error("HTTP listener descriptor went bad in select(); rebinding");
                if (!rebind_listener()) {
                    break;
                }
                continue;
            } else {
                if (running_) {
                    util::log_error("Server select error: " + util::socket_error_message(err));
                }
                break;
            }
        } else if (select_result == 0) {
            // Timeout - check running_ flag and continue
            continue;
        }
        
        // Connection available - accept it
        if (FD_ISSET(server_fd, &read_fds)) {
            struct sockaddr_storage client_address {};
            util::SocketLen client_len = sizeof(client_address);

            util::SocketHandle client_fd =
                calls_.accept(server_fd, reinterpret_cast<struct sockaddr*>(&client_address), &client_len);
            if (client_fd == util::kInvalidSocket) {
                int err = util::socket_get_last_error();
                if (util::socket_interrupted(err) || util::socket_would_block(err)) {
                    // Interrupted or would block - continue
                    continue;
                } else if (util::socket_bad_descriptor(err) || util::socket_not_socket(err)) {
                    if (!running_) {
                        break;  // stop() closed the listener deliberately
                    }
                    util::log_error("HTTP listener descriptor went bad in accept(); rebinding");
                    if (!rebind_listener()) {
                        break;
                    }
                    continue;
                } else if (is_resource_shortage(err)) {
                    const auto now = calls_.now();
                    if (now - last_shortage_log >= std::chrono::seconds(kAcceptFailureLogSeconds)) {
                        util::log_error("Failed to accept connection: " + util::socket_error_message(err) +
                                        "; new clients wait until descriptors or memory are free");
                        last_shortage_log = now;
                    }
                    calls_.sleep_for(kAcceptShortageWait);
                    continue;
                } else {
                    if (running_) {
                        util::log_error("Failed to accept connection: " + util::socket_error_message(err));
                    }
                    continue;
                }
            }

            // Bound how long a stalled peer can hold a worker. Fail closed:
            // without recv/send timeouts one could pin a worker forever.
            if (!calls_.set_timeouts(client_fd, kSocketTimeoutSeconds)) {
                util::log_warning("Dropping connection, failed to set socket timeouts: " +
                                  util::socket_error_message(util::socket_get_last_error()));
                util::socket_close(client_fd);
                continue;
            }

            std::string remote_address = peer_address_string(client_address);
            std::string remote_network = peer_network_string(client_address);
            {
                // Checked before the connection takes a worker or a keep-alive
                // slot. Refused with no response: the client has sent nothing
                // yet, and an answer would cost a write per attempt.
                std::lock_guard<std::mutex> lock(per_ip_mutex_);
                const auto held = [this](const std::string& key) {
                    const auto it = per_ip_connections_.find(key);
                    return it == per_ip_connections_.end() ? std::size_t{0} : it->second;
                };
                const bool network_full =
                    !remote_network.empty() && held(remote_network) >= max_per_ip * kNetworkConnectionFactor;
                if (max_per_ip > 0 && (network_full || held(remote_address) >= max_per_ip)) {
                    util::socket_close(client_fd);
                    ++refused_since_log;
                    const auto now = calls_.now();
                    if (now - last_refusal_log >= std::chrono::seconds(kPerIpRefusalLogSeconds)) {
                        util::log_info("Refused " + std::to_string(refused_since_log) +
                                       " connection(s) over the limit of " + std::to_string(max_per_ip) +
                                       " open connections per address (http.max_connections_per_ip) or " +
                                       std::to_string(max_per_ip * kNetworkConnectionFactor) +
                                       " per IPv6 /64 network, the latest from " + remote_address);
                        last_refusal_log = now;
                        refused_since_log = 0;
                    }
                    continue;
                }
                ++per_ip_connections_[remote_address];
                if (!remote_network.empty()) {
                    ++per_ip_connections_[remote_network];
                }
            }

            if (send_buffer_bytes_ > 0) {
                calls_.setsockopt(client_fd, SOL_SOCKET, SO_SNDBUF, &send_buffer_bytes_, sizeof(send_buffer_bytes_));
            }

            auto conn = std::make_unique<Connection>();
            conn->fd = client_fd;
            conn->remote_address = std::move(remote_address);
            conn->remote_network = std::move(remote_network);
            conn->opened_at = calls_.now();
            // Waited out on the reactor, like the rest of the request once it
            // begins: a client that connects and never sends costs no worker.
            conn->deadline = conn->opened_at + std::chrono::seconds(kSocketTimeoutSeconds);
            live_connections_.fetch_add(1, std::memory_order_relaxed);
            park_connection(std::move(conn));
        }
    }

    if (running_) {
        // The loop ended on its own; stop() ends it by clearing running_ first.
        listener_failed_ = true;
    }

    // Clean up socket if not already closed
    auto fd = server_fd_.exchange(util::kInvalidSocket);
    if (fd != util::kInvalidSocket) {
        util::socket_close(fd);
    }
    util::log_info("Server stopped");
}

namespace {

// Upper bound on how long the request line and headers of one request may take
// to arrive after its first byte, on every request, keep-alive ones included
// (issue #1694). The reactor collects them, so a peer that trickles one byte
// at a time costs a connection and no worker; this bounds how long it keeps
// that connection. A real client sends its headers in one write.
constexpr int kHeaderDeadlineSeconds = 10;

// Upper bound on how long the body of one request may take to arrive once its
// headers are in, collected by the reactor too. A body is at most 64 KiB
// (Request::kMaxBodyBytes), so this asks for about 2 KiB/s; a pause a slow
// link needs still fits.
constexpr int kBodyDeadlineSeconds = 30;

// Memory for requests that are still arriving or wait for a worker. Each
// connection may use kFreeCollectedBytes, more than the requests of the known
// clients need; what larger requests use past that is counted, and a request
// that takes the total over kMaxCollectedBytes is answered 503. So many large
// requests at once can make the server refuse a large one, never a normal one.
constexpr std::size_t kFreeCollectedBytes = std::size_t{16} * 1024;
constexpr std::size_t kMaxCollectedBytes = std::size_t{16} * 1024 * 1024;

// How many of the `pool` workers requests from one peer address may hold at
// the same time: half, so the default pool of 32 gives 16 and keeps 16 for
// everyone else. A worker gets only requests that have arrived in full, but a
// slow device call holds it, and a client that reads a large response slowly
// may hold it for minutes. Requests over the share wait in the queue, so
// several programs on one machine still get every answer. At least two, so a
// client with one slow request in progress can still send another, such as an
// abort.
constexpr std::size_t worker_share_per_address(std::size_t pool) {
    return std::min(pool, std::max<std::size_t>(pool / 2, 2));
}

// The same bound for one IPv6 /64 network: three quarters of the pool, so a
// host that takes a new address for every connection leaves the rest free.
constexpr std::size_t worker_share_per_network(std::size_t pool) { return pool - pool / 4; }

// Finite whole-response allowance: the greater of 120 s and the serialized
// header/body bytes at 64 KiB/s, rounded up by util::send_budget. Large images
// receive more time on slow links; a peer that stops making progress still
// meets the independent 30 s bound. Fixed policy, no configuration keys.
constexpr int kSendDeadlineSeconds = 120;
constexpr auto kSendDeadline = std::chrono::milliseconds(std::chrono::seconds(kSendDeadlineSeconds));
constexpr auto kSendStall = std::chrono::milliseconds(std::chrono::seconds(kSocketTimeoutSeconds));
constexpr std::size_t kSendMinBytesPerSecond = std::size_t{64} * 1024;

// How long a keep-alive connection may sit idle between requests before the
// worker gives it up. Persistent connections matter for timing: ConformU's
// .NET client stalled ~175 ms before opening each new TCP connection on a
// Raspberry Pi 3B, and with every response marked "Connection: close" that
// stall landed inside its FAST-target measurements (CameraState, CameraXSize,
// SensorType on a ZWO camera; DeviceState, AlignmentMode, EquatorialSystem on
// a mount) while the server itself answered in 2-8 ms. Kept well under the
// per-request slowloris bound so idle clients cannot pin the pool.
constexpr int kKeepAliveIdleSeconds = 15;

// Upper bound on requests served over one keep-alive connection. Without
// this, a small number of clients that simply send a request at least every
// kKeepAliveIdleSeconds (accidentally -- several long-lived Alpaca clients --
// or adversarially) can each pin one worker thread indefinitely, since the
// thread pool is fixed-size and the accept queue has no backpressure of its
// own (PR #2 review). Closing after N requests bounds how long any single
// connection can hold a worker, forcing well-behaved clients to reconnect
// (cheap: this is what keep-alive was added to avoid *per-request*, not
// forbid outright) and adversarial ones to give up a worker periodically.
constexpr std::uint64_t kMaxRequestsPerConnection = 1000;

// The connection lifetime cap (Config::keep_alive_lifetime_seconds, 300 s by
// default) is the second, independent bound on the same failure mode: the
// count cap alone still lets a connection that sends one request every
// kKeepAliveIdleSeconds stay persistent for ~4 hours (1000 * 15 s) and simply
// reconnect afterward (PR #2 review). Once a connection has been open that
// long, the NEXT response forces a reconnect no matter how few requests it
// has served (never a reactor-side close, which would race the client's next
// request; an idle connection past the cap just runs out its idle gap). A
// well-behaved
// long-lived client (autoguiding, ConformU) pays one extra handshake every
// few minutes, negligible next to the per-request handshake keep-alive
// exists to avoid. Lives in Config so the cap can be tested.

// Take one from a per-client count and erase it at zero. A key that was never
// counted (the empty network of an IPv4 peer) is ignored.
void release_count(std::unordered_map<std::string, std::size_t>& counts, const std::string& key) {
    const auto it = counts.find(key);
    if (it != counts.end() && --it->second == 0) {
        counts.erase(it);
    }
}

// Answers a request that is refused before it is routed: status, reason, body.
using SendError = std::function<void(int, const char*, const char*)>;

// True when the client wants the connection kept open after this request
// (RFC 7230 §6.3): HTTP/1.1 persists unless it says "Connection: close";
// anything else (HTTP/1.0, or no version at all) closes unless it says
// "Connection: keep-alive". The header is a comma-separated token list, so
// match whole tokens rather than substrings.
bool wants_keep_alive(const Request& request) {
    std::string connection = request.get_header("connection");
    std::transform(connection.begin(), connection.end(), connection.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    bool says_close = false;
    bool says_keep_alive = false;
    std::size_t start = 0;
    while (start <= connection.size()) {
        std::size_t comma = connection.find(',', start);
        std::string token = connection.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
        token.erase(0, token.find_first_not_of(" \t"));
        token.erase(token.find_last_not_of(" \t") + 1);
        if (token == "close") {
            says_close = true;
        } else if (token == "keep-alive") {
            says_keep_alive = true;
        }
        if (comma == std::string::npos) {
            break;
        }
        start = comma + 1;
    }
    if (says_close) {
        return false;
    }
    if (request.http_version() != "HTTP/1.1") {
        return says_keep_alive;
    }
    return true;
}

// Whether this exchange is one we understand well enough to leave the
// connection open afterwards. Persistence is opt-in: wants_keep_alive says
// what the client asked for, this says whether honouring it is safe.
//
// The distinction matters because the cost of being wrong is asymmetric. A
// needless close costs one TCP handshake; persisting through an exchange we
// framed incorrectly desynchronizes the stream, and the client reads our
// leftover bytes as the head of its next response. Every framing gap this
// server has (or grows later) should therefore degrade into a reconnect, not
// a desync.
//
// Deliberately not re-checked here: the HTTP version and the Connection
// tokens (wants_keep_alive owns those, and this is ANDed with it), and
// Transfer-Encoding (RequestCollector answers 501 and drops the connection
// before routing, since an undecodable body means we cannot know where the
// next request starts).
bool may_persist(const Request& request, const Response& response) {
    // An unknown method reaches the router as HttpMethod::UNKNOWN and is
    // answered with a normal bodied error. That is fine for the response
    // itself but wrong to persist through: HEAD is the common case, and a
    // HEAD client discards headers, expects no body per RFC 7231 §4.3.2, and
    // would read ours as its next response. Browsers, uptime monitors and
    // reverse-proxy health checks all send HEAD at the web UI.
    if (request.method() == HttpMethod::UNKNOWN) {
        return false;
    }
    // Without Content-Length the response is framed by connection close, so
    // it cannot share a connection with anything after it. Every router path
    // sets a body (and therefore a length) today, and to_header_string() now
    // defaults the header when a handler does not, but this stays as the
    // structural guard: a future bodyless response must close, not desync.
    if (response.get_header("Content-Length").empty()) {
        return false;
    }
    return true;
}

}  // namespace

void Server::send_error(Connection& conn, int status, const char* reason, const char* body) {
    Response error_response;
    error_response.set_status(status, reason);
    error_response.set_body(body);
    (void)send_response(conn, error_response);
}

// Send both buffers as one vectored write: small responses avoid the Nagle/delayed-ACK stall of separate header/body
// sends, and large bodies do not require a second full-sized HTTP response string. False when it was not fully sent.
bool Server::send_response(Connection& conn, const Response& response) {
    const std::string headers = response.to_header_string();
    const std::string& body = response.body();
    const std::string_view tail = response.body_tail();  // a shared camera frame (#1716)
    const std::size_t bytes = headers.size() + body.size() + tail.size();
    auto budget = send_deadline_.count() > 0 ? util::send_budget(bytes, send_deadline_, send_min_bytes_per_second_)
                                             : util::send_budget(bytes, kSendDeadline, kSendMinBytesPerSecond);
    {
        // A response that begins once the server stops gets the grace itself as its deadline, so cut_slow_connections()
        // leaves it alone: the short reply to a driver call that outlasted the grace still goes out.
        std::lock_guard<std::mutex> lock(queue_mutex_);
        conn.phase = shutdown_workers_ ? Connection::Phase::SendingBounded : Connection::Phase::Sending;
        if (shutdown_workers_) {
            budget = std::min<std::chrono::milliseconds>(budget, kStopGrace);
        }
    }
    const bool sent = util::socket_send_allv(conn.fd, headers.data(), headers.size(), body.data(), body.size(),
                                             tail.data(), tail.size(), std::chrono::steady_clock::now() + budget,
                                             send_stall_.count() > 0 ? send_stall_ : kSendStall);
    const int error = util::socket_get_last_error();
    set_phase(conn, Connection::Phase::Handling);
    if (!sent) {
        // A client that stops reading triggers this, so not WARNING (decision 0007 rule 9).
        util::log_info("Closing connection, response not fully sent: " + util::socket_error_message(error));
    }
    return sent;
}

// Serve the one request collected on `conn`, or answer the one that was
// refused. Returns KeepOpen when the connection may persist (the caller decides
// whether to serve the next request, if that has arrived in full too, or hand
// it back to the reactor) and Close when it must end: the client asked, the
// request was malformed, a cap fired, the server is stopping, the exchange was
// not framed with certainty, or a send failed.
Server::ServeResult Server::serve_one_request(Connection& conn) {
    if (conn.request.state() == RequestCollector::State::Refused) {
        const RequestCollector::Refusal& refusal = conn.request.refusal();
        send_error(conn, refusal.status, refusal.reason, refusal.body);
        return ServeResult::Close;
    }
    const std::string raw_request = conn.request.take();
    charge_collected(conn);

    // Parse request
    Request request;
    if (!request.parse(raw_request)) {
        send_error(conn, 400, "Bad Request", "Invalid request");
        return ServeResult::Close;
    }
    request.set_remote_address(conn.remote_address);

    bool keep_alive = wants_keep_alive(request);
    ++conn.requests_served;
    const auto connection_age = calls_.now() - conn.opened_at;
    if (conn.requests_served >= kMaxRequestsPerConnection ||
        connection_age >= std::chrono::seconds(config_.keep_alive_lifetime_seconds())) {
        // Force a reconnect so one connection cannot stay persistent forever
        // -- by request count or by wall clock, whichever comes first. A
        // fresh TCP handshake at either bound is negligible next to the
        // per-request handshake this feature exists to avoid.
        keep_alive = false;
    }
    if (!running_) {
        // stop() has begun. The reactor is already refusing handoffs, so a
        // KeepOpen here would be closed anyway; saying so in the response
        // lets a polling client (NINA/PHD2) reconnect cleanly instead of
        // reading EOF on its next request.
        keep_alive = false;
    }

    // Generate transaction ID (thread-safe)
    static std::atomic<std::uint32_t> transaction_counter{0};
    std::uint32_t server_tx_id = ++transaction_counter;

    // Route request
    Response response = router_.route(request, server_tx_id);
#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
    // Lets a test hand the persistence checks below a response no handler builds today.
    detail::run_routed_response_hook(response);
#endif

    // Persistence is opt-in: whatever the client asked for, only keep the
    // connection open if this exchange is one we framed correctly.
    keep_alive = keep_alive && may_persist(request, response);

    // A handler that set its own Connection header can only narrow
    // keep_alive to false, never widen it back to true past the count/
    // lifetime caps above. Matched case-insensitively for consistency
    // with how the request-side Connection header is parsed in
    // wants_keep_alive -- no handler sets this today, but a
    // differently-cased "Keep-Alive" would otherwise be silently treated
    // as a close.
    const std::string& connection_header = response.get_header("Connection");
    if (!connection_header.empty()) {
        std::string lower_connection_header = connection_header;
        std::transform(lower_connection_header.begin(), lower_connection_header.end(), lower_connection_header.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        keep_alive = keep_alive && lower_connection_header == "keep-alive";
    }
    // Always rewrite the header to match the final decision (rather than
    // only setting it when absent) -- otherwise a handler that had set
    // "Connection: keep-alive" before the count/lifetime caps forced
    // keep_alive to false would leave that stale header on the wire: the
    // client would read "keep-alive" while the server closes the socket
    // right after sending, a protocol-violating response (review round
    // 3). Explicitly writing "close" here is identical to leaving the
    // header unset, since Response::to_header_string() defaults to "close".
    response.set_header("Connection", keep_alive ? "keep-alive" : "close");

    if (!send_response(conn, response)) {
        return ServeResult::Close;
    }

    return keep_alive ? ServeResult::KeepOpen : ServeResult::Close;
}

void Server::worker_thread(std::uint64_t generation) {
#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
    detail::run_worker_start_hook();
#endif
    // Counted by run_server() at spawn; this thread only ever decrements.
    while (true) {
        ConnectionPtr conn;

        // Wait for a permit: a queued connection, a stop, or a generation
        // change. The critical section below is only the pop.
        ready_signal_.acquire();
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            if (worker_generation_ != generation) {
                // A newer generation of workers owns the queue now. This
                // thread outlived a restart: stop() was called on it, or
                // join_or_abandon() detached it after a failed join.
                // Whatever is queued belongs to the new pool, and so does the
                // permit just taken: it may be a queued connection's, the one
                // released for this thread having gone to a new worker.
                ready_signal_.release();
                break;
            }
            if (shutdown_workers_ && ready_queue_.empty()) {
                // Shutdown requested and no more work
                break;
            }

            conn = take_ready_locked();
        }
        if (!conn) {
            continue;
        }

        if (conn->close_only) {
            // The reactor gave up waiting on it (idle gap or lifetime cap).
            // Closed here, gracefully, so the reactor never blocks in a drain.
            close_connection(std::move(conn), true);
            continue;
        }

        // Serve the request the reactor collected. Then keep going only
        // while the next request of a pipelining client is already here in
        // full: the reactor polls the socket and would never see it. A
        // request that has only begun goes back to the reactor, which
        // collects the rest; a worker never waits for bytes.
        ServeResult result;
        do {
            result = serve_one_request(*conn);
        } while (result == ServeResult::KeepOpen && is_servable(*conn));
        finish_serving(*conn, generation);

        if (result != ServeResult::KeepOpen) {
            // Every closing exit of serve_one_request lands here: this and
            // the close_only branch above are the client-close sites for
            // served connections. Graceful, because with keep-alive the
            // peer often has its next request already in our receive queue
            // when we decide to stop, and a plain close() on a socket with
            // unread bytes sends RST.
            close_connection(std::move(conn), true);
            continue;
        }

        // Between requests the peer may legitimately go quiet; bound the
        // wait. Deliberately NOT clamped to the lifetime cap: closing an
        // idle connection the instant the cap passes races a polling
        // client's next request (it would meet EOF instead of a response,
        // and .NET HttpClient does not retry a PUT on a dead pooled
        // connection). The cap is enforced on the next RESPONSE instead,
        // with Connection: close, so the client reconnects cleanly; an idle
        // connection past the cap costs at most one more idle gap.
        conn->deadline = calls_.now() + std::chrono::seconds(kKeepAliveIdleSeconds);
        arm_request_deadline(*conn);
        park_connection(std::move(conn));
    }
    worker_count_.fetch_sub(1, std::memory_order_relaxed);
}

// Hand a connection without a complete request to the reactor. After stop() has begun the reactor
// no longer accepts, and the connection is closed here instead; nothing is
// ever left parked with no one to poll it.
void Server::park_connection(ConnectionPtr conn) {
    bool parked = false;
    {
        std::lock_guard<std::mutex> lock(reactor_mutex_);
        if (reactor_accepting_) {
            reactor_incoming_.push_back(std::move(conn));
            parked = true;
        }
    }
    if (!parked) {
        // Not parked: the reactor is gone. Graceful, since the peer may
        // already have sent its next request.
        close_connection(std::move(conn), true);
        return;
    }
    wake_reactor();
}

void Server::enqueue_ready(ConnectionPtr conn) {
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        ready_queue_.push_back(std::move(conn));
    }
    ready_signal_.release();
}

// Whether `conn` may take a worker now. Caller holds queue_mutex_.
bool Server::may_serve_locked(const Connection& conn) const {
    // A stop drains the queue whoever is in it, and a close_only connection
    // has no request to serve.
    if (shutdown_workers_ || conn.close_only) {
        return true;
    }
    const auto below = [this](const std::string& key, std::size_t share) {
        const auto it = serving_per_client_.find(key);
        return it == serving_per_client_.end() || it->second < share;
    };
    const std::size_t pool = config_.thread_pool_size();
    return below(conn.remote_address, worker_share_per_address(pool)) &&
           (conn.remote_network.empty() || below(conn.remote_network, worker_share_per_network(pool)));
}

// The oldest queued connection a worker may serve now, or null. The caller
// holds queue_mutex_, has taken a permit, and calls finish_serving() once it
// has served a connection that is not close_only.
Server::ConnectionPtr Server::take_ready_locked() {
    const auto oldest = [this](bool complete) {
        return std::find_if(ready_queue_.begin(), ready_queue_.end(), [this, complete](const ConnectionPtr& queued) {
            return (queued->request.state() == RequestCollector::State::Complete) == complete &&
                   may_serve_locked(*queued);
        });
    };
    // Requests first: a refused or expired connection may hold its worker for
    // the drain of socket_close_graceful(), and slow clients expire in crowds.
    auto it = oldest(true);
    if (it == ready_queue_.end()) {
        it = oldest(false);
    }
    if (it == ready_queue_.end()) {
        if (!ready_queue_.empty()) {
            ++withheld_permits_;
        }
        return nullptr;
    }
    ConnectionPtr conn = std::move(*it);
    ready_queue_.erase(it);
    // stop() waits for the queue to empty, and a close_only connection never enters serving_.
    serving_cv_.notify_all();
    if (!conn->close_only) {
        // In the same hold as the pop, so stop() never sees the queue empty and this connection nowhere.
        conn->phase = Connection::Phase::Handling;
        serving_.push_back(conn.get());
        ++serving_per_client_[conn->remote_address];
        if (!conn->remote_network.empty()) {
            ++serving_per_client_[conn->remote_network];
        }
    }
    return conn;
}

// The worker is done with the connection's socket: from here cut_slow_connections()
// cannot reach the descriptor, which the caller closes or hands to the reactor
// next. Gives back the share take_ready_locked() counted, and wakes a worker for
// a connection that may have waited for it.
void Server::finish_serving(const Connection& conn, std::uint64_t generation) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    serving_.erase(std::find(serving_.begin(), serving_.end(), &conn));
    serving_cv_.notify_all();
    if (worker_generation_ != generation) {
        return;  // counted for a pool that is gone
    }
    release_count(serving_per_client_, conn.remote_address);
    release_count(serving_per_client_, conn.remote_network);
    if (withheld_permits_ > 0) {
        --withheld_permits_;
        ready_signal_.release();
    }
}

// The single place a client socket is closed, so live_connections_ can never
// drift: every owner ends a connection through here, and always hands over a
// live one (the queues and the reactor's lists only ever hold live ones).
void Server::close_connection(ConnectionPtr conn, bool graceful) {
    if (graceful) {
        util::socket_close_graceful(conn->fd);
    } else {
        util::socket_close(conn->fd);
    }
    conn->fd = util::kInvalidSocket;
    collected_bytes_.fetch_sub(conn->charged, std::memory_order_relaxed);
    live_connections_.fetch_sub(1, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(per_ip_mutex_);
        release_count(per_ip_connections_, conn->remote_address);
        release_count(per_ip_connections_, conn->remote_network);
    }
}

void Server::wake_reactor() {
    const int fd = reactor_wake_fds_[1];
    if (fd < 0) {
        return;
    }
    const char byte = 0;
    // EAGAIN (pipe full) means a wake is already pending; any other failure
    // is a closed pipe during stop(), where the reactor is on its way out.
    (void)calls_.write(fd, &byte, 1);
}

// open-astro#314: refresh the hardware-RTC probe on a timer instead of on
// whichever request arrives next. The paths that read its answer -- the
// ITelescopeV4 connect initiator and the description endpoint -- have a 1 s
// budget, and the probe reads /sys/class/rtc/rtcN/since_epoch, which is an
// I2C transaction on a bus-attached RTC and can block for about that long
// when the bus is wedged.
//
// Its own thread, not the reactor's: the reactor must not block in anything
// but poll() (.github/instructions/alpaca-http-conformance.instructions.md),
// and a second spent in the probe there would delay the next request of every
// parked keep-alive connection, plus their idle deadlines -- the same stall
// moved to a worse place. The probe settles after one successful read, so on
// a host with an RTC this costs nothing within a minute of start; on a host
// without one each pass is an opendir.
//
// The interval comes from Config (HostClock::kRtcProbeRateLimit + 1 s by
// default, deliberately not the limiter itself: equal periods race, and a
// pass landing a few microseconds early is silently swallowed, which would
// make the effective period 60 s). It is settable for the same reason the keep-alive
// cap is -- a test cannot wait half a minute to see the thread do its job.
//
// open-astro#547: this same thread also ticks the client-silence motion
// watchdog now (see the declaration's comment in server.h for why it rides
// here rather than spawning a thread per device). The loop wakes every
// kTimerTick (1 s, the watchdog's cadence) and calls
// Router::run_motion_watchdogs() on every pass; the RTC probe keeps its own,
// longer period via a separate deadline checked on each tick and re-armed
// from the probe time, so consecutive probes stay a full interval apart.
void Server::rtc_probe_loop() {
    constexpr auto kTimerTick = std::chrono::seconds(1);
    const auto rtc_interval = std::chrono::seconds(config_.rtc_probe_interval_seconds());
    auto next_rtc = std::chrono::steady_clock::now() + rtc_interval;
    while (true) {
        {
            std::unique_lock<std::mutex> lock(rtc_probe_mutex_);
            rtc_probe_cv_.wait_for(lock, kTimerTick, [this] { return rtc_probe_stop_; });
            if (rtc_probe_stop_) {
                return;
            }
        }
        const auto now = std::chrono::steady_clock::now();
        // open-astro#2419: every tick, before the watchdog and whatever its
        // interval (<= 0 disables only the watchdog).
        router_.check_host_clock(std::chrono::system_clock::now(), now);
        router_.run_motion_watchdogs(now);
        if (now >= next_rtc) {
            router_.refresh_rtc_probe();
            // From now, not from the old deadline: each 1 s tick overshoots
            // slightly, so `next_rtc += rtc_interval` lets the probe phase
            // drift and, once per wrap, lands two probes only 30 ticks (just
            // over 30 s) apart -- most of the +1 s margin over
            // HostClock::kRtcProbeRateLimit gone.
            next_rtc = now + rtc_interval;
        }
    }
}

// Whether a worker can answer `conn` without waiting for the peer.
bool Server::is_servable(const Connection& conn) {
    return conn.request.state() == RequestCollector::State::Complete ||
           conn.request.state() == RequestCollector::State::Refused;
}

// Starts the clock of the phase a request in progress is in. An idle
// connection keeps the deadline it has.
void Server::arm_request_deadline(Connection& conn) const {
    if (conn.request.state() == RequestCollector::State::Headers) {
        conn.deadline = calls_.now() + (header_deadline_.count() > 0 ? header_deadline_
                                                                     : std::chrono::seconds(kHeaderDeadlineSeconds));
    } else if (conn.request.state() == RequestCollector::State::Body) {
        conn.deadline =
            calls_.now() + (body_deadline_.count() > 0 ? body_deadline_ : std::chrono::seconds(kBodyDeadlineSeconds));
    }
}

// Counts what the request of `conn` holds past its free allowance. False when
// that takes the total over the limit.
bool Server::charge_collected(Connection& conn) {
    const std::size_t held = conn.request.held_bytes();
    const std::size_t charge = held > kFreeCollectedBytes ? held - kFreeCollectedBytes : 0;
    collected_bytes_.fetch_sub(conn.charged, std::memory_order_relaxed);
    conn.charged = charge;
    const std::size_t total = collected_bytes_.fetch_add(charge, std::memory_order_relaxed) + charge;
    return charge == 0 || total <= (collected_limit_ > 0 ? collected_limit_ : kMaxCollectedBytes);
}

// Take in what has arrived on `conn`, with one recv that does not wait.
Server::Collected Server::collect_request(Connection& conn) {
    char buffer[8192];
    const int received = calls_.recv(conn.fd, buffer, static_cast<int>(sizeof(buffer)));
    if (received <= 0) {
        const int err = util::socket_get_last_error();
        const bool nothing_yet = received < 0 && (util::socket_interrupted(err) || util::socket_would_block(err));
        return nothing_yet ? Collected::Nothing : Collected::PeerGone;
    }
    const RequestCollector::State before = conn.request.state();
    const RequestCollector::State after =
        conn.request.append(std::string_view(buffer, static_cast<std::size_t>(received)));
    if (after != before) {
        arm_request_deadline(conn);
    }
    if (!charge_collected(conn)) {
        conn.request.refuse(503, "Service Unavailable", "Too many large requests are arriving; send it again");
        charge_collected(conn);
    }
    return is_servable(conn) ? Collected::Ready : Collected::Some;
}

// Ends the wait for a request at its deadline. The worker that picks the
// connection up answers and closes it, or only closes it when no request had
// begun.
void Server::expire_request(Connection& conn) {
    if (conn.request.state() == RequestCollector::State::Headers) {
        conn.request.refuse(408, "Request Timeout", "Request headers took too long to arrive");
    } else if (conn.request.state() == RequestCollector::State::Body) {
        conn.request.refuse(408, "Request Timeout", "Request body took too long to arrive");
    } else {
        conn.close_only = true;
    }
    charge_collected(conn);
}

// The reactor: parks connections on a poll set, collects the request that
// arrives on each, and hands a connection to the worker pool once its request
// is there in full. One thread, no routing, no blocking calls except poll(). A
// connection is here exactly when no worker holds it, which is what makes
// thread_pool_size mean concurrent requests rather than concurrent
// connections: a hundred clients that are idle, or slow to send, cost a hundred
// pollfds, the bytes they sent and nothing else.
void Server::reactor_loop() {
    std::vector<ConnectionPtr> idle;
    std::vector<struct pollfd> pfds;
    const int wake_fd = reactor_wake_fds_[0];
    while (true) {
        // Take in what workers and the accept loop parked since last time,
        // and find out whether stop() has begun (after draining, so nothing
        // handed over in the meantime is lost).
        bool accepting = true;
        {
            std::lock_guard<std::mutex> lock(reactor_mutex_);
            for (auto& conn : reactor_incoming_) {
                idle.push_back(std::move(conn));
            }
            reactor_incoming_.clear();
            accepting = reactor_accepting_;
        }
        if (!accepting) {
            break;
        }

        // Poll every idle connection plus the wake pipe, sleeping no longer
        // than the nearest deadline (capped, so a clock oddity cannot park
        // the reactor for long).
        pfds.clear();
        pfds.push_back({wake_fd, POLLIN, 0});
        const auto now = calls_.now();
        int timeout_ms = 1000;
        for (const auto& conn : idle) {
            pfds.push_back({conn->fd, POLLIN, 0});
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(conn->deadline - now).count();
            timeout_ms = static_cast<int>(std::min<long long>(timeout_ms, std::max<long long>(remaining, 0)));
        }

        const int ready = calls_.poll(pfds.data(), pfds.size(), timeout_ms);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            util::log_error("Reactor poll error: " + util::socket_error_message(errno));
            // Do not spin on a persistent error; the connections still get
            // their deadlines applied below.
            calls_.sleep_for(std::chrono::milliseconds(50));
        }
        if (pfds[0].revents != 0) {
            char drain[64];
            while (::read(wake_fd, drain, sizeof(drain)) > 0) {
            }
        }

        // Readable, hung up or errored: collect, and recv tells which. A
        // complete or refused request goes to the pool. So does a connection
        // past its deadline: refused with a 408 when a request had begun,
        // marked close-only when it was idle. The rest stay parked.
        std::vector<ConnectionPtr> still_idle;
        still_idle.reserve(idle.size());
        for (std::size_t i = 0; i < idle.size(); ++i) {
            ConnectionPtr& conn = idle[i];
            const short revents = ready > 0 ? pfds[i + 1].revents : short{0};
            const Collected collected =
                (revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)) != 0 ? collect_request(*conn) : Collected::Nothing;
            if (collected == Collected::PeerGone) {
                // Its receive queue is empty, so a plain close sends no RST
                // and does not wait.
                close_connection(std::move(conn), false);
            } else if (collected == Collected::Ready) {
                enqueue_ready(std::move(conn));
            } else if (calls_.now() >= conn->deadline) {
                expire_request(*conn);
                enqueue_ready(std::move(conn));
            } else {
                still_idle.push_back(std::move(conn));
            }
        }
        idle.swap(still_idle);
    }

    // stop(). One last look, without waiting: a request that is already here
    // in full goes to the workers, which are still draining their queue and
    // will answer it with Connection: close (serve_one_request sees
    // running_ false). One that is still arriving is closed with the idle
    // connections.
#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
    {
        // Lets a test land a request after the reactor's last poll and
        // before this look, a window only a race reached before.
        std::vector<int> idle_fds;
        idle_fds.reserve(idle.size());
        for (const auto& conn : idle) {
            idle_fds.push_back(conn->fd);
        }
        detail::run_reactor_last_look_hook(idle_fds);
    }
#endif
    pfds.clear();
    for (const auto& conn : idle) {
        pfds.push_back({conn->fd, POLLIN, 0});
    }
    std::vector<ConnectionPtr> quiet;
    quiet.reserve(idle.size());
    const int last_ready = idle.empty() ? 0 : calls_.poll(pfds.data(), pfds.size(), 0);
    for (std::size_t i = 0; i < idle.size(); ++i) {
        ConnectionPtr& conn = idle[i];
        Collected collected = Collected::Nothing;
        if (last_ready > 0 && (pfds[i].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)) != 0) {
            // Ends: the size limits refuse a request that goes on.
            do {
                collected = collect_request(*conn);
            } while (collected == Collected::Some);
        }
        if (collected == Collected::Ready) {
            enqueue_ready(std::move(conn));
        } else {
            quiet.push_back(std::move(conn));
        }
    }

    // The rest were silent at that poll, but a request could land in the
    // microseconds between it and a close(), and close() with unread bytes
    // is an RST that makes the peer discard what it has not read. So close
    // them the way socket_close_graceful does, in parallel rather than one
    // 400 ms drain at a time: send FIN to all of them at once, give every
    // peer one shared window to react (a well-behaved client closes on FIN
    // and sends nothing after it), then drain without blocking and close.
    // This is what keeps stop() at ~100 ms no matter how many clients were
    // parked, instead of a per-connection wait through the exiting workers.
    for (const auto& conn : quiet) {
        ::shutdown(conn->fd, SHUT_WR);
    }
    if (!quiet.empty()) {
        pfds.clear();
        for (const auto& conn : quiet) {
            pfds.push_back({conn->fd, POLLIN, 0});
        }
        calls_.poll(pfds.data(), pfds.size(), 100);
    }
    for (auto& conn : quiet) {
        char sink[2048];
        for (int i = 0; i < 4; ++i) {
            if (::recv(conn->fd, sink, sizeof(sink), MSG_DONTWAIT) <= 0) {
                break;
            }
        }
        close_connection(std::move(conn), false);
    }
}

void Server::handle_shutdown_request() {
    bool expected = false;
    if (!shutdown_requested_.compare_exchange_strong(expected, true)) {
        util::log_info("Shutdown request already in progress, ignoring duplicate request");
        return;
    }

    util::log_info("Shutdown requested via management endpoint");

    std::function<void()> callback_copy;
    {
        std::lock_guard<std::mutex> lock(shutdown_mutex_);
        callback_copy = shutdown_callback_;
    }

    if (callback_copy) {
        try {
            callback_copy();
        } catch (const std::exception& e) {
            util::log_error("Shutdown callback threw exception: " + std::string(e.what()));
        } catch (...) {
            util::log_error("Shutdown callback threw unknown exception");
        }
        // The embedder asked to be told, so the embedder owns the stop: the
        // example server's loop calls server.stop() once and that call returns
        // only after every server thread is joined. A second stop() from here
        // raced it (the concurrent-stop case in test_server_socket.cpp) and
        // dropped is_running() before the embedder had acted (#713).
        return;
    }

    stop();  // no callback installed: the handler is the only thing that can stop the server
}

void Server::handle_restart_request() {
    bool expected = false;
    if (!restart_requested_.compare_exchange_strong(expected, true)) {
        util::log_info("Restart request already in progress, ignoring duplicate request");
        return;
    }

    util::log_info("Restart requested via management endpoint");

    std::function<void()> callback_copy;
    {
        std::lock_guard<std::mutex> lock(restart_mutex_);
        callback_copy = restart_callback_;
    }

    if (callback_copy) {
        try {
            callback_copy();
        } catch (const std::exception& e) {
            util::log_error("Restart callback threw exception: " + std::string(e.what()));
        } catch (...) {
            util::log_error("Restart callback threw unknown exception");
        }
    }

    util::log_info("Restarting HTTP server");
    // Made odd BEFORE stop() clears running_, even again only after
    // start_async() has returned: is_running() never reads false across the
    // join window. If run_server() then fails to bind, it clears running_
    // itself and is_running() drops for real -- the embedder exits 1 and
    // systemd respawns.
    ++restart_epoch_;
    // A throw from stop() or start_async() still makes the epoch even and then
    // clears restart_requested_, in that order (restart_in_progress_for_test()
    // relies on restart_requested_ being the last write); the exception propagates.
    struct RestartEnd {
        Server& server;
        ~RestartEnd() {
            ++server.restart_epoch_;
            server.restart_requested_ = false;
        }
    } restart_end{*this};
    stop();
    start_async();
}

} // namespace alpacahttp
