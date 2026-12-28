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

#include <alpacacore/util/logging.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

namespace alpacacore {

/**
 * Async connection-thread lifecycle, extracted once (issue #100).
 *
 * This is the battle-tested protocol from the ToupTek camera driver (the
 * PR #99 review marathon): every rule below exists because its absence was a
 * shipped race. Drivers inherit this as a mixin next to their device base:
 *
 *     class FooDriver : public CameraDriver, protected AsyncConnectable { ... };
 *
 * The driver's existing `set_connected(bool)` / `get_connected()` overrides
 * satisfy this class's pure virtuals — no extra methods to write.
 *
 * What the base guarantees:
 * - `connect()`/`disconnect()` forward to start_connection_task(), which NEVER
 *   spawns a thread after shutdown began (a connect racing the destructor
 *   would otherwise leave an unjoined thread -> std::terminate).
 * - A disconnect racing an in-flight connect is NEVER dropped: it is recorded
 *   (pending_disconnect_) and run by the task's tail, even when Connected
 *   already reads false (a link lost meanwhile, #1289). A connect that finds
 *   it at entry stays down (newer request wins), and the tail still runs it:
 *   over a lost link the driver holds the loss reason, and maybe a handle,
 *   that only set_connected(false) drops (#4020).
 * - A connect racing an in-flight DISCONNECT is likewise never dropped: it is
 *   recorded (pending_connect_) and run by the disconnect task's tail, with
 *   Connecting staying true across the whole teardown+reconnect. This mirror
 *   was originally omitted ("the client observes Connected stays false and
 *   simply retries") — but a client that issues Connected=false, receives the
 *   success reply, then calls Connect() is following the Alpaca spec to the
 *   letter, and ConformU 4.4 does exactly that: the dropped connect fails its
 *   ConnectToDevice phase ("connected without error but Connected Get
 *   returned False"). Newer request wins in both directions: a disconnect
 *   during the disconnect task, asynchronous or on the client's own thread,
 *   cancels the queued connect.
 *   When both flags are somehow pending, disconnect wins (hardware left
 *   energized unattended is a safety problem; a missed connect is visible).
 * - conn_task_ only transitions to Idle inside the task's tail UNDER
 *   connection_mutex_ — the same lock every start_connection_task holds — so
 *   a recorder can never misjudge the in-flight state (the double-read race).
 *   When the tail has a deferred disconnect to run, it publishes
 *   kConnDisconnect (NOT Idle) before running it, and Idle only after it
 *   completes: Connecting stays true for the whole teardown, so a client can
 *   never observe Connecting==false && Connected==true mid-teardown. The
 *   non-kConnConnect publish still keeps the deferred set_connected(false)
 *   from being mistaken for another racing disconnect by the sync gate
 *   (self-block: device stays Connected, stale flag no-ops the next connect),
 *   and a recorder that loses the pending lock to the tail's consume observes
 *   the new state (published under pending_mutex_ before the lock released)
 *   and falls through to disconnecting synchronously itself — idempotent
 *   alongside the deferred teardown, so the racing disconnect is never lost.
 *   COST: the deferred disconnect runs while connection_mutex_ is held, so a
 *   concurrent connect()/disconnect() blocks for the full hardware teardown.
 *   Deliberate — correctness over latency; it only bites on the rare
 *   disconnect-races-connect path, but drivers with slow disconnects
 *   (long serial timeouts, USB re-enumeration) should know it's there.
 * - stop_connection_thread() joins OUTSIDE connection_mutex_ (the tail takes
 *   it; joining under it deadlocks with a finishing task).
 *
 * Driver obligations (each is one line, but they are contractual):
 * 1. DESTRUCTOR, first thing:  `shutdown_connection();`
 *    (sets shutting_down_ under the lock, then join — before any member the
 *    connection thread touches is destroyed).
 * 2. `connect()` / `disconnect()` forward to `start_connection_task(true/false)`
 *    and 3. `get_connecting()` returns `connection_task_active()`: write both as
 *    ALPACA_ASYNC_CONNECT_FORWARDERS() in a public section (issue #1757), never
 *    by hand, so a driver cannot drop one of the three.
 * 4. The SYNC set_connected(false) body, after taking the driver state mutex,
 *    where it reads `connected_`:
 *        if (record_disconnect_if_connect_in_flight(connected_.load())) return;
 * 5. The set_connected(true) body, same position:
 *        if (consume_pending_disconnect(connected_.load())) return;
 *    A driver whose link can be lost passes its link-aware value here (false
 *    over a lost link) and the raw flag in rule 4. The return is enough over a
 *    lost link too: the task's tail then runs set_connected(false).
 *    (newer disconnect wins; honored only when this is a REAL connect —
 *    a no-op connect on an already-connected device goes on to its
 *    idempotency return, and the tail runs the recorded disconnect)
 * Rules 4/5 keep the driver's own `connected_` reads under the driver's own
 * mutex; the base's pending flag has a dedicated leaf mutex (lock order:
 * driver mutex -> pending flag mutex; never the reverse).
 */
class AsyncConnectable {
public:
    /// True while a connect or disconnect task is in flight (get_connecting()).
    bool connection_task_active() const { return conn_task_.load() != kConnIdle; }

protected:
    /// The reason the most recent connect attempt failed, or "" when the last
    /// attempt succeeded, none has been made, or a new attempt has cleared it
    /// (issue #358).
    ///
    /// run_connection_task() runs as a std::thread entry point, where an
    /// escaping exception calls std::terminate, so the catch blocks there are
    /// deliberate and must stay. What they used to do was record only *that*
    /// the connect failed, never *why* -- the driver's explanation went to the
    /// log and stopped, and the client was told "Connection failed" and
    /// nothing else. Every driver deriving from this base lost its
    /// connect-failure reason the same way, so every "why won't it connect"
    /// question started with asking the operator for the log.
    ///
    /// Published under its own leaf mutex rather than connection_mutex_: the
    /// task tail holds that one across deferred set_connected() calls, and a
    /// client polling for the reason must not be parked behind a handshake.
    ///
    /// PROTECTED on purpose. The router reads this through the
    /// AlpacaDriver::get_last_connect_error() virtual, which a driver supplies
    /// with ALPACA_EXPOSE_CONNECT_ERROR() below -- never by dynamic_cast to
    /// this base, which every driver mixes in as `protected` and a cross-cast
    /// only traverses PUBLIC base paths.
    std::string last_connect_error() const {
        std::lock_guard<std::mutex> lock(connect_error_mutex_);
        return last_connect_error_;
    }

    /// The failure GET Connecting raises, or "" (issue #776). Set when a
    /// connect fails, but only when that connect is still the newest request:
    /// a client that has since asked for a Disconnect must not have the older
    /// connect's error raised at it. Reset by every Connect/Disconnect that
    /// start_connection_task() accepts, unlike last_connect_error(), which
    /// the management API keeps across a Disconnect.
    ///
    /// Raised for kConnectingErrorHold after the failure, then no more (#3619): the client that sent the Connect
    /// polls Connecting within that time, and a client that comes later (ConformU reads Connecting before it
    /// connects) is not handed an earlier attempt's failure and turned away without ever connecting.
    std::string connecting_error() const {
        std::lock_guard<std::mutex> lock(connect_error_mutex_);
        if (connecting_error_.empty()) return {};
        const auto now = connecting_error_now_ ? connecting_error_now_() : std::chrono::steady_clock::now();
        if (now - connecting_error_at_ >= kConnectingErrorHold) return {};
        return connecting_error_;
    }

    /// How long GET Connecting raises a failed connect's error (#3619).
    static constexpr std::chrono::seconds kConnectingErrorHold{30};

    /// Test hook: the clock connecting_error() ages the stored failure by. It is called with
    /// connect_error_mutex_ held, so it must not take a driver lock.
    void set_connecting_error_clock_for_testing(std::function<std::chrono::steady_clock::time_point()> now) {
        std::lock_guard<std::mutex> lock(connect_error_mutex_);
        connecting_error_now_ = std::move(now);
    }

    explicit AsyncConnectable(std::string log_tag) : log_tag_(std::move(log_tag)) {}

    // Destructor intentionally does NOT stop the thread: by the time this
    // base subobject is destroyed the derived driver (whose set_connected the
    // thread calls) is already gone. The DERIVED destructor must call
    // shutdown_connection() first — see the class comment.
    virtual ~AsyncConnectable() = default;

    // Satisfied by the driver's existing AlpacaDriver overrides.
    virtual void set_connected(bool connected) = 0;
    virtual bool get_connected() const = 0;

    /// Spawn (or record intent against) an async connect/disconnect.
    void start_connection_task(bool connect) {
        std::lock_guard<std::mutex> lock(connection_mutex_);
        if (shutting_down_) {
            return;  // Destruction in progress; never spawn a new thread.
        }
        const auto inflight = conn_task_.load();
        if (inflight != kConnIdle) {
            // A request racing an in-flight task must reconcile against BOTH
            // the in-flight direction and any already-queued flag, or a third
            // alternating request is silently dropped (review finding on the
            // pending_connect_ mirror): disconnect running, connect queued,
            // second disconnect arrives -> the queued connect must be
            // cancelled, else the tail reconnects against the caller's
            // newest instruction. Rules:
            // - A disconnect always cancels a queued connect. It queues
            //   itself only against an in-flight CONNECT; a running
            //   disconnect already ends in the requested state.
            // - A connect queues itself against an in-flight disconnect,
            //   but never cancels a queued disconnect: a dropped disconnect
            //   leaves hardware energized unattended (invisible, unsafe),
            //   while a dropped connect is visible to the client
            //   (Connected stays false) and retryable — the class's
            //   deliberate asymmetry.
            // Holding connection_mutex_ here excludes the task tail (which
            // takes it for its whole consume/publish sequence), so a flag
            // recorded against a non-Idle state is guaranteed to be seen.
            std::lock_guard<std::mutex> pending_lock(pending_mutex_);
            if (!connect) {
                begin_request();
                pending_connect_ = false;
                if (inflight == kConnConnect) {
                    pending_disconnect_ = true;
                    connect_cancel_.store(true);
                    ALPACA_LOG_TRACE(log_tag_, "start_connection_task: disconnect recorded against in-flight connect");
                }
            } else if (inflight == kConnDisconnect && !pending_disconnect_) {
                begin_request();
                pending_connect_ = true;
                ALPACA_LOG_TRACE(log_tag_, "start_connection_task: connect recorded against in-flight disconnect");
            } else {
                ALPACA_LOG_TRACE(log_tag_, std::string("start_connection_task: dropped connect=") +
                                               (connect ? "true" : "false") +
                                               " while inflight=" + std::to_string(static_cast<int>(inflight)));
            }
            return;
        }
        ALPACA_LOG_TRACE(log_tag_,
                         std::string("start_connection_task: spawning connect=") + (connect ? "true" : "false"));
        if (connection_thread_.joinable()) {
            connection_thread_.join();  // finished task; reap before reuse
        }
        const std::uint64_t request = begin_request();
        if (connect) connect_cancel_.store(false);
        conn_task_.store(connect ? kConnConnect : kConnDisconnect);
        try {
            connection_thread_ = spawn_ ? spawn_([this, connect, request] { run_connection_task(connect, request); })
                                        : std::thread(&AsyncConnectable::run_connection_task, this, connect, request);
        } catch (...) {
            // std::thread ctor can throw (e.g. OS thread limit). Roll back the
            // in-flight publish or conn_task_ stays non-Idle forever and every
            // future connect/disconnect becomes a no-op.
            conn_task_.store(kConnIdle);
            throw;
        }
    }

    /// Join a finished/running task. Never call while holding a lock the
    /// task body takes.
    void stop_connection_thread() {
        std::thread thread_to_join;
        {
            std::lock_guard<std::mutex> lock(connection_mutex_);
            thread_to_join = std::move(connection_thread_);
        }
        if (thread_to_join.joinable()) {
            thread_to_join.join();
        }
    }

    /// Test seam (#2896): replaces the std::thread the connection task runs on, as AsyncOperation's
    /// set_spawn_for_testing() does. A spawn that throws stands in for an OS that refuses a thread. Set it before
    /// the first connect or disconnect.
    void set_connection_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        std::lock_guard<std::mutex> lock(connection_mutex_);
        spawn_ = std::move(spawn);
    }

    /// Destructor helper — MUST be the derived destructor's first act:
    /// blocks new task spawns, then joins the in-flight one.
    void shutdown_connection() {
        {
            std::lock_guard<std::mutex> lock(connection_mutex_);
            shutting_down_ = true;
        }
        stop_connection_thread();
    }

    /// Sync-disconnect gate (driver obligation 4). Call with the driver state
    /// mutex held, passing the current connected_ value read under it.
    /// Returns true if the disconnect was recorded against an in-flight
    /// connect and the caller should return without touching hardware.
    ///
    /// conn_task_ is re-read INSIDE pending_mutex_, which pairs with the task
    /// tail publishing Idle BEFORE its pending-consume (also under
    /// pending_mutex_): either this recorder wins the pending lock first and
    /// the tail is guaranteed to see the flag, or the tail already consumed —
    /// in which case Idle was published before it released the lock, this
    /// re-read observes Idle, and we return false so the caller performs the
    /// disconnect synchronously itself. No stale-flag window (the round-4
    /// TOCTOU: check-then-record without the lock let a finishing tail slip
    /// between, leaving a flag no task would ever honor).
    ///
    /// With a disconnect task in flight it cancels the connect queued behind
    /// that task, as start_connection_task(false) does: the client's newest
    /// request is this disconnect. The task's own call cancels nothing: a
    /// connect queued before the task got here is newer than the task.
    bool record_disconnect_if_connect_in_flight(bool connected_now) {
        std::lock_guard<std::mutex> pending_lock(pending_mutex_);
        if (conn_task_.load() != kConnConnect) {
            if (std::this_thread::get_id() != task_thread_) pending_connect_ = false;
            return false;
        }
        ALPACA_LOG_TRACE(log_tag_, std::string("record_disconnect_if_connect_in_flight: recording, connected_now=") +
                                       (connected_now ? "true" : "false"));
        // Record REGARDLESS of connected_now: with a connect task in flight,
        // even a sync disconnect that is about to run real hardware teardown
        // (connected_now = true -> return false, caller proceeds) must leave
        // the flag so the in-flight task cannot undo it — a NO-OP connect
        // task that finds the device freshly disconnected would otherwise
        // pass its consume gate empty-handed and RECONNECT at the idempotency
        // fall-through (round-6 finding). The task finds the flag at entry and
        // stays down; the tail then runs set_connected(false), a no-op on a
        // driver this caller has torn down.
        pending_disconnect_ = true;
        connect_cancel_.store(true);
        // Skip-hardware only when there is nothing to tear down.
        return !connected_now;
    }

    /// Unconditionally record a pending disconnect. For drivers with an extra
    /// sync-connect window the conn_task_ gate cannot see — e.g. a
    /// mutex-released homing poll inside a synchronous set_connected(true)
    /// (ToupTek AFW) — which must record the disconnect themselves and consume
    /// it when the window closes.
    void record_pending_disconnect() {
        std::lock_guard<std::mutex> pending_lock(pending_mutex_);
        pending_disconnect_ = true;
    }

    /// Connect-entry gate (driver obligation 5). Call with the driver state
    /// mutex held, passing the current connected_ value read under it.
    /// Returns true if a newer disconnect was pending AND this is a real
    /// connect (device currently disconnected) — the caller must return
    /// without connecting.
    ///
    /// With a connect task in flight the flag stays set, whichever thread
    /// asks, and the task's tail runs set_connected(false) (#4020): "currently
    /// disconnected" can be a lost link, whose reason and handle only that
    /// teardown drops. With no task in flight the flag is one a driver set
    /// with record_pending_disconnect(), and this call takes it.
    ///
    /// A NO-OP connect (device already connected — possible whenever a client
    /// calls Connect/Connected=true on a connected device) must NOT consume
    /// the flag: it performs no hardware transition, so eating the flag here
    /// silently loses the recorded disconnect (round-4 finding — the old
    /// iOptron spawn-skip masked this; the sync setter path never had a
    /// guard anywhere). Left un-consumed, the flag is honored by the task
    /// tail's deferred disconnect (async path) or by the next real
    /// transition, and the idempotency early-return keeps the no-op a no-op.
    bool consume_pending_disconnect(bool connected_now) {
        if (connected_now) {
            return false;
        }
        std::lock_guard<std::mutex> pending_lock(pending_mutex_);
        if (!pending_disconnect_) return false;
        if (conn_task_.load() != kConnConnect) pending_disconnect_ = false;
        ALPACA_LOG_TRACE(log_tag_, "consume_pending_disconnect: connect dropped");
        return true;
    }

    /// The cancel flag of the connect in flight (#2712): cleared when a connect task starts, set when a Disconnect is
    /// recorded against it (start_connection_task() or record_disconnect_if_connect_in_flight()), cleared again when
    /// the task ends. The driver hands it to its wrapper's connect, which passes it to util::connect_tcp(): the host
    /// name lookup and the TCP connect stop within 50 ms. A flag, not a callback or a virtual (decision 0013 rule 5);
    /// handshake reads keep their own timeouts.
    const std::atomic<bool>* connect_cancel() const { return &connect_cancel_; }

    /// "<device> connection cancelled by Disconnect" while connect_cancel() is set, else "". A connect whose wrapper
    /// failed throws this text when it is not empty, so the client reads one message for every mount.
    std::string connect_cancel_message(const std::string& device) const {
        return connect_cancel_.load() ? device + " connection cancelled by Disconnect" : std::string();
    }

private:
    void run_connection_task(bool connect, std::uint64_t request) {
        ALPACA_LOG_TRACE(log_tag_, std::string("run_connection_task: entry connect=") + (connect ? "true" : "false"));
        {
            std::lock_guard<std::mutex> pending_lock(pending_mutex_);
            task_thread_ = std::this_thread::get_id();
        }
        bool last_failed = false;
        // Cleared at the start of the attempt, not at the end of the previous
        // one: a client reading the reason has to see it belong to the attempt
        // it just made, and a successful connect must not leave the last
        // failure's text behind for the next one to report.
        clear_last_connect_error(connect);
        try {
            set_connected(connect);
        } catch (const std::exception& e) {
            last_failed = true;
            record_connect_error(connect, e.what(), request);
            ALPACA_LOG_ERROR(log_tag_, std::string("Connection task failed: ") + e.what());
        } catch (...) {
            last_failed = true;
            // A non-std exception escaping a std::thread entry point calls
            // std::terminate. Every driver throws std:: exceptions today, but
            // this base is now the single chokepoint for EVERY driver's
            // connect path — swallow-and-log rather than bet on that forever.
            record_connect_error(connect, "the driver threw a non-std exception", request);
            ALPACA_LOG_ERROR(log_tag_, "Connection task failed: non-std exception");
        }
        // Tail under connection_mutex_: see the class comment for why the
        // Idle publish and the deferred-transition handoff must both
        // happen under this lock, in this order. The loop drains chained
        // pending flags (a connect recorded against this disconnect task can
        // itself be raced by another sync disconnect, and so on): each
        // iteration consumes at most one flag, runs the deferred transition,
        // and re-checks. Connecting stays true for the whole chain — a client
        // can never observe Connecting==false with a transition still queued.
        std::lock_guard<std::mutex> conn_lock(connection_mutex_);
        bool last_was_connect = connect;
        while (true) {
            // Read connected-now BEFORE taking pending_mutex_: get_connected()
            // may take the driver state mutex, and the sync set_connected path
            // takes driver mutex -> pending_mutex_ (obligations 4/5) — calling
            // it under pending_mutex_ is an ABBA deadlock. No driver creates
            // that hazard today. The blocking telescopes
            // () list is empty on purpose: Celestron's, Sky-Watcher's,
            // OnStep's, Bisque's and iOptron's get_connected() are lock-free
            // (#1437, #1530, #1375, #910). The wrapper-backed switch drivers
            // () used to lock in get_connected() via the wrapper's is_open();
            // since open-astro#382 every wrapper publishes an atomic instead,
            // so that list is empty on purpose too, and the gate below keeps
            // both empty (a telescope get_connected() or a wrapper is_open()
            // that takes a lock again puts its driver back in). The read here is a
            // momentary snapshot whichever driver answers it -- nothing holds
            // a driver lock across the call, so the value cannot be pinned by
            // this thread -- and a stale value is benign: the deferred
            // transitions below are idempotent.
            //
            // SynScan is deliberately NOT in that list: its get_connected()
            // is a bare atomic load, made lock-free by the issue #130 fix
            // because a blocking read stalled polling clients for the whole
            // hand-controller handshake. Do not add it back (open-astro#315).
            // The ordering above is still required for the drivers that nest
            // the two locks, so this is a list of who makes it necessary, not
            // an inventory of every get_connected() that takes a mutex.
            //
            // Both lists above are GATED, not hand-maintained
            // (open-astro#381): scripts/check_docs_drift.py classifies every
            // get_connected() override under AlpacaCore/src/vendors by its
            // body and fails the build if a blocking driver is missing here,
            // if a lock-free one is still named here, or if one cannot be
            // classified at all. Edit the driver and this comment in the same
            // change; do not add a count, which is what drifted before.
            const bool connected_now = last_was_connect && get_connected();
            // Consume a pending flag and publish the next conn_task_ state in
            // the SAME pending_mutex_ critical section. Paired with the
            // sync-path recorder re-reading conn_task_ under pending_mutex_,
            // this closes the stale-flag TOCTOU: a recorder that wins
            // pending_mutex_ first is guaranteed this consume sees its flag;
            // a recorder that loses observes the published state (no longer
            // kConnConnect) and falls back to disconnecting synchronously
            // itself (idempotent alongside the deferred teardown below).
            // Publish the deferred direction — NOT Idle — before running it;
            // Idle is only ever published here once no flag remains.
            // Disconnect outranks connect when both are pending (hardware
            // left energized unattended is the unrecoverable case).
            bool need_disconnect = false;
            bool need_connect = false;
            {
                std::lock_guard<std::mutex> pending_lock(pending_mutex_);
                if (pending_disconnect_) {
                    pending_disconnect_ = false;
                    pending_connect_ = false;
                    // Run it even when Connected already reads false: a link
                    // lost during the connect reads false too, and only the
                    // driver's set_connected(false) resets that session
                    // (#1289). Every driver's disconnect is idempotent: a
                    // Disconnect on a disconnected device already reaches it
                    // through the Idle spawn above.
                    need_disconnect = true;
                } else if (pending_connect_) {
                    pending_connect_ = false;
                    // A queued connect must NOT run right after a FAILED
                    // disconnect: the teardown threw partway, so the hardware
                    // state is unknown and connected_now (forced false by the
                    // last_was_connect short-circuit) can't be trusted.
                    // Drop it — a dropped connect is visible to the client
                    // (Connected stays false) and retryable, the class's
                    // usual asymmetry (issue #136).
                    need_connect = !connected_now && !(last_failed && !last_was_connect);
                }
                // The connect this flag was for has ended; a deferred connect starts with it clear.
                connect_cancel_.store(false);
                conn_task_.store(need_disconnect ? kConnDisconnect : need_connect ? kConnConnect : kConnIdle);
                // A later thread may get this thread's id.
                if (!need_disconnect && !need_connect) task_thread_ = {};
            }
            ALPACA_LOG_TRACE(log_tag_, std::string("run_connection_task: tail connected_now=") +
                                           (connected_now ? "true" : "false") +
                                           " need_disconnect=" + (need_disconnect ? "true" : "false") +
                                           " need_connect=" + (need_connect ? "true" : "false"));
            if (!need_disconnect && !need_connect) {
                return;
            }
            last_failed = false;
            clear_last_connect_error(need_connect);
            // The deferred transition answers the newest request: every
            // start_connection_task() waits on connection_mutex_, held here.
            request = current_request();
            try {
                set_connected(need_connect);
            } catch (const std::exception& e) {
                last_failed = true;
                record_connect_error(need_connect, e.what(), request);
                ALPACA_LOG_ERROR(log_tag_, std::string("Deferred ") + (need_connect ? "connect" : "disconnect") +
                                               " failed: " + e.what());
            } catch (...) {
                last_failed = true;
                record_connect_error(need_connect, "the driver threw a non-std exception", request);
                ALPACA_LOG_ERROR(log_tag_, std::string("Deferred ") + (need_connect ? "connect" : "disconnect") +
                                               " failed: non-std exception");
            }
            last_was_connect = need_connect;
        }
    }

    // Only a CONNECT attempt owns last_connect_error_. A disconnect failure is
    // reported on its own path and has no client waiting on a reason here;
    // letting it overwrite the string would replace the connect reason a
    // client is about to read with an unrelated teardown message.
    void record_connect_error(bool connect, const std::string& reason, std::uint64_t request) {
        if (!connect) {
            return;
        }
        std::lock_guard<std::mutex> lock(connect_error_mutex_);
        last_connect_error_ = reason;
        if (request == request_seq_) {
            connecting_error_ = reason;
            connecting_error_at_ = connecting_error_now_ ? connecting_error_now_() : std::chrono::steady_clock::now();
        }
    }

    // A Connect or Disconnect the client sent and this base accepted (spawned
    // or queued, not dropped): it supersedes any failure GET Connecting was
    // reporting (issue #776).
    std::uint64_t begin_request() {
        std::lock_guard<std::mutex> lock(connect_error_mutex_);
        connecting_error_.clear();
        return ++request_seq_;
    }

    std::uint64_t current_request() const {
        std::lock_guard<std::mutex> lock(connect_error_mutex_);
        return request_seq_;
    }

    void clear_last_connect_error(bool connect) {
        if (!connect) {
            return;
        }
        std::lock_guard<std::mutex> lock(connect_error_mutex_);
        last_connect_error_.clear();
    }

    enum ConnTaskState : std::uint8_t { kConnIdle = 0, kConnConnect = 1, kConnDisconnect = 2 };

    std::string log_tag_;
    std::atomic<ConnTaskState> conn_task_{kConnIdle};
    std::mutex connection_mutex_;  // guards shutting_down_, thread spawn, Idle publish
    std::mutex pending_mutex_;     // leaf lock for the pending flags and task_thread_
    bool pending_disconnect_ = false;
    bool pending_connect_ = false;  // under pending_mutex_, mirror of the above
    std::thread::id task_thread_;   // under pending_mutex_: the running task's thread, none while Idle
    std::atomic<bool> connect_cancel_{false};  // see connect_cancel()
    bool shutting_down_ = false;    // under connection_mutex_
    // Leaf lock, taken by nothing else and never held across a driver call.
    // mutable so the accessor can stay const.
    mutable std::mutex connect_error_mutex_;
    std::string last_connect_error_;                               // under connect_error_mutex_
    std::string connecting_error_;                                 // under connect_error_mutex_
    std::chrono::steady_clock::time_point connecting_error_at_{};  // under connect_error_mutex_: when it was set
    std::function<std::chrono::steady_clock::time_point()> connecting_error_now_;  // under connect_error_mutex_
    std::uint64_t request_seq_ = 0;                                                // under connect_error_mutex_
    std::thread connection_thread_;
    std::function<std::thread(std::function<void()>)> spawn_;  // test seam; guarded by connection_mutex_
};

}  // namespace alpacacore

/// The three public AsyncConnectable forwarders every driver owes (obligations 2
/// and 3 above): connect() and disconnect() start the connection task, and
/// get_connecting() reads it. Every driver that inherits AsyncConnectable uses
/// this once, in a public section, instead of writing them by hand (issue #1757);
/// a driver that dropped one used to compile and test green. Enforced by
/// scripts/check_connect_error_hook.py.
#define ALPACA_ASYNC_CONNECT_FORWARDERS()                        \
    void connect() override { start_connection_task(true); }     \
    void disconnect() override { start_connection_task(false); } \
    bool get_connecting() const override { return connection_task_active(); }

/// Forward AlpacaDriver::get_last_connect_error() to the AsyncConnectable
/// mixin. Every driver that inherits AsyncConnectable must use this once, in a
/// public section; a driver that omits it silently reports no reason and the
/// client is back to the bare "Connection failed" (issue #358). Enforced by
/// scripts/check_connect_error_hook.py.
#define ALPACA_EXPOSE_CONNECT_ERROR()                                                                      \
    std::string get_last_connect_error() const override { return AsyncConnectable::last_connect_error(); } \
    std::string get_connecting_error() const override { return AsyncConnectable::connecting_error(); }
