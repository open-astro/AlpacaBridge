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

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/filterwheel_slots.h>
#include <alpacacore/util/link_epoch.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/qhy/detail/qhy_enumeration.h>
#include <alpacacore/vendor/qhy/qhy_filterwheel_driver.h>
#include <alpacacore/vendor/qhy/qhy_sdk_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

namespace alpacacore::vendor::qhy {

// How long the wheel must keep reporting the same non-target slot before the
// move counts as ended there. Transit readings (observed 4,5,6,-1,0,1,2,3)
// change within a fraction of a second per slot, so a read that repeats for
// this long is a wheel at rest, not one passing by.
constexpr std::chrono::milliseconds kSettleTime{2000};
// Minimum identical reads inside that window, so one slow poll cannot settle.
constexpr int kSettleMinReads = 3;
// How long Position may keep reading -1 before it fails, from the order of a pending move (issue #2052) or, with no
// move pending, from the first -1 (issue #3922): a pulled cable can answer -1 on every status read. The bound is the
// larger of the floor and the slot count times the per-slot time, about twice the rig's measured move (roughly 1 s per
// slot on the 8-slot miniCam8M wheel).
constexpr std::chrono::seconds kMoveDeadlineFloor{15};
constexpr std::chrono::seconds kMoveTimePerSlot{2};
// How often a settled Position read asks whether the camera left USB (issue #3526). The check reads only sysfs, so
// it makes no SDK call on the shared handle and is safe while the paired camera exposes (rig, miniCam8M,
// 2026-12-21: a wheel at rest otherwise kept answering its last slot for minutes after a pull).
constexpr std::chrono::seconds kIdleUsbCheckInterval{1};
// How far apart the wheel status reads of a move are, and how long after the order the first one is. QHY's own ASCOM
// camera driver (24.12.27) polls the same call on a 500 ms timer that starts with the order, and its wheel driver
// answers -1 from memory in between. GetQHYCCDCFWStatus holds the SDK for about 100 ms and a USB pull inside that
// call crashes the server (issue #3878), so a read per client poll left a call in flight for half of a move or more
// with a fast client.
constexpr std::chrono::milliseconds kStatusReadInterval{500};

class QHYFilterWheelDriver : public FilterWheelDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    QHYFilterWheelDriver(int device_number, std::optional<std::string> camera_id, std::optional<int> camera_index,
                         QHYSDK& sdk, util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("QHY"),
          sdk_(sdk),
          clock_(clock),
          device_number_(device_number),
          camera_id_(std::move(camera_id)),
          camera_index_(camera_index),
          camera_model_(),
          cached_position_(),
          pending_target_(),
          connected_(false) {}

    ~QHYFilterWheelDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_.load()) {
            try {
                // Qualified: virtual dispatch is gone in a destructor anyway;
                // saying so explicitly keeps clang-analyzer's VirtualCall happy.
                QHYFilterWheelDriver::set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("QHY", "Error during CFW destruction: " + std::string(e.what()));
            }
        }
    }

    // ── AlpacaDriver ─────────────────────────────────────────────────────────

    int get_device_number() const override { return device_number_; }

    // Brand + model (decision 0024): the wheel is a QHY CFW whatever camera drives it; the camera is in
    // the Description.
    std::string get_name() const override { return "QHY CFW"; }

    DeviceType get_device_type() const override { return DeviceType::FilterWheel; }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_id_.has_value()) {
            return "QHY_CFW_" + camera_id_.value();
        }
        return "QHY_CFW_" + std::to_string(device_number_);
    }

    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!camera_model_.empty()) {
            return "QHY color filter wheel on " + camera_model_;
        }
        return "QHY integrated color filter wheel driver";
    }

    std::string get_driver_info() const override { return "AlpacaCore QHY Filter Wheel Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 3; }

    // Connected follows the link (decision 0009, issue #1985): a removal answer
    // from the wheel's own SDK call closes link_ at once. Lock-free.
    bool get_connected() const override { return connected_.load() && util::LostLinkLatch::is_open(link_.load()); }

    std::string get_link_fault() const override { return link_.reason(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }

    void set_release_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        release_op_.set_spawn_for_testing(std::move(spawn));
    }

    void set_connected(bool connected) override {
        // Whole transitions are serialised here, and no getter takes this lock
        // (decision 0016): the connect handshake below runs under it and the
        // I/O lock, never under mutex_.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down. The disconnect gate reads the
        // raw flag, so a lost wheel still runs its teardown; the connect gate reads
        // the link-aware value, so Connected=true over a lost link reconnects
        // (decision 0009 point 4, the CFW3 shape).
        // Qualified: the destructor reaches here, where virtual dispatch is gone anyway.
        const bool live = QHYFilterWheelDriver::get_connected();
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(live)) {
            return;
        }
        if (connected ? live : !connected_.load()) {
            return;
        }

        if (connected) {
            if (connected_.load()) {
                teardown();  // a lost link: closes its open only if the loss has not released it yet
            }
            connect_locked();
            return;
        }
        teardown();
    }

    // ── FilterWheelDriver ────────────────────────────────────────────────────

    int get_position() const override {
        ensure_connected();
        // GetQHYCCDCFWStatus is a genuine ~100-130ms hardware round trip on
        // this SDK (measured on real miniCam8M hardware, consistent per call
        // -- ConformU flags it OUTSIDE the FAST 0.1s target). Only serve the
        // cache when NO move is outstanding (pending_target_ empty): while a
        // move is pending, this SDK call does not report a distinct "moving"
        // sentinel the way ToupTek's does -- it reports whatever slot the
        // wheel is physically passing (observed 4->3 move: 4,5,6,-1,0,1,2,3,
        // taking the short way round) -- so caching the first post-move
        // reading unconditionally (an earlier version of this code did
        // exactly that) freezes Position at the stale old slot forever and
        // the wheel never appears to arrive. No reading taken while
        // pending_target_ is set is therefore cached; a transit
        // reading that doesn't match the commanded target is masked to -1
        // (matches ToupTek AFW's Position semantics) rather than passed
        // through raw, so an Alpaca client polling mid-move sees a clean
        // "moving" signal instead of a real but unrelated slot number
        // flashing by (NINA in particular read a mid-rotation digit as the
        // arrived filter and surfaced a spurious mismatch error). Only once
        // a live read matches the commanded target, or the wheel rests on
        // another slot (below), do we consider it settled and start serving
        // it from cache. The reads go to the SDK at most once per
        // kStatusReadInterval (issue #3878), the first one interval after the
        // order; in between, cached_or_id() answers -1 from memory.
        std::string id;
        util::LostLinkLatch::Word word = 0;
        bool usb_check_due = false;
        if (const auto cached = cached_or_id(id, word, &usb_check_due)) {
            if (usb_check_due) {
                lose_if_left_usb(id, word);
            }
            return *cached;
        }
        // The live read runs under the I/O lock, not mutex_. set_connected(false)
        // clears state under mutex_ and then closes the shared handle under this
        // same lock, so a concurrent disconnect cannot close it mid-call (the
        // reason this read once held mutex_), and the getters stay free.
        std::lock_guard<std::mutex> io(io_mutex_);
        // Another reader may have settled the move while this one waited for the
        // lock, and a disconnect may have run: look again. The same step claims
        // this interval's status read, so a reader that waited here behind
        // another one answers -1 instead of sending a second read.
        if (const auto cached = cached_or_id(id, word, nullptr, /*claim_status_read=*/true)) {
            return *cached;
        }
        const int pos = [&] {
            try {
                return on_link(id, word, [&] { return sdk_.get_cfw_position(id); });
            } catch (...) {
                // A failed read answered nothing: the next Position reads again and raises too, instead of a clean -1
                // for the rest of the interval (decision 0009 rule 1).
                std::lock_guard<std::mutex> lock(mutex_);
                next_status_read_ = {};
                throw;
            }
        }();
        // The wrapper answers -1 for a failed status read as well as a moving wheel, so a bare pull reads as a wheel
        // that never arrives. Past the deadline the SDK's camera list is asked before this is called a failure. A wheel
        // with no move pending (it still moved at the Connect, or its last order failed) gets its deadline here, at
        // the first -1 (#3922).
        bool overdue = false;
        if (pos < 0) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                const auto now = clock_.now();
                if (!position_deadline_.has_value()) {
                    position_deadline_ = now + move_time_limit_locked();
                }
                overdue = now >= *position_deadline_;
            }
            if (overdue) {
                (void)lose_if_unlisted(id, word);
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        // A disconnect between the check above and here cleared the state; do
        // not write a reading back into it. A reconnect cannot have run: it
        // needs the I/O lock this read holds.
        if (!get_connected()) {
            throw_not_connected();
        }
        // A digit is a wheel in transit or at rest, which the rules below end. Only
        // -1 can repeat forever: it is also what a failed status read answers, so
        // a wheel still reading it at the deadline has failed. The error stays
        // until the next move, a reconnect or a Disconnect (the failed-async
        // rule); Connected stays true (decision 0009, no latch).
        if (overdue) {
            move_failure_ = pending_target_.has_value()
                                ? "Filter wheel move to slot " + std::to_string(pending_target_.value()) +
                                      " did not finish: the wheel stopped reporting a position (check its USB cable)"
                                : "The filter wheel does not report a position (check its USB cable)";
            ALPACA_LOG_WARN("QHY", move_failure_);
            pending_target_.reset();
            rest_candidate_.reset();
            throw AlpacaException(move_failure_, AlpacaError::DriverException);
        }
        if (pending_target_.has_value()) {
            if (pos == pending_target_.value()) {
                cached_position_ = pos;
                pending_target_.reset();
                rest_candidate_.reset();
                return pos;
            }
            // Not the target. A repeating reading held for kSettleTime is the
            // wheel at rest on another slot (stalled or stopped short): end
            // the pending state and report where it is, instead of -1 forever.
            const auto now = clock_.now();
            if (!rest_candidate_.has_value() || rest_candidate_.value() != pos) {
                rest_candidate_ = pos;
                rest_since_ = now;
                rest_reads_ = 1;
            } else {
                ++rest_reads_;
            }
            if (pos >= 0 && rest_reads_ >= kSettleMinReads && now - rest_since_ >= kSettleTime) {
                ALPACA_LOG_WARN("QHY", "CFW settled on slot " + std::to_string(pos) + " instead of target " +
                                           std::to_string(pending_target_.value()));
                cached_position_ = pos;
                pending_target_.reset();
                rest_candidate_.reset();
                return pos;
            }
            return -1;
        }
        if (pos >= 0) {
            cached_position_ = pos;
        }
        return pos;
    }

    void set_position(int position) override {
        // Range validation precedes the connection check (ASCOM precedence,
        // per driver-lifecycle.instructions.md): a negative position is unconditionally invalid, so
        // it is InvalidValue even while disconnected. The upper bound depends
        // on the slot count (unknown until connect), so it is checked below.
        if (position < 0) {
            throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
        }
        ensure_connected();
        validate_position(position);
        // Serialise the move against live reads and the close (I/O lock), then
        // validate again under both locks: a disconnect and a reconnect to a
        // wheel with fewer slots can run between the early check above and here.
        std::lock_guard<std::mutex> io(io_mutex_);
        std::string id;
        util::LostLinkLatch::Word word = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            validate_position_locked(position);  // NotConnected without a camera id
            id = *camera_id_;
            word = link_.load();
            // Set BEFORE issuing the move (not after): if move_cfw throws mid-
            // call the catch below clears it again. Assumption: a failing
            // SendOrder2QHYCCDCFW means the order never reached the wheel, so
            // Position goes back to live reads. If the wheel did start moving,
            // the first live read of 0 or more is cached and Position can sit on
            // a transit slot until the next move; that trade-off is accepted
            // over reporting -1 forever for a target no read can match.
            cached_position_.reset();
            pending_target_ = position;
            // No status read before the order is accepted: Position answers -1 from memory meanwhile, and does not
            // wait behind an order that waits out a frame download on the shared handle (decision 0016 rule 1).
            next_status_read_ = util::TaskClock::clock::time_point::max();
            rest_candidate_.reset();
            move_failure_.clear();
        }
        try {
            on_link(id, word, [&] { sdk_.move_cfw(id, position); });
        } catch (const std::exception& e) {
            // The move failed, so no pending target exists: Position goes back
            // to live reads instead of -1 until a slot that can never match.
            {
                std::lock_guard<std::mutex> lock(mutex_);
                pending_target_.reset();
                position_deadline_.reset();
                next_status_read_ = {};
            }
            // A bare pull answers the generic error, not a removal code: ask the SDK's camera list (issue #3254).
            if (!util::is_link_loss(e)) {
                if (const std::string lost = lose_if_unlisted(id, word); !lost.empty()) {
                    throw AlpacaException(lost, AlpacaError::NotConnected);
                }
            }
            throw;
        }
        // Timed from the order's acceptance: move_cfw can wait behind a frame
        // download on the shared handle, and no read can run until this I/O lock
        // is released.
        std::lock_guard<std::mutex> lock(mutex_);
        const auto accepted = clock_.now();
        position_deadline_ = accepted + move_time_limit_locked();
        next_status_read_ = accepted + kStatusReadInterval;
    }

    std::vector<int> get_focus_offsets() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return slots_.offsets();
    }

    void set_focus_offsets(const std::vector<int>& offsets) override {
        std::lock_guard<std::mutex> lock(mutex_);
        slots_.set_offsets(offsets);
    }

    std::vector<std::string> get_names() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return slots_.names();
    }

    void set_names(const std::vector<std::string>& names) override {
        std::lock_guard<std::mutex> lock(mutex_);
        slots_.set_names(names);
    }

private:
    // Caller holds mutex_.
    std::chrono::seconds move_time_limit_locked() const {
        return std::max(kMoveDeadlineFloor, kMoveTimePerSlot * slots_.slot_count().value_or(0));
    }

    void ensure_connected() const {
        if (!get_connected()) {
            throw_not_connected();
        }
    }

    [[noreturn]] void throw_not_connected() const { link_.throw_not_connected("Filter wheel not connected"); }

    // Under mutex_: the connection check, the id and link word, then the settled-position cache, else nullopt for a
    // live read. Throws NotConnected (also for a disconnect or a loss since the caller's ensure_connected()). With
    // @p usb_check_due, a cached answer also says whether the idle USB check is due (#3526), in the same lock. A wheel
    // that is not settled answers -1 until the next status read is due (#3878); with @p claim_status_read, a nullopt
    // answer takes that read and starts the next interval, so the caller must then make it.
    std::optional<int> cached_or_id(std::string& id, util::LostLinkLatch::Word& word, bool* usb_check_due = nullptr,
                                    bool claim_status_read = false) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!get_connected() || !camera_id_.has_value()) {
            throw_not_connected();
        }
        if (!move_failure_.empty()) {
            throw AlpacaException(move_failure_, AlpacaError::DriverException);
        }
        id = camera_id_.value();
        word = link_.load();
        if (cached_position_.has_value() && !pending_target_.has_value()) {
            if (usb_check_due != nullptr) {
                const auto now = clock_.now();
                *usb_check_due = now >= next_usb_check_;
                if (*usb_check_due) {
                    next_usb_check_ = now + kIdleUsbCheckInterval;
                }
            }
            return cached_position_;
        }
        const auto now = clock_.now();
        if (now < next_status_read_) {
            return -1;
        }
        if (claim_status_read) {
            next_status_read_ = now + kStatusReadInterval;
        }
        return std::nullopt;
    }

    // Runs one device call on the shared handle. Caller holds io_mutex_, not
    // mutex_. Only the wrapper's NotConnected (a removal code, or the handle gone
    // from the map) is loss evidence (decision 0009 point 2(a)); the driver's own
    // NotConnected never reaches here. A word from before a transition cannot
    // close the newer link (LostLinkLatch), and a loss is applied once.
    template <typename Fn>
    auto on_link(const std::string& id, util::LostLinkLatch::Word word, Fn&& fn) const -> decltype(fn()) {
        try {
            return fn();
        } catch (const std::exception& e) {
            // Decision 0009 rules 3 and 5: the reason and the task-clock stamp are latched with the loss, in one step.
            if (util::is_link_loss(e) && link_.mark_lost(word, e.what(), clock_.now())) {
                lose_link(id, e.what());
            }
            throw;
        }
    }

    // True unless the SDK's camera list is readable and no longer holds @p id: a scan that failed is no evidence.
    bool camera_listed(const std::string& id) const {
        try {
            return sdk_.is_camera_listed(id);
        } catch (const std::exception&) {
            return true;
        }
    }

    // Decision 0009 point 2: a camera the SDK no longer lists has left the bus, and so has one listed again after a
    // pull and a replug no call saw (#3688: the wrapper finds its USB device renumbered). Latches the loss like a
    // removal code and returns its reason, or "" when the camera is still the one opened. Caller holds io_mutex_,
    // not mutex_.
    std::string lose_if_unlisted(const std::string& id, util::LostLinkLatch::Word word) const {
        std::string reason;
        if (!camera_listed(id)) {
            reason = detail::unlisted_reason(id);
        } else {
            try {
                if (sdk_.camera_replugged(id)) {
                    reason = detail::replugged_reason(id);
                }
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): a check that failed is no evidence
            }
        }
        if (reason.empty()) {
            return {};
        }
        if (link_.mark_lost(word, reason, clock_.now())) {
            lose_link(id, reason);
        }
        return reason;
    }

    // Issue #3526: a settled Position is served from the cache and the wheel has no poll, so a pulled camera was found
    // only by the next move. At most once per kIdleUsbCheckInterval this read asks the wrapper's sysfs snapshot
    // whether the camera left USB: no SDK call, no bus scan. Skipped when the I/O lock is busy (a move or a live read
    // holds it, and those find the loss themselves), so the read never waits. A loss latches like a removal code and
    // throws NotConnected with the reason; the wheel's count on the shared handle is released by release_op_, because
    // close_camera() can wait behind another camera's open and can run CloseQHYCCD, and this getter needs no device
    // access (decision 0016 rule 1). Caller holds no lock.
    void lose_if_left_usb(const std::string& id, util::LostLinkLatch::Word word) const {
        std::unique_lock<std::mutex> io(io_mutex_, std::try_to_lock);
        if (!io.owns_lock()) {
            return;
        }
        bool left = false;
        try {
            left = sdk_.camera_left_usb(id);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): a check that failed is no evidence
        }
        if (!left) {
            return;
        }
        const std::string reason = detail::left_usb_reason(id);
        if (link_.mark_lost(word, reason, clock_.now())) {
            log_link_lost(id, reason);
            const auto lost_word = link_.load();
            try {
                static_cast<void>(release_op_.start([this, lost_word](util::OperationContext&) {
                    std::lock_guard<std::mutex> release_io(io_mutex_);
                    release_open(lost_word);
                }));
            } catch (const std::exception& e) {
                // No thread, or a teardown is joining the slot: open_id_ is untouched, so the teardown closes it.
                ALPACA_LOG_WARN("QHY", "CFW handle release deferred to Disconnect: " + std::string(e.what()));
            }
        }
        throw_not_connected();
    }

    // The link is lost (decision 0009 point 3; the latch kept the reason for
    // get_link_fault() until the next Connect or Disconnect), and the wheel's one
    // reference on the shared handle is released here, so the teardown later has
    // nothing to close and never drops the paired camera's reference
    // (close_camera() counts opens, not owners). The move state needs no clearing
    // here: every member refuses while lost, and the teardown that runs before any
    // reconnect clears it. Caller holds io_mutex_.
    void lose_link(const std::string& id, const std::string& reason) const {
        log_link_lost(id, reason);
        release_open(link_.load());
    }

    static void log_link_lost(const std::string& id, const std::string& reason) {
        ALPACA_LOG_WARN("QHY", "CFW link lost on camera " + id + ": " + reason);
    }

    // Releases the wheel's reference on the shared handle once, if @p lost_word is still the link word: a Disconnect
    // or a Connect since the loss has its own epoch, and its open_id_ is not this loss's to close. Caller holds
    // io_mutex_, not mutex_.
    void release_open(util::LostLinkLatch::Word lost_word) const {
        std::optional<std::string> released;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (link_.load() != lost_word) {
                return;
            }
            released = std::move(open_id_);
            open_id_.reset();
        }
        if (released.has_value()) {
            try {
                sdk_.close_camera(*released);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("QHY", "CFW close after link loss failed: " + std::string(e.what()));
            }
        }
    }

    // Disconnect, or the stale state before a reconnect. Caller holds
    // transition_mutex_. Clears driver state under mutex_ and releases it BEFORE
    // the SDK close: if the close throws (e.g. device unplugged) the error still
    // surfaces, but the driver must not stay half-connected. The close then takes
    // the I/O lock, so a Position read or a move in flight never sees a closed
    // handle (the camera driver shares it; see get_position()).
    void teardown() {
        link_.begin_disconnect();  // clears the loss reason; the loss stamp stays for the next Connect
        std::optional<std::string> close_id;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            close_id = std::move(open_id_);
            open_id_.reset();
            if (camera_index_.has_value()) {
                // Re-resolved from the index on the next connect (matches the ZWO
                // EFW / QHY camera pattern); an explicit camera_id_ config stays
                // fixed across reconnects instead.
                camera_id_.reset();
            }
            slots_.clear_slot_count();
            cached_position_.reset();
            pending_target_.reset();
            rest_candidate_.reset();
            move_failure_.clear();
            next_usb_check_ = {};
            next_status_read_ = {};
            connected_.store(false);
        }
        // The release of a loss an idle read found (#3526) ends before the next Connect opens the handle. It takes
        // io_mutex_ and mutex_, so neither is held here; transition_mutex_ serialises the joins.
        release_op_.cancel_all_and_join();
        if (close_id.has_value()) {
            std::lock_guard<std::mutex> io(io_mutex_);
            sdk_.close_camera(close_id.value());
        }
    }

    void validate_position(int position) const {
        std::lock_guard<std::mutex> lock(mutex_);
        validate_position_locked(position);
    }

    // Caller holds mutex_.
    void validate_position_locked(int position) const {
        // A disconnect since ensure_connected() clears the slot count: report it as
        // NotConnected, not as a missing slot count.
        if (!get_connected() || !camera_id_.has_value()) {
            throw AlpacaException("Camera ID not set", AlpacaError::NotConnected);
        }
        // Published (at least 1: the connect refuses a lower count) before Connected goes true, and cleared by
        // teardown with it, both under mutex_.
        const int slot_count = slots_.slot_count().value_or(0);
        if (position >= slot_count) {
            throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
        }
        // Protocol ceiling, checked BEFORE any state mutation (PR #142 bot
        // review): the CFW wire protocol is a single ASCII digit, so slots
        // above 9 are unreachable even if a future wheel reports a larger
        // slot count. move_cfw() has the same guard, but throwing from there
        // would leave pending_target_ set for a move that was never issued —
        // a target no live read can ever match, so Position would answer -1
        // and keep reading the hardware for a move that never started.
        if (position > 9) {
            throw AlpacaException("Filter position out of range for QHY CFW protocol (max 9)",
                                  AlpacaError::InvalidValue);
        }
    }

    // Connect handshake. Caller holds transition_mutex_. Every SDK call runs
    // under the I/O lock with mutex_ free; identity, limits and names are
    // published under mutex_ at the end, then Connected flips (decision 0016).
    void connect_locked() {
        (void)link_.begin_connect();  // the relink consumes the loss stamp (decision 0009 rule 3)
        std::lock_guard<std::mutex> io(io_mutex_);
        std::optional<std::string> known_id;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            known_id = camera_id_;
        }
        std::string id;
        std::string enumerated_model;
        if (camera_index_.has_value() && !known_id.has_value()) {
            auto cameras = sdk_.enumerate_cameras();
            if (cameras.empty()) {
                throw AlpacaException("No QHY cameras detected", AlpacaError::NotConnected);
            }
            int index = camera_index_.value();
            if (index < 0 || index >= static_cast<int>(cameras.size())) {
                throw AlpacaException("Camera index out of range: " + std::to_string(index), AlpacaError::InvalidValue);
            }
            const auto& info = cameras[static_cast<std::size_t>(index)];
            ALPACA_LOG_INFO("QHY", "CFW resolved camera index " + std::to_string(index) + " → ID: " + info.camera_id);
            id = info.camera_id;
            enumerated_model = info.model;
        } else {
            // The factories give an id or an index, and a by-index driver keeps the id it resolved until teardown.
            id = known_id.value_or("");
        }

        // Shared, reference-counted open — coexists with the paired camera
        // driver on the same physical handle (see qhy_sdk_wrapper.h).
        // Deliberately no init_camera(): the CFW port works on the raw
        // opened handle (per the 25.09.29 SDK's ControlCFW.cpp sample,
        // which never calls InitQHYCCD; validated on real miniCam8M
        // hardware -- see .github/instructions/qhy.instructions.md), so the wheel doesn't need
        // to wait on -- or trigger -- the imaging chip's init sequence.
        sdk_.open_camera(id);
        try {
            if (!sdk_.is_control_available(id, control::CFWPORT)) {
                throw AlpacaException("No CFW detected on this QHY camera", AlpacaError::NotConnected);
            }
            const double raw_slots = sdk_.get_param(id, control::CFWSLOTSNUM);
            int slots = 0;
            try {
                slots = param_to_int(raw_slots, "CFW slot count");
            } catch (const AlpacaException&) {
                // Unreadable (the QHYCCD_ERROR sentinel, issue #510): refused
                // below with the same text as a zero count.
                slots = 0;
            }
            if (slots <= 0) {
                throw AlpacaException("QHY CFW reported an invalid slot count", AlpacaError::DriverException);
            }

            std::string model;
            if (sdk_.get_camera_model(id, model) && !model.empty()) {
                enumerated_model = model;
            }

            // Warm-up read: GetQHYCCDCFWStatus is a genuine hardware round
            // trip on this SDK (~100-130ms measured on real miniCam8M
            // hardware -- consistent per-call, not a one-time cold-start
            // cost), which blows the ASCOM FAST (0.1s) target for the
            // first Position/DeviceState read after Connect if done
            // lazily. Doing it here spends that cost against Connect's
            // STANDARD (1.0s) budget instead, and seeds cached_position_
            // (see get_position) so the read right after connect is fast.
            const int initial_pos = sdk_.get_cfw_position(id);

            std::lock_guard<std::mutex> lock(mutex_);
            // Publish with a rollback: the copies can throw (allocation), and a
            // half-published identity must not outlive a connect that fails. The
            // slot data commits all or nothing on its own (FilterWheelSlots).
            const auto saved_id = camera_id_;
            const auto saved_model = camera_model_;
            try {
                camera_id_ = id;
                if (!enumerated_model.empty()) {
                    camera_model_ = enumerated_model;
                }
                slots_.publish_slot_count(slots, "QHY");
            } catch (...) {
                camera_id_ = saved_id;
                camera_model_ = saved_model;
                throw;
            }
            if (initial_pos >= 0) {
                cached_position_ = initial_pos;
            } else {
                // mid-move at connect time -- rare; get_position() falls back to a live read
                cached_position_.reset();
            }
            pending_target_.reset();
            rest_candidate_.reset();
            // Here, not in teardown(): a read a Disconnect overtook can still set it after the teardown.
            position_deadline_.reset();
            open_id_ = id;
            connected_.store(true);
            link_.publish_open();
        } catch (...) {
            // Nothing was published, so a failed index-based connect pins no
            // resolved ID: the next connect re-resolves from the index, and a
            // USB re-enumeration between attempts can't leave us reusing a
            // stale one.
            sdk_.close_camera(id);
            throw;
        }
    }

    QHYSDK& sdk_;
    util::TaskClock& clock_;
    int device_number_;
    std::optional<std::string> camera_id_;
    std::optional<int> camera_index_;
    std::string camera_model_;
    // Names, focus offsets and the slot count they are checked against (guarded by mutex_).
    util::FilterWheelSlots slots_;
    // Settled-position cache: valid until the next set_position() invalidates
    // it (see get_position()/set_position() for the reasoning). Declared
    // mutable so the const get_position() can populate it on a cache miss.
    mutable std::optional<int> cached_position_;
    // Set by set_position() to the commanded slot while a move is in flight;
    // cleared once a live read confirms arrival, when the wheel rests on a
    // non-target slot (rest rule), when the move fails at its deadline, or when
    // move_cfw throws. See get_position().
    mutable std::optional<int> pending_target_;
    // Rest detection for a move that ends on a non-target slot (guarded by mutex_).
    mutable std::optional<int> rest_candidate_;
    mutable util::TaskClock::clock::time_point rest_since_{};
    mutable int rest_reads_ = 0;
    // When a wheel still reading -1 has failed (unset: no move pending and no -1 read yet), and the error Position
    // raises from then until the next move or teardown (guarded by mutex_, issues #2052 and #3922).
    mutable std::optional<util::TaskClock::clock::time_point> position_deadline_;
    mutable std::string move_failure_;
    // When a settled Position read next asks whether the camera left USB (guarded by mutex_, issue #3526).
    mutable util::TaskClock::clock::time_point next_usb_check_{};
    // When an unsettled Position read may next send a status read; -1 from memory until then (guarded by mutex_, issue
    // #3878).
    mutable util::TaskClock::clock::time_point next_status_read_{};
    std::atomic<bool> connected_;
    // Connected's link half (decision 0009, issue #1985): opened last in a
    // connect, closed by a loss or a transition; the loss reason (rule 5) and the loss stamp (rule 3) with it (issue
    // #3308). mutable: a const Position read can lose the link.
    mutable util::LostLinkLatch link_;
    // Guarded by mutex_. The id whose shared-handle reference this driver holds,
    // set at the end of a connect and taken by whichever comes first, the loss
    // or the teardown, so the reference is released exactly once.
    mutable std::optional<std::string> open_id_;
    // Lock order (decision 0016): transition_mutex_ -> io_mutex_ -> mutex_ -> SDK wrapper.
    // transition_mutex_ serialises whole connect/disconnect transitions; no getter takes it.
    std::mutex transition_mutex_;
    // The per-link I/O lock: every SDK call on the shared handle (status read, move, connect
    // handshake, close) runs under it. The close takes it too, so a call in flight never sees a
    // closed handle; it is never taken under mutex_.
    mutable std::mutex io_mutex_;
    // Short state lock, a leaf: guards the fields above except connected_, never held across an
    // SDK call.
    mutable std::mutex mutex_;
    // Releases the shared-handle reference after an idle Position read found the loss (issue #3526). Declared last:
    // its destructor joins a body that uses the members above.
    mutable util::OperationGeneration release_generation_;
    mutable util::AsyncOperation release_op_{"qhy-cfw-release", release_generation_, clock_};
};

// These default overloads resolve the singleton EAGERLY, at device-creation
// time -- before the seam, it was first touched on the driver's first SDK
// call. That is safe only because QHYSDKWrapper's constructor does no
// libqhyccd work (see Impl's constructor in qhy_sdk_wrapper.cpp) and
// InitQHYCCDResource() stays behind ensure_resource(). If that constructor
// ever gains real work, this moves a libqhyccd call onto the
// configure/management path, which on a USB-less host is the crash path this
// whole seam exists to avoid. Keep the constructor trivial, or make these
// overloads lazy -- issue #368 weighs that change, since today the constraint
// is held by this comment and nothing mechanical.
std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel(int device_number, const std::string& camera_id) {
    return create_qhy_filterwheel(device_number, camera_id, QHYSDKWrapper::instance());
}

std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel_by_index(int device_number, int camera_index) {
    return create_qhy_filterwheel_by_index(device_number, camera_index, QHYSDKWrapper::instance());
}

std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel(int device_number, const std::string& camera_id,
                                                          QHYSDK& sdk) {
    return std::make_unique<QHYFilterWheelDriver>(device_number, camera_id, std::nullopt, sdk);
}

std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel(int device_number, const std::string& camera_id, QHYSDK& sdk,
                                                          util::TaskClock& clock) {
    return std::make_unique<QHYFilterWheelDriver>(device_number, camera_id, std::nullopt, sdk, clock);
}

std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel_by_index(int device_number, int camera_index, QHYSDK& sdk) {
    return std::make_unique<QHYFilterWheelDriver>(device_number, std::nullopt, camera_index, sdk);
}

std::optional<util::TaskClock::clock::time_point> consume_integrated_wheel_link_lost_at_for_testing(
    FilterWheelDriver& driver) {
    return dynamic_cast<QHYFilterWheelDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_integrated_wheel_release_spawn_for_testing(FilterWheelDriver& driver,
                                                    std::function<std::thread(std::function<void()>)> spawn) {
    dynamic_cast<QHYFilterWheelDriver&>(driver).set_release_spawn_for_testing(std::move(spawn));
}

}  // namespace alpacacore::vendor::qhy
