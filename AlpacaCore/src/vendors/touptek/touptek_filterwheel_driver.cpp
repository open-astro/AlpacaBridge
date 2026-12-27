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
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/filterwheel_slots.h>
#include <alpacacore/util/link_epoch.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/poll_settle.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/ttl_status_cache.h>
#include <alpacacore/util/version_format.h>
#include <alpacacore/vendor/touptek/touptek_filterwheel_driver.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "device_check.h"

namespace alpacacore::vendor::touptek {

namespace {

constexpr const char* kLogTag = "ToupTek";

}  // namespace

class ToupTekFilterWheelDriver : public FilterWheelDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    // Decision 0009 rule 5: the one fault text. While lost, the loss reason, kept until the next Connect or
    // Disconnect; otherwise the Position cache's latched fault, empty while healthy.
    std::string get_link_fault() const override {
        if (std::string reason = link_.reason(); !reason.empty()) {
            return reason;
        }
        return status_cache_.fault();
    }

    ToupTekFilterWheelDriver(int device_number, std::optional<int> wheel_index, std::optional<std::string> wheel_id,
                             ToupTekSDK& sdk, util::TaskClock& clock)
        : AsyncConnectable(kLogTag),
          sdk_(sdk),
          clock_(clock),
          device_number_(device_number),
          wheel_index_(wheel_index),
          wheel_id_(std::move(wheel_id)),
          status_cache_("ToupTek AFW", kStatusTtl, 3, kLogTag, clock) {}

    ~ToupTekFilterWheelDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (link_.is_open()) {
            try {
                // Qualified: virtual dispatch is gone in a destructor anyway;
                // saying so explicitly keeps clang-analyzer's VirtualCall happy.
                ToupTekFilterWheelDriver::set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLogTag, std::string("Error during AFW destruction: ") + e.what());
            }
        }
    }

    // AlpacaDriver --------------------------------------------------------

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!info_.name.empty()) {
            return util::branded_name("ToupTek", info_.name);
        }
        return "ToupTek AFW";
    }

    DeviceType get_device_type() const override { return DeviceType::FilterWheel; }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!info_.id.empty()) {
            return "TOUPTEK_AFW_" + info_.id;
        }
        if (wheel_id_.has_value() && !wheel_id_->empty()) {
            return "TOUPTEK_AFW_" + *wheel_id_;
        }
        return "TOUPTEK_AFW_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "ToupTek AFW Filter Wheel Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore ToupTek AFW Filter Wheel Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Vendor SDK (library) version, surfaced in the web UI only (never in
    // DriverInfo). Toupcam_Version() returns e.g. "60.31488.20260519".
    std::optional<std::string> get_device_sdk_version() const override {
        auto version = sdk_.get_sdk_version();
        if (version.empty() || version == "unknown") {
            return std::nullopt;
        }
        return util::normalize_dotted_version(version);
    }

    int get_interface_version() const override { return 3; }

    bool get_connected() const override { return util::LostLinkLatch::is_open(link_.load()); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        if (!connected && !link_.is_open()) {
            // Disconnect requested during a connect's slot wait (a sync connect holds transition_mutex_ and the wheel
            // open for the poll, a window the base's conn_task_ gate cannot see). This gate runs BEFORE
            // transition_mutex_ so the disconnect returns at once instead of waiting it out.
            // Connected still reads false, so the "connected == Connected" early-return below would
            // silently drop it: the wheel would come up Connected despite an explicit disconnect.
            // Record the intent; the in-flight connect consumes it after the slot wait and stays disconnected.
            std::lock_guard<std::mutex> lock(mutex_);
            if (waiting_for_slot_) {
                record_pending_disconnect();
                return;
            }
        }
        // transition_mutex_ spans the rest of the call and no getter takes it: the connect handshake
        // and the slot poll run under it and the I/O lock, never under mutex_ (decision 0016).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Base gate for the async startup window (connection thread spawned but
        // not yet holding the transition lock, waiting_for_slot_ still false).
        if (!connected && record_disconnect_if_connect_in_flight(link_.is_open())) {
            return;
        }
        // A Disconnect of a lost link (Connected already reads false) still runs: it drops the kept loss reason
        // (decision 0009 rule 5).
        if (connected == link_.is_open() && (connected || link_.reason().empty())) {
            return;
        }

        auto& sdk = sdk_;

        if (connected) {
            // waiting_for_slot_ is false here: it is set and cleared inside one hold of
            // transition_mutex_, which this call holds, so a second connect cannot double-open.
            if (consume_pending_disconnect(link_.is_open())) {
                // A disconnect arrived AFTER this connect was requested but before
                // this thread took the transition lock (the spawner publishes the in-flight
                // state first). The disconnect is newer, so it supersedes this connect:
                // consume the flag and stay disconnected instead of opening the wheel.
                return;
            }
            // A new epoch first, the loss reason cleared with it (decision 0009 rule 5): a read that captured the
            // old link can no longer drop this one. The relink consumes the loss stamp (rule 3).
            (void)link_.begin_connect();
            set_waiting_for_slot(true);
            // Everything after the flag is set — INCLUDING enumeration and the SDK
            // open, which throw on a missing/unplugged wheel — must run inside the
            // try, so the catch always clears waiting_for_slot_. If it stayed set
            // after a failed connect, a stale flag would send every later disconnect
            // down the pending-disconnect path.
            ToupFilterWheelInfo info;
            HToupcam handle = nullptr;
            int slots = 0;
            bool superseded = false;
            try {
                {
                    std::lock_guard<std::mutex> io(io_mutex_);
                    info = resolve_wheel(sdk);
                    handle = sdk.open_filter_wheel_by_id(info.id);
                    const auto opened_at = clock_.now();
                    slots = sdk.get_filter_wheel_slot_count(handle);
                    if (slots <= 0) {
                        throw AlpacaException("Filter wheel reported invalid slot count", AlpacaError::DriverException);
                    }
                    device_check_ = device_check_usable(sdk, handle, "ToupTek AFW", kLogTag);
                    // No home and no slot write-back (#3420). The wheel homes itself at power-up and centres itself
                    // after the open; a home sent on top (FILTERWHEEL_POSITION = -1) jingles in place instead of
                    // turning, on Windows with ToupTek's own ASCOM driver too, and leaves the next move hanging at -1
                    // (rig, 2026-12-18). ToupTek's driver never homes at connect, only from its Calibrate button.
                    // A short poll for a slot: the wheel reads -1 while it homes or centres itself after the open.
                    // A wheel still turning when it ends does not hold the connect (#4153): the turn is judged like a
                    // move (Move::target empty). The poll holds the I/O lock but not mutex_, so a concurrent
                    // GetName/GetUniqueId (NINA calls these eagerly at enumeration) doesn't block; handle_/info_ are
                    // still unpublished, so other readers see "not connected" and fast-fail. It reads the SDK
                    // directly, never through status_cache_: a good read through the cache would clear the failure
                    // count.
                    const bool settled = wait_for_slot(sdk, handle);
                    {
                        // The consume and the flag clear are one mutex_ hold: a disconnect recorded
                        // between them (the gate in the top of set_connected reads waiting_for_slot_
                        // under mutex_) would be reported successful and then lost, leaving the wheel
                        // Connected and the flag set for the next connect. I/O lock then mutex_ is the
                        // decision 0016 order. A set_connected(false) that landed during the slot
                        // poll is honoured: nothing is published and the handle is closed below.
                        std::lock_guard<std::mutex> lock(mutex_);
                        superseded = consume_pending_disconnect(link_.is_open());
                        waiting_for_slot_ = false;
                        if (!superseded) {
                            // A move of the previous session is not this one's (#3420). Cleared here, under the I/O
                            // lock the refill writes these under, so a read still in flight cannot set them after.
                            move_.reset();
                            if (!settled) {
                                move_ = Move{std::nullopt, opened_at + kMoveDeadline, std::nullopt};
                            }
                            move_failure_.clear();
                            // The open settle runs from here without holding Connecting (#3420): ConformU allows a
                            // Connect 5 s. A move sent inside it is held and sent when it ends (see set_position()).
                            open_settle_until_ = opened_at + kOpenSettle;
                            deferred_target_.reset();
                            handle_ = handle;
                            info_ = info;
                            slots_.publish_slot_count(slots, kLogTag);
                        }
                    }
                    if (superseded) {
                        // A requested disconnect, not a failure: close the just-opened handle and
                        // return cleanly (handle_/info_ were never published).
                        sdk.close_filter_wheel(handle);
                        return;
                    }
                }
            } catch (...) {
                if (handle && !superseded) {  // null if resolve/open itself threw — nothing to close
                    std::lock_guard<std::mutex> io(io_mutex_);
                    sdk.close_filter_wheel(handle);
                }
                {
                    // Restore a clean disconnected state — handle_/info_ and the slot count
                    // may have been published before the throw.
                    std::lock_guard<std::mutex> lock(mutex_);
                    handle_ = nullptr;
                    info_ = {};
                    slots_.clear_slot_count();
                    waiting_for_slot_ = false;
                }
                // Deliberately consumed even if a disconnect was recorded during
                // the slot wait: the connect failed, so the device already ends in the
                // disconnected state that request wanted — and a stale flag must
                // not abort the user's NEXT (retry) connect at its entry check.
                consume_pending_disconnect(link_.is_open());
                throw;
            }
            // After the I/O lock is released: the cache lock is taken before it, never inside it.
            status_cache_.reset();
            link_.publish_open();
            return;
        }

        // Clear driver state before the SDK close: if the close throws (e.g.
        // device unplugged) the error still surfaces, but the driver must not
        // stay half-connected. The slot count is cleared so a post-disconnect
        // set_names/set_focus_offsets isn't validated against a stale count (e.g. after
        // swapping a 5-slot wheel for a 7-slot before reconnecting). A fresh instance has none either.
        link_.begin_disconnect();  // the loss stamp stays for the next Connect (decision 0009 Alternative E)
        std::function<void()> link_closed_hook;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            link_closed_hook = after_link_closed_hook_;
        }
        if (link_closed_hook) link_closed_hook();  // test seam: holds the Disconnect before status_cache_.reset()
        HToupcam close_handle = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            close_handle = handle_;
            handle_ = nullptr;
            slots_.clear_slot_count();
            info_ = {};
        }
        status_cache_.reset();
        if (close_handle) {
            // Waits for an exchange in flight: the handle is never closed under one.
            std::lock_guard<std::mutex> io(io_mutex_);
            sdk.close_filter_wheel(close_handle);
        }
    }

    // FilterWheelDriver ---------------------------------------------------

    int get_position() const override {
        ensure_connected();
        // The session this read belongs to: a staleness loss below drops only this one, never a link a Connect
        // opened since.
        const auto captured = link_.load();
        Status status;
        try {
            status = fetch_status();
        } catch (const std::exception&) {
            // Decision 0009 rule 2(b), issue #3253: a fault that has stood past the staleness bound is a lost link,
            // found here by the next failed read (the driver has no poll of its own).
            {
                std::lock_guard<std::mutex> io(io_mutex_);
                lose_link_if_fault_stale_locked(captured);
            }
            if (!link_.reason().empty()) {
                throw_closed();  // lost, here or by another caller: NotConnected, not the cache's DriverException
            }
            throw;
        }
        if (status.closed) {
            throw_closed();
        }
        // The SDK returns -1 while the wheel is in motion, the ASCOM "moving" sentinel. A -1 read is never cached, so
        // the next poll reads the wheel again. The driver adds its own -1 on top (#3420): a move held after the open
        // reads -1 until it is sent, and a wheel that has reached its slot, after a move or after the open's own turn
        // (#4153), reads -1 for kMoveSettle while it centres (judge_move_locked()).
        if (status.position == kMovingPosition) {
            status_cache_.invalidate();
        }
        {
            // After the device read, never before it: the reads must go on, or a wheel unplugged after a failed move
            // would never become a lost link (the driver has no poll of its own).
            std::lock_guard<std::mutex> lock(mutex_);
            if (!move_failure_.empty()) {
                throw AlpacaException(move_failure_, AlpacaError::DriverException);
            }
        }
        return status.position;
    }

    void set_position(int position) override {
        // Range validation precedes the connection check (ASCOM precedence, per
        // driver-lifecycle.instructions.md): a negative position is unconditionally invalid, so it is
        // InvalidValue even while disconnected. The upper bound depends on
        // the slot count (unknown until connect), so it is checked below under the lock.
        if (position < 0) {
            throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
        }
        std::function<void()> io_wait_hook;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // The connection check: handle_ and the slot count are published and cleared together under
            // mutex_. An early exit only: the handle this move uses is the one read under the I/O lock below
            // (#2037), never this one, and that read also refuses the gap before a connect publishes Connected.
            if (!handle_) {
                throw_closed();
            }
            if (position >= slots_.slot_count().value_or(0)) {
                throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
            }
            io_wait_hook = move_io_wait_hook_;
        }
        bool held = false;
        if (io_wait_hook) io_wait_hook();  // test seam: the window the I/O-lock check below guards
        try {
            std::lock_guard<std::mutex> io(io_mutex_);
            // Race (invariant B4 i): mutex_ was released after validation, so a disconnect can win the I/O
            // lock first and close the wheel, and a reconnect can open another handle (#2037); moving the handle
            // read above would be a use-after-close. The handle is read again here, under the I/O lock.
            const HToupcam handle = open_handle_locked();
            if (!handle) {
                throw_closed();
            }
            {
                // Inside the open settle (#3420) the wheel drops a move, so the move is held: Position reads -1
                // until the refill sends it at the settle's end and it lands. A later move replaces a held one. No
                // move of ours can be in flight here: move_ is empty or the open's own turn, which must run on.
                std::lock_guard<std::mutex> lock(mutex_);
                if (busy_after_open_locked()) {
                    deferred_target_ = position;
                    move_failure_.clear();
                    held = true;
                } else {
                    open_settle_until_.reset();
                    deferred_target_.reset();
                }
            }
            if (!held) {
                // Single absolute move. get_position() reports -1 until it arrives and the wheel has centred.
                sdk_.set_filter_wheel_position(handle, position);
                // Timed from the SDK's acceptance, under the I/O lock: no read can run before this, and a frame
                // read before the move cannot end it. A refused move changes nothing: Position keeps raising an
                // earlier failure.
                std::lock_guard<std::mutex> lock(mutex_);
                move_ = Move{position, clock_.now() + kMoveDeadline, std::nullopt};
                move_failure_.clear();
            }
        } catch (...) {
            // A refused or half-done move leaves the cached frame untrusted.
            status_cache_.invalidate();
            throw;
        }
        status_cache_.invalidate();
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

    void set_move_io_wait_hook_for_testing(std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(mutex_);
        move_io_wait_hook_ = std::move(hook);
    }

    void set_after_link_closed_hook_for_testing(std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(mutex_);
        after_link_closed_hook_ = std::move(hook);
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }

private:
    // One refill reads one device value. closed: a disconnect won the I/O lock, or the link was lost (not a frame,
    // not a link failure).
    struct Status {
        bool closed{};
        int position{};
    };

    // One Position frame from the cache. The refill runs under the cache's own mutex, then the I/O lock, then mutex_
    // (lock order: cache mutex, I/O lock, mutex_), so no caller may hold mutex_ or the I/O lock around the cache.
    Status fetch_status() const {
        return status_cache_.get([this] {
            std::lock_guard<std::mutex> io(io_mutex_);
            Status fresh;
            // The handle is read under the I/O lock (#2037): a disconnect clears it under mutex_ and closes it
            // under the I/O lock, so a value read before this lock can be the closed handle of a previous
            // session while a reconnect has made Connected true again. A null here means a disconnect won the
            // I/O lock; returning (not throwing) keeps that out of the link-health count, and the disconnect's
            // reset() drops this frame.
            const HToupcam handle = open_handle_locked();
            if (!handle) {
                fresh.closed = true;
                return fresh;
            }
            fresh.position = sdk_.get_filter_wheel_position(handle);
            // Issue #3635: the SDK can answer a pulled device's reads from the open handle with success (the AAF's
            // read 0), so this device read is what fails while the cable is out. Before the move judgment, so a
            // pulled wheel's answer never lands a move; its throw is a failed read for the latch.
            if (device_check_) {
                sdk_.check_device_answers(handle);
            }
            // Judged before the send: this position ends the open's own turn, which a held move waits for (#4153),
            // and it was read before the held move went out, so it never judges that one.
            fresh.position = judge_move_locked(fresh.position);
            if (send_deferred_move_locked(handle)) {
                fresh.position = kMovingPosition;
            }
            return fresh;
        });
    }

    // True while the wheel would drop a move after the open: inside the open settle (#3420), or while it still turns
    // or centres on its own (#4153). Caller holds mutex_.
    bool busy_after_open_locked() const {
        return (move_ && !move_->target) || (open_settle_until_ && clock_.now() < *open_settle_until_);
    }

    // Issue #3420: a move held after the open. While the wheel is busy, Position reads -1 if a move is held
    // and the judged position otherwise; once it is ready, the held move is sent here and timed like set_position()'s.
    // Returns true while a move is held or when one was just sent. Caller holds io_mutex_; the SDK call runs
    // without mutex_ (decision 0016). A refused send is kept as a failed move for Position to raise.
    bool send_deferred_move_locked(HToupcam handle) const {
        int target = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (busy_after_open_locked()) return deferred_target_.has_value();
            open_settle_until_.reset();
            if (!deferred_target_) return false;
            target = *deferred_target_;
            deferred_target_.reset();
        }
        try {
            sdk_.set_filter_wheel_position(handle, target);
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex_);
            move_failure_ = "Filter wheel move to position " + std::to_string(target) + " failed: " + e.what();
            ALPACA_LOG_WARN(kLogTag, move_failure_);
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        move_ = Move{target, clock_.now() + kMoveDeadline, std::nullopt};
        move_failure_.clear();
        return true;
    }

    // Issue #3420: the wheel can drop a move, and the SDK then answers -1 for ever. A move still reading -1 at its
    // deadline has failed (the failed-async rule): the text is kept for Position to raise until the next accepted
    // move or a reconnect. The first slot read starts kMoveSettle, during which Position still reads -1 (moving):
    // the wheel reports the slot before its back-and-forth centring ends, and a move sent then loses its position
    // (rig, 2026-12-18). The open's own turn (#4153, no target) is judged the same way, timed from the open; when it
    // fails, a move held for it is dropped with it. Returns the position to report. Caller holds io_mutex_, so @p
    // position was read after the latest move was sent.
    int judge_move_locked(int position) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!move_) {
            return position;
        }
        const auto now = clock_.now();
        if (move_->landed_at) {
            if (now - *move_->landed_at < kMoveSettle) {
                return kMovingPosition;
            }
            if (position != kMovingPosition) {
                move_.reset();
                return position;
            }
        } else if (position != kMovingPosition) {
            move_->landed_at = now;
            return kMovingPosition;
        }
        if (now < move_->deadline) {
            return position;
        }
        const std::string seconds = std::to_string(kMoveDeadline.count());
        if (move_->target) {
            // The SDK sends nothing for a second move to the same slot, so the text names what recovers the wheel.
            move_failure_ = "Filter wheel move to position " + std::to_string(*move_->target) +
                            " did not finish within " + seconds +
                            " s; disconnect and connect the wheel, then move it again";
        } else {
            deferred_target_.reset();
            move_failure_ = "Filter wheel did not report a slot within " + seconds +
                            " s of connecting; check that the wheel turns freely, then disconnect and connect it";
        }
        ALPACA_LOG_WARN(kLogTag, move_failure_);
        move_.reset();
        return position;
    }

    void ensure_connected() const {
        if (!link_.is_open()) {
            throw_closed();
        }
    }

    // NotConnected with the kept loss reason (decision 0009 rule 5), else the plain text.
    [[noreturn]] void throw_closed() const { link_.throw_not_connected("Filter wheel not connected"); }

    // Decision 0009 rule 2(b), issue #3253 (the ZWO EFW shape): a Position fault that has stood for
    // util::kLinkStalenessBound on the task clock, with no good read since it latched, is a lost link (rule 3):
    // Connected false, members NotConnected, DeviceState empty, the wheel closed here, the reason kept for
    // get_link_fault() until the next Connect or Disconnect, one WARN. Caller holds io_mutex_ (no device call is in
    // flight) and no other driver lock. @p captured is the link word the read loaded before its refill, so a Connect
    // or Disconnect since then makes mark_lost() refuse and the new session is never dropped on the old one's fault.
    void lose_link_if_fault_stale_locked(util::LostLinkLatch::Word captured) const {
        if (!status_cache_.fault_stale()) {
            return;
        }
        const std::string fault = status_cache_.fault();
        const std::string seconds = std::to_string(util::kLinkStalenessBound.count());
        // Decision 0009 rules 3 and 5: the reason and the task-clock stamp are latched with the loss, in one step.
        if (!link_.mark_lost(
                captured,
                "ToupTek AFW did not answer for " + seconds + " s (" + fault + "); Connect again when it answers",
                clock_.now())) {
            return;
        }
        ALPACA_LOG_WARN(kLogTag, "ToupTek AFW lost: Position fault stood for " + seconds + " s");
        HToupcam handle = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            handle = std::exchange(handle_, nullptr);
        }
        // The wheel may still be attached (a failed read, not a removal), so close it now: best effort, the loss
        // stands whatever the close does.
        if (handle) {
            try {
                sdk_.close_filter_wheel(handle);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLogTag, std::string("AFW close at a lost link failed: ") + e.what());
            }
        }
    }

    // The handle an SDK call may use, read under mutex_ while the caller holds the I/O lock (#2037): a disconnect
    // clears handle_ under mutex_ (after the link word closed) and closes the handle only under the I/O lock, so a
    // non-null value here is open for as long as the caller holds that lock. Null when no session is connected,
    // including the window of a reconnect that has opened a wheel but not yet published Connected.
    HToupcam open_handle_locked() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return link_.is_open() ? handle_ : nullptr;
    }

    void set_waiting_for_slot(bool value) {
        std::lock_guard<std::mutex> lock(mutex_);
        waiting_for_slot_ = value;
    }

    // Caller holds io_mutex_ (the enumeration is a device call).
    ToupFilterWheelInfo resolve_wheel(ToupTekSDK& sdk) {
        auto wheels = sdk.enumerate_filter_wheels();
        if (wheels.empty()) {
            ALPACA_LOG_WARN(kLogTag, "No ToupTek AFW filter wheels detected by SDK");
            throw AlpacaException("No ToupTek AFW filter wheels detected", AlpacaError::NotConnected);
        }
        if (wheel_id_.has_value() && !wheel_id_->empty()) {
            for (const auto& w : wheels) {
                if (w.id == *wheel_id_) {
                    return w;
                }
            }
            throw AlpacaException("ToupTek AFW id not found: " + *wheel_id_, AlpacaError::NotConnected);
        }
        if (wheel_index_.has_value()) {
            int index = wheel_index_.value();
            if (index < 0 || index >= static_cast<int>(wheels.size())) {
                throw AlpacaException("Filter wheel index out of range", AlpacaError::InvalidValue);
            }
            return wheels[static_cast<std::size_t>(index)];
        }
        throw AlpacaException("Filter wheel identifier not specified", AlpacaError::InvalidValue);
    }

    // Block until the wheel reads a slot, or a short timeout elapses. The driver sends
    // no home (#3420): the SDK reports -1 while the wheel homes or centres itself
    // after the open, and a non-negative slot once settled. Sleeps first, so a
    // motion the open started has begun before the first read.
    // Returns true once the wheel reads a settled slot, false on timeout: the
    // wheel still turns, and the caller connects and leaves the rest of the turn
    // to judge_move_locked(). The turn can outlast a client's Connect timeout
    // (ConformU: 5 s): the newer AFW (USB 0547:bf11) read its first slot 5.7 s
    // after the open (#4119), the AFW-M held a connect for up to 5.4 s.
    // Requires kStableReads CONSECUTIVE non-negative
    // reads before declaring the wheel settled — even after the -1 "moving"
    // state has cleared — so a brief valid-slot bounce during deceleration is
    // not mistaken for a settled slot (any -1 read resets the counter).
    // A wheel that is still, or settles in under one poll interval (no -1 read),
    // settles via the same consecutive-read requirement rather than waiting out
    // the full timeout. The unconditional stability requirement costs at most
    // kStableReads poll intervals over an on-first-slot return.
    bool wait_for_slot(ToupTekSDK& sdk, HToupcam handle) {
        constexpr int kPollMs = 100;
        constexpr int kMaxPolls = 10;    // 10 polls x 100 ms = 1 s cap
        constexpr int kStableReads = 3;  // consecutive real-slot reads = settled
        // The settle DECISION lives in the pure util::ConsecutiveSettle state
        // machine (deceleration-bounce reset, poll budget, final-poll settle),
        // unit-tested with scripted sequences in test_poll_settle.cpp — this
        // loop only supplies the cadence and the reading.
        util::ConsecutiveSettle settle(kStableReads, kMaxPolls);
        for (;;) {
            clock_.sleep_for(std::chrono::milliseconds(kPollMs));
            int pos = sdk.get_filter_wheel_position(handle);
            switch (settle.feed(pos >= 0)) {
                case util::ConsecutiveSettle::State::Settled:
                    return true;
                case util::ConsecutiveSettle::State::TimedOut:
                    return false;
                case util::ConsecutiveSettle::State::Pending:
                    break;
            }
        }
    }

    // The AFW drops a move sent too soon after Toupcam_Open (#3420), while it already reads a slot (0) and its home
    // reads settled within a poll. Rig, ZWO AirPlus RK3568, AFW-M 7-slot, SDK 60.31488.20260519, 2026-12-17, 16
    // open-then-move cycles each: a move at once landed 0 of 16 (with or without the home), 3 s after the open 12 of
    // 16 (the long trip to slot 6 still dropped), 6 s after it 16 of 16. A dropped move is not recovered by a reopen
    // or a second home, so a move sent within this long of the open is held until it has passed.
    static constexpr std::chrono::seconds kOpenSettle{6};

    static constexpr std::chrono::milliseconds kStatusTtl{100};
    static constexpr int kMovingPosition = -1;  // the SDK's value while the wheel moves
    // The slowest move of the AFW-M ConformU report took 7.2 s.
    static constexpr std::chrono::seconds kMoveDeadline{15};

    // The wheel's centring after it first reads the target (#3420). Rig, 2026-12-18, 16 moves on one open: a move
    // sent at once after the slot read lost position by the 7th move in 2 of 2 runs, 1 s after it in 1 of 2 runs,
    // 2 s after it in 0 of 1.
    static constexpr std::chrono::seconds kMoveSettle{2};

    struct Move {
        std::optional<int> target;  // empty: the wheel's own turn after the open (#4153), not a move of ours
        util::TaskClock::clock::time_point deadline;
        std::optional<util::TaskClock::clock::time_point> landed_at;  // the first slot read; kMoveSettle runs from it
    };

    // Injected SDK seam (issue #104); see touptek_sdk_wrapper.h.
    ToupTekSDK& sdk_;
    util::TaskClock& clock_;
    int device_number_;
    std::optional<int> wheel_index_;
    std::optional<std::string> wheel_id_;

    // Under mutex_; mutable: a staleness loss found by the const Position getter closes the wheel.
    mutable HToupcam handle_{nullptr};
    bool device_check_{false};  // issue #3635: under io_mutex_ (set at connect, read by the refill)
    ToupFilterWheelInfo info_{};
    util::FilterWheelSlots slots_;
    // The move in flight, empty once a read showed it landed or failed, and the text of a failed one, empty when none
    // (#3420). Written under io_mutex_ and mutex_ (set_position(), the connect's publish, judge_move_locked()), read
    // under mutex_; mutable because the const Position refill judges the move.
    mutable std::optional<Move> move_;
    mutable std::string move_failure_;

    // Connected, the loss reason (decision 0009 rule 5) and the loss stamp (rule 3): begin_connect(),
    // begin_disconnect() and publish_open() in set_connected(), mark_lost() on a fault past the staleness bound.
    mutable util::LostLinkLatch link_;
    // True while a set_connected(true) waits for the opened wheel to read a slot. Guarded by mutex_. Read by the sync
    // disconnect gate BEFORE transition_mutex_, which is why this driver keeps its own
    // record_pending_disconnect() call: the base's conn_task_ gate cannot see this sync-connect
    // window, and the disconnect must return at once instead of waiting it out.
    bool waiting_for_slot_ = false;
    // The open settle's end and the move held inside it (#3420). Written under io_mutex_ and mutex_, read under
    // mutex_; mutable because the const Position refill sends the held move.
    mutable std::optional<util::TaskClock::clock::time_point> open_settle_until_;
    mutable std::optional<int> deferred_target_;
    // Lock order: transition_mutex_, then the status cache's mutex, then io_mutex_, then mutex_ (a leaf:
    // short state reads and writes, never held across an SDK call), then the SDK wrapper's own mutex.
    // transition_mutex_ spans set_connected() only and no getter takes it (the disconnect-during-connect
    // gate takes mutex_ alone); io_mutex_ serialises the device transactions (connect and slot wait, close,
    // move, the Position refill). Never take the cache mutex (reset/invalidate) while holding io_mutex_
    // or mutex_.
    std::mutex transition_mutex_;
    mutable std::mutex io_mutex_;
    mutable std::mutex mutex_;
    // Guarded by mutex_. Test seam (set_move_io_wait_hook_for_testing); empty in production.
    std::function<void()> move_io_wait_hook_;
    // Guarded by mutex_. Test seam (set_after_link_closed_hook_for_testing): runs in a Disconnect right after the
    // link word is closed, before the status cache is reset; empty in production.
    std::function<void()> after_link_closed_hook_;
    mutable util::TtlStatusCache<Status> status_cache_;
};

std::unique_ptr<FilterWheelDriver> create_touptek_filterwheel_by_index(int device_number, int wheel_index) {
    return std::make_unique<ToupTekFilterWheelDriver>(device_number, wheel_index, std::nullopt,
                                                      ToupTekSDKWrapper::instance(), util::default_task_clock());
}

std::unique_ptr<FilterWheelDriver> create_touptek_filterwheel_by_id(int device_number, const std::string& wheel_id) {
    return std::make_unique<ToupTekFilterWheelDriver>(device_number, std::nullopt, wheel_id,
                                                      ToupTekSDKWrapper::instance(), util::default_task_clock());
}

std::unique_ptr<FilterWheelDriver> create_touptek_filterwheel_by_index(int device_number, int wheel_index,
                                                                       ToupTekSDK& sdk, util::TaskClock& clock) {
    return std::make_unique<ToupTekFilterWheelDriver>(device_number, wheel_index, std::nullopt, sdk, clock);
}

std::unique_ptr<FilterWheelDriver> create_touptek_filterwheel_by_id(int device_number, const std::string& wheel_id,
                                                                    ToupTekSDK& sdk, util::TaskClock& clock) {
    return std::make_unique<ToupTekFilterWheelDriver>(device_number, std::nullopt, wheel_id, sdk, clock);
}

void set_move_io_wait_hook_for_testing(FilterWheelDriver& driver, std::function<void()> hook) {
    if (auto* wheel = dynamic_cast<ToupTekFilterWheelDriver*>(&driver)) {
        wheel->set_move_io_wait_hook_for_testing(std::move(hook));
    }
}

void set_after_link_closed_hook_for_testing(FilterWheelDriver& driver, std::function<void()> hook) {
    if (auto* wheel = dynamic_cast<ToupTekFilterWheelDriver*>(&driver)) {
        wheel->set_after_link_closed_hook_for_testing(std::move(hook));
    }
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FilterWheelDriver& driver) {
    return dynamic_cast<ToupTekFilterWheelDriver&>(driver).consume_link_lost_at_for_testing();
}

}  // namespace alpacacore::vendor::touptek
