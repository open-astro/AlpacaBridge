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

// The connect half both Jackery drivers share: join or open the unit's JackeryLink, and hold it until the next
// Connect or Disconnect. Private to the Jackery drivers. The iFR session holder's shape (ioptron_ifr_session.h) without
// the port resolver, and with an explicit detach: the radio closes on the thread that drops the last hold (a connect
// or teardown thread), never on a getter thread that happens to hold the last shared_ptr copy.

#include <alpacacore/util/link_health.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/jackery/jackery_protocol_wrapper.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::vendor::jackery::detail {

// The state poll both drivers run (decision 0010), start to start. One status query per 5 s per unit: the sibling
// device's poll reuses a reply younger than JackeryLinkTiming::coalesce. Three failed polls latch a fault (about
// 15 s); the frame is stale after 8 s (under the contract sweep's 10 s stale step and the 30 s loss bound); the loss
// bound is util::kLinkStalenessBound, as for every polled driver.
inline constexpr std::chrono::seconds kStatePollPeriod{5};
inline constexpr int kFaultThreshold = 3;
inline constexpr std::chrono::seconds kMaxFrameAge{8};

/// The reason on_lost() gives the link when the poll's latch, not BlueZ, found the loss.
inline std::string no_reply_text() {
    return "Jackery status queries have had no valid reply for " +
           std::to_string(std::chrono::duration_cast<std::chrono::seconds>(util::kLinkStalenessBound).count()) + " s";
}

/// The poll settings both drivers share: a 5 s poll, three failed polls latch a fault, a frame is stale after 8 s.
template <typename Frame>
typename util::PolledState<Frame>::Config poll_config(const char* log_tag) {
    return {kStatePollPeriod, kFaultThreshold, kMaxFrameAge, log_tag, util::kLinkStalenessBound};
}

/// The link's fault (or the reason it was lost), else the poll's latched fault, else `fallback`.
inline std::string fault_text(const std::string& link, const std::string& latched, const std::string& fallback) {
    if (!link.empty()) return link;
    return latched.empty() ? fallback : latched;
}

/// "...0001": the only part of a serial any text carries (decision 0028 rule 11).
inline std::string serial_tail_of(const std::string& serial) {
    JackeryUnitInfo info;
    info.serial = serial;
    return info.serial_tail();
}

class JackerySessionHolder {
public:
    JackerySessionHolder(JackeryLinkConfig config, util::TaskClock& clock)
        : config_(std::move(config)), clock_(clock) {}

    JackerySessionHolder(const JackerySessionHolder&) = delete;
    JackerySessionHolder& operator=(const JackerySessionHolder&) = delete;

    /// Caller holds its driver's transition_mutex_. Drops any session it held (a lost one included), then joins the
    /// unit's live session or opens one, honouring `cancel` (the driver's connect_cancel()). The link comes back
    /// attached: publish() it, or close() it through a publish on a failed connect. Throws the operator-facing refusal.
    std::shared_ptr<JackeryLink> open(const std::atomic<bool>* cancel) {
        close();
        return JackeryLink::acquire(config_, cancel);
    }

    /// Publish the session once the driver's own connect checks have passed.
    void publish(std::shared_ptr<JackeryLink> link) { link_.store(std::move(link)); }

    /// Drop this driver's hold. The pointer leaves under stamp_mutex_ (so note_if_lost() never stamps a session this
    /// holder no longer holds); detach() runs outside it, on the caller's thread, and closes the radio when the other
    /// device holds none either.
    void close() {
        std::shared_ptr<JackeryLink> old;
        {
            std::lock_guard<std::mutex> lock(stamp_mutex_);
            old = link_.exchange(nullptr);
        }
        if (old) old->detach();
    }

    /// The held session, possibly lost. Never waits on the wire.
    std::shared_ptr<JackeryLink> current() const { return link_.load(); }

    /// Held and not lost. Lock-free and never stamps: Connected reads it (decision 0016 rule 3).
    bool alive() const {
        const auto link = link_.load();
        return link && link->link_alive();
    }

    /// Decision 0009 rule 3: this device's loss stamp, on the task clock, first detection wins. Each device holds its
    /// own, so the sibling's loss of the shared session is stamped by this device too, when one of its operations next
    /// finds the session lost. A session this holder no longer holds never stamps.
    void note_if_lost() const {
        const auto link = link_.load();
        if (!link || link->link_alive()) return;
        std::lock_guard<std::mutex> lock(stamp_mutex_);
        if (link_.load() == link) link_lost_at_.note(clock_.now());
    }

    /// The relink consumes the stamp (Connect, after the old session is dropped).
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return link_lost_at_.consume(); }

    /// Runs note_if_lost() as an operation unwinds, so an operation that finds the link lost stamps it. Declare it
    /// first in the operation.
    struct LossStamp {
        const JackerySessionHolder& session;
        ~LossStamp() { session.note_if_lost(); }
    };

    /// The link's latest fault, or after a loss the reason it was lost, kept until the next Connect or Disconnect
    /// drops the session (decision 0009 rule 5). Empty when nothing is held.
    std::string link_fault() const {
        const auto link = link_.load();
        return link ? link->link_fault() : std::string();
    }

    /// The serial this holder joins, upper-cased (the registry key).
    const std::string& serial() const { return config_.serial; }

private:
    const JackeryLinkConfig config_;
    util::TaskClock& clock_;
    mutable util::LinkLostStamp link_lost_at_;
    // Orders note_if_lost()'s stamp against close(); only link_lost_at_'s own mutex is taken under it, no I/O. A leaf.
    mutable std::mutex stamp_mutex_;
    std::atomic<std::shared_ptr<JackeryLink>> link_;
};

}  // namespace alpacacore::vendor::jackery::detail
