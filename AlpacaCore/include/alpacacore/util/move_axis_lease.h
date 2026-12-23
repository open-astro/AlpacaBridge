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

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::util {

/// The telescope Action that sets and reads a client's MoveAxis lease (open-astro#2771). Matched case-insensitively.
inline constexpr std::string_view kMoveAxisLeaseAction = "moveaxislease";

/**
 * @brief The per-client MoveAxis lease book of one telescope (open-astro#2771).
 *
 * A client opts in with the `moveaxislease` Action: it names a renewal interval (1 to 30 s), and from then on each
 * `MoveAxis(axis, rate != 0)` it sends must be sent again within that interval, or the axis is stopped. Only a
 * MoveAxis from the same client (the router's address + ClientID key) renews it; any other client's requests,
 * polling included, do not. Without a lease nothing changes: ASCOM MoveAxis runs until it is stopped.
 *
 * The book also records which axes are running under MoveAxis at all, leased or not, so the client-silence watchdog
 * can use its shorter MoveAxis interval (kMoveAxisSilenceStopInterval) while one runs and the configured one for a
 * GoTo.
 *
 * Clock-free and I/O-free: every call takes the caller's time, and the book never calls a driver. Its mutex is a
 * leaf, taken by nothing else and never held across a driver call; take_expired() hands back the axes to stop and
 * the caller stops them after it returns.
 */
class MoveAxisLeaseBook {
public:
    /// The renewal intervals a client may set, in seconds (the maintainer's decision on #2771). 0 clears a lease.
    static constexpr int kMinLeaseSeconds = 1;
    static constexpr int kMaxLeaseSeconds = 30;
    /// At most this many clients hold a lease on one telescope at once: the key is client-supplied on an
    /// unauthenticated LAN surface (decision 0007), so the book is bounded like the Connected registry is.
    static constexpr std::size_t kMaxLeasedClients = 256;
    /// Axis 0 (primary), 1 (secondary) and 2 (tertiary), as ASCOM MoveAxis numbers them.
    static constexpr int kAxes = 3;

    /// An axis whose lease ran out: the axis to stop and the client whose lease it was.
    struct Expired {
        int axis = 0;
        std::string client;
    };

    /**
     * @brief Set @p client's lease to @p seconds (1..30), or clear it with 0.
     *
     * Clearing also drops every axis entry that lease created, so an axis that client left moving runs on as an
     * unleased MoveAxis. The range is checked by the caller (it owns the InvalidValue text).
     * @return false when the book already holds kMaxLeasedClients other leases and this one was not set.
     */
    bool set_lease(const std::string& client, int seconds) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (seconds <= 0) {
            leases_.erase(client);
            for (auto& entry : entries_) {
                if (entry && entry->client == client) {
                    entry.reset();
                }
            }
            return true;
        }
        if (leases_.find(client) == leases_.end() && leases_.size() >= kMaxLeasedClients) {
            return false;
        }
        leases_[client] = seconds;
        return true;
    }

    /// The clients that hold a lease, so the caller can clear those of clients that are gone.
    std::vector<std::string> leased_clients() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::vector<std::string> clients;
        clients.reserve(leases_.size());
        for (const auto& lease : leases_) {
            clients.push_back(lease.first);
        }
        return clients;
    }

    /// The lease @p client has set, in seconds; 0 when it has none.
    int lease_seconds(const std::string& client) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto found = leases_.find(client);
        return found == leases_.end() ? 0 : found->second;
    }

    /**
     * @brief The generation to pass to note_move_axis() for a MoveAxis about to be sent.
     *
     * Read before the driver call: a note_motion_ended() that lands while the MoveAxis is in the driver (an
     * AbortSlew or a GoTo from another client) moves the generation on. The late note then gets no lease, so a lease
     * can never be granted to a MoveAxis that a later stop or GoTo already replaced, but a non-zero rate still marks
     * the axis running, so the MoveAxis silence interval applies to it (#2855).
     */
    std::uint64_t generation() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return generation_;
    }

    /**
     * @brief Record a MoveAxis that the driver accepted.
     *
     * A non-zero @p rate marks the axis as running under MoveAxis. When @p client holds a lease the axis gets the
     * deadline now + lease (a renewal moves it); a MoveAxis from a client with no lease drops the axis entry, since
     * that client now drives the axis. A zero rate marks the axis stopped and drops its entry. Ignored for an axis
     * outside 0..2. When note_motion_ended() ran after @p generation was read, a non-zero rate only marks the axis
     * running, with no lease: the MoveAxis may have reached the mount after that stop (open-astro#2855).
     */
    void note_move_axis(const std::string& client, int axis, double rate, std::chrono::steady_clock::time_point now,
                        std::uint64_t generation) {
        if (axis < 0 || axis >= kAxes) {
            return;
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto index = static_cast<std::size_t>(axis);
        noted_[index] = ++notes_;
        if (generation != generation_) {
            if (rate != 0.0) {
                running_[index] = true;
            }
            return;
        }
        auto& entry = entries_[index];
        if (rate == 0.0) {
            running_[index] = false;
            entry.reset();
            return;
        }
        running_[index] = true;
        const auto lease = leases_.find(client);
        if (lease == leases_.end()) {
            entry.reset();
            return;
        }
        entry = Entry{client, now + std::chrono::seconds(lease->second)};
    }

    /**
     * @brief Every MoveAxis has ended: AbortSlew, Park, FindHome, a slew, or a disconnect.
     *
     * Drops every axis entry and running flag, so an expiry never stops a GoTo that followed a leased MoveAxis.
     * The leases themselves stay; they belong to the clients, not to a motion.
     */
    void note_motion_ended() { note_motion_ended_through(std::numeric_limits<std::uint64_t>::max()); }

    /**
     * @brief The note count to pass to note_motion_ended_through() for a stop about to be sent (open-astro#2922).
     */
    std::uint64_t notes() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return notes_;
    }

    /**
     * @brief A stop sent after notes() returned @p notes ended every MoveAxis noted up to then (open-astro#2922).
     *
     * As note_motion_ended(), but an axis noted after @p notes keeps its running flag and entry: that MoveAxis may
     * have reached the mount after the stop. Keeping them is the safe side: the shorter silence interval and the
     * lease expiry still stand behind it.
     */
    void note_motion_ended_through(std::uint64_t notes) {
        const std::lock_guard<std::mutex> lock(mutex_);
        ++generation_;
        for (std::size_t index = 0; index < entries_.size(); ++index) {
            if (noted_[index] <= notes) {
                running_[index] = false;
                entries_[index].reset();
            }
        }
    }

    /**
     * @brief The driver itself stopped @p axis: its MoveAxis cap fired (open-astro#2856).
     *
     * Drops that axis's running flag and entry, as MoveAxis(axis, 0) does; the other axes and the generation stay.
     * The driver calls it under its own state lock, where a renewal MoveAxis supersedes the cap, so a renewal is
     * always noted after it. Ignored for an axis outside 0..2.
     */
    void note_axis_stopped(int axis) {
        if (axis < 0 || axis >= kAxes) {
            return;
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        running_[static_cast<std::size_t>(axis)] = false;
        entries_[static_cast<std::size_t>(axis)].reset();
    }

    /// Drops every lease, entry and running flag: the device itself disconnected.
    void clear() {
        const std::lock_guard<std::mutex> lock(mutex_);
        ++generation_;
        leases_.clear();
        running_.fill(false);
        for (auto& entry : entries_) {
            entry.reset();
        }
    }

    /**
     * @brief The axes whose lease deadline is at or before @p now, dropped from the book.
     *
     * Each is returned once: the axis also stops counting as running, since the caller stops it next.
     */
    std::vector<Expired> take_expired(std::chrono::steady_clock::time_point now) {
        std::vector<Expired> expired;
        const std::lock_guard<std::mutex> lock(mutex_);
        for (std::size_t index = 0; index < entries_.size(); ++index) {
            auto& entry = entries_[index];
            if (entry && entry->deadline <= now) {
                expired.push_back({static_cast<int>(index), entry->client});
                entry.reset();
                running_[index] = false;
            }
        }
        return expired;
    }

    /// True while any axis runs under a MoveAxis the book has seen started and not ended.
    bool move_axis_running() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        for (const bool running : running_) {
            if (running) {
                return true;
            }
        }
        return false;
    }

private:
    struct Entry {
        std::string client;
        std::chrono::steady_clock::time_point deadline;
    };

    mutable std::mutex mutex_;
    std::map<std::string, int> leases_;
    std::array<std::optional<Entry>, kAxes> entries_{};
    std::array<bool, kAxes> running_{};
    std::uint64_t generation_ = 0;
    std::uint64_t notes_ = 0;                   // note_move_axis() calls so far
    std::array<std::uint64_t, kAxes> noted_{};  // notes_ at each axis's last note
};

}  // namespace alpacacore::util
