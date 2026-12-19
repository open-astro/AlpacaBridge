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

// JackeryLink: the one Bluetooth session to one power station, shared by its SafetyMonitor and its Switch (the iFR
// rendezvous shape, ioptron_ifr_protocol_wrapper.h, without the registry lock held across the open). Decision 0028
// owns the Bluetooth rules; decision 0005 rule 6 puts every wire deadline here on steady_clock.

#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/jackery/jackery_ble.h>
#include <alpacacore/vendor/jackery/jackery_protocol.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace alpacacore::vendor::jackery {

/// Wire budgets, steady_clock (decision 0005 rule 6). Rig 2026-12-08 (stellavita, BlueZ 5.82): a connect took 15 to
/// 26 s with 30 to 48 le-connection-abort-by-local failures before a hold, hence 60 s and 128 attempts.
struct JackeryLinkTiming {
    std::chrono::milliseconds open_budget{60000};  // the whole open, retries included
    int max_connect_attempts = 128;
    std::chrono::milliseconds scan_window{30000};  // per scan; no usable advert in it refuses the Connect. Rig
                                                   // 2026-12-10: the unit's full advert came and went for minutes
    std::chrono::milliseconds retry_pause{250};
    std::chrono::milliseconds reply_timeout{5000};  // the app's 5 s
    std::chrono::milliseconds coalesce{2000};       // task-clock window in which a sibling's reply is reused
};

struct JackeryLinkConfig {
    std::string serial;          // jackery_serial_valid(), upper-cased: the registry key
    JackeryBleFactory make_ble;  // production: [] { return make_bluez_jackery_ble(); }
    JackeryLinkTiming timing;
};

/// What the open learned; fixed for the session. No GUID and no key.
struct JackeryUnitInfo {
    std::string serial;  // the full serial: never put in a text (Description shows serial_tail())
    std::string address;
    std::uint16_t model_code = 0;
    std::string model;      // "Explorer 1000 v2"
    std::uint16_t mtu = 0;  // as BlueZ reported it at connect, 0 when absent; informational (logged at DEBUG only)

    /// "..." and the last four characters of the serial ("...0001"); the serial itself when shorter.
    std::string serial_tail() const { return serial.size() <= 4 ? serial : "..." + serial.substr(serial.size() - 4); }
};

/**
 * The one Bluetooth session to one power station, shared by its SafetyMonitor and Switch.
 *
 * acquire() returns an ATTACHED link: the live one for the serial, the one another device is opening (waited for in
 * 50 ms slices that honour `cancel`), or a new one this caller opens WITHOUT holding the registry lock. The radio
 * closes when the last attached holder calls detach(), on that holder's (connect/teardown) thread; ~JackeryLink does
 * no I/O, so a getter thread holding the last shared_ptr copy only frees memory.
 *
 * Lock order: the registry mutex (inside acquire() only, never across a wait or I/O) -> io_mutex_ (the per-link wire
 * lock of decision 0016; the opener holds it for the whole open) -> leaves (open state, holds, fault).
 */
class JackeryLink {
public:
    /// Throws NotConnected with an operator text (no key, GUID or full serial) when the open fails, or the
    /// connect-cancel text when *cancel was set.
    static std::shared_ptr<JackeryLink> acquire(const JackeryLinkConfig& config, const std::atomic<bool>* cancel);

    /// holds - 1; at zero the link is closed and the radio disconnected under the I/O lock, on the caller's thread.
    void detach() noexcept;

    const JackeryUnitInfo& info() const noexcept;

    /// !lost: lock-free, never stamps, never touches the seam.
    bool link_alive() const noexcept;

    /// The latest fault or loss reason (a leaf lock); kept after a loss.
    std::string link_fault() const;

    /// The probe body. Takes the I/O lock; NotConnected once lost. Drains pushes; reuses a reply younger than
    /// timing.coalesce on `now` (the caller's task clock); else writes the one status query and reassembles the reply
    /// within reply_timeout. Throws DriverException for a failed exchange (timeout, code != 0, unparsable, no `rb`),
    /// NotConnected after marking the link lost on BleError::Gone.
    JackeryStatus status(util::TaskClock::clock::time_point now);

    /// The PolledState on_lost hook; idempotent; closes the radio under the I/O lock.
    void declare_link_lost(const std::string& reason);

    ~JackeryLink();
    JackeryLink(const JackeryLink&) = delete;
    JackeryLink& operator=(const JackeryLink&) = delete;

    struct OpenTag {
        explicit OpenTag() = default;
    };
    /// Not opened yet: only acquire() builds one (through make_shared, hence public behind the tag).
    JackeryLink(OpenTag, JackeryLinkConfig config);

private:
    class Impl;  // codec state, ble_, key, merged map, salt, assemblers, locks
    std::unique_ptr<Impl> impl_;
};

/// Drops every registry entry (tests only; call with no link attached).
void reset_jackery_link_registry_for_testing();

/// Test seam (#3371): runs on the thread of an acquire() that found another caller's open under way, before it waits for
/// that open, so a case can open and close the link in that window. Pass an empty function to clear it.
void set_jackery_waiter_hook_for_testing(std::function<void()> hook);

}  // namespace alpacacore::vendor::jackery
