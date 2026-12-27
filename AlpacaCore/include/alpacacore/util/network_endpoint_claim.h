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

// The process-wide TCP endpoint claim of the mount wrappers that take one: the ZWO AM mount
// (zwo_mount_protocol_wrapper.cpp, where it was file-local until a second wrapper needed it) and the Rainbow Astro
// RST/MC mount (rainbowastro_protocol_wrapper.cpp). Decision 0013 section 3: shared code moves into a small class
// under util/ once a second wrapper needs it. The algorithm is ZWO's, unchanged: its Auto link is an ExclusiveLink,
// its explicit link a SharedLink, and the caller names its own log component.
//
// Not to be confused with util::SerialPortClaim (serial_port_registry.h, decision 0017), which covers serial port
// paths only, or the Celestron wrapper's own endpoint registry (celestron.instructions.md, "Endpoint claim").

#include <alpacacore/util/logging.h>
#include <alpacacore/util/tcp_connect.h>
#include <netinet/in.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::util {

/**
 * A process-wide claim on one IPv4 network endpoint (address and TCP port), so two configured devices of this server
 * never hold one mount's TCP endpoint at once, and an auto-detect probe never lands on an endpoint a link holds.
 *
 * Kinds:
 * - Probe: a short discovery exchange. Refused while any holder has the endpoint.
 * - ExclusiveLink: a link that must be the endpoint's only user (an auto-detected link, or a mount whose server takes
 *   one client). Refused while any holder has the endpoint.
 * - SharedLink: an explicitly configured link that keeps the caller's sharing policy: it shares with another
 *   SharedLink, is refused by an ExclusiveLink holder, and waits up to 1500 ms (or `latest`) for a Probe holder.
 *
 * Locks: the registry lock is a leaf. Under it there is only memory work: no DNS, no socket I/O, no other lock, no
 * join. Take a claim with no driver state lock held (it may wait). The destructor releases the claim.
 */
class NetworkEndpointClaim {
public:
    enum class Kind : std::uint8_t { Probe, ExclusiveLink, SharedLink };
    enum class Result : std::uint8_t { Acquired, Held, TimedOut, Cancelled };

    /// `log_component` names the caller on the one DEBUG line a wait for a probe logs ("ZWO", "RainbowAstro").
    explicit NetworkEndpointClaim(std::string log_component) : log_component_(std::move(log_component)) {}

    ~NetworkEndpointClaim() {
        auto& reg = registry();
        {
            std::lock_guard lock(reg.mutex);
            reg.holders.erase(this);
        }
        reg.released.notify_all();
    }

    NetworkEndpointClaim(const NetworkEndpointClaim&) = delete;
    NetworkEndpointClaim& operator=(const NetworkEndpointClaim&) = delete;

    /// Claims `address` as `kind`. A wait for a probe ends after 1500 ms or at `latest` (the caller's connect
    /// deadline), whichever is first; `cancelled` is checked every 50 ms. Calling it again on a claim that already
    /// holds an endpoint is not supported.
    Result claim(const sockaddr_in& address, Kind kind, const std::atomic<bool>* cancelled = nullptr,
                 std::chrono::steady_clock::time_point latest = std::chrono::steady_clock::time_point::max()) {
        auto& reg = registry();
        std::unique_lock lock(reg.mutex);
        std::optional<std::chrono::steady_clock::time_point> deadline;
        for (;;) {
            if (cancelled && cancelled->load()) return Result::Cancelled;
            bool probe = false;
            for (const auto& [owner, holder] : reg.holders) {
                if (holder.address.sin_addr.s_addr != address.sin_addr.s_addr ||
                    holder.address.sin_port != address.sin_port)
                    continue;
                if (kind != Kind::SharedLink || holder.kind == Kind::ExclusiveLink) return Result::Held;
                probe = probe || holder.kind == Kind::Probe;
            }
            // Never admit after the deadline, even if the probe released just before it.
            if (deadline && std::chrono::steady_clock::now() >= *deadline) return Result::TimedOut;
            if (!probe) {
                reg.holders.emplace(this, Holder{address, kind});
                return Result::Acquired;
            }
            if (!deadline) {
                deadline = std::min(std::chrono::steady_clock::now() + std::chrono::milliseconds(1500), latest);
                lock.unlock();
                ALPACA_LOG_DEBUG(log_component_,
                                 "Waiting up to 1500 ms for a network discovery probe to release its endpoint");
                lock.lock();
                continue;  // Logging runs unlocked; recheck before waiting or admitting a link.
            }
            // Cancellation is lock-free; bounded slices avoid needing its caller to take the registry lock.
            reg.released.wait_until(
                lock, std::min(*deadline, std::chrono::steady_clock::now() + std::chrono::milliseconds(50)));
        }
    }

private:
    struct Holder {
        sockaddr_in address;
        Kind kind;
    };
    struct Registry {
        std::mutex mutex;
        std::condition_variable released;
        std::map<const NetworkEndpointClaim*, Holder> holders;
    };
    static Registry& registry() {
        // Claims held by static objects may be released at process exit.
        static auto* r = new Registry();  // NOLINT(cppcoreguidelines-owning-memory): never destroyed (exit order)
        return *r;
    }

    std::string log_component_;
};

/// Resolves `host`:`port` to its first IPv4 address (util::lookup_tcp_host() with AF_INET), for a claim and the
/// connect that follows it. Returns "" and fills `address`, or the lookup's error text.
inline std::string resolve_ipv4_endpoint(const std::string& host, int port, sockaddr_in& address,
                                         const TcpDeadline& deadline, const std::atomic<bool>* cancel = nullptr,
                                         const TcpResolver& resolver = {}) {
    const TcpLookup lookup = lookup_tcp_host(host, port, AF_INET, deadline, cancel, resolver);
    if (!lookup.error.empty()) return lookup.error;
    std::memcpy(&address, &lookup.addresses.front().storage, sizeof(address));
    return "";
}

}  // namespace alpacacore::util
