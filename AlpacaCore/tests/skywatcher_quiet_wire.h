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

// A silent Sky-Watcher board without the wire waits in real time (#3274), for
// the cases that mute a fake board (FakeSkyWatcherSerialBoard::set_muted,
// FakeSkyWatcherMount::set_silent) or close it, and count what the driver does
// about the silence. It is the wrapper's own OS-call seam
// (SkyWatcherOsCalls, #2889), so the production wire code runs unchanged.

#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace alpacacore::test::skywatcher_wire {

namespace sw = alpacacore::vendor::skywatcher;

// While `quiet` is set the case's board answers nothing (muted, silent, or its
// socket gone), so a wait on the wire can only end with nothing read: the seam
// polls for at most kQuietPollMs instead of the wrapper's budget, and a byte
// that did arrive or an error the kernel queued (the ECONNREFUSED of a closed
// UDP port) still comes back at once. The wrapper then reaches the same
// timeout, settle drain and resync verdicts it would have, sooner. Over UDP
// those waits loop on SkyWatcherOsCalls::now until their deadline, so `now`
// also moves on by each receive timeout the seam did not wait. With `quiet`
// clear every call is the real one. A case that uses it must not be about how
// long a wire wait lasts. The wire must outlive the wrapper whose seam it is.
inline constexpr int kQuietPollMs = 5;

struct QuietWire {
    std::atomic<bool> quiet{false};
    std::atomic<std::int64_t> skipped_ns{0};

    sw::SkyWatcherOsCalls os() {
        sw::SkyWatcherOsCalls calls;
        calls.poll = [this](int fd, short events, int timeout_ms) {
            pollfd pfd{};
            pfd.fd = fd;
            pfd.events = events;
            const bool shorten = quiet.load() && events == POLLIN && timeout_ms > kQuietPollMs;
            return ::poll(&pfd, 1, shorten ? kQuietPollMs : timeout_ms);
        };
        calls.recv = [this](int fd, char* buf, std::size_t len, int flags) -> std::ptrdiff_t {
            if (!quiet.load() || (flags & MSG_DONTWAIT) != 0) {
                return ::recv(fd, buf, len, flags);
            }
            timeval tv{};
            socklen_t tv_len = sizeof(tv);
            ::getsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, &tv_len);
            const auto timeout = std::chrono::seconds(tv.tv_sec) + std::chrono::microseconds(tv.tv_usec);
            pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, kQuietPollMs) == 0) {
                skipped_ns.fetch_add(std::chrono::duration_cast<std::chrono::nanoseconds>(timeout).count());
                errno = EAGAIN;
                return -1;
            }
            return ::recv(fd, buf, len, flags | MSG_DONTWAIT);
        };
        calls.now = [this] { return std::chrono::steady_clock::now() + std::chrono::nanoseconds(skipped_ns.load()); };
        return calls;
    }
};

// A wrapper on `wire`'s seam, for a driver factory's protocol argument.
inline std::unique_ptr<sw::SkyWatcherProtocolWrapper> quiet_wire_wrapper(QuietWire& wire) {
    return std::make_unique<sw::SkyWatcherProtocolWrapper>(sw::SkyWatcherProtocolWrapper::SerialRead{},
                                                           sw::SkyWatcherProtocolWrapper::SerialWrite{},
                                                           sw::SkyWatcherProtocolWrapper::UdpSend{}, wire.os());
}

}  // namespace alpacacore::test::skywatcher_wire
