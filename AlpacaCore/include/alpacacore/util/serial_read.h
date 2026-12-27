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

// The read loop above util::tty_read(): read a reply to its terminator, its
// length, an idle gap or the first of a terminator and an idle gap, drop the
// bytes the protocol ignores, cap the length,
// keep one steady_clock deadline (late_byte_grace may run past it) and
// classify a hangup.
//
// read_until() reads a tty fd (SerialLink::fd()) through tty_read();
// read_until_socket() reads a TCP fd through recv(). Both share one private
// template, so the loop exists once. They are two concrete overloads and not a
// transport parameter on purpose (decision 0013 section 7: no ByteChannel).
//
// The helper classifies and reports; it never decides policy. It does not
// latch, close, throw or sleep, and it does not flush or delay: a wrapper
// flushes before its command, waits its command delay and turns the outcome
// into its own exception or latch. It calls no raw read(), so the port
// ownership gate needs no exemption for it (decision 0017 rules 5 and 9).
//
// Bytes are read one at a time, so bytes after the stop condition stay in the
// fd for the next read.
//
// ReadSpec::cancel lets another thread end a read in flight (a disconnect that
// must not wait out a silent device's timeout, issue #2070): the loop checks the
// flag between waits of at most ReadSpec::cancel_poll and reports Cancelled. The
// caller decides what that means; the helper still never throws or closes. The
// late-byte grace wait below checks it too, so a caller that sets cancel must
// handle Cancelled from a read that already timed out, not only from the main loop.
//
// ReadSpec::late_byte_grace keeps the old loops' rule for a reply that is
// still arriving when its timeout runs out: the byte in flight settles it (a
// late '#' ends its own reply instead of answering the next command). It is
// read-loop behaviour, not policy: the wrapper still turns the outcome into
// its own exception or latch.

#include <alpacacore/util/serial_link.h>
#include <poll.h>
#include <sys/socket.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::util {

/// poll() until @p deadline. A signal (EINTR) does not end the wait: a stop and continue of the process, or a handler,
/// says nothing about the fds (#4069).
inline int poll_until(struct pollfd* fds, std::size_t count, std::chrono::steady_clock::time_point deadline) {
    int ready = 0;
    do {
        ready = ::poll(fds, static_cast<nfds_t>(count), detail::wait_ms_until(deadline));
    } while (ready < 0 && errno == EINTR);
    return ready;
}

struct ReadSpec {
    enum class Stop : std::uint8_t {
        Terminator,  ///< any byte of `terminators` ends the read (kept in the result)
        Length,      ///< `length` kept bytes end the read; `length` 0 ends it at once, reading nothing
        IdleGap,     ///< `idle_gap` of silence after the first kept byte ends the read
        /// Terminator and IdleGap together: a byte of `terminators` ends the read
        /// (kept, outcome Terminator), and so does `idle_gap` of silence after
        /// the first kept byte (outcome Idle). For a reply whose terminator is optional.
        TerminatorOrIdleGap,
    };
    Stop stop = Stop::Terminator;
    std::string terminators = "#";
    std::size_t length = 0;
    std::chrono::milliseconds idle_gap{100};
    /// Bytes dropped on arrival, in every mode (a Length read included, so an
    /// ack read skips a stray CR/LF). Empty for binary data.
    std::string skip = "\r\n";
    /// A reply may hold at most this many kept bytes: reaching it without
    /// stopping is Overflow. A Length or Terminator hit on that same byte wins.
    std::size_t max_len = 256;
    /// Timeout if no kept byte arrives in this window (the deadline still applies).
    std::optional<std::chrono::milliseconds> first_byte_timeout;
    /// The byte in flight when the read times out settles it, as the last read
    /// of a byte-at-a-time loop did (issue #1686). Once the deadline or
    /// first_byte_timeout passes, the read waits up to this long for one more
    /// kept byte. In a Terminator or TerminatorOrIdleGap read a terminator is
    /// kept and ends the read (outcome Terminator), and any other byte is kept
    /// and the outcome stays Timeout, so a whole late reply is not taken. In a
    /// Length read each byte that comes within this long of the last is kept,
    /// so a payload in flight is read whole (outcome Length once complete).
    /// A hangup in that wait is LinkDead. Unset: the read ends at the deadline.
    /// The grace does not check max_len. A text read keeps at most one more
    /// byte, and the grace only follows a read that stopped below max_len, so
    /// it never ends above it; a Length read is bounded by `length` instead.
    /// The read can end up to one grace past the deadline, and a Length read
    /// up to one grace per payload byte past it (the grace restarts each byte).
    std::optional<std::chrono::milliseconds> late_byte_grace;
    /// Another thread sets it to end the read early (outcome Cancelled, `bytes`
    /// holds what arrived). Read between waits, each at most `cancel_poll` long,
    /// and before the first; null: the read is never cancelled.
    const std::atomic<bool>* cancel = nullptr;
    std::chrono::milliseconds cancel_poll{20};
};

enum class ReadOutcome : std::uint8_t {
    Terminator,
    Length,
    Idle,
    Timeout,    ///< the deadline or first_byte_timeout passed; `bytes` holds what arrived;
                ///< `err` is non-zero when the read failed with an errno that is not a hangup
    Overflow,   ///< max_len reached without stopping
    LinkDead,   ///< the line is gone; `err` holds the errno
    Cancelled,  ///< ReadSpec::cancel was set before the read stopped; `bytes` holds what arrived
};

struct ReadResult {
    std::string bytes;
    ReadOutcome outcome = ReadOutcome::Timeout;
    int err = 0;
};

namespace detail {

inline bool cancelled(const ReadSpec& spec) { return spec.cancel != nullptr && spec.cancel->load(); }

/// The wait for the next byte: until @p t, cut to ReadSpec::cancel_poll when the read can be cancelled.
inline int read_wait_ms(const ReadSpec& spec, std::chrono::steady_clock::time_point t) {
    const int wait = wait_ms_until(t);
    if (spec.cancel == nullptr) return wait;
    return std::min(wait, static_cast<int>(std::max<std::chrono::milliseconds::rep>(spec.cancel_poll.count(), 1)));
}

inline bool tty_hangup_errno(int e) { return is_serial_loss_errno(e); }  // the one serial rule (#2262)
inline bool socket_hangup_errno(int e) {
    return e == ENOTCONN || e == ECONNRESET || e == EPIPE || e == ENOTSOCK || e == EBADF;
}

/// One byte from a socket, waiting at most @p timeout_ms: 1, 0 on timeout, -1
/// with errno set. An orderly close by the peer is -1 / ECONNRESET.
inline ssize_t socket_read_byte(int fd, char* c, int timeout_ms) {
    struct pollfd pfd {};
    pfd.fd = fd;
    pfd.events = POLLIN;
    const int pr = poll_until(&pfd, 1, std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms));
    if (pr < 0) return -1;
    if (pr == 0) return 0;
    if ((pfd.revents & POLLNVAL) != 0) {
        errno = EBADF;
        return -1;
    }
    // Callers hold their wrapper mutex across I/O. This recv cannot block:
    // MSG_DONTWAIT, and poll() just reported data (or it returns EAGAIN at once).
    // NOLINTNEXTLINE(clang-analyzer-unix.BlockInCriticalSection): MSG_DONTWAIT after poll()
    const ssize_t n = ::recv(fd, c, 1, MSG_DONTWAIT);
    if (n == 1) return 1;
    if (n == 0) {
        errno = ECONNRESET;
        return -1;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
    return -1;
}

/// The wait after a timed-out read: @p grace is ReadSpec::late_byte_grace.
/// @p res holds the timed-out read; the late byte, if any, is added to it.
template <typename ReadByte, typename IsHangup>
void read_late_byte(ReadByte& read_byte, IsHangup& is_hangup, const ReadSpec& spec, bool terminator_stop,
                    std::chrono::milliseconds grace, ReadResult& res) {
    using Clock = std::chrono::steady_clock;
    auto until = Clock::now() + grace;
    for (;;) {
        if (cancelled(spec)) {
            res.outcome = ReadOutcome::Cancelled;
            return;
        }
        char c = 0;
        const ssize_t r = read_byte(&c, read_wait_ms(spec, until));
        if (r < 0) {
            if (errno == EINTR) continue;
            res.err = errno;
            if (is_hangup(res.err)) res.outcome = ReadOutcome::LinkDead;
            return;
        }
        if (r == 0) {
            if (Clock::now() >= until) return;
            continue;
        }
        // A skipped byte (CR/LF) does not restart the grace, so the wait stays bounded.
        if (spec.skip.find(c) != std::string::npos) continue;
        res.bytes += c;
        if (terminator_stop && spec.terminators.find(c) != std::string::npos) {
            res.outcome = ReadOutcome::Terminator;
            return;
        }
        if (spec.stop != ReadSpec::Stop::Length) return;
        if (res.bytes.size() >= spec.length) {
            res.outcome = ReadOutcome::Length;
            return;
        }
        until = Clock::now() + grace;
    }
}

/// The loop. @p read_byte is `ssize_t(char*, int timeout_ms)` with tty_read's contract. The result is a parameter
/// that callers leave at its default: a local returned by NRVO leaves its exception cleanup alone on the closing
/// brace, which gcov counts as a line no test runs (#2896).
template <typename ReadByte, typename IsHangup>
ReadResult read_until_impl(ReadByte read_byte, IsHangup is_hangup, const ReadSpec& spec,
                           std::chrono::steady_clock::time_point deadline, ReadResult res = {}) {
    using Clock = std::chrono::steady_clock;
    // Zero bytes to read: done before reading one, so no byte is taken from
    // the next reply. Without this the first byte, on time or in the grace,
    // would meet `size() >= 0` and be kept.
    if (spec.stop == ReadSpec::Stop::Length && spec.length == 0) {
        res.outcome = ReadOutcome::Length;
        return res;
    }
    const bool idle_stop = spec.stop == ReadSpec::Stop::IdleGap || spec.stop == ReadSpec::Stop::TerminatorOrIdleGap;
    const bool terminator_stop =
        spec.stop == ReadSpec::Stop::Terminator || spec.stop == ReadSpec::Stop::TerminatorOrIdleGap;
    const bool has_first_limit = spec.first_byte_timeout.has_value();
    const Clock::time_point first_limit =
        Clock::now() + (has_first_limit ? *spec.first_byte_timeout : std::chrono::milliseconds::zero());
    Clock::time_point last_kept = Clock::now();
    for (;;) {
        // The next instant something other than a byte ends the read.
        auto limit = deadline;
        if (res.bytes.empty()) {
            if (has_first_limit && first_limit < limit) limit = first_limit;
        } else if (idle_stop && last_kept + spec.idle_gap < limit) {
            limit = last_kept + spec.idle_gap;
        }
        if (cancelled(spec)) {
            res.outcome = ReadOutcome::Cancelled;
            return res;
        }
        char c = 0;
        const ssize_t r = read_byte(&c, read_wait_ms(spec, limit));
        if (r < 0) {
            if (errno == EINTR) continue;
            res.err = errno;
            res.outcome = is_hangup(res.err) ? ReadOutcome::LinkDead : ReadOutcome::Timeout;
            return res;
        }
        if (r == 0) {
            const auto now = Clock::now();
            if (!res.bytes.empty() && idle_stop && now >= last_kept + spec.idle_gap) {
                res.outcome = ReadOutcome::Idle;
                return res;
            }
            if (now >= limit) {
                res.outcome = ReadOutcome::Timeout;
                if (spec.late_byte_grace.has_value()) {
                    read_late_byte(read_byte, is_hangup, spec, terminator_stop, *spec.late_byte_grace, res);
                }
                return res;
            }
            continue;
        }
        if (spec.skip.find(c) != std::string::npos) continue;
        res.bytes += c;
        last_kept = Clock::now();
        if (terminator_stop && spec.terminators.find(c) != std::string::npos) {
            res.outcome = ReadOutcome::Terminator;
            return res;
        }
        if (spec.stop == ReadSpec::Stop::Length && res.bytes.size() >= spec.length) {
            res.outcome = ReadOutcome::Length;
            return res;
        }
        if (res.bytes.size() >= spec.max_len) {
            res.outcome = ReadOutcome::Overflow;
            return res;
        }
    }
}

// Record a lost link and return the result of the read on its fd.
inline ReadResult noted_on_link(SerialLink& link, ReadResult&& res) {
    if (res.outcome == ReadOutcome::LinkDead) link.note_error(res.err);
    return std::move(res);
}

}  // namespace detail

/// Read from the tty @p tty_fd (non-blocking, as SerialLink keeps it) until
/// @p spec says stop or @p deadline passes. Hangup errnos: EIO, ENXIO, ENODEV, EBADF.
inline ReadResult read_until(int tty_fd, const ReadSpec& spec, std::chrono::steady_clock::time_point deadline) {
    return detail::read_until_impl([tty_fd](char* c, int timeout_ms) { return tty_read(tty_fd, c, 1, timeout_ms); },
                                   detail::tty_hangup_errno, spec, deadline);
}

/// read_until() on @p link's fd that also feeds the link's loss verdict
/// (issue #2262): a LinkDead outcome on an open link sets link.lost() before
/// the return. The helper still never closes or throws; the wrapper decides.
inline ReadResult read_until(SerialLink& link, const ReadSpec& spec, std::chrono::steady_clock::time_point deadline) {
    return detail::noted_on_link(link, read_until(link.fd(), spec, deadline));
}

/// An errno that says the TCP connection itself is gone (decision 0009 rule 2a): ENOTCONN, ECONNRESET, EPIPE,
/// ENOTSOCK, EBADF. The one list for a read (read_until_socket) and a send (send_all). EHOSTUNREACH, ENETUNREACH
/// and a timeout report reachability, not a gone connection: they are not in it.
inline bool socket_hangup_errno(int e) { return detail::socket_hangup_errno(e); }

/// Read one byte already queued on a stream socket, waiting up to timeout_ms for the first byte.
/// Returns 1 for a byte, 0 for silence and -1 with errno for an error (including ECONNRESET on EOF).
using detail::socket_read_byte;

/// The same read over a connected stream socket. Hangup errnos: socket_hangup_errno();
/// the peer closing the stream reports ECONNRESET.
inline ReadResult read_until_socket(int socket_fd, const ReadSpec& spec,
                                    std::chrono::steady_clock::time_point deadline) {
    return detail::read_until_impl(
        [socket_fd](char* c, int timeout_ms) { return detail::socket_read_byte(socket_fd, c, timeout_ms); },
        detail::socket_hangup_errno, spec, deadline);
}

}  // namespace alpacacore::util
