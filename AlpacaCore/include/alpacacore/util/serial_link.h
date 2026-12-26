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

// The one way a vendor wrapper opens a serial port (issue #1202).
//
// SerialLink::open() does, in this order:
//   1. claim the port in the registry (serial_port_registry.h): a port another
//      connected driver holds is refused, a port another probe has open is
//      waited for;
//   2. open it O_RDWR | O_NOCTTY | O_NONBLOCK;
//   3. take TIOCEXCL, so another program (a GPS scanner, ModemManager, an
//      older AlpacaBridge probe) cannot open the port and retune it;
//   4. apply the caller's line settings and record what the kernel kept.
//
// The fd stays NON-BLOCKING. Every read goes through tty_read() and every
// write through tty_write_all(), both bounded with poll(). VMIN/VTIME have no
// effect on a non-blocking fd, so a retune to VMIN=1/VTIME=0 cannot park a
// reader in n_tty_read and hang Disconnect or service stop (the #1202
// WandererRotator and OnStep hangs). Some USB CDC-ACM ports ignore VTIME
// anyway (the Sky-Watcher rule in the serial-autodetect instructions); this
// makes that the only shape.
//
// When a read times out, tty_read() checks the line settings against the
// ones SerialLink recorded and puts them back if another program changed
// them, logging a warning. A retuned port therefore costs one timed-out
// reply instead of a link that never recovers (the PDH in #1202 stayed
// faulted until restart). Streaming readers that never time out (garbage
// arrives at the wrong baud) call restore_serial_line_settings() from their
// link-fault path.
//
// close() (and the destructor) releases TIOCEXCL before close(): on a tty that
// another fd keeps open (a pty fake's keep-alive, a second program) the
// exclusive flag would otherwise outlive this fd and refuse the next connect.
//
// The link also owns the verdict that it is lost (issue #2262, decision 0009
// point 2a). Its read(), write_all() and read_until(SerialLink&, ...) (in
// serial_read.h) classify every failure with is_serial_loss_errno(): EIO,
// ENXIO, ENODEV and EBADF on an open link set a lock-free latch (lost()) once
// and keep the text that set it (fault()). The wrapper still releases the
// port itself, with close() under its own I/O lock: close() keeps the verdict,
// so the fault text survives the port release until the next open (a new
// link moved in) or an explicit clear_loss() on Disconnect (decision 0009
// rule 5). The link never closes an fd under another thread's poll().
//
// A pull with no exchange under way fails nothing, so a request/response
// driver would only learn of it from the next client command (issue #3481: a
// Gemini flat panel kept Connected true for 15 s). The link therefore also
// remembers which device node it opened: the canonical path (a by-id link
// resolved once at open, so udev moving the link to another adapter is not a
// loss) and the node's device number and inode. note_unplugged() checks the
// held fd's link count and stat()s the canonical path, with no I/O on the fd
// and no wrapper lock, and latches the same verdict when the node is gone or
// that name is now another node (decision 0009 point 2a: a serial node removed
// or re-pointed). A wrapper calls it from link_alive(), so the Connected getter
// sees a pull at once.

#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_port_registry.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace alpacacore::util {

namespace detail {

struct SerialLineRecord {
    std::string port;
    struct termios applied {};
};

// fd -> the line settings SerialLink applied to it. Lets tty_read() restore a
// retuned port without every wrapper threading its SerialLink through its
// static read helpers. An entry lives exactly as long as the open fd: it is
// erased before ::close(), so a reused fd number never inherits it.
struct SerialLineRegistry {
    std::mutex mutex;
    std::map<int, SerialLineRecord> lines;
};
// Never destroyed, for the same reason as detail::serial_registry().
inline SerialLineRegistry& serial_line_registry() {
    static auto* r = new SerialLineRegistry();  // NOLINT(cppcoreguidelines-owning-memory): never destroyed (exit order)
    return *r;
}

inline bool same_line_settings(const struct termios& a, const struct termios& b) {
    return a.c_iflag == b.c_iflag && a.c_oflag == b.c_oflag && a.c_cflag == b.c_cflag && a.c_lflag == b.c_lflag &&
           cfgetispeed(&a) == cfgetispeed(&b) && cfgetospeed(&a) == cfgetospeed(&b) && a.c_cc[VMIN] == b.c_cc[VMIN] &&
           a.c_cc[VTIME] == b.c_cc[VTIME];
}

/// Whole milliseconds left to @p t, rounded up, so a wait never ends early: a
/// wait under 1 ms polls 1 ms, not 0 (a 0 returns at once and spins, #1696).
/// 0 only once @p t has passed.
inline int wait_ms_until(std::chrono::steady_clock::time_point t) {
    const auto left = t - std::chrono::steady_clock::now();
    if (left <= std::chrono::steady_clock::duration::zero()) return 0;
    return static_cast<int>(std::chrono::ceil<std::chrono::milliseconds>(left).count());
}

}  // namespace detail

/**
 * @brief Put back the line settings SerialLink applied to @p fd if another
 *        program changed them.
 * @return true if a change was found (and the restore attempted).
 *
 * A no-op for an fd SerialLink did not open. Cheap: one tcgetattr().
 */
inline bool restore_serial_line_settings(int fd) {
    // The registry lock is a leaf: held only to copy the record out. tcgetattr()
    // and tcsetattr() can park on a stalled adapter, and the lock is shared by
    // every port. The fd belongs to the caller, so it cannot be closed (and its
    // number reused) under this call; no re-check under the lock is needed.
    detail::SerialLineRecord record;
    {
        auto& reg = detail::serial_line_registry();
        std::lock_guard<std::mutex> lock(reg.mutex);
        auto it = reg.lines.find(fd);
        if (it == reg.lines.end()) return false;
        record = it->second;
    }
    struct termios now {};
    if (tcgetattr(fd, &now) != 0) return false;
    if (detail::same_line_settings(now, record.applied)) return false;
    const bool ok = tcsetattr(fd, TCSANOW, &record.applied) == 0;
    const int err = errno;
    const std::string& port = record.port;
    // Logged with no lock held.
    ALPACA_LOG_WARN("Serial", "Line settings of " + port +
                                  " were changed by another program while this driver held it; " +
                                  (ok ? std::string("restored them") : "restoring them failed: " + errno_string(err)));
    return true;
}

/**
 * @brief Test seams for tty_read() and tty_write_all(): the read() and write() they call.
 *
 * Null, the default, is the system call. No real fd makes read() report EAGAIN after poll() said it
 * was readable (another reader took the byte), or write() return 0, so those two paths have no
 * hardware-free test without them (#2896). A test installs one, and resets it to null before it ends.
 */
using TtyReadFn = ssize_t (*)(int fd, void* buf, std::size_t len);
using TtyWriteFn = ssize_t (*)(int fd, const void* buf, std::size_t len);
inline std::atomic<TtyReadFn>& tty_read_syscall_for_testing() {
    static std::atomic<TtyReadFn> fn{nullptr};
    return fn;
}
inline std::atomic<TtyWriteFn>& tty_write_syscall_for_testing() {
    static std::atomic<TtyWriteFn> fn{nullptr};
    return fn;
}

/**
 * @brief Read up to @p len bytes from @p fd, waiting at most @p timeout_ms.
 * @return bytes read (> 0); 0 when nothing arrived in time; -1 on an error
 *         (errno set). A 0 return from read() itself after poll() reported
 *         POLLHUP or POLLERR is reported as -1 with errno EIO, so a caller's
 *         "nothing yet" path cannot spin on a dead link. Without a hangup, a
 *         0 is an input flush between poll() and read() on a VMIN=0/VTIME=0
 *         port: poll and read once more, and report EIO only if the second
 *         read is also 0 (issue #4094).
 *
 * Use on a non-blocking fd (SerialLink keeps it so): a byte that another
 * reader took between poll() and read() then costs an EAGAIN and another
 * poll(), never a blocked read().
 */
inline ssize_t tty_read(int fd, void* buf, std::size_t len, int timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 0);
    bool zero_read_retried = false;
    for (;;) {
        struct pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, detail::wait_ms_until(deadline));
        if (pr < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (pr == 0) {
            const int saved = errno;
            restore_serial_line_settings(fd);
            errno = saved;
            return 0;
        }
        if ((pfd.revents & POLLNVAL) != 0) {
            errno = EBADF;
            return -1;
        }
        // Callers hold their wrapper mutex across I/O. This read cannot block: the fd is
        // non-blocking and poll() just reported data (or it returns EAGAIN at once).
        const TtyReadFn read_fn = tty_read_syscall_for_testing().load();
        // NOLINTNEXTLINE(clang-analyzer-unix.BlockInCriticalSection): non-blocking fd
        const ssize_t n = read_fn != nullptr ? read_fn(fd, buf, len) : ::read(fd, buf, len);
        if (n > 0) return n;
        if (n == 0) {
            // A real hangup reports POLLHUP or POLLERR with no data. An input flush between
            // poll() and read() on a VMIN=0/VTIME=0 port reports only POLLIN, so poll once
            // more and require a second 0 read before declaring the link dead (#4094).
            if ((pfd.revents & (POLLHUP | POLLERR)) != 0 || zero_read_retried) {
                errno = EIO;
                return -1;
            }
            zero_read_retried = true;
            continue;
        }
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
            if (detail::wait_ms_until(deadline) == 0) return 0;
            continue;
        }
        return -1;
    }
}

/**
 * @brief Write the whole of @p data to @p fd within @p timeout_ms.
 *
 * The non-blocking counterpart of write_all(): an EAGAIN (the output queue is
 * full, a flow-controlled or stalled adapter) waits on poll(POLLOUT) instead
 * of failing at once or blocking forever. Returns false on a hard error or
 * when the deadline passes (errno ETIMEDOUT).
 */
inline bool tty_write_all(int fd, const void* data, std::size_t len, int timeout_ms = 2000) {
    const auto* p = static_cast<const char*>(data);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 0);
    std::size_t total = 0;
    while (total < len) {
        const TtyWriteFn write_fn = tty_write_syscall_for_testing().load();
        const ssize_t n =
            write_fn != nullptr ? write_fn(fd, p + total, len - total) : ::write(fd, p + total, len - total);
        if (n > 0) {
            total += static_cast<std::size_t>(n);
            continue;
        }
        if (n == 0) {
            errno = EIO;
            return false;
        }
        if (errno == EINTR) continue;
        if (errno != EAGAIN && errno != EWOULDBLOCK) return false;
        const int left = detail::wait_ms_until(deadline);
        if (left == 0) {
            errno = ETIMEDOUT;
            return false;
        }
        struct pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLOUT;
        if (::poll(&pfd, 1, left) < 0 && errno != EINTR) return false;
    }
    return true;
}

/// Overload for string payloads.
inline bool tty_write_all(int fd, const std::string& data, int timeout_ms = 2000) {
    return tty_write_all(fd, data.data(), data.size(), timeout_ms);
}

/**
 * @brief Test seam for tty_drain_bounded(): what reports the transmit queue depth.
 *
 * A pty always drains, so the stalled-endpoint path (#2030) has no hardware-free test without
 * one (#2040). Null, the default, asks the kernel with TIOCOUTQ. A test installs a probe that
 * reports a queue that never empties; it returns false when the tty cannot report its queue,
 * which counts as drained, as the ioctl failure does. Set with nothing draining, and reset to
 * null before the test ends.
 */
using TtyOutqProbe = bool (*)(int fd, int& pending);
inline std::atomic<TtyOutqProbe>& tty_outq_probe_for_testing() {
    static std::atomic<TtyOutqProbe> probe{nullptr};
    return probe;
}

/**
 * @brief Waits until the tty's transmit queue is empty, at most @p timeout_ms.
 *
 * tcdrain() has no timeout: a USB CDC device whose bulk OUT endpoint has stopped taking data (a
 * Q-Focuser enumerated without its 12 V supply, #2030) parks it forever, with the port held and
 * every later connect queued behind it. This polls the queue depth (TIOCOUTQ) instead. True once
 * the queue is empty; on the deadline it discards the queued bytes (TCOFLUSH) and returns false,
 * so the caller fails the exchange. A tty whose driver cannot report its queue counts as drained.
 * Every drain in a wrapper goes through this, never a bare tcdrain()
 * (scripts/check_serial_port_ownership.py, #2038).
 *
 * A @p timeout_ms of 0 or less polls once: a queue that is not empty at that poll is flushed at
 * once and the call returns false. It never means "check without flushing"; a caller that only
 * wants the depth asks TIOCOUTQ itself (#2040; no caller passes 0 today).
 */
inline bool tty_drain_bounded(int fd, int timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 0);
    const TtyOutqProbe probe = tty_outq_probe_for_testing().load();
    int pending = 0;
    for (;;) {
        bool reported = false;
        if (probe != nullptr) {
            reported = probe(fd, pending);
            if (!reported) errno = ENOTTY;  // no ioctl ran: the log below must not show a stale errno
        } else {
            reported = ::ioctl(fd, TIOCOUTQ, &pending) == 0;
        }
        if (!reported) {
            // Fails open: a driver that cannot report its queue is not evidence of a stall.
            ALPACA_LOG_DEBUG("Serial", "TIOCOUTQ failed (" + errno_string(errno) + "); the drain counts as done");
            return true;
        }
        if (pending <= 0) return true;
        if (std::chrono::steady_clock::now() >= deadline) break;
        (void)::poll(nullptr, 0, 2);  // 2 ms, the shape of a bounded sleep on a header with poll.h
    }
    ::tcflush(fd, TCOFLUSH);
    return false;
}

/// Adjusts the line settings SerialLink applies: baud, framing, flow control.
/// VMIN/VTIME are ignored (the fd is non-blocking).
using SerialLineConfigure = std::function<void(struct termios&)>;

/**
 * @brief The one rule for a lost serial link (issue #2262, decision 0009 point 2a).
 *
 * EIO (a hangup; tty_read() reports end-of-file as EIO), ENXIO and ENODEV say the
 * device behind the fd is gone. EBADF says the fd itself is unusable, which on a
 * link we opened is our own bug, not a pulled cable: still a loss, logged as an
 * error by SerialLink. Timeouts, EAGAIN and EINTR are not.
 */
constexpr bool is_serial_loss_errno(int e) noexcept { return e == EIO || e == ENXIO || e == ENODEV || e == EBADF; }

/// The fault text a lost serial link keeps: "Serial link lost (errno N)".
inline std::string serial_link_lost_text(int err) { return "Serial link lost (errno " + std::to_string(err) + ")"; }

/// The fault text a serial link keeps when its device node went away before any I/O failed.
inline std::string serial_link_unplugged_text() { return "Serial link lost (device node gone)"; }

/**
 * @brief Test seam for SerialLink::note_unplugged(): the stat() it calls on the canonical node path.
 *
 * Null, the default, is the system call. No pty makes stat() of its /dev/pts node fail with
 * anything but ENOENT, so the "a failed stat() proves nothing" path (EACCES, ENOMEM) has no
 * hardware-free test without it. A test installs one, and resets it to null before it ends.
 */
using NodeStatFn = int (*)(const char* path, struct stat* buf);
inline std::atomic<NodeStatFn>& node_stat_syscall_for_testing() {
    static std::atomic<NodeStatFn> fn{nullptr};
    return fn;
}

/**
 * @brief Test seam for the gap between a getter's read of a latched link loss and its re-check under a lock.
 *
 * A wrapper's link_alive() (or a driver's Connected check) reads the loss with no lock, then takes the I/O or state
 * lock and checks it again: a Disconnect and a Connect that finish in between own the verdict, and the old loss must
 * not close the new connection's port. No test can stop a thread there without this (#3808). Null, the default, does
 * nothing. A test installs one (it runs with no lock held and must not throw), and resets it to null before it ends.
 */
using LinkLossRecheckGapFn = void (*)();
inline std::atomic<LinkLossRecheckGapFn>& link_loss_recheck_gap_for_testing() {
    static std::atomic<LinkLossRecheckGapFn> fn{nullptr};
    return fn;
}

/// Runs the link_loss_recheck_gap_for_testing() seam, if a test installed one. Call it with no lock held.
inline void link_loss_recheck_gap() noexcept {
    if (const LinkLossRecheckGapFn fn = link_loss_recheck_gap_for_testing().load()) fn();
}

/// 8N1, raw, no flow control, CLOCAL|CREAD, at @p baud: the shape almost every
/// wrapper builds by hand. Callers that need more (HUPCL off, RTS/CTS) start
/// from this and adjust.
inline void make_raw_8n1(struct termios& tty, speed_t baud) {
    cfmakeraw(&tty);
    cfsetispeed(&tty, baud);
    cfsetospeed(&tty, baud);
    tty.c_cflag &= ~static_cast<tcflag_t>(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tty.c_cflag |= CS8 | CLOCAL | CREAD;
    tty.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY);
}

/// Whether SerialLink::open() fails when the kernel refuses TIOCEXCL. Best
/// effort logs a warning and keeps the port (the default); Required refuses
/// it, for a link that must not share its tty (the Celestron CGX, decision
/// 0011). The general rule is best effort (decision 0017).
enum class SerialExclusive : std::uint8_t {
    BestEffort,
    Required,
};

/**
 * @brief A serial port this process owns: registry claim + fd + TIOCEXCL.
 *
 * Move-only. Thread-compatible like the int fd it replaces: the owning wrapper
 * serialises open/close against its I/O with its own mutex. The loss verdict is
 * the exception: lost() is lock-free and fault() takes only a leaf mutex, so a
 * getter can read them while another thread holds the wrapper's I/O lock.
 */
class SerialLink {
public:
    SerialLink() = default;
    ~SerialLink() { close(); }
    SerialLink(const SerialLink&) = delete;
    SerialLink& operator=(const SerialLink&) = delete;
    /// A move carries the loss verdict with the fd, so a link returned from a factory keeps it.
    SerialLink(SerialLink&& other) noexcept
        : claim_(std::move(other.claim_)), fd_(std::exchange(other.fd_, -1)), path_(std::move(other.path_)) {
        take_verdict(other);
    }
    /// A newly opened link moved in brings its clear verdict: that is how a reconnect clears the latch.
    SerialLink& operator=(SerialLink&& other) noexcept {
        if (this != &other) {
            close();
            claim_ = std::move(other.claim_);
            fd_ = std::exchange(other.fd_, -1);
            path_ = std::move(other.path_);
            take_verdict(other);
        }
        return *this;
    }

    /**
     * @brief Claim, open, lock and configure @p path.
     *
     * @param kind  Link for a connected driver, Probe for an auto-detect probe.
     * @param owner Operator-facing device name, shown to whoever is refused.
     * @param error Receives the operator-facing reason on failure. A probe
     *              refused because a connected driver holds the port gets an
     *              error too; probes normally just skip that port.
     * @param exclusive Required makes a refused TIOCEXCL a failure.
     * @return an open link, or a closed one on failure (nothing held).
     */
    static SerialLink open(const std::string& path, SerialClaimKind kind, const std::string& owner,
                           const SerialLineConfigure& configure, std::string* error = nullptr,
                           std::chrono::milliseconds probe_wait = kSerialProbeClaimWait,
                           SerialExclusive exclusive = SerialExclusive::BestEffort) {
        SerialLink link;
        auto fail = [&](const std::string& why) {
            if (error != nullptr) *error = why;
            link.close();
            return std::move(link);
        };
        SerialPortHolder holder;
        link.claim_ = SerialPortClaim::acquire(path, kind, owner, probe_wait, &holder);
        if (!link.claim_) return fail(serial_port_held_message(path, holder));
        link.path_ = path;

        link.fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (link.fd_ < 0) {
            const int err = errno;
            std::string why = "Failed to open serial port " + path + ": " + errno_string(err);
            if (err == EBUSY) why += " (another program holds it open exclusively)";
            return fail(why);
        }
        link.watch_node();
        if (::ioctl(link.fd_, TIOCEXCL) != 0) {
            if (exclusive == SerialExclusive::Required) {
                return fail("Could not lock serial port " + path + " for exclusive use: " + errno_string(errno));
            }
            ALPACA_LOG_WARN("Serial", "Could not lock " + path + " for exclusive use (" + errno_string(errno) +
                                          "); another program can still open it");
        }
        if (!link.apply(configure)) {
            return fail("Failed to configure serial port " + path + ": " + errno_string(errno));
        }
        return link;
    }

    bool is_open() const { return fd_ >= 0; }
    explicit operator bool() const { return is_open(); }
    int fd() const { return fd_; }
    /// The path as the caller passed it.
    const std::string& path() const { return path_; }
    /// The canonical path the registry holds.
    const std::string& key() const { return claim_.key(); }

    /// Change the line settings (a baud-rate step in a probe). Keeps the fd
    /// non-blocking and records the new settings for restore.
    bool reconfigure(const SerialLineConfigure& configure) { return is_open() && apply(configure); }

    /// See restore_serial_line_settings().
    bool restore_line_settings() { return is_open() && restore_serial_line_settings(fd_); }

    /**
     * @brief True while the device node at path() is still the one this fd
     *        opened. False once the adapter is unplugged (the node is gone, or
     *        it now names a different device). No I/O.
     */
    bool node_present() const {
        if (!is_open()) return false;
        struct stat held {};
        struct stat now {};
        if (::fstat(fd_, &held) != 0) return false;
        if (::stat(path_.c_str(), &now) != 0) return false;
        return held.st_rdev == now.st_rdev && held.st_nlink > 0;
    }

    /**
     * @brief Read up to @p len bytes, as tty_read(), and classify a failure.
     * @return as tty_read(): bytes read, 0 on timeout, -1 with errno set. A loss
     *         errno on an open link sets lost() before the return; errno is kept.
     */
    ssize_t read(void* buf, std::size_t len, int timeout_ms) {
        const ssize_t n = tty_read(fd_, buf, len, timeout_ms);
        if (n < 0) {
            const int err = errno;
            note_error(err);
            errno = err;
        }
        return n;
    }

    /**
     * @brief Write all of @p data, as tty_write_all(), and classify a failure.
     * @return false on an error or a timeout (errno set); a loss errno on an open
     *         link sets lost() first. errno is kept.
     */
    bool write_all(const void* data, std::size_t len, int timeout_ms = 2000) {
        if (tty_write_all(fd_, data, len, timeout_ms)) return true;
        const int err = errno;
        note_error(err);
        errno = err;
        return false;
    }
    bool write_all(const std::string& data, int timeout_ms = 2000) {
        return write_all(data.data(), data.size(), timeout_ms);
    }

    /**
     * @brief Feed one failed exchange's errno to the verdict.
     * @return true when the link is lost after this call: @p err is a loss errno
     *         on an open link (the first such error sets the latch and its text;
     *         a later one keeps them), or the link was already lost while open.
     *         A closed link never becomes lost: a late EBADF from a stale thread
     *         after the wrapper's own close() is not a new loss.
     *
     * read(), write_all() and read_until(SerialLink&, ...) call this; a wrapper
     * calls it itself only for an fd operation they do not cover.
     */
    bool note_error(int err) {
        if (!is_open()) return false;
        if (!is_serial_loss_errno(err)) return lost();
        bool first = false;
        {
            std::lock_guard<std::mutex> lock(fault_mutex_);
            if (fault_.empty() && !fault_unplugged_) fault_ = serial_link_lost_text(err);
            first = !lost_.exchange(true);
        }
        if (first && err == EBADF) {
            // Our own fd is unusable: a bug in this process, not a pulled cable (issue #2262).
            ALPACA_LOG_ERROR(
                "Serial", "The fd for " + path_ + " is no longer valid (EBADF); a driver bug, treated as a lost link");
        }
        return true;
    }

    /// Lock-free: true once a loss errno was seen on this link while it was open (a driver's Connected getter).
    bool lost() const noexcept { return lost_.load(std::memory_order_acquire); }

    /**
     * @brief Latch the loss when the device node this link opened is gone (decision 0009 point 2a).
     *
     * The node is gone when the held fd's inode has no links left (the kernel
     * removed the node; this also holds when a new device has since taken the
     * same name or pty number), or when the canonical path the link resolved at
     * open no longer exists or now names another node (device number or inode
     * differ). Either sets lost() and the fault text serial_link_unplugged_text().
     * A by-id link that moves to another adapter is not a loss: the canonical
     * node is what is watched. A stat() that fails for any other reason (EACCES,
     * ENOMEM) proves nothing and latches nothing.
     *
     * No I/O on the fd and only the leaf fault mutex, so a Connected getter may
     * call it while another thread holds the wrapper's I/O lock across an
     * exchange. A closed link never becomes lost.
     *
     * @return true only for the call that set the latch, so the caller stamps,
     *         logs and releases once; false when the node is there, the link is
     *         closed, or it was already lost.
     */
    bool note_unplugged() noexcept {
        if (lost_.load(std::memory_order_acquire)) return false;
        std::shared_ptr<const std::string> path;
        dev_t rdev{};
        ino_t ino{};
        std::uint64_t watch = 0;
        bool unlinked = false;
        {
            // Nothing in here allocates: the path is a shared copy, so the stat() below runs without the lock.
            std::lock_guard<std::mutex> lock(fault_mutex_);
            if (node_watch_ == 0 || !node_path_) return false;
            // close() clears the watch under this lock before it closes the fd, so the fd is still ours here.
            struct stat held {};
            unlinked = ::fstat(node_fd_, &held) == 0 && held.st_nlink == 0;
            path = node_path_;
            rdev = node_rdev_;
            ino = node_ino_;
            watch = node_watch_;
        }
        if (!unlinked && !node_gone(path->c_str(), rdev, ino)) return false;
        std::lock_guard<std::mutex> lock(fault_mutex_);
        // A Disconnect, a close or a relink since the copy above owns the verdict now.
        if (node_watch_ != watch || lost_.load(std::memory_order_acquire)) return false;
        // A flag, not the text: fault() builds serial_link_unplugged_text(), so the latch never allocates.
        if (fault_.empty()) fault_unplugged_ = true;
        lost_.store(true, std::memory_order_release);
        return true;
    }

    /// The text that set lost(), kept after close() until clear_loss() or a new link moved in; empty while not lost.
    std::string fault() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_unplugged_ ? serial_link_unplugged_text() : fault_;
    }

    /// Forget the verdict: an explicit Disconnect (decision 0009 rule 5). Does not close the fd.
    void clear_loss() noexcept {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_.clear();
        fault_unplugged_ = false;
        lost_.store(false, std::memory_order_release);
    }

    /// Release TIOCEXCL, close the fd and release the claim. Idempotent, never throws.
    /// Keeps the loss verdict: the port release after a loss must not erase why it was lost.
    void close() noexcept {
        {
            // After a close the node is no longer this link's: note_unplugged() latches nothing.
            std::lock_guard<std::mutex> lock(fault_mutex_);
            node_watch_ = 0;
            node_fd_ = -1;
            node_path_.reset();
        }
        if (fd_ >= 0) {
            {
                auto& reg = detail::serial_line_registry();
                std::lock_guard<std::mutex> lock(reg.mutex);
                reg.lines.erase(fd_);
            }
            (void)::ioctl(fd_, TIOCNXCL);
            (void)::close(fd_);
            fd_ = -1;
        }
        claim_.release();
    }

private:
    bool apply(const SerialLineConfigure& configure) {
        struct termios tty {};
        if (tcgetattr(fd_, &tty) != 0) return false;
        if (configure) configure(tty);
        // Non-blocking reads ignore these, but a blocking reader that reuses the
        // fd by mistake should still return rather than park.
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;
        if (tcsetattr(fd_, TCSANOW, &tty) != 0) return false;
        if (!set_nonblocking(fd_)) return false;
        struct termios kept {};
        if (tcgetattr(fd_, &kept) != 0) return false;
        auto& reg = detail::serial_line_registry();
        std::lock_guard<std::mutex> lock(reg.mutex);
        reg.lines[fd_] = detail::SerialLineRecord{path_, kept};
        return true;
    }

    // True when the canonical node @p path no longer exists or names another node than (@p rdev, @p ino). A stat()
    // that fails for any other reason (EACCES, ENOMEM) proves nothing: false.
    static bool node_gone(const char* path, dev_t rdev, ino_t ino) noexcept {
        struct stat now {};
        const NodeStatFn stat_fn = node_stat_syscall_for_testing().load();
        if ((stat_fn != nullptr ? stat_fn(path, &now) : ::stat(path, &now)) == 0) {
            return now.st_rdev != rdev || now.st_ino != ino;
        }
        return errno == ENOENT || errno == ENOTDIR;
    }

    // Remember the node the fd opened, for note_unplugged(): its canonical path (a by-id link resolved now, so the
    // link moving later is not a loss), device number and inode. A failed fstat() leaves the watch off.
    void watch_node() {
        struct stat held {};
        if (::fstat(fd_, &held) != 0) return;
        auto canonical = std::make_shared<std::string>(path_);
        if (char* resolved = ::realpath(path_.c_str(), nullptr)) {
            *canonical = resolved;
            std::free(resolved);
        }
        static std::atomic<std::uint64_t> next_watch{1};
        std::lock_guard<std::mutex> lock(fault_mutex_);
        node_fd_ = fd_;
        node_path_ = std::move(canonical);
        node_rdev_ = held.st_rdev;
        node_ino_ = held.st_ino;
        node_watch_ = next_watch.fetch_add(1);
    }

    void take_verdict(SerialLink& other) noexcept {
        std::string text;
        bool unplugged = false;
        std::shared_ptr<const std::string> node_path;
        dev_t node_rdev{};
        ino_t node_ino{};
        int node_fd = -1;
        std::uint64_t node_watch = 0;
        {
            std::lock_guard<std::mutex> lock(other.fault_mutex_);
            node_fd = std::exchange(other.node_fd_, -1);
            text = std::move(other.fault_);
            other.fault_.clear();
            unplugged = std::exchange(other.fault_unplugged_, false);
            node_path = std::move(other.node_path_);
            other.node_path_.reset();
            node_rdev = other.node_rdev_;
            node_ino = other.node_ino_;
            node_watch = std::exchange(other.node_watch_, 0);
        }
        const bool lost = other.lost_.exchange(false);
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_ = std::move(text);
        fault_unplugged_ = unplugged;
        node_path_ = std::move(node_path);
        node_rdev_ = node_rdev;
        node_ino_ = node_ino;
        node_fd_ = node_fd;
        node_watch_ = node_watch;
        lost_.store(lost, std::memory_order_release);
    }

    SerialPortClaim claim_;
    int fd_ = -1;
    std::string path_;
    std::atomic<bool> lost_{false};
    // A leaf: held only to copy the text or the node watch in or out, never across I/O.
    mutable std::mutex fault_mutex_;
    std::string fault_;
    // Set instead of fault_ when note_unplugged() latched first: fault() reads it as serial_link_unplugged_text().
    bool fault_unplugged_ = false;
    // The node the fd opened (note_unplugged()), under fault_mutex_. node_watch_ is 0 while closed and unique per
    // open, so a latch never lands on a link that was closed or replaced after its stat(). node_fd_ is fd_, copied
    // under the lock so the check never reads fd_ while the owner moves or closes it.
    int node_fd_ = -1;
    std::shared_ptr<const std::string> node_path_;
    dev_t node_rdev_{};
    ino_t node_ino_{};
    std::uint64_t node_watch_ = 0;
};

}  // namespace alpacacore::util
