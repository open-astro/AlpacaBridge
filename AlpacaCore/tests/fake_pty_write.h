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

// The shared pty plumbing for the pty-backed fakes: PtyPair, which owns the
// pseudo-terminal pair a fake answers a driver over (issue #387), and
// pty_write_bounded(), the bounded write every reply goes through (issue
// #424, the shape #364 describes). All six fakes -- the five fake_*.h doubles
// plus FakeSerialHandset in test_synscan_handset_probe.cpp -- hold one PtyPair
// and write only through the bounded helper; the hand-rolled posix_openpt()
// block that PtyPair replaced leaked the master on every setup-failure path
// and ignored a failed keep-alive open.
//
// Why the write is bounded: every one of these fakes wrote its reply with a bare
//
//     (void)!write(master_fd_, reply.data(), reply.size());
//
// on a master obtained from posix_openpt(O_RDWR | O_NOCTTY) -- no O_NONBLOCK.
// Once the pty's buffer fills, which is exactly what happens as a concurrency
// test winds down and the driver side stops draining, that write() parks the
// worker thread indefinitely. The destructor then sets stop_ and joins, and
// the join never returns, because the thread is not at the top of its loop to
// observe stop_: it is asleep inside write(). The process hangs rather than
// failing, and in CI that burns the job's whole time budget before reporting
// anything.
//
// It is a race, not a reproducible red -- the same tree passes a full ctest
// run most of the time -- so it surfaces as an occasional CI hang.
//
// Two rules, applied to all six pty-backed fakes rather than to the one that
// was caught (driver-lifecycle.instructions.md: a template bug found in one place is fixed
// everywhere):
//
//   1. The master is opened non-blocking, so a write can never park.
//   2. A reply that cannot be written within a short bound, or while the fake
//      is being torn down, is DROPPED. That is the right answer for a test
//      double: a reply the driver is not draining is a reply it was never
//      going to read, and a fake whose destructor can hang is worse than one
//      that drops a frame.

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <deque>
#include <filesystem>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

namespace alpacacore::test {

// Temporarily point a process descriptor at a test tty, restoring its old
// file and close-on-exec flag (or its closed state) when the case exits.
class ScopedTestFdAlias {
public:
    ScopedTestFdAlias(int target, int source) : target_(target) {
        flags_ = ::fcntl(target_, F_GETFD);
        if (flags_ >= 0) {
            backup_ = ::fcntl(target_, F_DUPFD_CLOEXEC, 3);
            if (backup_ < 0) throw std::system_error(errno, std::generic_category(), "save test descriptor");
        } else if (errno != EBADF) {
            throw std::system_error(errno, std::generic_category(), "inspect test descriptor");
        }
        if (::dup2(source, target_) != target_) {
            const int error = errno;
            if (backup_ >= 0) ::close(backup_);
            throw std::system_error(error, std::generic_category(), "alias test descriptor");
        }
    }

    ~ScopedTestFdAlias() {
        if (backup_ >= 0) {
            (void)::dup2(backup_, target_);
            (void)::fcntl(target_, F_SETFD, flags_);
            ::close(backup_);
        } else {
            ::close(target_);
        }
    }

    ScopedTestFdAlias(const ScopedTestFdAlias&) = delete;
    ScopedTestFdAlias& operator=(const ScopedTestFdAlias&) = delete;

private:
    int target_;
    int backup_ = -1;
    int flags_ = -1;
};

/// Put a pty master into non-blocking mode. Call once, right after
/// posix_openpt(), before any worker thread can write to it.
inline bool make_pty_nonblocking(int fd) {
    const int flags = fcntl(fd, F_GETFL, 0);
    return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

// A pseudo-terminal pair for a serial-device fake: the non-blocking master
// this fake reads and writes, the slave path the driver opens, and a
// keep-alive slave handle so the master never sees EIO between the driver's
// disconnect (close) and reconnect (open). Owns both descriptors, so a
// constructor that throws after opening the master no longer leaks it for
// the life of the test binary (issue #387: no destructor runs for a
// partially constructed fake, so the fake's own destructor could not close
// what its constructor had opened). A keep-alive open that fails throws
// too, rather than surfacing later as a confusing EIO on the first read.
class PtyPair {
public:
    explicit PtyPair(const char* who) {
        master_fd_ = posix_openpt(O_RDWR | O_NOCTTY);
        // Issue #424: the master goes non-blocking here, so a reply to a
        // driver that has stopped draining can never park a fake's worker
        // inside write() and hang the destructor's join. Folded into the
        // same throw as the other setup failures: a silent fallback to a
        // blocking master would look exactly like the hang this removes.
        if (master_fd_ < 0 || grantpt(master_fd_) != 0 || unlockpt(master_fd_) != 0 ||
            !make_pty_nonblocking(master_fd_)) {
            close_all();
            throw std::runtime_error(std::string(who) + ": cannot open pty");
        }
        const char* name = ptsname(master_fd_);
        if (name == nullptr) {
            close_all();
            throw std::runtime_error(std::string(who) + ": ptsname failed");
        }
        slave_path_ = name;
        // A slave open that fails on a loaded runner (CI saw "cannot open the keep-alive slave", cause unknown, not
        // reproduced) is retried a few times; the final error names errno.
        int open_errno = 0;
        for (int attempt = 0; attempt < 5 && keepalive_fd_ < 0; ++attempt) {
            keepalive_fd_ = ::open(slave_path_.c_str(), O_RDWR | O_NOCTTY);
            if (keepalive_fd_ < 0) {
                open_errno = errno;
                std::this_thread::yield();
            }
        }
        if (keepalive_fd_ < 0) {
            close_all();
            throw std::runtime_error(std::string(who) + ": cannot open the keep-alive slave " + slave_path_ + ": " +
                                     std::strerror(open_errno));
        }
        struct termios tty {};
        if (tcgetattr(keepalive_fd_, &tty) == 0) {
            cfmakeraw(&tty);
            tcsetattr(keepalive_fd_, TCSANOW, &tty);
        }
    }
    /// The master closes, so the node is gone, but the slave handle goes to retired_slaves() and keeps the number
    /// allocated, as sever() does: a driver whose fake a case destroyed still holds the path, and its next connect
    /// must get ENOENT, not the port of a fake in another test process that was given the freed number.
    ~PtyPair() {
        if (master_fd_ >= 0) {
            ::close(master_fd_);
            master_fd_ = -1;
        }
        retired_slaves().keep(std::exchange(keepalive_fd_, -1));
    }
    PtyPair(const PtyPair&) = delete;
    PtyPair& operator=(const PtyPair&) = delete;

    /// -1 after sever(). A reader thread that loaded the number before the cut
    /// still holds a valid fd: sever() points it at /dev/null instead of closing it.
    int master_fd() const { return severed_.load() ? -1 : master_fd_; }
    /// The keep-alive slave handle. It shares one termios with every other
    /// fd open on the slave, so a fake can read back the line speed the
    /// driver configured (FakeSkyWatcherSerialBoard::line_baud()).
    /// -1 after sever(), but the descriptor stays a live slave on purpose, past the destructor too (see ~PtyPair()).
    int keepalive_fd() const { return severed_.load() ? -1 : keepalive_fd_; }
    /// Empty after sever(): the path named a pty that no longer exists. By
    /// value, so a copy taken before the cut is not emptied underneath the
    /// caller by sever() clearing the member.
    std::string slave_path() const { return slave_path_; }

    /// Release the pty master now: the driver's writes on the slave fail with EIO
    /// and its reads return 0 at once from here on, which is what a USB
    /// unplug looks like (issues #237, #772). Not reversible, and slave_path() is cleared here so a
    /// test that tried to reopen the severed pty fails on an empty path. (close_all() is only for a
    /// constructor that fails; the destructor does not run it.)
    ///
    /// The driver still holds the path it was made with, so the keep-alive slave
    /// stays open (issue #3802), past the destructor too: the node is gone with the
    /// master, but an open slave keeps its number allocated, so a reconnect gets
    /// ENOENT. A freed number goes to the next pty on the host, often a fake of a
    /// case ctest runs beside this one, whose port the reconnect would claim.
    ///
    /// Safe while the fake's reader thread uses the master (issue #3355): the
    /// master is replaced by /dev/null with dup2(), which releases it at
    /// once but keeps its number open until the destructor. A close() here
    /// raced the reader's read()/write() and freed the number for the next
    /// open() in the process, where a late reply would land in someone else's file.
    /// A reader that keeps the old number gets EOF from /dev/null at once, so it
    /// must reload master_fd() each loop pass (it is -1 now) or it spins.
    void sever() {
        if (severed_.exchange(true)) return;
        const int null_fd = ::open("/dev/null", O_RDWR | O_CLOEXEC);
        if (null_fd < 0) {
            throw std::runtime_error("PtyPair: cannot open /dev/null to sever the pty");
        }
        (void)::dup2(null_fd, master_fd_);
        ::close(null_fd);
        slave_path_.clear();
    }

    /// Closes the slave handles that destroyed pairs left behind, for a case that counts descriptors.
    static void release_retired() { retired_slaves().release(); }

    /// How many destroyed pairs keep their number. A case that destroys more before a driver retries an old path has
    /// no such guard for the oldest ones; the limit keeps a run of the whole suite in one process inside its
    /// descriptor limit.
    static constexpr std::size_t kMaxRetired = 16;

private:
    class RetiredSlaves {
    public:
        ~RetiredSlaves() { release(); }
        void keep(int fd) {
            if (fd < 0) return;
            const std::lock_guard<std::mutex> lock(mutex_);
            fds_.push_back(fd);
            if (fds_.size() <= kMaxRetired) return;
            ::close(fds_.front());
            fds_.pop_front();
        }
        void release() {
            const std::lock_guard<std::mutex> lock(mutex_);
            for (const int fd : fds_) ::close(fd);
            fds_.clear();
        }

    private:
        std::mutex mutex_;
        std::deque<int> fds_;
    };
    static RetiredSlaves& retired_slaves() {
        static RetiredSlaves slaves;
        return slaves;
    }

    void close_all() {
        if (keepalive_fd_ >= 0) {
            ::close(keepalive_fd_);
            keepalive_fd_ = -1;
        }
        if (master_fd_ >= 0) {
            ::close(master_fd_);
            master_fd_ = -1;
        }
    }
    // Set in the constructor and not changed until the destructor, so the reader thread may read them unlocked.
    int master_fd_ = -1;
    int keepalive_fd_ = -1;
    std::atomic<bool> severed_{false};
    std::string slave_path_;
};

/// Write `data` to a non-blocking pty master, giving up after `budget` or as
/// soon as `stop` is set. Returns the number of bytes actually written; the
/// remainder is deliberately dropped.
///
/// `stop` is the fake's own teardown flag, so a destructor that sets it and
/// joins is never waiting on a thread parked in here for the full budget.
inline std::size_t pty_write_bounded(int fd, const char* data, std::size_t len, const std::atomic<bool>& stop,
                                     std::chrono::milliseconds budget = std::chrono::milliseconds(250)) {
    if (fd < 0) {
        return 0;
    }
    const auto deadline = std::chrono::steady_clock::now() + budget;
    std::size_t written = 0;
    while (written < len && !stop.load()) {
        const ssize_t n = ::write(fd, data + written, len - written);
        if (n > 0) {
            written += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            break;  // EIO after a sever_link(), or the slave went away
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            break;
        }
        // Wait for room, but never past the deadline, and in slices short
        // enough that a stop_ set mid-write is noticed promptly.
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
        const int slice = static_cast<int>(remaining.count() < 20 ? remaining.count() : 20);
        struct pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLOUT;
        const int ready = ::poll(&pfd, 1, slice);
        if (ready < 0 && errno != EINTR) {
            break;
        }
        if (ready > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            break;
        }
    }
    return written;
}

/// The fds of this process open on @p path (a pty slave), read from /proc/self/fd. A test takes this set before
/// and after a wrapper's connect to find the wrapper's own fd, which it cannot otherwise see (issue #2262).
inline std::set<int> fds_open_on(const std::string& path) {
    std::set<int> fds;
    std::error_code ec;
    const auto target = std::filesystem::canonical(path, ec);
    if (ec) return fds;
    for (const auto& entry : std::filesystem::directory_iterator("/proc/self/fd", ec)) {
        std::error_code link_ec;
        const auto points_at = std::filesystem::read_symlink(entry.path(), link_ec);
        if (link_ec || points_at != target) continue;
        try {
            fds.insert(std::stoi(entry.path().filename().string()));
        } catch (const std::exception&) {
        }
    }
    return fds;
}

/// The one fd in @p after that is not in @p before, or -1 when there is not exactly one.
inline int new_fd(const std::set<int>& before, const std::set<int>& after) {
    int found = -1;
    for (const int fd : after) {
        if (before.count(fd) != 0) continue;
        if (found >= 0) return -1;
        found = fd;
    }
    return found;
}

/// Make @p fd unusable for writing while keeping its number valid: a read-only /dev/null takes its place, so the
/// owner's next write fails with EBADF (the fd can no longer be written) and its later close() closes that
/// stand-in, never a number another thread has reused. The EBADF shape of issue #2262, without a double close.
/// TIOCEXCL is released first: the owner's close() now reaches the stand-in, so it could not release it, and the
/// keep-alive fd would hold the tty exclusive against the next open.
inline bool make_fd_unwritable(int fd) {
    (void)::ioctl(fd, TIOCNXCL);
    const int nul = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
    if (nul < 0) return false;
    const bool ok = ::dup2(nul, fd) == fd;
    ::close(nul);
    return ok;
}

/// Make @p fd's next write fail with an errno that is not a lost link: /dev/full takes its place, so a write meets
/// ENOSPC, which util::is_serial_loss_errno() does not count. The shape of a failed exchange on a healthy port. As
/// make_fd_unwritable(), TIOCEXCL is released first and the owner's close() closes the stand-in.
inline bool make_fd_full(int fd) {
    (void)::ioctl(fd, TIOCNXCL);
    const int full = ::open("/dev/full", O_WRONLY | O_CLOEXEC);
    if (full < 0) return false;
    const bool ok = ::dup2(full, fd) == fd;
    ::close(full);
    return ok;
}

/// Put a second fd on the tty at @p path, opened with @p flags, in @p fd's place: the shape of make_fd_unwritable() for
/// a wrapper that flushes the tty's input before every command (tcflush() on /dev/null fails with ENOTTY before the
/// write). A stand-in on the same tty keeps the flush working, so O_RDONLY makes the command's write meet EBADF and
/// O_WRONLY its reply read (issue #2262; the ZWO mount and OnStep cases). TIOCEXCL is released first, so the stand-in
/// can open; the owner's close() later closes the stand-in.
inline bool replace_fd_on_tty(int fd, const std::string& path, int flags) {
    (void)::ioctl(fd, TIOCNXCL);
    const int stand_in = ::open(path.c_str(), flags | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (stand_in < 0) return false;
    const bool ok = ::dup2(stand_in, fd) == fd;
    ::close(stand_in);
    return ok;
}

/// Make @p fd unusable for reads and writes alike while keeping its number valid: an O_PATH descriptor takes its
/// place, so the owner's next read() and write() both fail with EBADF (a poll() reports it ready, then the call
/// fails). For an owner with a reader thread, which make_fd_unwritable() would hand an end-of-file (an EIO) before
/// its own write met the EBADF (issue #2262). TIOCEXCL is released first, as there.
inline bool make_fd_unusable(int fd) {
    (void)::ioctl(fd, TIOCNXCL);
    const int path_only = ::open("/dev/null", O_PATH | O_CLOEXEC);
    if (path_only < 0) return false;
    const bool ok = ::dup2(path_only, fd) == fd;
    ::close(path_only);
    return ok;
}

/// Put an eventfd (non-blocking) in @p fd's place: a failure that is not a lost link (issue #2882). A write of any
/// length but 8 bytes fails with EINVAL, as does a read once an 8-byte write has set the counter; an eventfd is no
/// tty, so a tcflush() on it fails with ENOTTY and nothing else. TIOCEXCL is released first, as there.
inline bool replace_fd_with_eventfd(int fd) {
    (void)::ioctl(fd, TIOCNXCL);
    const int event = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (event < 0) return false;
    const bool ok = ::dup2(event, fd) == fd;
    ::close(event);
    return ok;
}

inline std::size_t pty_write_bounded(int fd, const std::string& data, const std::atomic<bool>& stop,
                                     std::chrono::milliseconds budget = std::chrono::milliseconds(250)) {
    return pty_write_bounded(fd, data.data(), data.size(), stop, budget);
}

}  // namespace alpacacore::test
