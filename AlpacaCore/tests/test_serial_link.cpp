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

// The shared serial-port ownership helpers (issue #1202): registry claims and
// SerialLink, tested directly over a pty pair.

#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "fake_pty_write.h"
#include "stalled_outq_probe.h"

using alpacacore::util::is_serial_loss_errno;
using alpacacore::util::is_serial_port_in_use;
using alpacacore::util::make_raw_8n1;
using alpacacore::util::SerialClaimKind;
using alpacacore::util::SerialLink;
using alpacacore::util::SerialPortClaim;
using alpacacore::util::SerialPortHolder;
using alpacacore::util::tty_read;
using alpacacore::util::tty_write_all;

// Test-binary-only interposer for tcsetattr (issue #1439): forwards to the real
// one, but parks a call on the latched fd until the test releases it, standing
// in for a wedged USB-serial adapter. Every other fd passes straight through.
namespace {
struct TcsetattrLatch {
    std::mutex m;
    std::condition_variable cv;
    int fd = -1;  // -1: disarmed
    bool entered = false;
    bool released = false;
};
TcsetattrLatch& tcsetattr_latch() {
    static auto* l = new TcsetattrLatch();
    return *l;
}
}  // namespace

extern "C" int tcsetattr(int fd, int optional_actions, const struct termios* tio) __THROW {
    using Fn = int (*)(int, int, const struct termios*);
    static const Fn real = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, "tcsetattr"));
    auto& l = tcsetattr_latch();
    {
        std::unique_lock<std::mutex> lock(l.m);
        if (l.fd == fd) {
            l.entered = true;
            l.cv.notify_all();
            l.cv.wait(lock, [&] { return l.released; });
        }
    }
    return real(fd, optional_actions, tio);
}

namespace {

void raw_9600(struct termios& tty) { make_raw_8n1(tty, B9600); }
void raw_19200(struct termios& tty) { make_raw_8n1(tty, B19200); }

std::string unique_path(const char* tag) {
    static std::atomic<int> n{0};
    return std::string("/nonexistent/serial-link-test-") + tag + "-" + std::to_string(n++);
}

}  // namespace

TEST_CASE("Serial port claim - a connected link refuses a second link and a probe",
          "[serial][serial_link][issue1202]") {
    const std::string path = unique_path("link");
    auto first = SerialPortClaim::acquire(path, SerialClaimKind::Link, "Gemini PDH");
    REQUIRE(first);
    REQUIRE(is_serial_port_in_use(path));

    SerialPortHolder holder;
    const auto t0 = std::chrono::steady_clock::now();
    auto second =
        SerialPortClaim::acquire(path, SerialClaimKind::Link, "WandererRotator", std::chrono::seconds(5), &holder);
    auto probe = SerialPortClaim::acquire(path, SerialClaimKind::Probe, "Gemini flat panel", std::chrono::seconds(5));
    // A link-held port is refused at once, never waited for.
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(1));
    CHECK_FALSE(second);
    CHECK_FALSE(probe);
    CHECK(holder.kind == SerialClaimKind::Link);
    CHECK(holder.owner == "Gemini PDH");
    CHECK(alpacacore::util::serial_port_held_message(path, holder).find("Gemini PDH") != std::string::npos);

    first.release();
    CHECK_FALSE(is_serial_port_in_use(path));
    CHECK(SerialPortClaim::acquire(path, SerialClaimKind::Link, "WandererRotator"));
}

TEST_CASE("Serial port claim - a probe waits for another probe to finish", "[serial][serial_link][issue1202]") {
    const std::string path = unique_path("probe");
    auto first = SerialPortClaim::acquire(path, SerialClaimKind::Probe, "iOptron mount");
    REQUIRE(first);

    auto waiter = std::async(std::launch::async, [&] {
        return SerialPortClaim::acquire(path, SerialClaimKind::Link, "OnStep", std::chrono::seconds(5)).held();
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    first.release();
    REQUIRE(waiter.wait_for(std::chrono::seconds(3)) == std::future_status::ready);
    CHECK(waiter.get());
    CHECK_FALSE(is_serial_port_in_use(path));  // the waiter's claim died with its future's value
}

TEST_CASE("Serial port claim - waiting for a probe is bounded", "[serial][serial_link][issue1202]") {
    const std::string path = unique_path("bounded");
    auto first = SerialPortClaim::acquire(path, SerialClaimKind::Probe, "QHY CFW3");
    REQUIRE(first);
    SerialPortHolder holder;
    const auto t0 = std::chrono::steady_clock::now();
    auto second = SerialPortClaim::acquire(path, SerialClaimKind::Probe, "Gemini focuser",
                                           std::chrono::milliseconds(200), &holder);
    const auto waited = std::chrono::steady_clock::now() - t0;
    CHECK_FALSE(second);
    CHECK(waited >= std::chrono::milliseconds(150));
    CHECK(waited < std::chrono::seconds(2));
    CHECK(holder.kind == SerialClaimKind::Probe);
    CHECK(holder.owner == "QHY CFW3");
}

TEST_CASE("Serial port claim - moves transfer ownership and a symlink names the same port",
          "[serial][serial_link][issue1202]") {
    alpacacore::test::PtyPair pty("claim-move");
    const auto link_path =
        std::filesystem::temp_directory_path() / ("serial-link-test-" + std::to_string(::getpid()) + "-by-id");
    std::error_code ec;
    std::filesystem::remove(link_path, ec);
    std::filesystem::create_symlink(pty.slave_path(), link_path, ec);
    REQUIRE_FALSE(ec);

    SerialPortClaim outer;
    {
        auto inner = SerialPortClaim::acquire(link_path.string(), SerialClaimKind::Link, "SynScan");
        REQUIRE(inner);
        CHECK(inner.key() == pty.slave_path());
        outer = std::move(inner);
    }
    // The moved-from claim's destructor released nothing.
    CHECK(is_serial_port_in_use(pty.slave_path()));
    CHECK_FALSE(
        SerialPortClaim::acquire(pty.slave_path(), SerialClaimKind::Probe, "Celestron", std::chrono::milliseconds(0)));
    outer = SerialPortClaim();
    CHECK_FALSE(is_serial_port_in_use(pty.slave_path()));
    std::filesystem::remove(link_path, ec);
}

TEST_CASE("Serial link - open claims the port and refuses a second driver before touching it",
          "[serial][serial_link][issue1202]") {
    alpacacore::test::PtyPair pty("link-refuse");
    std::string error;
    auto rotator = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "WandererRotator", raw_19200, &error);
    REQUIRE(rotator);
    REQUIRE(error.empty());

    struct termios before {};
    REQUIRE(tcgetattr(pty.keepalive_fd(), &before) == 0);
    REQUIRE(cfgetospeed(&before) == B19200);

    auto focuser = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600, &error);
    CHECK_FALSE(focuser);
    CHECK(error.find("WandererRotator") != std::string::npos);

    struct termios after {};
    REQUIRE(tcgetattr(pty.keepalive_fd(), &after) == 0);
    CHECK(cfgetospeed(&after) == B19200);  // the refused driver never retuned it

    rotator.close();
    CHECK_FALSE(is_serial_port_in_use(pty.slave_path()));
    CHECK(SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600));
}

TEST_CASE("Serial link - another program cannot open a held port, and can after close",
          "[serial][serial_link][issue1202]") {
    if (::geteuid() == 0) {
        WARN("running as root: TIOCEXCL does not apply to CAP_SYS_ADMIN, skipping");
        return;
    }
    alpacacore::test::PtyPair pty("link-excl");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "OnStep", raw_9600);
    REQUIRE(link);

    const int outsider = ::open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    const int outsider_errno = errno;
    if (outsider >= 0) ::close(outsider);
    CHECK(outsider < 0);
    CHECK(outsider_errno == EBUSY);

    // The keep-alive fd keeps the tty open, so the exclusive flag would outlive
    // the link unless close() clears it.
    link.close();
    const int after = ::open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    CHECK(after >= 0);
    if (after >= 0) ::close(after);
}

TEST_CASE("Serial link - a read returns on time after the port is retuned to VMIN=1, and the settings come back",
          "[serial][serial_link][issue1202]") {
    alpacacore::test::PtyPair pty("link-retune");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "OnStep", raw_19200);
    REQUIRE(link);

    // Another program (opened before us, so TIOCEXCL did not stop it) retunes
    // the line the way the #1202 GPS scanner did.
    struct termios tty {};
    REQUIRE(tcgetattr(pty.keepalive_fd(), &tty) == 0);
    cfsetispeed(&tty, B9600);
    cfsetospeed(&tty, B9600);
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;
    REQUIRE(tcsetattr(pty.keepalive_fd(), TCSANOW, &tty) == 0);

    char ch = 0;
    const auto t0 = std::chrono::steady_clock::now();
    const ssize_t n = tty_read(link.fd(), &ch, 1, 200);
    const auto waited = std::chrono::steady_clock::now() - t0;
    CHECK(n == 0);
    CHECK(waited < std::chrono::seconds(2));

    // The timeout put the driver's settings back.
    struct termios now {};
    REQUIRE(tcgetattr(pty.keepalive_fd(), &now) == 0);
    CHECK(cfgetospeed(&now) == B19200);
}

TEST_CASE("Serial link - reads and writes go through the pty", "[serial][serial_link][issue1202]") {
    alpacacore::test::PtyPair pty("link-io");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "iOptron iEAF", raw_9600);
    REQUIRE(link);
    CHECK(link.node_present());

    REQUIRE(tty_write_all(link.fd(), std::string(":GP#")));
    char buf[16] = {};
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    std::string got;
    while (got.size() < 4 && std::chrono::steady_clock::now() < deadline) {
        const ssize_t n = ::read(pty.master_fd(), buf, sizeof(buf));
        if (n > 0) got.append(buf, static_cast<std::size_t>(n));
    }
    CHECK(got == ":GP#");

    const char reply[] = "1234#";
    REQUIRE(::write(pty.master_fd(), reply, 5) == 5);
    std::string answer;
    while (answer.size() < 5) {
        const ssize_t n = tty_read(link.fd(), buf, sizeof(buf), 1000);
        if (n <= 0) break;
        answer.append(buf, static_cast<std::size_t>(n));
    }
    CHECK(answer == "1234#");
}

TEST_CASE("Serial link - a severed pty reads as an error, not as silence", "[serial][serial_link][issue1202]") {
    alpacacore::test::PtyPair pty("link-sever");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini PDH", raw_9600);
    REQUIRE(link);
    pty.sever();
    char ch = 0;
    CHECK(tty_read(link.fd(), &ch, 1, 500) < 0);
    CHECK_FALSE(link.node_present());
}

// Falsified by: serial_link.h tty_read() passing poll() the remaining wait rounded down (a wait under 1 ms polls 0 and
// returns at once, so read_until spins through its last millisecond)
TEST_CASE("Serial link - a 1 ms read on a silent line waits the whole millisecond",
          "[serial][serial_link][issue1696]") {
    alpacacore::test::PtyPair pty("link-wait");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    for (int i = 0; i < 20; ++i) {
        char ch = 0;
        const auto start = std::chrono::steady_clock::now();
        const ssize_t n = tty_read(link.fd(), &ch, 1, 1);
        const auto took = std::chrono::steady_clock::now() - start;
        INFO("read " << i << " took " << std::chrono::duration_cast<std::chrono::microseconds>(took).count() << " us");
        CHECK(n == 0);
        CHECK(took >= std::chrono::milliseconds(1));
    }
}

TEST_CASE("Serial link - a probe skips a port a connected driver holds without opening it",
          "[serial][serial_link][issue1202]") {
    alpacacore::test::PtyPair pty("link-probe");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini PDH", raw_9600);
    REQUIRE(link);
    std::string error;
    const auto t0 = std::chrono::steady_clock::now();
    auto probe = SerialLink::open(pty.slave_path(), SerialClaimKind::Probe, "Gemini flat panel", raw_19200, &error);
    CHECK_FALSE(probe);
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(1));
    struct termios now {};
    REQUIRE(tcgetattr(pty.keepalive_fd(), &now) == 0);
    CHECK(cfgetospeed(&now) == B9600);
}

TEST_CASE("Serial port claim - a scan counts a sibling's port and skips another kind's",
          "[serial][serial_link][issue1202]") {
    using alpacacore::util::serial_candidate_use;
    using alpacacore::util::SerialCandidateUse;
    const std::string path = unique_path("candidate");
    CHECK(serial_candidate_use(path, "Gemini focuser") == SerialCandidateUse::Free);
    {
        auto probe = SerialPortClaim::acquire(path, SerialClaimKind::Probe, "iOptron mount");
        REQUIRE(probe);
        // Another scan's probe is waited out by the probe's own claim, not skipped.
        CHECK(serial_candidate_use(path, "Gemini focuser") == SerialCandidateUse::Free);
    }
    auto link = SerialPortClaim::acquire(path, SerialClaimKind::Link, "Gemini focuser");
    REQUIRE(link);
    CHECK(serial_candidate_use(path, "Gemini focuser") == SerialCandidateUse::HeldBySibling);
    CHECK(serial_candidate_use(path, "Gemini flat panel") == SerialCandidateUse::HeldByOther);
}

TEST_CASE("Serial link - a retune of VMIN/VTIME alone is put back too", "[serial][serial_link][issue1202]") {
    alpacacore::test::PtyPair pty("link-vmin");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "WandererRotator", raw_19200);
    REQUIRE(link);
    struct termios tty {};
    REQUIRE(tcgetattr(pty.keepalive_fd(), &tty) == 0);
    tty.c_cc[VMIN] = 1;  // the #1202 retune, baud unchanged
    tty.c_cc[VTIME] = 0;
    REQUIRE(tcsetattr(pty.keepalive_fd(), TCSANOW, &tty) == 0);

    CHECK(alpacacore::util::restore_serial_line_settings(link.fd()));
    struct termios now {};
    REQUIRE(tcgetattr(pty.keepalive_fd(), &now) == 0);
    CHECK(now.c_cc[VMIN] == 0);
    CHECK(cfgetospeed(&now) == B19200);
    CHECK_FALSE(alpacacore::util::restore_serial_line_settings(link.fd()));  // nothing left to restore
}

TEST_CASE("Serial link - a stalled line restore on one port does not block close or open on another",
          "[serial][serial_link][issue1439]") {
    alpacacore::test::PtyPair pty_a("link-stall-a");
    alpacacore::test::PtyPair pty_b("link-stall-b");
    alpacacore::test::PtyPair pty_c("link-stall-c");
    auto link_a = SerialLink::open(pty_a.slave_path(), SerialClaimKind::Link, "OnStep", raw_19200);
    auto link_b = SerialLink::open(pty_b.slave_path(), SerialClaimKind::Link, "WandererRotator", raw_19200);
    REQUIRE(link_a);
    REQUIRE(link_b);

    // Another program retunes A, so the restore on A reaches tcsetattr().
    struct termios tty {};
    REQUIRE(tcgetattr(pty_a.keepalive_fd(), &tty) == 0);
    cfsetispeed(&tty, B9600);
    cfsetospeed(&tty, B9600);
    REQUIRE(tcsetattr(pty_a.keepalive_fd(), TCSANOW, &tty) == 0);

    auto& latch = tcsetattr_latch();
    {
        std::lock_guard<std::mutex> lock(latch.m);
        latch.fd = link_a.fd();
        latch.entered = false;
        latch.released = false;
    }
    auto release = [&] {
        std::lock_guard<std::mutex> lock(latch.m);
        latch.released = true;
        latch.fd = -1;
        latch.cv.notify_all();
    };

    const int fd_a = link_a.fd();
    auto restoring =
        std::async(std::launch::async, [fd_a] { return alpacacore::util::restore_serial_line_settings(fd_a); });
    {
        std::unique_lock<std::mutex> lock(latch.m);
        const bool in = latch.cv.wait_for(lock, std::chrono::seconds(5), [&] { return latch.entered; });
        if (!in) {
            lock.unlock();
            release();
            restoring.wait();
            FAIL("restore on A never reached tcsetattr");
        }
    }

    const auto bound = std::chrono::milliseconds(500);
    auto closing = std::async(std::launch::async, [&] { link_b.close(); });
    const bool close_done = closing.wait_for(bound) == std::future_status::ready;

    auto opening = std::async(std::launch::async, [&] {
        return SerialLink::open(pty_c.slave_path(), SerialClaimKind::Link, "Gemini PDH", raw_19200);
    });
    const bool open_done = opening.wait_for(bound) == std::future_status::ready;

    release();  // never leave the red path hanging
    CHECK(restoring.get());
    closing.wait();
    auto link_c = opening.get();

    CHECK(close_done);  // B.close() must not wait for A's tcsetattr
    CHECK(open_done);   // open + apply on C must not wait for it either
    CHECK(link_c);

    struct termios now {};
    REQUIRE(tcgetattr(pty_a.keepalive_fd(), &now) == 0);
    CHECK(cfgetospeed(&now) == B19200);
}

// #2030: tcdrain() has no timeout and parked a Q-Focuser connect forever; the bounded drain returns at once
// on a line that takes data and never later than its deadline.
TEST_CASE("Serial link - tty_drain_bounded returns at once on a pty that takes data", "[serial][serial_link]") {
    alpacacore::test::PtyPair pty("drain-bounded");
    const int fd = ::open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    REQUIRE(fd >= 0);
    const auto started = std::chrono::steady_clock::now();
    REQUIRE(alpacacore::util::tty_write_all(fd, std::string("{\"cmd_id\":1}"), 200));
    CHECK(alpacacore::util::tty_drain_bounded(fd, 500));
    CHECK(std::chrono::steady_clock::now() - started < std::chrono::milliseconds(500));
    ::close(fd);
}

// #2040: the false path. The queue never empties, so the drain gives up at its deadline, not before and not
// much after, and reports it, so the caller fails the exchange instead of waiting on the port forever.
TEST_CASE("Serial link - tty_drain_bounded gives up at its deadline on a queue that never empties",
          "[serial][serial_link]") {
    alpacacore::test::PtyPair pty("drain-stalled");
    const int fd = ::open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    REQUIRE(fd >= 0);
    alpacacore::test::StalledOutqGuard stalled;
    const auto started = std::chrono::steady_clock::now();
    CHECK_FALSE(alpacacore::util::tty_drain_bounded(fd, 100));
    const auto elapsed = std::chrono::steady_clock::now() - started;
    CHECK(elapsed >= std::chrono::milliseconds(100));
    CHECK(elapsed < std::chrono::milliseconds(1000));
    CHECK(alpacacore::test::stalled_outq_probe_calls().load() > 1);  // polled until the deadline, not once
    ::close(fd);
}

// #2040: a timeout of 0 is one poll, then the flush. A caller that passes 0 to mean "check once" discards the
// queued command; the header says so, and this pins it.
TEST_CASE("Serial link - tty_drain_bounded with a zero timeout polls once and flushes a queue that is not empty",
          "[serial][serial_link]") {
    alpacacore::test::PtyPair pty("drain-zero");
    const int fd = ::open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    REQUIRE(fd >= 0);
    alpacacore::test::StalledOutqGuard stalled;
    const auto started = std::chrono::steady_clock::now();
    CHECK_FALSE(alpacacore::util::tty_drain_bounded(fd, 0));
    CHECK(std::chrono::steady_clock::now() - started < std::chrono::milliseconds(100));
    CHECK(alpacacore::test::stalled_outq_probe_calls().load() == 1);
    ::close(fd);
}

// ---- The lost-link verdict (issue #2262, decision 0009 point 2a) ----
// Every case below drives a real pty. They fail to compile on the code before #2262: SerialLink had no verdict and
// each wrapper kept its own latch, text and errno classifier, which disagreed on EBADF.

namespace {
// A link whose next write fails EBADF while its fd number stays valid (fake_pty_write.h make_fd_unwritable()).
void break_writes(SerialLink& link) { REQUIRE(alpacacore::test::make_fd_unwritable(link.fd())); }
}  // namespace

// Falsified by: serial_link.h is_serial_loss_errno() dropping any one of EIO, ENXIO, ENODEV or EBADF, or adding
// ETIMEDOUT, EAGAIN or EINTR.
TEST_CASE("Serial link verdict - the one classifier counts EIO, ENXIO, ENODEV and EBADF and nothing else",
          "[serial][serial_link][link-loss][issue2262]") {
    CHECK(is_serial_loss_errno(EIO));
    CHECK(is_serial_loss_errno(ENXIO));
    CHECK(is_serial_loss_errno(ENODEV));
    CHECK(is_serial_loss_errno(EBADF));
    CHECK_FALSE(is_serial_loss_errno(ETIMEDOUT));
    CHECK_FALSE(is_serial_loss_errno(EAGAIN));
    CHECK_FALSE(is_serial_loss_errno(EINTR));
    CHECK_FALSE(is_serial_loss_errno(0));
    // read_until()'s hangup test is the same rule, not a copy.
    for (const int e : {EIO, ENXIO, ENODEV, EBADF, ETIMEDOUT, EAGAIN, EINTR}) {
        CHECK(alpacacore::util::detail::tty_hangup_errno(e) == is_serial_loss_errno(e));
    }
}

// Falsified by: serial_link.h SerialLink::read() not calling note_error() on a failed tty_read().
TEST_CASE("Serial link verdict - a hangup marks the link lost with the EIO text",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-hangup");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    CHECK_FALSE(link.lost());
    CHECK(link.fault().empty());
    pty.sever();
    char ch = 0;
    CHECK(link.read(&ch, 1, 500) < 0);
    CHECK(errno == EIO);  // the errno survives the verdict for the wrapper's own message
    CHECK(link.lost());
    CHECK(link.fault() == "Serial link lost (errno 5)");
}

// Falsified by: serial_link.h SerialLink::write_all() not calling note_error(), or is_serial_loss_errno() leaving
// EBADF out (the Gemini, iOptron, SynScan, Celestron and WandererAstro classifiers before #2262).
TEST_CASE("Serial link verdict - a write to an fd that can no longer be written is EBADF and a lost link",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-ebadf");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    break_writes(link);
    CHECK_FALSE(link.write_all(std::string(":00#")));
    CHECK(errno == EBADF);
    CHECK(link.lost());
    CHECK(link.fault() == "Serial link lost (errno 9)");
}

// Falsified by: serial_read.h read_until(SerialLink&, ...) not feeding a LinkDead outcome to note_error().
TEST_CASE("Serial link verdict - read_until on the link feeds a hangup to the verdict",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-read-until");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    pty.sever();
    alpacacore::util::ReadSpec spec;
    const auto r = alpacacore::util::read_until(link, spec, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    CHECK(r.outcome == alpacacore::util::ReadOutcome::LinkDead);
    CHECK(link.lost());
    CHECK(link.fault() == "Serial link lost (errno 5)");
}

// Falsified by: serial_link.h SerialLink::close() clearing lost_ or fault_ (the port release after a loss would then
// erase why the link was lost, decision 0009 rule 5).
TEST_CASE("Serial link verdict - the port release after a loss keeps the latch and the fault text",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-release");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    pty.sever();
    char ch = 0;
    (void)link.read(&ch, 1, 500);
    REQUIRE(link.lost());
    link.close();
    CHECK_FALSE(link.is_open());
    CHECK(link.lost());
    CHECK(link.fault() == "Serial link lost (errno 5)");
}

// Falsified by: serial_link.h note_error() overwriting fault_ on every loss errno instead of keeping the first.
TEST_CASE("Serial link verdict - the text that set the latch is kept after a second error",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-first-text");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    break_writes(link);
    CHECK_FALSE(link.write_all(std::string("x")));
    REQUIRE(link.fault() == "Serial link lost (errno 9)");
    char ch = 0;
    CHECK(link.read(&ch, 1, 200) < 0);  // the read-only stand-in reads end-of-file: EIO
    CHECK(errno == EIO);
    CHECK(link.lost());
    CHECK(link.fault() == "Serial link lost (errno 9)");
}

// Falsified by: serial_link.h SerialLink::clear_loss() leaving lost_ set or fault_ filled.
TEST_CASE("Serial link verdict - a Disconnect after a loss clears the latch and the text",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-disconnect");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    break_writes(link);
    CHECK_FALSE(link.write_all(std::string("x")));
    REQUIRE(link.lost());
    link.close();       // the wrapper's port release
    link.clear_loss();  // then the client's Disconnect
    CHECK_FALSE(link.lost());
    CHECK(link.fault().empty());
}

// Falsified by: serial_link.h SerialLink::operator=(SerialLink&&) keeping the old link's verdict instead of taking
// the newly opened link's clear one.
TEST_CASE("Serial link verdict - a relink on the same link object clears the latch and the text",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-relink");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    break_writes(link);
    CHECK_FALSE(link.write_all(std::string("x")));
    REQUIRE(link.lost());
    link.close();
    link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    CHECK_FALSE(link.lost());
    CHECK(link.fault().empty());
    CHECK(link.write_all(std::string("x")));
}

// Falsified by: serial_link.h note_error() latching without checking is_open() (a stale thread's EBADF after the
// wrapper closed the link would then read as a new loss).
TEST_CASE("Serial link verdict - an EBADF after the link's own close is not a new loss",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-stale");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    link.close();
    CHECK_FALSE(link.write_all(std::string("x")));
    CHECK(errno == EBADF);
    CHECK_FALSE(link.note_error(EBADF));
    CHECK_FALSE(link.lost());
    CHECK(link.fault().empty());
}

// Falsified by: serial_link.h SerialLink's move constructor or take_verdict() dropping lost_ or fault_.
TEST_CASE("Serial link verdict - a move carries the verdict and leaves the source clear",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-move");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    break_writes(link);
    CHECK_FALSE(link.write_all(std::string("x")));
    REQUIRE(link.lost());
    SerialLink moved(std::move(link));
    CHECK(moved.lost());
    CHECK(moved.fault() == "Serial link lost (errno 9)");
    CHECK_FALSE(link.lost());     // NOLINT(bugprone-use-after-move,clang-analyzer-cplusplus.Move): moved-from is clear
    CHECK(link.fault().empty());  // NOLINT(bugprone-use-after-move,clang-analyzer-cplusplus.Move): moved-from is clear
}

// Falsified by: serial_link.h lost_ as a plain bool (the TSan job reports the getter thread's read racing the latch).
TEST_CASE("Serial link verdict - a getter thread reads the verdict while an exchange sets it",
          "[serial][serial_link][link-loss][issue2262]") {
    alpacacore::test::PtyPair pty("verdict-lockfree");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini focuser", raw_9600);
    REQUIRE(link);
    // lost() and fault() are read from getter threads with no wrapper lock; hammer both while the latch is set.
    std::atomic<bool> stop{false};
    std::thread reader([&] {
        while (!stop.load()) {
            (void)link.lost();
            (void)link.fault();
        }
    });
    break_writes(link);
    CHECK_FALSE(link.write_all(std::string("x")));
    stop.store(true);
    reader.join();
    CHECK(link.lost());
}

// open-astro#2896: the read()/write() paths no real fd gives, through the syscall seams, and the POLLOUT wait.
namespace {

std::atomic<int> g_2896_reads{0};
ssize_t eagain_once_read(int fd, void* buf, std::size_t len) {
    if (g_2896_reads.fetch_add(1) == 0) {
        errno = EAGAIN;  // another reader took the byte between poll() and read()
        return -1;
    }
    return ::read(fd, buf, len);
}
ssize_t zero_write(int, const void*, std::size_t) { return 0; }

std::atomic<int> g_4094_reads{0};
ssize_t zero_once_read(int fd, void* buf, std::size_t len) {
    if (g_4094_reads.fetch_add(1) == 0) return 0;  // an input flush between poll() and read()
    return ::read(fd, buf, len);
}
ssize_t always_zero_read(int, void*, std::size_t) {
    (void)g_4094_reads.fetch_add(1);
    return 0;
}

}  // namespace

TEST_CASE("Serial link - a read that loses its byte after poll polls again and reads the next one",
          "[serial][serial_link]") {
    int fds[2];
    REQUIRE(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
    REQUIRE(::write(fds[1], "a", 1) == 1);
    g_2896_reads = 0;
    alpacacore::util::tty_read_syscall_for_testing().store(eagain_once_read);
    char ch = 0;
    const ssize_t n = tty_read(fds[0], &ch, 1, 1000);
    alpacacore::util::tty_read_syscall_for_testing().store(nullptr);
    ::close(fds[0]);
    ::close(fds[1]);
    CHECK(n == 1);
    CHECK(ch == 'a');
    CHECK(g_2896_reads == 2);
}

// Falsified by: serial_link.h tty_read() treating the first 0 read as EIO without polling once more.
TEST_CASE("Serial link - a zero read after poll retries and reads the next byte", "[serial][serial_link][issue4094]") {
    int fds[2];
    REQUIRE(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
    REQUIRE(::write(fds[1], "a", 1) == 1);
    g_4094_reads = 0;
    alpacacore::util::tty_read_syscall_for_testing().store(zero_once_read);
    char ch = 0;
    const ssize_t n = tty_read(fds[0], &ch, 1, 1000);
    alpacacore::util::tty_read_syscall_for_testing().store(nullptr);
    ::close(fds[0]);
    ::close(fds[1]);
    CHECK(n == 1);
    CHECK(ch == 'a');
    CHECK(g_4094_reads == 2);
}

// Falsified by: serial_link.h tty_read() retrying a 0 read forever instead of reporting EIO on the second 0.
TEST_CASE("Serial link - a second zero read after poll is EIO", "[serial][serial_link][issue4094]") {
    int fds[2];
    REQUIRE(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
    REQUIRE(::write(fds[1], "a", 1) == 1);
    g_4094_reads = 0;
    alpacacore::util::tty_read_syscall_for_testing().store(always_zero_read);
    char ch = 0;
    errno = 0;
    const ssize_t n = tty_read(fds[0], &ch, 1, 1000);
    const int err = errno;
    alpacacore::util::tty_read_syscall_for_testing().store(nullptr);
    ::close(fds[0]);
    ::close(fds[1]);
    CHECK(n == -1);
    CHECK(err == EIO);
    CHECK(g_4094_reads == 2);
}

TEST_CASE("Serial link - a write that returns 0 fails with EIO", "[serial][serial_link]") {
    int fds[2];
    REQUIRE(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
    alpacacore::util::tty_write_syscall_for_testing().store(zero_write);
    errno = 0;
    const bool ok = tty_write_all(fds[1], std::string("x"), 1000);
    const int err = errno;
    alpacacore::util::tty_write_syscall_for_testing().store(nullptr);
    ::close(fds[0]);
    ::close(fds[1]);
    CHECK_FALSE(ok);
    CHECK(err == EIO);
}

TEST_CASE("Serial link - a write to a full queue waits for room and then times out", "[serial][serial_link]") {
    int fds[2];
    REQUIRE(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
    const std::string block(4096, 'x');
    while (::write(fds[1], block.data(), block.size()) > 0) {
    }
    REQUIRE(errno == EAGAIN);  // nothing drains it: the next write must wait on POLLOUT
    errno = 0;
    const auto started = std::chrono::steady_clock::now();
    const bool ok = tty_write_all(fds[1], std::string("y"), 30);  // a wire timeout, real time (decision 0005 rule 6)
    const int err = errno;
    const auto waited = std::chrono::steady_clock::now() - started;
    ::close(fds[0]);
    ::close(fds[1]);
    CHECK_FALSE(ok);
    CHECK(err == ETIMEDOUT);
    CHECK(waited >= std::chrono::milliseconds(30));
}

TEST_CASE("Serial link - a node that is not a tty is refused after a lock warning", "[serial][serial_link]") {
    const auto path = std::filesystem::temp_directory_path() / ("serial_link_2896_" + std::to_string(::getpid()));
    { std::ofstream(path) << ""; }
    std::vector<std::string> warnings;
    const auto previous = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink(
        [&warnings](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn) {
                warnings.emplace_back(message);
            }
        });
    std::string error;
    auto link = SerialLink::open(path.string(), SerialClaimKind::Link, "Gemini focuser", raw_9600, &error);
    alpacacore::logging::set_log_sink(previous);
    std::filesystem::remove(path);
    CHECK_FALSE(link);
    CHECK(error.find("Failed to configure serial port " + path.string()) != std::string::npos);
    REQUIRE(warnings.size() == 1);
    CHECK(warnings[0].find("Could not lock " + path.string() + " for exclusive use") != std::string::npos);
    CHECK_FALSE(is_serial_port_in_use(path.string()));  // the failed open released its claim
}

TEST_CASE("Serial port claim - a port a probe holds is refused with a try-again message", "[serial][serial_link]") {
    alpacacore::util::SerialPortHolder holder;
    holder.kind = SerialClaimKind::Probe;
    holder.owner = "SynScan hand controller check";
    CHECK(alpacacore::util::serial_port_held_message("/dev/ttyUSB3", holder) ==
          "Serial port /dev/ttyUSB3 is busy: the SynScan hand controller check auto-detect scan is still probing it. "
          "Try again in a few seconds.");
}

// ---------------------------------------------------------------------------
// note_unplugged() (issue #3481, decision 0009 point 2a): a removed device
// node is a lost link, found with no I/O on the fd.
// ---------------------------------------------------------------------------

namespace {

// A by-id style link to a pty, removed with the test.
struct NodeLink {
    std::filesystem::path path;
    explicit NodeLink(const std::string& target) {
        static std::atomic<int> serial{0};
        path = std::filesystem::temp_directory_path() /
               ("alpacacore-node-" + std::to_string(::getpid()) + "-" + std::to_string(serial.fetch_add(1)));
        std::filesystem::create_symlink(target, path);
    }
    void point_at(const std::string& target) const {
        std::filesystem::remove(path);
        std::filesystem::create_symlink(target, path);
    }
    ~NodeLink() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
    NodeLink(const NodeLink&) = delete;
    NodeLink& operator=(const NodeLink&) = delete;
};

}  // namespace

// Falsified by: serial_link.h note_unplugged() never latching (returning false whatever the node checks say)
TEST_CASE("Serial link - a removed device node is a lost link with no I/O", "[serial][serial_link][issue3481]") {
    alpacacore::test::PtyPair pty("link-node-gone");
    NodeLink node(pty.slave_path());  // opened through a by-id style link, as a configured port usually is
    auto link = SerialLink::open(node.path.string(), SerialClaimKind::Link, "Gemini flat panel", raw_9600);
    REQUIRE(link);
    CHECK_FALSE(link.note_unplugged());  // the node is there
    CHECK_FALSE(link.lost());

    pty.sever();                   // the kernel removes the pty's node, as it removes /dev/ttyUSB0 on a pull
    CHECK(link.note_unplugged());  // this call set the latch
    CHECK(link.lost());
    CHECK(link.fault() == alpacacore::util::serial_link_unplugged_text());
    CHECK_FALSE(link.note_unplugged());  // only once
    CHECK(link.lost());
}

// Falsified by: serial_link.h watch_node() keeping the path as opened instead of its realpath() (udev moving a by-id
// link to another adapter would read as a pull of a working device)
TEST_CASE("Serial link - a by-id link that moves to another adapter is not a loss",
          "[serial][serial_link][issue3481]") {
    alpacacore::test::PtyPair pty("link-node-held");
    alpacacore::test::PtyPair other("link-node-other");
    NodeLink node(pty.slave_path());
    auto link = SerialLink::open(node.path.string(), SerialClaimKind::Link, "QHY CFW3", raw_9600);
    REQUIRE(link);
    node.point_at(other.slave_path());  // two adapters with one empty serial number share a by-id name
    CHECK_FALSE(link.note_unplugged());
    std::filesystem::remove(node.path);  // the link gone too: the node the fd opened is still there
    CHECK_FALSE(link.note_unplugged());
    CHECK_FALSE(link.lost());
}

// Falsified by: serial_link.h close() not clearing the node watch (a link closed on Disconnect latches a loss when
// the adapter is pulled afterwards)
TEST_CASE("Serial link - a closed link never becomes lost when its node goes", "[serial][serial_link][issue3481]") {
    alpacacore::test::PtyPair pty("link-node-closed");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini flat panel", raw_9600);
    REQUIRE(link);
    link.close();
    pty.sever();
    CHECK_FALSE(link.note_unplugged());
    CHECK_FALSE(link.lost());
    CHECK(link.fault().empty());
}

// Falsified by: serial_link.h take_verdict() not moving the node watch (a link moved into the wrapper's member never
// notices its node going)
TEST_CASE("Serial link - a moved link keeps watching its node", "[serial][serial_link][issue3481]") {
    alpacacore::test::PtyPair pty("link-node-moved");
    SerialLink held;
    held = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini flat panel", raw_9600);
    REQUIRE(held);
    pty.sever();
    CHECK(held.note_unplugged());
    CHECK(held.lost());
}

// Falsified by: serial_link.h node_gone() treating any failed stat() as a gone node (an EACCES on the canonical
// path would read as a pull of a working device)
TEST_CASE("Serial link - a node stat that fails for another reason latches nothing",
          "[serial][serial_link][issue3481]") {
    using alpacacore::util::node_stat_syscall_for_testing;
    alpacacore::test::PtyPair pty("link-node-stat");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini flat panel", raw_9600);
    REQUIRE(link);
    struct RestoreStat {
        alpacacore::util::NodeStatFn previous;
        ~RestoreStat() { node_stat_syscall_for_testing().store(previous); }
    } restore{node_stat_syscall_for_testing().exchange([](const char*, struct stat*) -> int {
        errno = EACCES;
        return -1;
    })};
    CHECK_FALSE(link.note_unplugged());  // a refused stat() proves nothing
    CHECK_FALSE(link.lost());
    CHECK(link.fault().empty());

    node_stat_syscall_for_testing().store([](const char*, struct stat*) -> int {
        errno = ENOENT;
        return -1;
    });
    CHECK(link.note_unplugged());  // the same check reporting the node gone does latch
    CHECK(link.fault() == alpacacore::util::serial_link_unplugged_text());
}

namespace {

// Installed as the node stat(): runs `step` once, on the thread that checks the node, then reports the node gone.
std::function<void()> g_3371_stat_step;
int step_then_gone_stat(const char*, struct stat*) {
    if (auto step = std::exchange(g_3371_stat_step, nullptr)) step();
    errno = ENOENT;
    return -1;
}

}  // namespace

// The node check runs without the fault lock, so a Disconnect or another getter can end the link in between.
// Falsified by: serial_link.h note_unplugged() without its last `node_watch_ != watch || lost_` check (the closed link
// becomes lost, and the loss that another call latched is reported twice).
TEST_CASE("Serial link - a node check that a close or another check overtakes latches nothing",
          "[serial][serial_link][issue3371]") {
    using alpacacore::util::node_stat_syscall_for_testing;
    alpacacore::test::PtyPair pty("link-node-overtaken");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini flat panel", raw_9600);
    REQUIRE(link);
    struct RestoreStat {
        alpacacore::util::NodeStatFn previous = node_stat_syscall_for_testing().exchange(step_then_gone_stat);
        ~RestoreStat() {
            node_stat_syscall_for_testing().store(previous);
            g_3371_stat_step = nullptr;
        }
    } const restore;

    SECTION("a close") {
        g_3371_stat_step = [&] { link.close(); };
        CHECK_FALSE(link.note_unplugged());
        CHECK_FALSE(link.lost());
        CHECK(link.fault().empty());
    }
    SECTION("another check") {
        bool first = false;
        g_3371_stat_step = [&] { first = link.note_unplugged(); };
        CHECK_FALSE(link.note_unplugged());  // the other call set the latch, and only one may report it
        CHECK(first);
        CHECK(link.lost());
        CHECK(link.fault() == alpacacore::util::serial_link_unplugged_text());
    }
}

// Falsified by: serial_link.h take_verdict() not moving fault_unplugged_ (a lost link moved into the wrapper's member
// reads Connected false with an empty fault text)
TEST_CASE("Serial link - a moved link keeps the unplugged fault text until clear_loss",
          "[serial][serial_link][issue3481]") {
    alpacacore::test::PtyPair pty("link-node-moved-text");
    auto link = SerialLink::open(pty.slave_path(), SerialClaimKind::Link, "Gemini flat panel", raw_9600);
    REQUIRE(link);
    pty.sever();
    REQUIRE(link.note_unplugged());
    CHECK(link.note_error(EIO));  // a later loss errno keeps the first verdict's text
    SerialLink held;
    held = std::move(link);
    CHECK(held.lost());
    CHECK(held.fault() == alpacacore::util::serial_link_unplugged_text());
    held.close();  // the port release after a loss keeps why it was lost
    CHECK(held.fault() == alpacacore::util::serial_link_unplugged_text());
    held.clear_loss();
    CHECK_FALSE(held.lost());
    CHECK(held.fault().empty());
}
