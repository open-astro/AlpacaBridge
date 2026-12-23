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

// Serial-transport tests for the Sky-Watcher protocol wrapper, over a
// pty-backed fake motor controller (fake_skywatcher_serial_board.h). These
// drive exchange_serial() itself: the late-reply settle after a timeout, the
// mis-paired-reply shape check and resend, and the ":i" readback's failure
// classification. The UDP loopback tests in test_skywatcher_async.cpp cannot
// reach any of this.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_pty_write.h"
#include "fake_skywatcher_serial_board.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "skywatcher_quiet_wire.h"

using alpacacore::test::FakeMountProfile;
using alpacacore::test::FakeSkyWatcherSerialBoard;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::skywatcher_wire::quiet_wire_wrapper;
using alpacacore::test::skywatcher_wire::QuietWire;
namespace sw = alpacacore::vendor::skywatcher;

namespace {

struct SerialLink {
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherProtocolWrapper& proto = sw::SkyWatcherProtocolWrapper::instance();

    explicit SerialLink(int timeout_ms = 300) {
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Serial;
        info.port_path = board.slave_path();
        info.baud_rate = 9600;
        info.response_timeout_ms = timeout_ms;
        REQUIRE(proto.connect(info));
        REQUIRE_FALSE(proto.get_motor_board_version().empty());  // ":e1" answered
    }
    ~SerialLink() { proto.disconnect(); }
};

}  // namespace

TEST_CASE("SkyWatcher serial - a reply that arrives after the timeout is not read as the next command's answer",
          "[skywatcher][serial]") {
    // A plain tcflush before the next write only discards bytes that have
    // ALREADY arrived. If the previous reply is still in flight it lands
    // after the flush and is consumed as this command's reply: here a ":j1"
    // answered with the STALE counts. exchange_serial marks the link dirty
    // after a timeout and settles (waits for the line to go quiet) before the
    // next write instead.
    SerialLink link(300);
    link.board.set_counts(1, 0x800000);
    // Lands 100 ms after the wrapper gives up, inside the 200 ms settle
    // window. A reply later than that window is only caught by the shape
    // check, which cannot help when it is the SAME command's shape.
    link.board.delay_next_reply(400);
    require_alpaca_error([&] { (void)link.proto.inquire_position(1); }, alpacacore::AlpacaError::DriverException);

    link.board.set_counts(1, 0x812345);
    // The late "=…800000" reply is now on the line (or about to be). The next
    // inquiry must return the NEW counts, i.e. its own reply.
    REQUIRE(link.proto.inquire_position(1) == 0x812345);
}

TEST_CASE("SkyWatcher serial - a mis-paired OK reply is rejected and the command resent once", "[skywatcher][serial]") {
    // An OK reply whose data length does not match the command is a reply to
    // something else. Before the shape check, ":j1" answered with "=00" would
    // have been decoded as counts 0 (a 3-hex-char nothing) and reported as
    // success.
    SerialLink link(300);
    link.board.set_counts(1, 0x8000FF);
    link.board.mispair_next();
    REQUIRE(link.proto.inquire_position(1) == 0x8000FF);
    REQUIRE(link.board.count_frames('j') == 2);  // rejected once, resent once
}

TEST_CASE("SkyWatcher serial - a malformed (byte-dropped) reply is resent and recovers", "[skywatcher][serial]") {
    // A reply with a dropped byte ("25278", neither "=" nor "!") is not a valid
    // answer. Before this change it threw immediately and failed the whole
    // operation. Electrical noise on a serial link produces these, so -- like a
    // mis-paired reply -- the wrapper now settles and resends once, recovering
    // the clean reply.
    SerialLink link(300);
    link.board.set_counts(1, 0x8000FF);
    link.board.malform_next();
    REQUIRE(link.proto.inquire_position(1) == 0x8000FF);
    REQUIRE(link.board.count_frames('j') == 2);  // rejected once, resent once
}

TEST_CASE("SkyWatcher serial - a started :J whose ack was garbled is not reported as rejected on resend",
          "[skywatcher][serial]") {
    // The board applies the first ":J1" (the axis starts) but its ack is garbled.
    // The resend then draws "!2" (motor not stopped) because the axis is running.
    // That refusal proves the first frame landed, so the start succeeded: the
    // driver must not tell the client the move failed while the axis runs.
    SerialLink link(300);
    link.board.reject_j_on_running_axis();
    link.board.malform_next();
    REQUIRE_NOTHROW(link.proto.send_command('J', 1));
    REQUIRE(link.board.count_frames('J') == 2);
    REQUIRE(link.proto.inquire_status(1).running);
}

TEST_CASE("SkyWatcher serial - a genuine :J rejection on the first frame still throws", "[skywatcher][serial]") {
    SerialLink link(300);
    link.board.reject_j_on_running_axis();
    REQUIRE_NOTHROW(link.proto.send_command('J', 1));
    require_alpaca_error([&] { link.proto.send_command('J', 1); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(link.board.count_frames('J') == 2);  // no resend after a "!"
}

TEST_CASE("SkyWatcher serial - giving up on a second mis-pair still settles the line", "[skywatcher][serial]") {
    // send_command settles the link before its one resend. It must also
    // settle before it gives up on a second mis-pair: the stale frame behind
    // the mis-paired reply is still in flight, and a caller that catches the
    // exception and carries on (the driver's dispatch threads do) would have
    // its NEXT command answered by it. When that straggler has the same
    // shape as the next reply the shape check cannot help, so only the
    // settle window catches it (PR #245 review).
    SerialLink link(300);
    link.board.set_counts(1, 0x800000);
    // Two mis-paired ":j1" replies, then a stale ":j" reply (the old counts)
    // landing 50 ms after the second one -- inside the settle window.
    link.board.mispair_next(2, "=800000", 50);
    require_alpaca_error([&] { (void)link.proto.inquire_position(1); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(link.board.count_frames('j') == 2);  // one resend, then gave up

    link.board.set_counts(1, 0x812345);
    // The next inquiry must get its OWN reply, not the straggler.
    REQUIRE(link.proto.inquire_position(1) == 0x812345);
}

TEST_CASE("SkyWatcher serial - giving up on a second malformed reply throws the Malformed refusal",
          "[skywatcher][serial]") {
    // Two byte-dropped replies in a row: the wrapper resends once, then gives up
    // with the "Malformed" refusal (not "Mis-paired"), and the next inquiry is
    // answered by its own reply. (This fake sends no straggler after a malformed
    // reply, so the settle itself is pinned by the mis-pair case above.)
    SerialLink link(300);
    link.board.set_counts(1, 0x800000);
    link.board.malform_next(2);
    try {
        (void)link.proto.inquire_position(1);
        FAIL("expected a malformed-reply refusal");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()).find("Malformed motor controller reply") != std::string::npos);
    }
    REQUIRE(link.board.count_frames('j') == 2);  // one resend, then gave up

    link.board.set_counts(1, 0x812345);
    REQUIRE(link.proto.inquire_position(1) == 0x812345);
}

TEST_CASE("SkyWatcher serial - the settle drain keeps polling after a spurious-readable EAGAIN",
          "[skywatcher][serial]") {
    // poll() can report a tty readable while the read that follows yields EAGAIN.
    // settle_serial used to end the drain there, so a straggler that arrived after
    // that point survived the settle and could pass the next shape check. Model the
    // spurious wakeups through the read seam (two EAGAINs while armed) and require
    // the drain to go on until the straggler is consumed.
    FakeSkyWatcherSerialBoard board;
    // The two mis-paired replies are "=00\r" each (8 one-byte reads). The EAGAINs
    // start once those are consumed, i.e. inside the give-up settle, where the
    // straggler lands 50 ms after the second reply.
    constexpr int kReplyBytes = 8;
    std::atomic<bool> armed{false};
    std::atomic<int> ok_reads{0};
    std::atomic<int> eagain_left{2};
    std::atomic<int> settle_reads{0};
    auto spurious_read = [&](int fd, char* buf, std::size_t n) -> std::ptrdiff_t {
        if (armed.load() && ok_reads.load() >= kReplyBytes) {
            ++settle_reads;
            if (eagain_left.load() > 0) {
                --eagain_left;
                errno = EAGAIN;
                return -1;
            }
        }
        const auto r = ::read(fd, buf, n);
        if (armed.load() && r > 0) ++ok_reads;
        return r;
    };
    sw::SkyWatcherProtocolWrapper proto{spurious_read};
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.baud_rate = 9600;
    info.response_timeout_ms = 300;
    REQUIRE(proto.connect(info));
    board.set_counts(1, 0x800000);
    board.mispair_next(2, "=800000", 50);
    armed = true;
    require_alpaca_error([&] { (void)proto.inquire_position(1); }, alpacacore::AlpacaError::DriverException);
    CHECK(eagain_left.load() == 0);
    // Two EAGAINs, then the straggler's bytes: the drain went on past the first.
    CHECK(settle_reads.load() > 2);
    proto.disconnect();
}

TEST_CASE("SkyWatcher serial - a quiet board times out within the command budget, not the broken-read block",
          "[skywatcher][serial]") {
    // Regression test for the poll()-bounded reads. Some USB CDC-ACM virtual COM
    // ports do NOT honour VMIN=0/VTIME=1 as a read() timeout, so a bare read() on a
    // board that has gone quiet parks forever in n_tty_read, holding io_mutex_ (and
    // the driver mutex above it) and wedging the whole server until it is killed.
    // That broken read is modelled through the read seam: it returns at once when
    // data is present but otherwise blocks (here up to 2 s) rather than timing out.
    // With the board MUTED (quiet, healthy fd) the exchange read never gets data:
    //   - WITH the fix: poll(response_timeout) returns 0, the broken read is never
    //     entered, and the exchange times out at ~response_timeout.
    //   - WITHOUT it (bare read in exchange_serial): the seam blocks the full 2 s
    //     before the exchange deadline is even re-checked.
    // Asserting the call fails well under 2 s fails on the base exchange_serial and
    // passes on the poll-bounded one -- i.e. it catches a revert of the exchange
    // poll(), which the old mis-pair-based version did not (it recovered in ms
    // whether or not the poll was there).
    FakeSkyWatcherSerialBoard board;
    auto vtime_ignoring_read = [](int fd, char* buf, std::size_t n) -> std::ptrdiff_t {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        for (;;) {
            const ssize_t r = ::read(fd, buf, n);
            if (r > 0) {
                return r;  // data present: a real tty returns at once here too
            }
            if (std::chrono::steady_clock::now() >= deadline) {
                return 0;  // bounded so a regression cannot hang the suite
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };
    sw::SkyWatcherProtocolWrapper proto{vtime_ignoring_read};
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.baud_rate = 9600;
    info.response_timeout_ms = 300;
    REQUIRE(proto.connect(info));

    board.set_muted(true);  // board goes quiet (healthy fd): reads get no data
    const auto start = std::chrono::steady_clock::now();
    require_alpaca_error([&] { (void)proto.inquire_position(1); },
                         alpacacore::AlpacaError::DriverException);  // times out, does not hang
    const auto elapsed =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
    // WITH the fix: ~response_timeout (300 ms). WITHOUT it: >= the 2 s broken-read
    // block. The 1500 ms bound fails on the base code and passes on the fix.
    CHECK(elapsed < std::chrono::milliseconds(1500));

    // The first timeout set serial_dirty_, so a second call (still muted) runs
    // settle_serial(200) BEFORE its write -- exercising the broken read on the
    // SETTLE path too, not just exchange. It must also stay bounded; without the
    // settle poll() gate it would block the seam's full 2 s inside settle_serial.
    const auto start2 = std::chrono::steady_clock::now();
    require_alpaca_error([&] { (void)proto.inquire_position(1); }, alpacacore::AlpacaError::DriverException);
    const auto elapsed2 =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start2);
    CHECK(elapsed2 < std::chrono::milliseconds(1500));
    proto.disconnect();
}

TEST_CASE("SkyWatcher serial - a stalled TX buffer (write EAGAIN) is waited out, not failed fast",
          "[skywatcher][serial]") {
    // The fd is kept non-blocking for the read fix, so write() can return EAGAIN
    // before the first byte when the TX buffer is full (a board that stopped
    // draining). util::write_all only retries EAGAIN AFTER a partial write, so it
    // would fail such a frame at once ("Serial write failed: Resource temporarily
    // unavailable"); write_all_bounded instead waits for POLLOUT within the command
    // budget. Model a write that reports EAGAIN a few times before it succeeds (the
    // seam is armed only after connect so the handshake writes go through normally).
    // Without write_all_bounded this throws on the first EAGAIN.
    FakeSkyWatcherSerialBoard board;
    bool armed = false;
    int eagain_left = 0;
    auto flaky_write = [&](int fd, const char* buf, std::size_t n) -> std::ptrdiff_t {
        if (armed && eagain_left > 0) {
            --eagain_left;
            errno = EAGAIN;
            return -1;  // TX buffer "full": not writable yet
        }
        return ::write(fd, buf, n);
    };
    sw::SkyWatcherProtocolWrapper proto{{}, flaky_write};  // default read seam, flaky write seam
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.baud_rate = 9600;
    info.response_timeout_ms = 300;
    REQUIRE(proto.connect(info));

    board.set_counts(1, 0x8000FF);
    armed = true;
    eagain_left = 3;                                 // first three writes of the ":j1" frame report a full TX buffer
    REQUIRE(proto.inquire_position(1) == 0x8000FF);  // waited out EAGAIN; reply read normally
    CHECK(eagain_left == 0);                         // all three EAGAINs consumed (not failed-fast on the first)
    proto.disconnect();
}

TEST_CASE("SkyWatcher serial - a transient failure of the ':i' readback does not disable the diagnostic",
          "[skywatcher][serial]") {
    // Only an explicit "!0" (Unknown command) means the board has no ":i". A
    // timeout or a mis-pair on the readback itself is a transport blip, and a
    // busy link is exactly when the diagnostic matters, so it must stay on.
    SerialLink link(300);

    // 1. The ":i" reply times out: the write is done, the readback is skipped,
    //    nothing throws, and the NEXT write still reads back.
    link.board.delay_next_reply(400, 'i');  // 100 ms past the timeout, inside the settle window
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 5000));
    REQUIRE(link.board.count_frames('I') == 1);
    REQUIRE(link.board.count_frames('i') == 1);
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 5004));
    REQUIRE(link.board.count_frames('I') == 2);
    REQUIRE(link.board.count_frames('i') == 2);  // still enabled

    // 2. A refusal for another reason ("!2" Motor not stopped) is skipped, not
    //    treated as unsupported.
    link.board.reject_next_readback("2");
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 5008));
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 5012));
    REQUIRE(link.board.count_frames('i') == 4);  // still enabled

    // 3. "!0" Unknown command: off until the next connect.
    link.board.set_no_readback(true);
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 5016));
    REQUIRE(link.board.count_frames('i') == 5);
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 5020));
    REQUIRE(link.board.count_frames('i') == 5);  // no further ":i"
}

namespace {
// Every WARN logged while alive, by message.
struct SerialWarnCapture {
    std::vector<std::string> messages;
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    SerialWarnCapture() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) messages.emplace_back(message);
            });
    }
    ~SerialWarnCapture() { alpacacore::logging::set_log_sink(previous); }
    SerialWarnCapture(const SerialWarnCapture&) = delete;
    SerialWarnCapture& operator=(const SerialWarnCapture&) = delete;
    size_t mismatches() const {
        size_t n = 0;
        for (const auto& m : messages) n += m.find("step period readback") != std::string::npos ? 1 : 0;
        return n;
    }
};
}  // namespace

TEST_CASE("SkyWatcher serial - a signed /16 ':i' readback does not warn", "[skywatcher][serial]") {
    // EQM-35 Pro fw 3.47 answers ":i" with the period / 16, signed by the
    // direction (open-astro#1021); the table rows are from the rig log.
    SerialLink link(300);
    SerialWarnCapture warns;
    for (const bool negative : {true, false}) {
        link.board.set_readback_div16(negative);
        for (const uint32_t period : {149590u, 299181u, 56250u, 187u}) {
            REQUIRE_NOTHROW(link.proto.set_step_period(1, period));
        }
    }
    CHECK(link.board.count_frames('i') == 8);
    CHECK(warns.mismatches() == 0);
}

TEST_CASE("SkyWatcher serial - a ':i' readback fitting neither encoding still warns", "[skywatcher][serial]") {
    SerialLink link(300);
    SerialWarnCapture warns;
    link.board.set_readback_div16(true, /*wrong_value=*/9999);
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 149590));
    CHECK(warns.mismatches() == 1);
}

TEST_CASE("SkyWatcher serial - a raw ':i' readback keeps its tolerance and mismatch warning", "[skywatcher][serial]") {
    SerialLink link(300);
    SerialWarnCapture warns;
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 5000));  // verbatim
    CHECK(warns.mismatches() == 0);
    link.board.set_readback_div16(false, /*wrong_value=*/5100);  // raw, 100 off
    REQUIRE_NOTHROW(link.proto.set_step_period(1, 5000));
    CHECK(warns.mismatches() == 1);
}

TEST_CASE("SkyWatcher serial - connect claims the port in the cross-vendor registry and releases it",
          "[skywatcher][serial][registry]") {
    // Issue #230: EQDIR cables share their USB-serial chips with other
    // vendors' hardware, so the registry is what keeps one driver's connect
    // off a port another driver holds. connect_serial() must refuse a held
    // port, claim a free one before opening, and release it on disconnect
    // and on every failure path.
    FakeSkyWatcherSerialBoard board;
    auto& proto = sw::SkyWatcherProtocolWrapper::instance();
    const std::string key = std::filesystem::canonical(board.slave_path()).string();
    REQUIRE_FALSE(alpacacore::util::is_serial_port_in_use(key));

    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.baud_rate = 9600;
    info.response_timeout_ms = 300;

    // Held by "another vendor": refused, nothing on the wire, still held.
    {
        auto other =
            alpacacore::util::SerialPortClaim::acquire(key, alpacacore::util::SerialClaimKind::Link, "Other device");
        REQUIRE(other);
        REQUIRE_FALSE(proto.connect(info));
        REQUIRE(board.frames().empty());
        REQUIRE(alpacacore::util::is_serial_port_in_use(key));
    }

    // Free: claimed for the life of the connection, released on disconnect.
    REQUIRE(proto.connect(info));
    REQUIRE(alpacacore::util::is_serial_port_in_use(key));
    REQUIRE_FALSE(proto.get_motor_board_version().empty());
    proto.disconnect();
    REQUIRE_FALSE(alpacacore::util::is_serial_port_in_use(key));

    // A failed open must not leave a stale claim behind.
    info.port_path = "/dev/alpacacore-no-such-port";
    REQUIRE_FALSE(proto.connect(info));
    REQUIRE_FALSE(alpacacore::util::is_serial_port_in_use(info.port_path));
}

TEST_CASE("SkyWatcher serial - the dual-baud probe finds a Synta EQ board at 115200 and carries the baud",
          "[skywatcher][serial][probe]") {
    // Issue #230: a Synta EQ board over its own USB port speaks 115200 and
    // never answered the 9600-only scan. probe_skywatcher_port_any_baud()
    // tries 9600 first (a Wave answers there) and then 115200.
    FakeSkyWatcherSerialBoard board;
    sw::MotorBoardInfo info;
    int baud = 0;

    SECTION("a Wave answers the 9600 attempt") {
        REQUIRE(sw::probe_skywatcher_port_any_baud(board.slave_path(), info, baud));
        CHECK(baud == 9600);
        CHECK(info.firmware_version == "3.58");
        CHECK(board.count_frames('e') == 1);  // no second attempt
    }

    SECTION("an EQM-35 board only decodes at 115200") {
        FakeSkyWatcherSerialBoard eqm35(FakeMountProfile::eqm35_pro());  // MC 3.39, mount code 0x32
        eqm35.answer_only_at_baud(115200);
        REQUIRE(sw::probe_skywatcher_port_any_baud(eqm35.slave_path(), info, baud));
        CHECK(baud == 115200);
        CHECK(info.firmware_version == "3.39");
        CHECK(info.mount_code == 0x32);
        CHECK(info.model_name == "EQM-35 Pro");
    }

    SECTION("a port another device holds is not probed at all") {
        // The probe's registry claim (#1202; issue #230 before it) covers
        // the echo guard and both rates: nothing is written to a held port.
        const std::string key = std::filesystem::canonical(board.slave_path()).string();
        auto other =
            alpacacore::util::SerialPortClaim::acquire(key, alpacacore::util::SerialClaimKind::Link, "Other device");
        REQUIRE(other);
        REQUIRE_FALSE(sw::probe_skywatcher_port_any_baud(key, info, baud));
        REQUIRE(board.frames().empty());
    }
}

TEST_CASE("SkyWatcher serial discovery - scan keeps held siblings and deduplicates raw aliases",
          "[skywatcher][serial][probe][discovery]") {
    using alpacacore::util::SerialClaimKind;
    using alpacacore::util::SerialPortClaim;
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSkyWatcherSerialBoard sibling;
    FakeSkyWatcherSerialBoard occupied;
    FakeSkyWatcherSerialBoard wave;
    FakeSkyWatcherSerialBoard raw_wave;
    FakeSkyWatcherSerialBoard unsupported;
    for (const auto* board : {&sibling, &occupied, &wave, &raw_wave, &unsupported}) {
        REQUIRE_FALSE(board->slave_path().empty());
    }

    const auto other_device = SerialPortClaim::acquire(occupied.slave_path(), SerialClaimKind::Link, "Other device");
    const auto connected_mount =
        SerialPortClaim::acquire(sibling.slave_path(), SerialClaimKind::Link, "Sky-Watcher mount");
    REQUIRE(other_device);
    REQUIRE(connected_mount);
    tree.add_by_id_link("usb-FTDI_1-occupied", occupied.slave_path());
    tree.add_by_id_link("usb-FTDI_2-sibling", sibling.slave_path());
    tree.add_by_id_link("usb-STM32_3-wave", wave.slave_path());
    tree.add_by_id_link("usb-Unrelated", unsupported.slave_path());
    tree.add_by_id_link("usb-STM32_4-stale", (tree.dev() / "gone").string());
    tree.add_linked_port("ttyACM0", wave.slave_path(), "0483", "STMicroelectronics", "STM32");
    tree.add_linked_port("ttyACM1", raw_wave.slave_path(), "0483", "STMicroelectronics", "STM32");
    tree.add_linked_port("ttyUSB0", unsupported.slave_path(), "1234", "Unrelated", "Adapter");

    const auto ports = sw::enumerate_skywatcher_ports(tree.roots());
    REQUIRE(ports.size() == 3);
    CHECK(ports[0].port_path == sibling.slave_path());
    CHECK(ports[0].device_id == "usb-FTDI_2-sibling");
    CHECK(ports[1].port_path == wave.slave_path());
    CHECK(ports[1].device_id == "usb-STM32_3-wave");
    CHECK(ports[2].port_path == raw_wave.slave_path());
    CHECK(ports[2].device_id.empty());
    CHECK(ports[2].firmware_version == "3.58");
    CHECK(wave.count_frames('e') == 1);
    CHECK(raw_wave.count_frames('e') == 1);
    CHECK(sibling.frames().empty());
    CHECK(occupied.frames().empty());
    CHECK(unsupported.frames().empty());
}

TEST_CASE("SkyWatcher serial discovery - raw nodes scan ttyUSB before ttyACM and carry the baud that answered",
          "[skywatcher][serial][probe][discovery]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSkyWatcherSerialBoard wave;
    FakeSkyWatcherSerialBoard eqm35(FakeMountProfile::eqm35_pro());
    eqm35.answer_only_at_baud(115200);
    tree.add_linked_port("ttyACM0", wave.slave_path(), "0483", "STMicroelectronics", "STM32");
    tree.add_linked_port("ttyUSB0", eqm35.slave_path(), "067b", "Prolific", "PL2303");

    const auto ports = sw::enumerate_skywatcher_ports(tree.roots());
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].port_path == eqm35.slave_path());
    CHECK(ports[0].baud_rate == 115200);
    CHECK(ports[0].firmware_version == "3.39");
    CHECK(ports[0].mount_code == 0x32);
    CHECK(ports[0].model_name == "EQM-35 Pro");
    CHECK(ports[1].port_path == wave.slave_path());
    CHECK(ports[1].baud_rate == 9600);
}

TEST_CASE("SkyWatcher serial discovery - a connected mount on a high raw node keeps its place and is not opened",
          "[skywatcher][serial][probe][discovery]") {
    using alpacacore::util::SerialClaimKind;
    using alpacacore::util::SerialPortClaim;
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSkyWatcherSerialBoard sibling;
    FakeSkyWatcherSerialBoard wave;
    tree.add_linked_port("ttyUSB10", sibling.slave_path(), "067b", "Prolific", "PL2303");
    tree.add_linked_port("ttyUSB11", wave.slave_path(), "0403", "FTDI", "FT232R");
    const auto connected_mount =
        SerialPortClaim::acquire(sibling.slave_path(), SerialClaimKind::Link, "Sky-Watcher mount");
    REQUIRE(connected_mount);

    const auto ports = sw::enumerate_skywatcher_ports(tree.roots());
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].port_path == sibling.slave_path());
    CHECK(ports[0].firmware_version.empty());  // counted, not probed
    CHECK(sibling.frames().empty());
    CHECK(ports[1].port_path == wave.slave_path());
    CHECK(ports[1].firmware_version == "3.58");
}

TEST_CASE("SkyWatcher serial discovery - resolver carries the winning baud and bounds the index",
          "[skywatcher][serial][probe][discovery]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSkyWatcherSerialBoard eqm35(FakeMountProfile::eqm35_pro());
    REQUIRE_FALSE(eqm35.slave_path().empty());
    tree.add_by_id_link("usb-Prolific_EQM-35", eqm35.slave_path());
    eqm35.answer_only_at_baud(115200);

    SECTION("the selected controller is reopened at its working baud") {
        const auto info = sw::resolve_skywatcher_auto(0, tree.roots());
        CHECK(info.type == sw::ConnectionType::Serial);
        CHECK(info.port_path == eqm35.slave_path());
        CHECK(info.baud_rate == 115200);
        sw::SkyWatcherProtocolWrapper protocol;
        REQUIRE(protocol.connect(info));
        CHECK(protocol.get_motor_board_version() == "3.39");
    }

    SECTION("out-of-range does not fall through to Wi-Fi") {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { sw::resolve_skywatcher_auto(1, tree.roots()); }, &message) != 0);
        CHECK(message == "Mount index 1 out of range (found 1 mount(s))");
    }
}

TEST_CASE("FakeSkyWatcherBoard - answer_next answers one command verbatim and applies nothing", "[skywatcher][unit]") {
    alpacacore::test::FakeSkyWatcherBoard board;
    board.answer_next('J', "!4", 2);
    CHECK(board.handle(":J1") == "!4");
    CHECK(board.handle(":f1") == "=101");  // another command is untouched
    CHECK(board.handle(":J2") == "!4");    // either axis
    CHECK_FALSE(board.axis_running(1));
    CHECK_FALSE(board.axis_running(2));
    CHECK(board.frames_seen('J') == 2);
    CHECK(board.handle(":J1") == "=");  // spent
    CHECK(board.axis_running(1));
    board.answer_next('f', "!0", 1, 1);
    CHECK(board.handle(":f1") == "=111");  // skipped: answered as usual
    CHECK(board.handle(":f1") == "!0");
    CHECK(board.handle(":f1") == "=111");
}

TEST_CASE("SkyWatcher serial - a connect with no port or no host says which is missing", "[skywatcher][serial][unit]") {
    sw::SkyWatcherProtocolWrapper proto;
    sw::ConnectionInfo serial;
    serial.type = sw::ConnectionType::Serial;
    CHECK_FALSE(proto.connect(serial));
    CHECK(proto.connect_failure() == "no serial port is set");
    sw::ConnectionInfo network;
    network.type = sw::ConnectionType::Network;
    CHECK_FALSE(proto.connect(network));
    CHECK(proto.connect_failure() == "no host is set");
}

TEST_CASE("SkyWatcher serial - TRACE logs every frame and its reply", "[skywatcher][serial]") {
    SerialLink link(300);
    link.board.set_counts(1, 0x812345);
    std::mutex logged_mutex;
    std::vector<std::string> traces;
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (level != alpacacore::logging::LogLevel::Trace) return;
                                               std::lock_guard<std::mutex> lock(logged_mutex);
                                               traces.emplace_back(message);
                                           });
        CHECK(link.proto.inquire_position(1) == 0x812345);
        CHECK(link.proto.send_raw_command(":e1\r") == "=033A44");
    }
    std::lock_guard<std::mutex> lock(logged_mutex);
    CHECK(std::find(traces.begin(), traces.end(), "MC :j1 -> =452381") != traces.end());
    CHECK(std::find(traces.begin(), traces.end(), "MC raw :e1 -> =033A44") != traces.end());
}

TEST_CASE("SkyWatcher serial - a probe answer that is not a version is no mount", "[skywatcher][serial][probe]") {
    FakeSkyWatcherSerialBoard board;
    board.set_version_reply("ZZZZZZ");
    sw::MotorBoardInfo info;
    int baud = 0;
    CHECK_FALSE(sw::probe_skywatcher_port_any_baud(board.slave_path(), info, baud));
    CHECK(board.count_frames('e') == 2);  // asked at 9600 and at 115200
    CHECK(baud == 0);
}

TEST_CASE("SkyWatcher serial - a probe at another baud skips a SynScan hand controller",
          "[skywatcher][serial][probe]") {
    FakeSkyWatcherSerialBoard board;
    board.answer_synscan_echo(true);
    CHECK(sw::probe_skywatcher_port(board.slave_path(), 115200).empty());
    CHECK(board.count_frames('e') == 0);  // the motor-controller probe was never sent
    board.answer_synscan_echo(false);
    CHECK(sw::probe_skywatcher_port(board.slave_path(), 115200) == "033A44");
}

TEST_CASE("SkyWatcher serial - a probe whose baud switch fails sends nothing", "[skywatcher][serial][probe]") {
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherOsCalls os;
    int asked_baud = 0;
    os.probe_set_baud = [&](int baud) {
        asked_baud = baud;
        return false;
    };
    CHECK(sw::probe_skywatcher_port(board.slave_path(), 115200, os).empty());
    CHECK(asked_baud == 115200);
    CHECK(board.count_frames('e') == 0);  // the line still runs at 9600: no probe on it
}

TEST_CASE("SkyWatcher serial - a probe whose write reports a failure ignores any answer",
          "[skywatcher][serial][probe]") {
    // The frame reaches the board, then the write reports an error (a short write that then failed): the probe
    // gives up instead of reading what the board answered.
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherOsCalls os;
    os.probe_write = [](int fd, const char* data, std::size_t len) {
        CHECK(::write(fd, data, len) == static_cast<ssize_t>(len));
        return false;
    };
    CHECK(sw::probe_skywatcher_port(board.slave_path(), 9600, os).empty());
    CHECK(sw::probe_skywatcher_port(board.slave_path(), 9600) == "033A44");
}

TEST_CASE("SkyWatcher serial - a port whose node cannot be read connects and says link-loss detection is off",
          "[skywatcher][serial]") {
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherOsCalls os;
    os.fstat = [](int, struct stat*) {
        errno = EIO;
        return -1;
    };
    sw::SkyWatcherProtocolWrapper proto{{}, {}, {}, os};
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    std::mutex logged_mutex;
    std::vector<std::string> warnings;
    {
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (level != alpacacore::logging::LogLevel::Warn) return;
                                               std::lock_guard<std::mutex> lock(logged_mutex);
                                               warnings.emplace_back(message);
                                           });
        REQUIRE(proto.connect(info));
    }
    CHECK(proto.link_alive());
    proto.disconnect();
    std::lock_guard<std::mutex> lock(logged_mutex);
    CHECK(std::find(warnings.begin(), warnings.end(),
                    "fstat failed on the newly opened serial port; link-loss detection disabled for this connection: " +
                        alpacacore::util::errno_string(EIO)) != warnings.end());
}

TEST_CASE("SkyWatcher serial - a poll that fails while a frame waits to be written fails the command",
          "[skywatcher][serial]") {
    // Each write reports a full TX buffer until the poll answers, so the frame waits on POLLOUT.
    FakeSkyWatcherSerialBoard board;
    std::atomic<bool> armed{false};
    std::atomic<int> write_polls{0};
    // The next POLLOUT poll's result: -1 with this errno, or 0 for a quiet budget.
    std::atomic<int> poll_errno{0};
    auto write = [&](int fd, const char* buf, std::size_t n) -> std::ptrdiff_t {
        if (armed.load() && write_polls.load() == 0) {
            errno = EAGAIN;
            return -1;
        }
        return ::write(fd, buf, n);
    };
    sw::SkyWatcherOsCalls os;
    os.poll = [&](int fd, short events, int timeout_ms) {
        if (armed.load() && events == POLLOUT) {
            write_polls.fetch_add(1);
            if (const int err = poll_errno.exchange(0); err != 0) {
                errno = err;
                return -1;
            }
            return 0;
        }
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = events;
        return ::poll(&pfd, 1, timeout_ms);
    };
    sw::SkyWatcherProtocolWrapper proto{{}, write, {}, os};
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.response_timeout_ms = 200;
    REQUIRE(proto.connect(info));
    board.set_counts(1, 0x812345);
    armed = true;
    std::string message;
    SECTION("an interrupted poll is retried") {
        poll_errno = EINTR;
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(write_polls.load() == 1);
    }
    SECTION("a quiet poll is retried") {
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(write_polls.load() == 1);
    }
    SECTION("a poll error fails the command with its errno and keeps the link") {
        poll_errno = EINVAL;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
        CHECK(message == "Serial write failed: " + alpacacore::util::errno_string(EINVAL));
        CHECK(proto.is_connected());
    }
    armed = false;
    proto.disconnect();
}

TEST_CASE("SkyWatcher serial - a poll that fails while a reply or a settle waits", "[skywatcher][serial]") {
    FakeSkyWatcherSerialBoard board;
    // The errno the next POLLIN poll fails with, once; 0 polls the tty.
    std::atomic<int> poll_errno{0};
    std::atomic<int> failed_polls{0};
    // How long the failing poll stalls before it reports the errno, once.
    std::atomic<int> stall_ms{0};
    sw::SkyWatcherOsCalls os;
    os.poll = [&](int fd, short events, int timeout_ms) {
        if (events == POLLIN) {
            if (const int err = poll_errno.exchange(0); err != 0) {
                failed_polls.fetch_add(1);
                if (const int stall = stall_ms.exchange(0); stall > 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(stall));
                }
                errno = err;
                return -1;
            }
        }
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = events;
        return ::poll(&pfd, 1, timeout_ms);
    };
    sw::SkyWatcherProtocolWrapper proto{{}, {}, {}, os};
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.response_timeout_ms = 200;
    REQUIRE(proto.connect(info));
    board.set_counts(1, 0x812345);
    std::string message;
    SECTION("an interrupted reply poll is retried") {
        poll_errno = EINTR;
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(failed_polls.load() == 1);
    }
    SECTION("an interrupted settle poll is retried") {
        board.set_muted(true);
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
        board.set_muted(false);
        const int j_frames = board.count_frames('j');
        poll_errno = EINTR;  // the first POLLIN poll of the next command is its settle
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(failed_polls.load() == 1);
        CHECK(board.count_frames('j') == j_frames + 1);
    }
    SECTION("a settle poll interrupted after the window closed ends the drain") {
        board.set_muted(true);
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
        board.set_muted(false);
        poll_errno = EINTR;
        stall_ms = 250;  // past the 200 ms settle window: the re-entered loop finds no time left
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(failed_polls.load() == 1);
        // Falsified by: dropping the `remaining <= 0` break in settle_serial (the drain would
        // call poll with a non-positive timeout and the command would hang or misread).
    }
    SECTION("a poll error that says the device is gone loses the link") {
        poll_errno = EIO;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              static_cast<int>(alpacacore::AlpacaError::NotConnected));
        CHECK(message.find("Serial poll failed: " + alpacacore::util::errno_string(EIO)) != std::string::npos);
        CHECK_FALSE(proto.is_connected());
    }
    SECTION("any other poll error fails the command and keeps the link") {
        poll_errno = EINVAL;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
        CHECK(message == "Serial poll failed: " + alpacacore::util::errno_string(EINVAL));
        CHECK(proto.is_connected());
        CHECK(proto.inquire_position(1) == 0x812345);
    }
    proto.disconnect();
}

TEST_CASE("SkyWatcher serial - a board refusal names its MC command-set error code", "[skywatcher][serial][unit]") {
    SerialLink link(300);
    const std::pair<const char*, const char*> codes[] = {
        {"0", "Unknown command"},      {"1", "Command length error"}, {"2", "Motor not stopped"},
        {"3", "Invalid character"},    {"4", "Not initialized"},      {"5", "Driver sleeping"},
        {"7", "PEC training running"}, {"8", "No valid PEC data"},    {"9", "Motor controller error code 9"}};
    for (const auto& [code, text] : codes) {
        link.board.answer_next('j', std::string("!") + code);
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)link.proto.inquire_position(1); }, &message) != 0);
        CHECK(message == std::string("Motor controller rejected 'j1': ") + text);
    }
}

TEST_CASE("SkyWatcher serial - every known mount code names its model", "[skywatcher][serial][unit]") {
    SerialLink link(300);
    const std::pair<const char*, const char*> models[] = {{"00", "EQ6"},
                                                          {"01", "HEQ5"},
                                                          {"02", "EQ5"},
                                                          {"03", "EQ3"},
                                                          {"04", "EQ8"},
                                                          {"05", "AZ-EQ6"},
                                                          {"06", "AZ-EQ5"},
                                                          {"09", "EQ-AL55i Pro"},
                                                          {"0A", "Star Adventurer"},
                                                          {"0C", "Star Adventurer GTi"},
                                                          {"20", "EQ8-R Pro"},
                                                          {"22", "AZ-EQ6 Pro"},
                                                          {"23", "EQ6-R Pro"},
                                                          {"24", "EQ6 Pro"},
                                                          {"25", "CQ350 Pro"},
                                                          {"31", "EQ5 Pro"},
                                                          {"32", "EQM-35 Pro"},
                                                          {"44", "Wave 100i"},
                                                          {"45", "Wave 150i"},
                                                          {"A2", "AZ-GTe"},
                                                          {"A5", "AZ-GTi"}};
    for (const auto& [code, name] : models) {
        link.board.answer_next('e', std::string("=033A") + code);
        const auto info = link.proto.get_motor_board_info();
        CHECK(info.model_name == name);
        CHECK(info.firmware_version == "3.58");
    }
}

TEST_CASE("SkyWatcher serial - a reply the board model never gives is refused, not decoded",
          "[skywatcher][serial][unit]") {
    SerialLink link(300);
    std::string message;
    const auto refusal = [&](const std::function<void()>& fn) {
        message.clear();
        return alpacacore::test::error_code_of(fn, &message);
    };
    SECTION("zero counts per revolution") {
        link.board.answer_next('a', "=000000");
        CHECK(refusal([&] { (void)link.proto.get_axis_parameters(1); }) != 0);
        CHECK(message == "Motor controller reported zero CPR or timer frequency on axis 1");
    }
    SECTION("a zero high-speed ratio reads as 1") {
        link.board.answer_next('g', "=00");
        CHECK(link.proto.get_axis_parameters(2).high_speed_ratio == 1);
    }
    SECTION("a short steps-per-worm value") {
        link.board.answer_next('s', "=1234");
        CHECK(refusal([&] { (void)link.proto.get_steps_per_worm(1); }) != 0);
        CHECK(message == "Motor controller reply too short for 24-bit value: '1234'");
    }
    SECTION("a position that is not hex") {
        link.board.answer_next('j', "=12ZZ56");
        CHECK(refusal([&] { (void)link.proto.inquire_position(1); }) != 0);
        CHECK(message == "Motor controller reply is not hex: '12ZZ56'");
    }
    SECTION("a status that is not hex") {
        link.board.answer_next('f', "=1G1");
        CHECK(refusal([&] { (void)link.proto.inquire_status(1); }) != 0);
        CHECK(message == "Non-hex status reply: '1G1'");
    }
    SECTION("an axis the board does not have is refused before the wire") {
        const auto frames = link.board.frames().size();
        CHECK(refusal([&] { (void)link.proto.send_command('j', 3); }) != 0);
        CHECK(message == "Invalid motor controller axis 3");
        CHECK(link.board.frames().size() == frames);
    }
}

TEST_CASE("SkyWatcher serial - an empty, an overlong or an unreadable reply ends the exchange",
          "[skywatcher][serial]") {
    FakeSkyWatcherSerialBoard board;
    // 1: a bare frame end; 2: bytes with no frame end; 3: a read error that is not a lost link. Each answers in place
    // of the board's real reply, which stays queued and is flushed before the next frame.
    std::atomic<int> mode{0};
    auto read = [&](int fd, char* buf, std::size_t n) -> std::ptrdiff_t {
        switch (mode.load()) {
            case 1:
                mode = 0;
                *buf = '\r';
                return 1;
            case 2:
                *buf = 'X';
                return 1;
            case 3:
                mode = 0;
                errno = EINVAL;
                return -1;
            default:
                return ::read(fd, buf, n);
        }
    };
    sw::SkyWatcherProtocolWrapper proto{read};
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.response_timeout_ms = 300;
    REQUIRE(proto.connect(info));
    std::string message;
    SECTION("a bare frame end") {
        mode = 1;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) != 0);
        CHECK(message == "Malformed motor controller reply to 'j1': ''");
    }
    SECTION("a reply past 32 bytes") {
        mode = 2;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) != 0);
        mode = 0;
        CHECK(message == "Motor controller reply overflow");
    }
    SECTION("a read error that is not a lost link") {
        mode = 3;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
        CHECK(message.find("Serial read failed: ") == 0);
        CHECK(proto.is_connected());
    }
    board.set_counts(1, 0x812345);
    CHECK(proto.inquire_position(1) == 0x812345);  // the link is usable for the next command
    proto.disconnect();
}

// #2889 (#2942): link_alive() latches a fault past the staleness bound as a lost link, but closes it only when no
// exchange holds the link (it try-locks). The exchange in flight is held inside its write here, so the close is left
// pending; the next exchange, or finish_lost_close(), finishes it.
TEST_CASE("SkyWatcher serial - a loss seen while an exchange holds the link is closed by the next caller",
          "[skywatcher][serial][linkhealth]") {
    FakeSkyWatcherSerialBoard board;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch held;
    std::atomic<bool> hold_next_write{false};
    auto write = [&](int fd, const char* buf, std::size_t n) -> std::ptrdiff_t {
        if (hold_next_write.exchange(false)) held.block();
        return ::write(fd, buf, n);
    };
    sw::SkyWatcherProtocolWrapper proto{{}, write};
    proto.set_task_clock(clock);
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.response_timeout_ms = 100;
    REQUIRE(proto.connect(info));
    board.set_muted(true);
    for (int i = 0; i < 3; ++i) {
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }) != 0);
    }
    REQUIRE_FALSE(proto.link_fault().empty());
    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    board.set_muted(false);
    hold_next_write = true;
    std::thread in_flight([&] { (void)alpacacore::test::worker_code_of([&] { (void)proto.inquire_position(1); }); });
    REQUIRE(held.wait_entered());
    CHECK_FALSE(proto.link_alive());  // lost; the close waits for the exchange that holds the link
    held.release();
    in_flight.join();
    // Read once the exchange is done: is_connected() takes the I/O lock, so read while the write was held it
    // waited out the latch's 20 s bound (#3274). The exchange in flight did not finish the close either.
    CHECK(proto.is_connected());
    SECTION("the next exchange finishes the close") {
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }) ==
              alpacacore::AlpacaError::NotConnected);
    }
    SECTION("finish_lost_close() finishes it") { proto.finish_lost_close(); }
    CHECK_FALSE(proto.is_connected());
    proto.disconnect();
}

TEST_CASE("SkyWatcher serial - a write that never completes or fails is refused, a signal is retried",
          "[skywatcher][serial]") {
    FakeSkyWatcherSerialBoard board;
    // 1: EAGAIN on every call (a TX buffer that never drains); 2: one EINTR; 3: one EINVAL; 4: one zero-byte write.
    std::atomic<int> mode{0};
    auto write = [&](int fd, const char* buf, std::size_t n) -> std::ptrdiff_t {
        switch (mode.load()) {
            case 1:
                errno = EAGAIN;
                return -1;
            case 2:
                mode = 0;
                errno = EINTR;
                return -1;
            case 3:
                mode = 0;
                errno = EINVAL;
                return -1;
            case 4:
                mode = 0;
                return 0;
            default:
                return ::write(fd, buf, n);
        }
    };
    sw::SkyWatcherProtocolWrapper proto{{}, write};
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = board.slave_path();
    info.response_timeout_ms = 200;
    REQUIRE(proto.connect(info));
    board.set_counts(1, 0x812345);
    std::string message;
    const auto j_frames = board.count_frames('j');
    SECTION("a TX buffer that never drains fails at the deadline and keeps the link") {
        mode = 1;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
        mode = 0;
        CHECK(message == "Serial write failed: " + alpacacore::util::errno_string(EAGAIN));
        CHECK(proto.is_connected());
        CHECK(proto.inquire_position(1) == 0x812345);
    }
    SECTION("an interrupted write is retried") {
        mode = 2;
        CHECK(proto.inquire_position(1) == 0x812345);
        CHECK(board.count_frames('j') == j_frames + 1);
    }
    SECTION("a write error that is not a lost link keeps the link") {
        mode = 3;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              static_cast<int>(alpacacore::AlpacaError::DriverException));
        CHECK(message == "Serial write failed: " + alpacacore::util::errno_string(EINVAL));
        CHECK(proto.inquire_position(1) == 0x812345);
    }
    SECTION("a zero-byte write is an I/O error and loses the link") {
        mode = 4;
        CHECK(alpacacore::test::error_code_of([&] { (void)proto.inquire_position(1); }, &message) ==
              static_cast<int>(alpacacore::AlpacaError::NotConnected));
        CHECK(message.find("Serial write failed: " + alpacacore::util::errno_string(EIO)) == 0);
        CHECK_FALSE(proto.is_connected());
    }
    proto.disconnect();
}

TEST_CASE("SkyWatcher serial - the probe gives up within its budget when reads ignore VTIME",
          "[skywatcher][serial][probe]") {
    // #836 bounded the connected link's reads with poll() because some USB
    // CDC-ACM ports ignore VMIN/VTIME and a bare read() then parks forever.
    // The ":e1" probe must hold its 1500 ms budget on such a port too: a
    // silent candidate must not hang the auto-detect scan.
    FakeSkyWatcherSerialBoard board;
    board.set_muted(true);
    board.set_reads_ignore_vtime(true);

    std::promise<std::string> result;
    auto done = result.get_future();
    const auto start = std::chrono::steady_clock::now();
    std::thread prober([&] { result.set_value(sw::probe_skywatcher_port(board.slave_path(), 9600)); });
    // Budget 1500 ms plus margin; a parked read never gets there.
    const bool finished = done.wait_for(std::chrono::milliseconds(3000)) == std::future_status::ready;
    const auto elapsed =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    if (!finished) {
        board.release_blocked_reader();  // unpark the read so the thread can be joined
    }
    prober.join();
    INFO("probe elapsed " << elapsed << " ms");
    REQUIRE(finished);
    CHECK(done.get().empty());
    CHECK(board.count_frames('e') == 1);  // the probe was sent and went unanswered
}

TEST_CASE("SkyWatcher serial - the dual-baud scan gives up within its budget when reads ignore VTIME",
          "[skywatcher][serial][probe]") {
    // The scan always reaches 115200 after a silent 9600 attempt, and that
    // attempt first runs the SynScan echo guard (util/synscan_handset_probe.h)
    // on its own fd: its read must be poll()-bounded too, or the scan parks
    // there on the same silent port.
    FakeSkyWatcherSerialBoard board;
    board.set_muted(true);
    board.set_reads_ignore_vtime(true);

    std::promise<bool> result;
    auto done = result.get_future();
    const auto start = std::chrono::steady_clock::now();
    std::thread prober([&] {
        sw::MotorBoardInfo info;
        int baud = 0;
        result.set_value(sw::probe_skywatcher_port_any_baud(board.slave_path(), info, baud));
    });
    // Budget 1500 (9600 :e1) + 300 (echo guard) + 1500 (115200 :e1) ms plus margin.
    const bool finished = done.wait_for(std::chrono::milliseconds(5000)) == std::future_status::ready;
    const auto elapsed =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    if (!finished) {
        board.release_blocked_reader();  // unpark the read so the thread can be joined
    }
    prober.join();
    INFO("scan elapsed " << elapsed << " ms");
    REQUIRE(finished);
    CHECK_FALSE(done.get());
    CHECK(board.count_frames('e') == 2);  // :e1 went out at both bauds, unanswered
}

// ── open-astro#445: Connected follows the serial link ──────────────────────

namespace {

sw::ConnectionInfo serial_info(const std::string& path) {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Serial;
    info.port_path = path;
    info.baud_rate = 9600;
    info.response_timeout_ms = 300;
    return info;
}

// With `wire`, the driver's wrapper runs on that quiet-wire seam (skywatcher_quiet_wire.h).
std::unique_ptr<alpacacore::TelescopeDriver> serial_driver(const std::string& path, QuietWire* wire = nullptr) {
    return sw::create_skywatcher_telescope(0, serial_info(path), -37.0, 175.0, 50.0,
                                           wire != nullptr ? quiet_wire_wrapper(*wire) : nullptr);
}

// The board stops (true) or starts (false) answering, and the quiet wire knows it.
void mute(FakeSkyWatcherSerialBoard& board, QuietWire& wire, bool on) {
    // Quiet only while nothing can answer: on after the mute, off before the board answers again.
    if (!on) wire.quiet = false;
    board.set_muted(on);
    if (on) wire.quiet = true;
}

using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// A by-id style symlink to a fake board, repointable to a "replugged" one.
struct PortLink {
    std::filesystem::path path;
    explicit PortLink(const std::string& target) {
        path = std::filesystem::temp_directory_path() /
               ("alpacacore-sw445-" + std::to_string(::getpid()) + "-" +
                std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_symlink(target, path);
    }
    void repoint(const std::string& target) const {
        std::filesystem::remove(path);
        std::filesystem::create_symlink(target, path);
    }
    ~PortLink() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
};

}  // namespace

TEST_CASE("SkyWatcher serial - Connected drops when the adapter is pulled, with no client I/O",
          "[skywatcher][serial][connected]") {
    // The #445 rig trace: `connected` read True on every sample for 80 s with
    // the device node gone. Nothing is asked of the mount between the unplug
    // and the read, so the answer must come from the link, not from an error.
    FakeSkyWatcherSerialBoard board;
    const std::string key = std::filesystem::canonical(board.slave_path()).string();
    auto driver = serial_driver(board.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    board.sever_link();
    CHECK_FALSE(driver->get_connected());
    // A link lost under a connected client is a fault, not an idle device: the
    // Devices dot must not read like a mount nobody opened.
    CHECK(driver->get_link_fault().find("lost") != std::string::npos);
    // The stale descriptor is what kept the kernel from handing the returning
    // adapter its old name (/dev/ttyUSB0 -> ttyUSB1); noticing the loss
    // releases it, and the port's registry claim with it. The status poll may
    // hold the link in an exchange at that moment, and that exchange then
    // finishes the close (decision 0009, point 3).
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(key); }, 3s));
    require_alpaca_error([&] { driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);

    // An explicit disconnect of the dead link still completes cleanly, and
    // the client's own disconnect settles the fault.
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("SkyWatcher serial - an operation that hits a dead link fails NotConnected and drops Connected",
          "[skywatcher][serial][connected]") {
    // The other half of the trace: "Serial write failed: Input/output error"
    // from every read, as a generic driver error, with Connected still True.
    FakeSkyWatcherSerialBoard board;
    auto& proto = sw::SkyWatcherProtocolWrapper::instance();
    REQUIRE(proto.connect(serial_info(board.slave_path())));
    REQUIRE_FALSE(proto.get_motor_board_version().empty());

    board.sever_link();
    require_alpaca_error([&] { proto.inquire_position(sw::kAxisRa); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(proto.is_connected());
    proto.disconnect();
}

// #3673: a loss latched while an exchange holds the link leaves its close pending (see "closed by the next caller"
// above). With no client exchange to come, the driver's status poll finishes it on its exit. The poll is paused before
// the Connect that starts it, so no cycle that passed the pause check can latch the loss or close the link early
// (#3768).
TEST_CASE("SkyWatcher serial - a loss seen while an exchange holds the link is closed by the status poll",
          "[skywatcher][serial][linkhealth]") {
    FakeSkyWatcherSerialBoard board;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch held;
    std::atomic<bool> hold_next_write{false};
    auto write = [&](int fd, const char* buf, std::size_t n) -> std::ptrdiff_t {
        if (hold_next_write.exchange(false)) held.block();
        return ::write(fd, buf, n);
    };
    auto owned = std::make_unique<sw::SkyWatcherProtocolWrapper>(sw::SkyWatcherProtocolWrapper::SerialRead{}, write);
    auto* proto = owned.get();
    auto info = serial_info(board.slave_path());
    info.response_timeout_ms = 100;
    auto driver = sw::create_skywatcher_telescope(0, info, -37.0, 175.0, 50.0, std::move(owned), {}, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    board.set_muted(true);
    for (int i = 0; i < 3; ++i) {
        CHECK(alpacacore::test::error_code_of([&] { (void)proto->inquire_position(1); }) != 0);
    }
    clock.advance(alpacacore::util::kLinkStalenessBound + 1s);
    board.set_muted(false);
    hold_next_write = true;
    // jthread: a failed REQUIRE below joins it (the latch is bounded) instead of terminating the binary.
    std::jthread in_flight([&] { (void)alpacacore::test::worker_code_of([&] { (void)proto->inquire_position(1); }); });
    REQUIRE(held.wait_entered());
    CHECK_FALSE(proto->link_alive());  // lost; the close waits for the exchange that holds the link
    held.release();
    in_flight.join();
    REQUIRE(proto->is_connected());  // still pending: only the poll is left to finish it
    sw::set_status_poll_paused_for_testing(*driver, false);
    for (int i = 0; i < 300 && proto->is_connected(); ++i) {
        clock.advance(100ms);
        static_cast<void>(clock.wait_for_woken_settled(2s));
    }
    CHECK_FALSE(proto->is_connected());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - Connected=true on a stale link reconnects instead of short-circuiting",
          "[skywatcher][serial][connected]") {
    // The #445 recovery path: the adapter comes back (here under the same
    // by-id style symlink, repointed as udev does) and the client re-sends
    // Connected=true without a disconnect first. That used to return success
    // with no driver activity at all.
    auto board = std::make_unique<FakeSkyWatcherSerialBoard>();
    PortLink link(board->slave_path());
    auto driver = serial_driver(link.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // A redundant connect on a LIVE link is still a no-op: no connect sequence
    // on the wire. Count ':e' only; the 100 ms status poll sends j/f frames.
    const int identity_queries_before = board->count_frames('e');
    driver->set_connected(true);
    CHECK(board->count_frames('e') == identity_queries_before);

    // devpts assigns st_ino = index + 3, so link_alive() would call a
    // recycled index the same node. The test owns the old index itself: the
    // replacement is built while `board` still holds its master, so the index
    // cannot be reused whatever the driver's reader does with its own fd
    // (open-astro#1245). old_path is captured first because PtyPair::sever()
    // clears slave_path_.
    const std::string old_path = board->slave_path();
    FakeSkyWatcherSerialBoard replugged;
    REQUIRE(replugged.slave_path() != old_path);
    board->sever_link();
    link.repoint(replugged.slave_path());
    REQUIRE(replugged.frames().empty());

    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(replugged.count_frames('e') >= 1);  // the connect sequence really ran
    CHECK_NOTHROW(driver->get_right_ascension());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - a connect whose board never answers leaves Connected false",
          "[skywatcher][serial][connected]") {
    // open() and tcsetattr() succeeding proves only that a port exists. The
    // ":e" identity query is allowed to fail, but the axis-parameter reads
    // after it are not; when they throw, the connect must not stay latched.
    FakeSkyWatcherSerialBoard board;
    board.answer_only_at_baud(115200);  // the driver speaks 9600: nothing decodes
    const std::string key = std::filesystem::canonical(board.slave_path()).string();
    auto driver = serial_driver(board.slave_path());

    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(key));
}

TEST_CASE("SkyWatcher serial - separate drivers keep separate links", "[skywatcher][serial][connected]") {
    FakeSkyWatcherSerialBoard first;
    FakeSkyWatcherSerialBoard second;
    first.set_version_reply("032732");
    auto a = serial_driver(first.slave_path());
    auto b = sw::create_skywatcher_telescope(1, serial_info(second.slave_path()), -37.0, 175.0, 50.0);
    a->set_connected(true);
    b->set_connected(true);
    CHECK(a->command_string("e1", false) == "=032732");
    CHECK(b->command_string("e1", false) == "=033A44");
    CHECK(a->get_connected());
    // Disconnecting B must not close A's descriptor or change A's Connected.
    b->set_connected(false);
    CHECK(a->get_connected());
    CHECK_NOTHROW(a->get_right_ascension());
    b->set_connected(true);
    first.sever_link();
    CHECK_FALSE(a->get_connected());
    CHECK(b->get_connected());
    CHECK_NOTHROW(b->get_right_ascension());
    a->set_connected(false);
    CHECK(b->get_connected());
    b->set_connected(false);
}

// Uses the real transport, but makes a link disappear immediately after one
// successful health probe. The next probe observes loss deterministically.
class LateLossProtocol final : public sw::SkyWatcherProtocolWrapper {
public:
    void arm(std::function<void()> callback) {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        owner_ = std::this_thread::get_id();
        after_probe_ = std::move(callback);
    }
    bool link_alive() override {
        const bool result = sw::SkyWatcherProtocolWrapper::link_alive();
        std::function<void()> callback;
        {
            std::lock_guard<std::mutex> lock(callback_mutex_);
            if (owner_ == std::this_thread::get_id()) {
                callback = std::move(after_probe_);
                after_probe_ = {};
            }
        }
        if (callback) callback();
        return result;
    }

private:
    std::mutex callback_mutex_;
    std::thread::id owner_;
    std::function<void()> after_probe_;
};

TEST_CASE("SkyWatcher serial - late loss joins an old pulse before reconnecting",
          "[skywatcher][serial][connected][late-loss]") {
    FakeSkyWatcherSerialBoard board;
    FakeSkyWatcherSerialBoard replugged;
    PortLink port(board.slave_path());
    auto protocol = std::make_unique<LateLossProtocol>();
    auto* probe = protocol.get();
    auto driver =
        sw::create_skywatcher_telescope(0, serial_info(port.path.string()), -37.0, 175.0, 50.0, std::move(protocol));
    driver->set_connected(true);
    driver->set_tracking(true);
    const auto starts = board.count_frames('J');
    // Only the fake board moves. Wait for dispatch before introducing the loss.
    driver->pulse_guide(0, 400);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (board.count_frames('J') == starts && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    REQUIRE(board.count_frames('J') > starts);
    probe->arm([&] {
        board.sever_link();
        port.repoint(replugged.slave_path());
    });
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(replugged.count_frames('e') > 0);
    // Without the late-loss join, the old pulse timer sends its stop to the
    // NEW board after reconnect. Observe beyond the original pulse deadline.
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    CHECK(replugged.count_frames('K') == 0);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - immediate no-progress reads do not spin at the timeout",
          "[skywatcher][serial][read-stall]") {
    const int retry = GENERATE(0, EAGAIN, EINTR);
    FakeSkyWatcherSerialBoard board;
    bool no_progress = false;
    int reads = 0;
    sw::SkyWatcherProtocolWrapper protocol([&](int fd, char* data, std::size_t size) -> std::ptrdiff_t {
        if (no_progress) {
            ++reads;
            errno = retry;
            return retry == 0 ? 0 : -1;
        }
        return ::read(fd, data, size);
    });
    REQUIRE(protocol.connect(serial_info(board.slave_path())));
    REQUIRE_FALSE(protocol.get_motor_board_version().empty());
    no_progress = true;
    CHECK_THROWS(protocol.send_command('j', 1, "", 60));
    CHECK(reads > 0);
    CHECK(reads <= 100);
    // A still-present node with no answer retains the existing timeout policy.
    CHECK(protocol.link_alive());
}

TEST_CASE("SkyWatcher serial - read errors on a present node lose the link", "[skywatcher][serial][connected]") {
    const int failure = GENERATE(EIO, ENXIO, ENODEV, EBADF);
    FakeSkyWatcherSerialBoard board;
    bool fail_read = false;
    sw::SkyWatcherProtocolWrapper protocol([&](int fd, char* data, std::size_t size) -> std::ptrdiff_t {
        if (fail_read) {
            errno = failure;
            return -1;
        }
        return ::read(fd, data, size);
    });
    const std::string key = std::filesystem::canonical(board.slave_path()).string();
    REQUIRE(protocol.connect(serial_info(board.slave_path())));
    REQUIRE_FALSE(protocol.get_motor_board_version().empty());
    fail_read = true;
    REQUIRE(std::filesystem::exists(board.slave_path()));
    require_alpaca_error([&] { protocol.inquire_position(1); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(protocol.link_alive());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(key));
}

// Issue #2262: over serial the errno verdict is the shared util::SerialLink one, so EBADF on the
// wrapper's own fd, met by its own write (no seam), is a lost link (the wrapper already counted it in
// a list of its own, now gone): the command fails NotConnected, link_alive(), which the driver's
// Connected reads, goes false, the port is released, and the next connect starts clean. The fd is
// found with fds_open_on()/new_fd() and made unwritable in place; the flush before the write fails
// on it unchecked, as it always did, and the node check still sees a present node.
TEST_CASE("SkyWatcher serial - EBADF on the wrapper's own fd is a lost link until the next connect",
          "[skywatcher][serial][unit][link-lost][issue2262]") {
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherProtocolWrapper protocol;
    const auto info = serial_info(board.slave_path());
    const std::string key = std::filesystem::canonical(board.slave_path()).string();
    const auto before = alpacacore::test::fds_open_on(board.slave_path());
    REQUIRE(protocol.connect(info));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(board.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE_FALSE(protocol.get_motor_board_version().empty());
    REQUIRE(protocol.link_alive());

    REQUIRE(alpacacore::test::make_fd_unwritable(fd));
    require_alpaca_error([&] { protocol.inquire_position(sw::kAxisRa); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(protocol.link_alive());
    CHECK_FALSE(protocol.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(key));

    protocol.disconnect();
    REQUIRE(protocol.connect(info));
    CHECK(protocol.link_alive());
    CHECK_NOTHROW(protocol.inquire_position(sw::kAxisRa));
    protocol.disconnect();
}

// ── open-astro#505: a board that stops answering on a healthy link ──────────
//
// Distinct from #445 above: there the node is REMOVED, Connected drops and
// operations throw NotConnected. Here the mount is powered off with the
// adapter still plugged in, so the fd is healthy, the node still resolves,
// link_alive() stays true, and only the exchange timeouts reveal anything.
// Reproduced on an EQM-35 Pro 2026-09-17: `connected` read true for every one
// of 62 samples, and the reported right ascension kept ADVANCING at sidereal
// rate off the cached hour angle while the mount was unpowered — stale data
// that ticks is far harder for a client to notice than stale data that sits.

namespace {

void require_driver_error(const std::function<void()>& fn, const std::string& needle) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find(needle) != std::string::npos);
        return;
    }
    FAIL("expected AlpacaException(DriverException) containing '" << needle << "'");
}

}  // namespace

TEST_CASE("SkyWatcher serial - a silent board latches a link fault after three exchanges, Connected stays true",
          "[skywatcher][serial][linkhealth]") {
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    sw::SkyWatcherProtocolWrapper protocol{{}, {}, {}, wire.os()};
    REQUIRE(protocol.connect(serial_info(board.slave_path())));
    REQUIRE_FALSE(protocol.get_motor_board_version().empty());
    CHECK_FALSE(protocol.link_faulted());

    mute(board, wire, true);
    // One transient timeout must not brick a session: a single mis-timed reply
    // during a slew is ordinary.
    require_alpaca_error([&] { (void)protocol.inquire_position(sw::kAxisRa); },
                         alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(protocol.link_faulted());
    require_alpaca_error([&] { (void)protocol.inquire_position(sw::kAxisRa); },
                         alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(protocol.link_faulted());
    require_alpaca_error([&] { (void)protocol.inquire_position(sw::kAxisRa); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(protocol.link_faulted());
    CHECK(protocol.link_fault().find("consecutive failures") != std::string::npos);

    // The node is still there and the board may come back on the same fd, so
    // the client — not the driver — decides whether to reconnect (#237).
    CHECK(protocol.is_connected());
    CHECK(protocol.link_alive());

    // The driver must keep talking while faulted: on a polled link these reads
    // are the only traffic that can ever clear the latch.
    const int frames_while_faulted = board.count_frames('j');
    require_alpaca_error([&] { (void)protocol.inquire_position(sw::kAxisRa); },
                         alpacacore::AlpacaError::DriverException);
    // The quiet wire ends the wait in virtual time, so the board's thread may read the frame after the call returned.
    CHECK(wait_until([&] { return board.count_frames('j') > frames_while_faulted; }, 5s));

    const std::uint64_t epoch_before = protocol.link_recovery_epoch();
    mute(board, wire, false);
    CHECK(protocol.inquire_position(sw::kAxisRa) == 0x800000);
    CHECK_FALSE(protocol.link_faulted());
    CHECK(protocol.link_recovery_epoch() == epoch_before + 1);
    CHECK(protocol.is_connected());  // never dropped, so no reconnect was needed
    protocol.disconnect();
}

TEST_CASE("SkyWatcher serial - the connected port is claimed exclusively and released on disconnect",
          "[skywatcher][serial][exclusive]") {
    // open-astro#912: an outside open reprograms the line and makes a reconnect
    // fail EBUSY. TIOCEXCL refuses a non-root open while we hold the port.
    if (geteuid() == 0) {
        SUCCEED("root bypasses TIOCEXCL");
        return;
    }
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherProtocolWrapper protocol;
    REQUIRE(protocol.connect(serial_info(board.slave_path())));

    errno = 0;
    int fd = open(board.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    const int err = errno;
    if (fd >= 0) close(fd);
    CHECK(fd < 0);
    CHECK(err == EBUSY);

    protocol.disconnect();
    fd = open(board.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    CHECK(fd >= 0);
    if (fd >= 0) close(fd);
}

TEST_CASE("SkyWatcher serial - a latched fault from a reprogrammed line recovers without a reconnect",
          "[skywatcher][serial][linkhealth]") {
    // open-astro#912: line settings belong to the tty. After an outside open
    // leaves it at the wrong rate the board is unreachable until the driver
    // re-applies its own settings.
    FakeSkyWatcherSerialBoard board;
    board.answer_only_at_baud(9600);
    QuietWire wire;
    sw::SkyWatcherProtocolWrapper protocol{{}, {}, {}, wire.os()};
    REQUIRE(protocol.connect(serial_info(board.slave_path())));
    REQUIRE(protocol.inquire_position(sw::kAxisRa) == 0x800000);

    mute(board, wire, true);
    for (int i = 0; i < 3; ++i) {
        require_alpaca_error([&] { (void)protocol.inquire_position(sw::kAxisRa); },
                             alpacacore::AlpacaError::DriverException);
    }
    CHECK(protocol.link_faulted());

    // An outside open leaves the shared line at the wrong rate, then the board
    // answers again. The first exchange may still time out; the driver
    // re-applies its settings, so a later one succeeds without a reconnect.
    board.set_line_baud(115200);
    mute(board, wire, false);
    bool recovered = false;
    for (int i = 0; i < 3 && !recovered; ++i) {
        try {
            recovered = protocol.inquire_position(sw::kAxisRa) == 0x800000;
        } catch (const alpacacore::AlpacaException&) {
        }
    }
    CHECK(recovered);
    CHECK_FALSE(protocol.link_faulted());
    CHECK(protocol.is_connected());
    protocol.disconnect();
}

TEST_CASE("SkyWatcher serial - a faulted link refuses the position cache instead of serving it",
          "[skywatcher][serial][linkhealth]") {
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    auto driver = serial_driver(board.slave_path(), &wire);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const double ra_before = driver->get_right_ascension();

    mute(board, wire, true);
    // Getters never ask the board (decision 0010): the status poll finds the
    // silence. Until it latches the fault the frame is served; once latched the
    // frame is not an answer at any age.
    REQUIRE(wait_until([&] { return !driver->get_link_fault().empty(); }, 6s));
    require_driver_error([&] { driver->get_right_ascension(); }, "communications compromised");
    require_driver_error([&] { driver->get_declination(); }, "communications compromised");
    CHECK(driver->get_connected());  // DriverException, not NotConnected
    CHECK_FALSE(driver->get_link_fault().empty());  // surfaced to the management listing

    mute(board, wire, false);
    // Recovery is automatic: no reconnect, no client action; the poll's first
    // good reply clears the latch.
    REQUIRE(wait_until([&] { return driver->get_link_fault().empty(); }, 6s));
    const double ra_after = driver->get_right_ascension();
    CHECK(std::abs(ra_after - ra_before) < 0.01);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - a faulted link refuses Slewing and every start without sending; AbortSlew stop goes out",
          "[skywatcher][serial][linkhealth]") {
    // open-astro#882: driver-lifecycle.instructions.md "Cache-backed reads must track link health" —
    // value reads AND writes throw the same DriverException while latched.
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    auto driver = serial_driver(board.slave_path(), &wire);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_NOTHROW(driver->get_slewing());
    driver->move_axis(0, 1.0);  // commanded motion: Slewing would answer true from it
    REQUIRE(driver->get_slewing());

    mute(board, wire, true);
    REQUIRE(wait_until([&] { return !driver->get_link_fault().empty(); }, 6s));

    const auto expect_compromised = [&](const std::function<void()>& fn) {
        try {
            fn();
            FAIL_CHECK("expected a DriverException");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(e.what()).find("communications compromised") != std::string::npos);
        }
    };
    // The status poll keeps probing a faulted link ('f'/'j'); anything else on
    // the wire after this point is a command the driver should have refused.
    const std::size_t frames_before = board.frames().size();
    expect_compromised([&] { driver->get_slewing(); });
    expect_compromised([&] { driver->set_tracking(true); });
    expect_compromised([&] { driver->move_axis(0, 1.0); });
    expect_compromised([&] { driver->pulse_guide(0, 500); });
    expect_compromised([&] { driver->sync_to_coordinates(1.0, 10.0); });
    expect_compromised([&] { driver->slew_to_coordinates_async(1.0, 10.0); });
    // open-astro#2068: AbortSlew sends its ':L' stops (the silent board never acks them, so it still throws).
    expect_compromised([&] { driver->abort_slew(); });
    expect_compromised([&] { driver->set_tracking_rate(1); });
    expect_compromised([&] { driver->command_string("V1", true); });
    expect_compromised([&] { driver->park(); });
    expect_compromised([&] { driver->unpark(); });
    expect_compromised([&] { driver->find_home(); });
    expect_compromised([&] { driver->set_right_ascension_rate(0.5); });
    expect_compromised([&] { driver->set_declination_rate(1.0); });
    // State getters answer from commanded state, which is no more trustworthy
    // than the stale frame once the link is down.
    expect_compromised([&] { driver->get_tracking(); });
    expect_compromised([&] { driver->get_tracking_rate(); });
    expect_compromised([&] { driver->get_right_ascension_rate(); });
    expect_compromised([&] { driver->get_declination_rate(); });
    expect_compromised([&] { driver->get_guide_rate(); });  // decision 0009 rule 1 (open-astro#1786)
    expect_compromised([&] { driver->get_is_pulse_guiding(); });
    expect_compromised([&] { driver->get_at_home(); });
    expect_compromised([&] { driver->get_at_park(); });
    expect_compromised([&] { driver->get_side_of_pier(); });
    const auto frames = board.frames();
    int stop_frames = 0;
    for (std::size_t i = frames_before; i < frames.size(); ++i) {
        INFO("unexpected frame on a faulted link: " << frames[i]);
        CHECK((frames[i][0] == 'f' || frames[i][0] == 'j' || frames[i][0] == 'L'));
        stop_frames += frames[i][0] == 'L' ? 1 : 0;
    }
    CHECK(stop_frames >= 1);  // the AbortSlew above

    CHECK(driver->get_connected());               // DriverException, not NotConnected
    CHECK_NOTHROW(driver->get_alignment_mode());  // static metadata keeps answering
    CHECK_NOTHROW(driver->get_equatorial_system());
    CHECK_NOTHROW(driver->get_can_pulse_guide());

    mute(board, wire, false);
    REQUIRE(wait_until([&] { return driver->get_link_fault().empty(); }, 6s));
    CHECK_NOTHROW(driver->get_slewing());
    CHECK_NOTHROW(driver->set_tracking(true));
    CHECK_NOTHROW(driver->get_tracking());
    CHECK_NOTHROW(driver->get_tracking_rate());
    CHECK_NOTHROW(driver->get_right_ascension_rate());
    CHECK_NOTHROW(driver->get_declination_rate());
    CHECK_NOTHROW(driver->get_guide_rate());
    CHECK_NOTHROW(driver->get_is_pulse_guiding());
    CHECK_NOTHROW(driver->get_at_home());
    CHECK_NOTHROW(driver->get_at_park());
    CHECK_NOTHROW(driver->get_side_of_pier());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - a faulted link refuses a hemisphere-crossing SiteLatitude write",
          "[skywatcher][serial][linkhealth]") {
    // open-astro#882: crossing the equator while tracking re-applies the drive
    // on the board, so that write is refused like every other command while
    // latched, and the stored site is left as it was.
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    auto driver = serial_driver(board.slave_path(), &wire);  // site latitude -37.0
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_tracking(true);
    REQUIRE(driver->get_tracking());

    mute(board, wire, true);
    REQUIRE(wait_until([&] { return !driver->get_link_fault().empty(); }, 6s));

    const std::size_t frames_before = board.frames().size();
    try {
        driver->set_site_latitude(51.477833);
        FAIL_CHECK("expected a DriverException");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("communications compromised") != std::string::npos);
    }
    const auto frames = board.frames();
    for (std::size_t i = frames_before; i < frames.size(); ++i) {
        INFO("unexpected frame on a faulted link: " << frames[i]);
        CHECK((frames[i][0] == 'f' || frames[i][0] == 'j'));
    }
    CHECK(driver->get_site_latitude() == -37.0);
    CHECK(driver->get_connected());

    mute(board, wire, false);
    REQUIRE(wait_until([&] { return driver->get_link_fault().empty(); }, 6s));
    CHECK_NOTHROW(driver->set_site_latitude(51.477833));
    CHECK(driver->get_site_latitude() == 51.477833);
    driver->set_connected(false);
}

namespace {

int count_exact_frames(const FakeSkyWatcherSerialBoard& board, const std::string& frame) {
    int n = 0;
    for (const auto& f : board.frames()) {
        if (f == frame) ++n;
    }
    return n;
}

// A serial driver and its board on one FakeTaskClock, on the quiet wire (#3274): the duty worker's 3 s period, the
// status poll and every stop wait run in virtual time, and a muted board fails each exchange at once, so a stretch
// of virtual time costs only the exchanges it holds.
struct DutyRig {
    alpacacore::test::FakeTaskClock clock;
    FakeSkyWatcherSerialBoard board{FakeMountProfile::wave_100i(), clock};
    QuietWire wire;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    DutyRig() {
        driver = sw::create_skywatcher_telescope(0, serial_info(board.slave_path()), -37.0, 175.0, 50.0,
                                                 quiet_wire_wrapper(wire), {}, clock);
        driver->set_connected(true);
    }
    ~DutyRig() { driver->set_connected(false); }
    DutyRig(const DutyRig&) = delete;
    DutyRig& operator=(const DutyRig&) = delete;

    // step_until() in status-poll periods; false once `budget` of virtual time has passed.
    bool tick_until(const std::function<bool()>& pred, std::chrono::milliseconds budget) {
        return alpacacore::test::step_until(clock, pred, {.step = std::chrono::milliseconds(100), .limit = budget});
    }
    // `d` of virtual time, the stretch the case asserts the driver sent nothing in.
    void tick_for(std::chrono::milliseconds d) {
        const auto start = clock.now();
        static_cast<void>(tick_until([] { return false; }, d));
        REQUIRE(clock.now() - start >= d);  // step_until() gives up early when the clock does not go quiet
    }
    void mute(bool on) {
        // Quiet only while nothing can answer: on after the mute, off before the board answers again.
        if (!on) wire.quiet = false;
        board.set_muted(on);
        if (on) wire.quiet = true;
    }

    // Sets a sub-floor DeclinationRate (on-time clamped to 50 ms of each 3 s duty
    // period) and returns once a burst has started and its stop has landed, so
    // the duty worker is idle between bursts. A link that faults mid-burst keeps
    // resending the burst's stop (the burst END is not gated), which would hide
    // a start that should have been refused.
    void start_dec_duty_and_wait_idle() {
        alpacacore::test::call_stepping(clock, [&] { driver->set_tracking(true); });
        const int starts = count_exact_frames(board, "J2");
        alpacacore::test::call_stepping(clock, [&] { driver->set_declination_rate(0.01); });
        REQUIRE(tick_until([&] { return count_exact_frames(board, "J2") > starts; }, 5s));
        REQUIRE(tick_until([&] { return !board.axis_running(2); }, 2s));
        // The stop's confirming ':f2' follows the ':K2' at once; let it land.
        tick_for(std::chrono::milliseconds(300));
    }
};

// No frame but the status poll's ':f'/':j' inquiries since @p from.
void check_only_poll_frames(const FakeSkyWatcherSerialBoard& board, std::size_t from) {
    const auto frames = board.frames();
    for (std::size_t i = from; i < frames.size(); ++i) {
        INFO("unexpected frame on a faulted link: " << frames[i]);
        CHECK((frames[i][0] == 'f' || frames[i][0] == 'j'));
    }
}

}  // namespace

TEST_CASE("SkyWatcher serial - a faulted link starts no sub-floor rate burst until it recovers",
          "[skywatcher][serial][linkhealth]") {
    // open-astro#882: a duty burst is a motion command the driver sends by
    // itself. On a muted board a refused-too-late start shows as its leading
    // ':K2' (the stop before the start), which times out before any ':G2',
    // ':I2' or ':J2' goes out, so the check is "nothing but the poll".
    DutyRig r;
    REQUIRE(r.driver->get_connected());
    r.start_dec_duty_and_wait_idle();

    r.mute(true);
    REQUIRE(r.tick_until([&] { return !r.driver->get_link_fault().empty(); }, 6s));
    // A start attempt in flight when the latch set may still be timing out.
    r.tick_for(std::chrono::milliseconds(1500));
    const std::size_t frames_before = r.board.frames().size();
    r.tick_for(std::chrono::milliseconds(6500));  // more than two duty periods
    REQUIRE_FALSE(r.driver->get_link_fault().empty());
    check_only_poll_frames(r.board, frames_before);

    const int starts = count_exact_frames(r.board, "J2");
    r.mute(false);
    REQUIRE(r.tick_until([&] { return r.driver->get_link_fault().empty(); }, 6s));
    CHECK(r.tick_until([&] { return count_exact_frames(r.board, "J2") > starts; }, 5s));
}

TEST_CASE("SkyWatcher serial - a board that restarted under a recovered link starts no sub-floor rate burst",
          "[skywatcher][serial][linkhealth]") {
    // open-astro#882: the board answers again, so an ungated start would reach
    // it as ':K2' ':G2' ':I2' ':J2' and drive an axis whose position registers
    // no longer mean anything.
    DutyRig r;
    REQUIRE(r.driver->get_connected());
    r.start_dec_duty_and_wait_idle();

    r.mute(true);
    REQUIRE(r.tick_until([&] { return !r.driver->get_link_fault().empty(); }, 6s));
    r.board.set_init_done(false);
    r.mute(false);
    REQUIRE(r.tick_until([&] { return r.driver->get_link_fault().find("restarted") != std::string::npos; }, 6s));
    // A burst started between the good reply and the restart check ends in 50 ms.
    r.tick_for(std::chrono::milliseconds(1000));
    const std::size_t frames_before = r.board.frames().size();
    r.tick_for(std::chrono::milliseconds(6500));  // more than two duty periods
    check_only_poll_frames(r.board, frames_before);
    CHECK_FALSE(r.board.axis_running(2));
}

TEST_CASE("SkyWatcher serial - state getters on a faulted link that is then lost report NotConnected",
          "[skywatcher][serial][linkhealth]") {
    // open-astro#882 review: the latch outlives the link (the fault text stays
    // until the client disconnects), so a state getter that tests the latch
    // before the connection answered DriverException while Connected read false.
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    auto driver = serial_driver(board.slave_path(), &wire);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mute(board, wire, true);
    REQUIRE(wait_until([&] { return !driver->get_link_fault().empty(); }, 6s));
    board.sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, 6s));
    REQUIRE_FALSE(driver->get_link_fault().empty());  // the latch is still set

    const auto expect_not_connected = [&](const char* name, const std::function<void()>& fn) {
        INFO(name);
        try {
            fn();
            FAIL_CHECK("expected NotConnected");
        } catch (const alpacacore::AlpacaException& e) {
            INFO(e.what());
            CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        }
    };
    expect_not_connected("TrackingRate", [&] { driver->get_tracking_rate(); });
    expect_not_connected("RightAscensionRate", [&] { driver->get_right_ascension_rate(); });
    expect_not_connected("DeclinationRate", [&] { driver->get_declination_rate(); });
    expect_not_connected("Tracking", [&] { driver->get_tracking(); });
    expect_not_connected("IsPulseGuiding", [&] { driver->get_is_pulse_guiding(); });
    expect_not_connected("AtHome", [&] { driver->get_at_home(); });
    expect_not_connected("AtPark", [&] { driver->get_at_park(); });
    expect_not_connected("SideOfPier", [&] { driver->get_side_of_pier(); });
    expect_not_connected("Slewing", [&] { driver->get_slewing(); });
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - a board that restarted while the link was down is not silently resumed",
          "[skywatcher][serial][linkhealth]") {
    // The hardware run's sharpest finding (EQM-35 Pro, 2026-09-17): after a
    // mains power cycle the board answered every frame normally while ":f1"
    // read "=100" - initialization cleared - and ":j2" read the bare home
    // count. The driver only sends ":F" at connect, so it would have gone on
    // serving reset registers as a position for the rest of the session, and
    // the board would have refused every motion command.
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    auto driver = serial_driver(board.slave_path(), &wire);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_NOTHROW(driver->get_right_ascension());

    mute(board, wire, true);
    REQUIRE(wait_until([&] { return !driver->get_link_fault().empty(); }, 6s));

    // The board comes back - but it is not the board we set up. The status
    // poll's first good reply finds out.
    board.set_init_done(false);
    mute(board, wire, false);
    REQUIRE(wait_until([&] { return driver->get_link_fault().find("restarted") != std::string::npos; }, 6s));
    require_driver_error([&] { driver->get_right_ascension(); }, "restarted");
    // Terminal for the session: the latch cleared on that good reply, so
    // nothing else would ever raise this again.
    require_driver_error([&] { driver->get_right_ascension(); }, "restarted");
    CHECK(driver->get_connected());
    // The link latch cleared on the good reply, but every read still fails:
    // the management listing must keep reporting a fault.
    CHECK(driver->get_link_fault().find("restarted") != std::string::npos);

    // A reconnect re-runs the ":F" init, which is what actually fixes it.
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK_NOTHROW(driver->get_right_ascension());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// #2889 (#2942): the restart check after a recovered link probes both axes. A probe that fails leaves the recovery
// unchecked, so the next poll checks it again rather than skipping it for the rest of the session. The poll's own
// sample reads ":f1" and ":f2" first; the check's ":f1" right after them is the one refused.
TEST_CASE("SkyWatcher serial - a restart check whose probe fails runs again on the next poll",
          "[skywatcher][serial][linkhealth]") {
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    auto driver = serial_driver(board.slave_path(), &wire);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_NOTHROW(driver->get_right_ascension());

    mute(board, wire, true);
    REQUIRE(wait_until([&] { return !driver->get_link_fault().empty(); }, 6s));
    board.set_init_done(false);
    const int status_reads = board.count_frames('f');
    board.answer_next('f', "!0", 1, 2);
    mute(board, wire, false);
    REQUIRE(wait_until([&] { return driver->get_link_fault().find("restarted") != std::string::npos; }, 6s));
    // The muted frames were recorded without an answer; of the answered ones, the third was the refused probe and a
    // later poll's check found the restart.
    CHECK(board.count_frames('f') >= status_reads + 5);
    require_driver_error([&] { driver->get_right_ascension(); }, "restarted");
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - a board that merely went quiet resumes with its session intact",
          "[skywatcher][serial][linkhealth]") {
    // The other half of the decision: forcing a client to re-establish tracking
    // after a brief hiccup would be disruptive and needs a human, so a board
    // that comes back initialized resumes with no client action at all.
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    auto driver = serial_driver(board.slave_path(), &wire);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    mute(board, wire, true);
    REQUIRE(wait_until([&] { return !driver->get_link_fault().empty(); }, 6s));
    mute(board, wire, false);  // init_done left true: same session, still aligned
    REQUIRE(wait_until([&] { return driver->get_link_fault().empty(); }, 6s));
    CHECK_NOTHROW(driver->get_right_ascension());
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// ── open-astro#521: motion that outlived the link ───────────────────────────
//
// A Sky-Watcher axis keeps running until something tells it to stop, so a
// cable pulled mid-slew leaves the mount moving with nothing driving it. On an
// EQM-35 Pro (2026-09-17, bare mount): RA at 0.5 deg/s, cable pulled and
// replaced, and after Connected=true the board reported ":f1" = "=111" (speed
// mode, running, initialized) while the driver reported Slewing false and sent
// no ":K" anywhere in the relink. Worse, MoveAxis(axis, 0) — the documented
// way to stop a MoveAxis — returned success without putting a stop on the
// wire at all, because the runtime-state reset had cleared the flag that call
// consults. A client doing exactly the right thing could not stop its mount.

namespace {

// Relink under the same by-id style symlink, as udev does: sever the board,
// stand up a replacement, repoint. Returns the replacement, which the caller
// keeps alive. The replacement is built first so devpts cannot reuse the old
// index — see the #445 case.
std::unique_ptr<FakeSkyWatcherSerialBoard> relink_board(std::unique_ptr<FakeSkyWatcherSerialBoard>& board,
                                                        const PortLink& link, alpacacore::TelescopeDriver& driver) {
    // The test owns the severed board's pty index itself: the replacement is
    // built while `board` still holds its master, so devpts cannot hand back
    // the old path whatever the driver does. Building it after sever_link()
    // depended on the driver's fd outliving the loss, which its reader can
    // close at any moment (open-astro#1245).
    const std::string old_path = board->slave_path();
    auto replugged = std::make_unique<FakeSkyWatcherSerialBoard>();
    REQUIRE(replugged->slave_path() != old_path);
    board->sever_link();
    // Observing the loss is what stamps it, and the stamp is what the relink
    // decision measures its outage from.
    CHECK_FALSE(driver.get_connected());
    link.repoint(replugged->slave_path());
    return replugged;
}

struct RelinkWindowGuard {
    std::chrono::milliseconds previous_ = sw::detail::relink_motion_preserve_window();
    explicit RelinkWindowGuard(std::chrono::milliseconds window) {
        sw::detail::set_relink_motion_preserve_window(window);
    }
    // Restore whatever was configured before this guard, rather than a
    // hardcoded default that would silently drift from
    // kRelinkMotionPreserveWindow if that constant ever changes (PR review,
    // 2026-09-18).
    ~RelinkWindowGuard() { sw::detail::set_relink_motion_preserve_window(previous_); }
};

}  // namespace

TEST_CASE("SkyWatcher serial - a brief outage preserves surviving motion and reports Slewing honestly",
          "[skywatcher][serial][relink]") {
    // The default 5 s window would also cover this relink on an idle box, but a
    // loaded arm64 runner under ASan/TSan can stretch sever -> new pty ->
    // connect -> six probes past it, and then the case silently flips to the
    // stop branch and fails on count_frames('K'). Pin the branch under test
    // the way the sibling pins the other one (review of #553).
    RelinkWindowGuard window(std::chrono::hours(1));  // every outage is "brief"
    auto board = std::make_unique<FakeSkyWatcherSerialBoard>();
    PortLink link(board->slave_path());
    auto driver = serial_driver(link.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    auto replugged = relink_board(board, link, *driver);
    // The board kept turning across the outage, in SPEED mode. ":f" cannot say
    // whether that is a MoveAxis or an ordinary tracking drive — they are the
    // same bits on the wire — so the driver must not guess.
    replugged->set_axis_running(sw::kAxisRa, true, /*speed_mode=*/true);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Inside the window the motion is still wanted: aborting a long slew
    // because a connector was jostled for a second is worse than the bug.
    CHECK(replugged->axis_running(sw::kAxisRa));
    CHECK(replugged->count_frames('K') == 0);
    // Slewing reports what the board actually says, and a speed-mode axis is
    // NOT slewing. Claiming otherwise (by reconstructing the MoveAxis flag on
    // a guess) wedges Slewing true for the whole session on a mount that is
    // merely tracking, and strands every rate/site write behind
    // axis_busy_locked(). Review of #553.
    CHECK_FALSE(driver->get_slewing());

    // The accepted cost of not guessing, pinned so it cannot regress silently:
    // MoveAxis(axis, 0) consults that flag, so it is a no-op here.
    driver->move_axis(0, 0.0);
    CHECK(replugged->count_frames('K') == 0);
    CHECK(replugged->axis_running(sw::kAxisRa));

    // AbortSlew is the route that still works: it stops both axes
    // unconditionally (":L"), without consulting the flag.
    driver->abort_slew();
    CHECK_FALSE(replugged->axis_running(sw::kAxisRa));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - an outage past the window stops a surviving axis and confirms it at rest",
          "[skywatcher][serial][relink]") {
    RelinkWindowGuard window(std::chrono::milliseconds(0));  // every outage is "long"
    auto board = std::make_unique<FakeSkyWatcherSerialBoard>();
    PortLink link(board->slave_path());
    auto driver = serial_driver(link.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    auto replugged = relink_board(board, link, *driver);
    replugged->set_axis_running(sw::kAxisRa, true, /*speed_mode=*/true);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Nobody has been in control of a moving mount: stop it, and prove it
    // came to rest rather than that the command was merely accepted.
    CHECK(replugged->count_frames('K') >= 1);
    CHECK_FALSE(replugged->axis_running(sw::kAxisRa));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// open-astro#2407: a GOTO-mode axis is never tracking. Found running after a link loss it is a goto the lost
// session started, and nobody owns it now, so the relink stops it however brief the outage. (Before #2407 it was
// preserved and reported through Slewing.)
TEST_CASE("SkyWatcher serial - a GOTO-mode axis that survived the outage is stopped on relink",
          "[skywatcher][serial][relink][goto-safety]") {
    RelinkWindowGuard window(std::chrono::hours(1));  // every outage is "brief": the window does not decide
    auto board = std::make_unique<FakeSkyWatcherSerialBoard>();
    PortLink link(board->slave_path());
    auto driver = serial_driver(link.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    auto replugged = relink_board(board, link, *driver);
    replugged->set_axis_running(sw::kAxisDec, true, /*speed_mode=*/false);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(replugged->count_frames('K') >= 1);
    CHECK_FALSE(replugged->axis_running(sw::kAxisDec));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// The stop check stops both axes, so a Dec GOTO that ignores its relink stop must not cost RA the tracking the window
// kept. Slewing stays true from the board's GOTO flag.
TEST_CASE("SkyWatcher serial - an unverified relink stop on one axis leaves the other axis's kept tracking alone",
          "[skywatcher][serial][relink][goto-safety]") {
    RelinkWindowGuard window(std::chrono::hours(1));
    auto board = std::make_unique<FakeSkyWatcherSerialBoard>();
    PortLink link(board->slave_path());
    auto driver = serial_driver(link.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    auto replugged = relink_board(board, link, *driver);
    replugged->set_axis_running(sw::kAxisRa, true, /*speed_mode=*/true);
    replugged->set_axis_running(sw::kAxisDec, true, /*speed_mode=*/false);
    replugged->ignore_ramped_stops(sw::kAxisDec, 10);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(replugged->count_frames('K') >= 1);
    CHECK_FALSE(replugged->wait_for_frames('L', 1, std::chrono::milliseconds(1500)));
    CHECK(replugged->axis_running(sw::kAxisRa));
    CHECK(driver->get_slewing());
    replugged->ignore_ramped_stops(sw::kAxisDec, 0);
    driver->set_connected(false);
}

// open-astro#2407: a MoveAxis this driver started is stopped on relink, however brief the outage. The client
// that jogged the axis lost its link with it; the #521 window keeps only motion the driver cannot attribute.
TEST_CASE("SkyWatcher serial - a MoveAxis under way when the link dropped is stopped on relink",
          "[skywatcher][serial][relink][goto-safety]") {
    RelinkWindowGuard window(std::chrono::hours(1));
    auto board = std::make_unique<FakeSkyWatcherSerialBoard>();
    PortLink link(board->slave_path());
    auto driver = serial_driver(link.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->move_axis(0, 1.0);
    REQUIRE(board->axis_running(sw::kAxisRa));

    auto replugged = relink_board(board, link, *driver);
    replugged->set_axis_running(sw::kAxisRa, true, /*speed_mode=*/true);  // the jog kept turning

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(replugged->count_frames('K') >= 1);
    CHECK_FALSE(replugged->axis_running(sw::kAxisRa));
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - a relink onto a board at rest sends no stop", "[skywatcher][serial][relink]") {
    // The negative control, with the window forced to zero so the stopping
    // branch is the one under test: an idle board must not be commanded.
    RelinkWindowGuard window(std::chrono::milliseconds(0));
    auto board = std::make_unique<FakeSkyWatcherSerialBoard>();
    PortLink link(board->slave_path());
    auto driver = serial_driver(link.path.string());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    auto replugged = relink_board(board, link, *driver);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(replugged->count_frames('K') == 0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// PR review, 2026-09-18: a driver instance that has NEVER connected before
// has no recorded link-loss stamp at all -- not because the outage was
// brief, but because there was no outage to record. That must not be
// mistaken for "no stamp means a clean disconnect, so anything running is
// unexplained": a process restart while the mount kept tracking under its
// own power looks identical at the protocol level, and the old code sent
// ":K" to a perfectly healthy, already-running axis on first connect.
TEST_CASE("SkyWatcher serial - a fresh connect finds an already-running axis and does not stop it",
          "[skywatcher][serial][relink]") {
    FakeSkyWatcherSerialBoard board;
    board.set_axis_running(sw::kAxisRa, true, /*speed_mode=*/true);
    auto driver = serial_driver(board.slave_path());

    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // No stamp exists for a driver that has never connected before, so the
    // destructive branch must never fire here.
    CHECK(board.count_frames('K') == 0);
    CHECK(board.axis_running(sw::kAxisRa));
    // And the axis is left honestly reported: this is the service-restart
    // case, where the running speed-mode axis is almost certainly tracking.
    // Reporting Slewing true here would hang any sequencer that waits for it
    // to drop, and strand rate/site writes behind axis_busy_locked() for the
    // rest of the session (review of #553).
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Review of #553: the fake decoded ":G"'s mode digit as "1 or 2 = speed
// mode", but the board tests bit 0, and the driver sends '3' for a FAST speed
// move. The fake therefore recorded a fast MoveAxis as GOTO motion, which is
// what get_hardware_slewing_locked() reads as Slewing after a relink. Pin the
// wire semantics: both MoveAxis rates select speed mode on the board.
TEST_CASE("SkyWatcher serial - a fast MoveAxis puts the fake's axis in speed mode, like a slow one",
          "[skywatcher][serial][fake]") {
    FakeSkyWatcherSerialBoard board;
    auto driver = serial_driver(board.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // 1 deg/s is above kFastModeThresholdDegPerSec (128x sidereal), so the
    // driver sends ":G3x" (fast, speed mode) rather than ":G1x".
    driver->move_axis(0, 1.0);
    CHECK(board.axis_running(sw::kAxisRa));
    CHECK(board.axis_speed_mode(sw::kAxisRa));
    driver->move_axis(0, 0.0);
    CHECK_FALSE(board.axis_running(sw::kAxisRa));

    // Sidereal-class rate: ":G1x", also speed mode.
    driver->move_axis(0, 0.01);
    CHECK(board.axis_running(sw::kAxisRa));
    CHECK(board.axis_speed_mode(sw::kAxisRa));
    driver->move_axis(0, 0.0);
    CHECK_FALSE(board.axis_running(sw::kAxisRa));
    driver->set_connected(false);
}

// ── open-astro#559: a lost ":K" on serial is retransmitted, not waited out ──
//
// The serial transport has no retransmit: exchange_serial() waits the whole
// reply timeout (1000 ms by default) and throws, and only the driver's outer
// stop loop resends, 100 ms later, after a 200 ms settle. A ":K" frame that
// the board never decoded (a corrupted byte on an EQDIR link) therefore
// leaves the axis running at guide rate for ~1.3 s past the pulse end -- the
// +9.4 arcsec overshoot on a 37.6 arcsec pulse the issue measured. The UDP
// transport already retransmits (kUdpRetries); the serial one must too, and
// a stop -- idempotent by nature -- must not wait the full data-command
// timeout before it does.

namespace {

// Production-shaped link: the 1000 ms default reply timeout the issue names,
// on the pty-backed board. Reuses the SerialLink fixture's shape rather than
// its 300 ms default so the bound below is the real one.
constexpr int kIssue559ReplyTimeoutMs = 1000;

}  // namespace

TEST_CASE("SkyWatcher serial - a lost ':K' is retransmitted and the stop lands well inside the reply timeout (#559)",
          "[skywatcher][serial][pulseguide]") {
    SerialLink link(kIssue559ReplyTimeoutMs);
    link.board.set_axis_running(sw::kAxisRa, true);
    link.board.drop_next_frames('K');  // the board never sees the first ":K1"

    const auto t0 = std::chrono::steady_clock::now();
    // Before the fix: throws "Timeout waiting for motor controller reply"
    // after the full 1000 ms with no second ":K1" on the wire.
    REQUIRE_NOTHROW(link.proto.stop_motion(sw::kAxisRa));
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();

    CHECK(link.board.count_frames('K') == 2);  // lost once, resent once
    CHECK_FALSE(link.board.axis_running(sw::kAxisRa));
    // The retransmit must fire on a stop-sized wait, not the data-command
    // timeout: one short attempt + the 200 ms dirty-link settle + the resend
    // is ~450 ms. 700 ms leaves scheduling room and still rules out a stop
    // that only lands because the full 1000 ms elapsed.
    CHECK(elapsed_ms < 700);
}

TEST_CASE("SkyWatcher serial - a raised response timeout also governs ':K' on a slow link (#559)",
          "[skywatcher][serial]") {
    // A user who raises responseTimeoutMs above the 1000 ms default is
    // declaring a link that answers slowly. The 250 ms stop cap must not
    // override that: a ":K" whose reply takes 400 ms on such a link would
    // otherwise time out, and on a link that slow every attempt would, ending
    // in "STOP FAILED" for a board that did stop.
    SerialLink link(2000);
    link.board.set_axis_running(sw::kAxisRa, true);
    link.board.delay_next_reply(400, 'K');

    REQUIRE_NOTHROW(link.proto.stop_motion(sw::kAxisRa));
    CHECK(link.board.count_frames('K') == 1);  // answered inside the user's timeout: no resend
    CHECK_FALSE(link.board.axis_running(sw::kAxisRa));
}

TEST_CASE("SkyWatcher serial - a state-latching command is NOT retransmitted after a lost frame (#559 guard)",
          "[skywatcher][serial]") {
    // The retransmit is for idempotent frames only. ":I" latches a step
    // period the board may or may not have applied; blindly resending it
    // (or ":E", ":S", ":G", ":J", ":F", ":W") after silence could double-apply
    // a state change behind a late reply. Those keep the single attempt and
    // the throw. GREEN before the fix as well: it pins the boundary the fix
    // must not cross, it does not reproduce the issue.
    SerialLink link(300);
    link.board.drop_next_frames('I');
    require_alpaca_error([&] { link.proto.set_step_period(sw::kAxisRa, 0x001234, /*with_readback=*/false); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(link.board.count_frames('I') == 1);
}

TEST_CASE("SkyWatcher serial - a Dec pulse whose ':K' is lost stops before the full reply timeout would expire (#559)",
          "[skywatcher][serial][pulseguide]") {
    // Driver-level shape of the same defect: the pulse task's stop goes out
    // through proto.stop_motion(); when the board never decodes it, the axis
    // stays running until the wrapper gives up (1000 ms), the outer stop
    // loop waits 100 ms, settles 200 ms and resends. Measured from the pulse
    // start, the axis then stops at ~duration + 1300 ms. With the serial
    // retransmit it stops at ~duration + 450 ms. The bound is the reply
    // timeout itself: a stop that only lands AFTER the full timeout is the
    // overshoot the issue reports.
    FakeSkyWatcherSerialBoard board;
    sw::ConnectionInfo info = serial_info(board.slave_path());
    info.response_timeout_ms = kIssue559ReplyTimeoutMs;
    auto driver = sw::create_skywatcher_telescope(0, info, -37.0, 175.0, 50.0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_tracking(true);
    REQUIRE_FALSE(board.axis_running(sw::kAxisDec));

    constexpr int kPulseMs = 500;

    const auto t0 = std::chrono::steady_clock::now();
    driver->pulse_guide(0, kPulseMs);  // North: Dec axis starts, ":K2" at the end
    REQUIRE(driver->get_is_pulse_guiding());
    // The axis must be running before we time its stop, or a pulse that
    // never started would pass trivially. Dispatch sends its own ":K2"
    // before ":J2", so the drop is armed only once the axis is running:
    // the next ":K2" on the wire is then the pulse-ending one.
    {
        const auto start_deadline = t0 + std::chrono::milliseconds(kPulseMs);
        while (!board.axis_running(sw::kAxisDec) && std::chrono::steady_clock::now() < start_deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        REQUIRE(board.axis_running(sw::kAxisDec));
    }
    const int stops_before = board.count_frames('K');
    board.drop_next_frames('K');  // the pulse-ending ":K2" is lost on the wire
    // Poll the BOARD, not IsPulseGuiding: the driver's flag follows the
    // deadline, not the axis (a separate defect noted on the issue).
    const auto give_up = t0 + std::chrono::seconds(5);
    while (board.axis_running(sw::kAxisDec) && std::chrono::steady_clock::now() < give_up) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const auto stopped_after_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();

    REQUIRE_FALSE(board.axis_running(sw::kAxisDec));
    CHECK(board.count_frames('K') - stops_before >= 2);  // the lost stop was resent
    CHECK(stopped_after_ms < kPulseMs + kIssue559ReplyTimeoutMs);

    driver->set_connected(false);
}

TEST_CASE("FakeSkyWatcherSerialBoard - a steady reply latency is paid by every transaction and counted",
          "[skywatcher][serial]") {
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherProtocolWrapper protocol;
    REQUIRE(protocol.connect(serial_info(board.slave_path())));

    const auto timed_reads = [&](int n) {
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < n; ++i) (void)protocol.inquire_position(sw::kAxisRa);
        return std::chrono::steady_clock::now() - start;
    };
    const int before = board.transactions_served();
    board.set_reply_latency(40);
    const auto slow = timed_reads(5);
    CHECK(board.transactions_served() - before == 5);  // counted before each reply was sent
    CHECK(slow >= std::chrono::milliseconds(5 * 40));

    board.set_reply_latency(0);
    const auto fast = timed_reads(5);
    CHECK(board.transactions_served() - before == 10);
    CHECK(fast < std::chrono::milliseconds(5 * 40));
    protocol.disconnect();
}

// ── open-astro#1202: serial-port ownership ─────────────────────────────────

TEST_CASE("SkyWatcher serial - a port another device holds is refused untouched, naming the holder",
          "[skywatcher][serial][issue1202]") {
    FakeSkyWatcherSerialBoard board;
    struct termios tty {};
    REQUIRE(tcgetattr(board.keepalive_fd(), &tty) == 0);
    cfsetispeed(&tty, B19200);
    cfsetospeed(&tty, B19200);
    REQUIRE(tcsetattr(board.keepalive_fd(), TCSANOW, &tty) == 0);
    auto other = alpacacore::util::SerialPortClaim::acquire(board.slave_path(), alpacacore::util::SerialClaimKind::Link,
                                                            "Other device");
    REQUIRE(other);

    auto driver = serial_driver(board.slave_path());
    std::string message;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
    }
    CHECK(message.find("Other device") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(board.frames().empty());
    struct termios after {};
    REQUIRE(tcgetattr(board.keepalive_fd(), &after) == 0);
    CHECK(cfgetospeed(&after) == B19200);  // the driver's 9600 never reached the line
}

TEST_CASE("SkyWatcher serial - the connected port is claimed, released on disconnect, and reconnects",
          "[skywatcher][serial][issue1202]") {
    FakeSkyWatcherSerialBoard board;
    sw::SkyWatcherProtocolWrapper protocol;
    REQUIRE(protocol.connect(serial_info(board.slave_path())));
    CHECK(alpacacore::util::is_serial_port_in_use(board.slave_path()));

    protocol.disconnect();
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(board.slave_path()));

    // A second connect opens the port again: the claim and TIOCEXCL were both released.
    REQUIRE(protocol.connect(serial_info(board.slave_path())));
    CHECK(alpacacore::util::is_serial_port_in_use(board.slave_path()));
    CHECK_FALSE(protocol.get_motor_board_version().empty());
    protocol.disconnect();
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(board.slave_path()));
}

// open-astro#602: the serial fake answered the Wave 100i's counts, timer and
// features to every board, so an EQM-35 Pro advertised home-index sensors the
// real mount lacks (its ":q" is 0x7000) and tracked on the wrong step period.
TEST_CASE("SkyWatcher serial - an EQM-35 board's geometry and features reach the driver",
          "[skywatcher][serial][eqm35]") {
    FakeSkyWatcherSerialBoard board(FakeMountProfile::eqm35_pro());
    auto driver = serial_driver(board.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // 0x7000 has no HOME_INDEXER bit; the Wave's 0x100C does. get_can_find_home()
    // is true on every board, so the feature word shows in what FindHome sends:
    // AutoHome arms the indexers with ":W" (kIndexerReset); the count-frame
    // fallback goes to the origin with a GOTO and never sends one.
    driver->find_home();
    REQUIRE(wait_until([&] { return board.count_frames('S') > 0 || board.count_frames('W') > 0; }, 3s));
    CHECK(board.count_frames('W') == 0);
    driver->abort_slew();

    // Sidereal T1 = TMR_Freq * 360 / CPR / sidereal rate (deg/s), from the
    // EQM-35 Pro capture (16e6 counts/s, 9216000 counts/rev): ~149592.
    driver->set_tracking(true);
    uint32_t t1 = 0;
    for (const auto& f : board.frames()) {
        if (f.size() >= 8 && f[0] == 'I' && f[1] == '1') {
            t1 = 0;
            for (int byte = 0; byte < 3; ++byte) {
                t1 |= static_cast<uint32_t>(std::stoul(f.substr(2 + byte * 2, 2), nullptr, 16)) << (8 * byte);
            }
        }
    }
    const double expected = 16000000.0 * 360.0 / 9216000.0 / (360.0 / 86164.0905);
    REQUIRE(t1 != 0);
    CHECK(std::abs(static_cast<double>(t1) - expected) <= 2.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher serial - a refused connect names the port or host:port and the reason",
          "[skywatcher][serial][connect-error]") {
    SECTION("a serial node that does not exist") {
        const std::string path = "/dev/alpaca-no-such-skywatcher-port";
        auto driver = serial_driver(path);
        try {
            driver->set_connected(true);
            FAIL("connect to a missing port must throw");
        } catch (const alpacacore::AlpacaException& e) {
            const std::string what = e.what();
            INFO(what);
            CHECK(what.find(path) != std::string::npos);
            CHECK(what.find("No such file or directory") != std::string::npos);
            CHECK(what.find("Serial Port setting") != std::string::npos);
        }
        CHECK_FALSE(driver->get_connected());
        driver->connect();  // LastConnectError is stored by the async path
        REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 5s));
        const std::string last = driver->get_last_connect_error();
        CHECK(last.find(path) != std::string::npos);
        CHECK(last.find("No such file or directory") != std::string::npos);
    }
    SECTION("a UDP endpoint that never answers the handshake") {
        // A mutation that removes the socket timeout can strand the connect thread even after the check fails.
        alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(30));
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.udp_port = 9;  // discard port, nothing replies
        info.response_timeout_ms = 100;
        auto driver = sw::create_skywatcher_telescope(0, info, -37.0, 175.0, 50.0);
        try {
            driver->set_connected(true);
            FAIL("connect to a silent endpoint must throw");
        } catch (const alpacacore::AlpacaException& e) {
            const std::string what = e.what();
            INFO(what);
            CHECK(what.find("127.0.0.1:9") != std::string::npos);
            CHECK(what.find("did not reply to the handshake") != std::string::npos);
        }
        driver->connect();  // LastConnectError is stored by the async path
        REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 5s));
        const std::string last = driver->get_last_connect_error();
        CHECK(last.find("127.0.0.1:9") != std::string::npos);
        CHECK(last.find("did not reply to the handshake") != std::string::npos);
    }
}

TEST_CASE("SkyWatcher serial - a muted board's refused connect names the port and the setting",
          "[skywatcher][serial][connect-error]") {
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    mute(board, wire, true);
    const std::string path = board.slave_path();
    auto driver = serial_driver(path, &wire);
    try {
        driver->set_connected(true);
        FAIL("connect to a silent board must throw");
    } catch (const alpacacore::AlpacaException& e) {
        const std::string what = e.what();
        INFO(what);
        CHECK(what.find(path) != std::string::npos);
        CHECK(what.find("Serial Port setting") != std::string::npos);
    }
    CHECK_FALSE(driver->get_connected());
    driver->connect();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, 15s));
    const std::string last = driver->get_last_connect_error();
    CHECK(last.find(path) != std::string::npos);
    CHECK(last.find("Serial Port setting") != std::string::npos);
}

namespace {

// Little-endian 24-bit hex, the board's encoding (":j" replies, ":S" and ":I" payloads).
std::string sw_u24(uint32_t v) {
    char out[7];
    std::snprintf(out, sizeof out, "%02X%02X%02X", v & 0xFFu, (v >> 8) & 0xFFu, (v >> 16) & 0xFFu);
    return out;
}
int64_t sw_count(const std::string& reply) {
    REQUIRE(reply.size() == 7);
    const auto byte = [&](int i) { return std::stoul(reply.substr(1 + 2 * i, 2), nullptr, 16); };
    return static_cast<int64_t>(byte(0) | byte(1) << 8 | byte(2) << 16) - 0x800000;
}
bool sw_running(alpacacore::test::FakeSkyWatcherBoard& board) { return board.handle(":f1").at(2) == '1'; }

}  // namespace

// The rig board, moved directly on 2026-11-29 (FakeMountProfile::rig_mc347): a 2 degree fast goto is a triangle at
// 47,100 counts/s^2 that lands exactly, ":f" reads running ~75 ms past the last count, and a 1 deg/s speed start
// ramps at the same rate; ":K" and ":L" both coast v^2 / 2a.
TEST_CASE("FakeSkyWatcherBoard - the rig profile accelerates, lands and brakes as the rig board did",
          "[skywatcher][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSkyWatcherBoard board(FakeMountProfile::rig_mc347(), clock);
    constexpr uint32_t kTwoDegrees = 51200;  // 9,216,000 counts per revolution
    using std::chrono::milliseconds;

    SECTION("a 2 degree goto") {
        REQUIRE(board.handle(":G100") == "=");
        REQUIRE(board.handle(":S1" + sw_u24(0x800000 + kTwoDegrees)) == "=");
        REQUIRE(board.handle(":J1") == "=");
        clock.advance(milliseconds(211));
        CHECK(sw_count(board.handle(":j1")) == Catch::Approx(1046).margin(60));  // rig: +1046 at 211 ms
        clock.advance(milliseconds(839));
        CHECK(sw_count(board.handle(":j1")) == Catch::Approx(25969).margin(400));  // rig: +25969 at 1050 ms
        clock.advance(milliseconds(1050));
        CHECK(sw_count(board.handle(":j1")) == kTwoDegrees);  // landed by 2100 ms (rig: 2100 ms), still running
        CHECK(sw_running(board));
        clock.advance(milliseconds(80));
        CHECK_FALSE(sw_running(board));  // rig: cleared at 2170 ms
    }
    for (const char* stop : {":K1", ":L1"}) {
        SECTION(std::string("a 1 deg/s slew ended by ") + stop) {
            REQUIRE(board.handle(":G130") == "=");
            REQUIRE(board.handle(":I1" + sw_u24(625)) == "=");  // 16 MHz / 625 = 25,600 counts/s
            REQUIRE(board.handle(":J1") == "=");
            clock.advance(milliseconds(1500));
            const int64_t at_stop = sw_count(board.handle(":j1"));
            CHECK(at_stop == Catch::Approx(31485).margin(150));  // rig: +31485 at 1502 ms
            REQUIRE(board.handle(stop) == "=");
            clock.advance(milliseconds(560));
            CHECK(sw_running(board));
            clock.advance(milliseconds(70));
            CHECK_FALSE(sw_running(board));  // rig: cleared after 615 ms
            CHECK(sw_count(board.handle(":j1")) - at_stop == Catch::Approx(6991).margin(60));  // rig: coast 6991
        }
    }
    SECTION("an axis 3 position read answers axis 1") { CHECK(board.handle(":j3") == board.handle(":j1")); }
}

TEST_CASE("FakeSkyWatcherBoard - answers :D and :h (#2084)", "[skywatcher][unit]") {
    alpacacore::test::FakeSkyWatcherBoard board(FakeMountProfile::eqm35_pro());
    // ":D" is the board's sidereal step period; the EQM-35 Pro capture reads 149592 (0x024858).
    CHECK(board.handle(":D1") == "=584802");
    // ":h" reads back the goto target last written with ":S".
    CHECK(board.handle(":S1563412") == "=");
    CHECK(board.handle(":h1") == "=563412");
    CHECK(board.handle(":h2") == "=000080");  // untouched axis: kHome 0x800000
}
