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

// OnStep serial link loss (decision 0009, issue #1241): an unplugged or
// re-enumerated adapter reads as not connected, operations fail NotConnected
// at once, a Connected=true reconnects instead of short-circuiting, and the
// reconnect after a link loss stops the motion that ran unattended (#521, #2406).
// The serial cases run the driver over a pty reached through a symlink, which
// an unplug removes. The network cases at the end (#2220) run it over the TCP
// command channel against a loopback FakeMountServer, where a hangup is the
// loss (decision 0009 rule 2a).
// The write-side loss mapping (fail_write_locked) is pinned by the EBADF case
// (#2262): on a severed pty the removed-node check before every write fires
// first, so a pty cannot make the write itself return EIO with the node still
// present, but a read-only stand-in on the same tty makes it return EBADF.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_onstep_scripted.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

using alpacacore::test::require_alpaca_error;
using alpacacore::vendor::onstep::ConnectionInfo;
using alpacacore::vendor::onstep::ConnectionType;
using alpacacore::vendor::onstep::OnStepProtocolWrapper;
using alpacacore::vendor::onstep::detail::LinkLossHookPoint;

// A minimal OnStepX behind a pseudo-terminal: answers the LX200 commands the
// driver's connect and position reads send, and records every command.
// Unterminated set commands (:S...) ack "1"; stops (:Q...) are silent, as on
// the firmware.
class FakeOnStepSerialMount {
public:
    FakeOnStepSerialMount() : pty_("FakeOnStepSerialMount") {
        worker_ = std::thread([this] { run(); });
    }

    ~FakeOnStepSerialMount() { stop_and_join(); }

    FakeOnStepSerialMount(const FakeOnStepSerialMount&) = delete;
    FakeOnStepSerialMount& operator=(const FakeOnStepSerialMount&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }

    /// The line speed the driver set on the pty (the master reads the slave's termios).
    speed_t output_speed() const {
        struct termios tty {};
        ::tcgetattr(pty_.master_fd(), &tty);
        return ::cfgetospeed(&tty);
    }

    /// Bytes the controller sent before the port was opened (boot output): queued on the slave, unasked.
    void push_unasked(const std::string& bytes) {
        REQUIRE(::write(pty_.master_fd(), bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size()));
    }

    /// USB unplug: stop answering and close the pty master, so the slave node
    /// is gone, writes fail with EIO and reads see the hang-up.
    void sever_link() {
        stop_and_join();
        pty_.sever();
    }

    /// Delay every reply by `ms`, so a test can act while an exchange holds
    /// the driver's link.
    void hold_replies(int ms) { hold_ms_.store(ms); }

    /// Ends the bare-digit acks (":S..." and ":GXEE#", "1") with a '#', which
    /// the driver's read takes at once instead of waiting out its 100 ms idle
    /// gap (#3274); the digit read is the same. For cases that do not test the
    /// ack framing.
    void hash_acks(bool on) { hash_acks_.store(on); }

    /// A mount that stops answering with the adapter still plugged in (mount
    /// unpowered, cable pulled at the mount end; #1414): the port stays open
    /// and healthy, commands are read and logged, nothing is answered.
    void mute(bool muted) { muted_.store(muted); }

    /// Goes silent when `command` arrives, without answering it.
    void mute_on(const std::string& command) {
        std::lock_guard<std::mutex> lock(mutex_);
        mute_on_ = command;
    }

    /// Answers `command` with `reply` instead of the default.
    void set_reply(const std::string& command, const std::string& reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        replies_[command] = reply;
    }

    /// Unplug in the middle of an exchange: when `command` arrives the fake
    /// closes the pty instead of replying, so the driver is already reading.
    void sever_on(const std::string& command) {
        std::lock_guard<std::mutex> lock(mutex_);
        sever_on_ = command;
    }

    /// As sever_on(), but for the command that follows `command`.
    void sever_after(const std::string& command) {
        std::lock_guard<std::mutex> lock(mutex_);
        sever_after_ = command;
    }

    /// Runs `action` once, on the fake's thread, when `command` next arrives, before its reply.
    void run_once_on(const std::string& command, std::function<void()> action) {
        std::lock_guard<std::mutex> lock(mutex_);
        once_on_ = command;
        once_action_ = std::move(action);
    }

    std::vector<std::string> commands() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }

    bool received(const std::string& command) const {
        const auto all = commands();
        return std::find(all.begin(), all.end(), command) != all.end();
    }

    bool received_any_stop() const {
        for (const auto& c : commands()) {
            if (c.rfind(":Q", 0) == 0) {
                return true;
            }
        }
        return false;
    }

private:
    void stop_and_join() {
        stop_.store(true);
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    static std::string reply_to(const std::string& cmd) {
        if (cmd == ":GVP#") return "On-Step#";
        if (cmd == ":GVN#") return "10.23a#";
        if (cmd == ":GU#") return "nNpHEo190#";
        if (cmd == ":GRa#") return "01:00:00.0000#";
        if (cmd == ":GDe#") return "+10*00:00.000#";
        if (cmd == ":GA#") return "+40*00:00#";
        if (cmd == ":GZ#") return "000*00:00#";
        if (cmd.rfind(":Q", 0) == 0) return "";
        if (cmd.rfind(":S", 0) == 0 || cmd == ":GXEE#") return "1";
        return "0#";
    }

    void run() {
        std::string pending;
        char buf[64];
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (poll(&pfd, 1, 20) <= 0) {
                continue;
            }
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) {
                continue;
            }
            pending.append(buf, static_cast<std::size_t>(n));
            std::size_t end = 0;
            while ((end = pending.find('#')) != std::string::npos) {
                const std::string cmd = pending.substr(0, end + 1);
                pending.erase(0, end + 1);
                bool cut = false;
                std::string reply = reply_to(cmd);
                std::function<void()> action;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    commands_.push_back(cmd);
                    cut = (!sever_on_.empty() && cmd == sever_on_) || sever_next_;
                    sever_next_ = !sever_after_.empty() && cmd == sever_after_;
                    if (!mute_on_.empty() && cmd == mute_on_) {
                        muted_.store(true);
                    }
                    if (const auto it = replies_.find(cmd); it != replies_.end()) {
                        reply = it->second;
                    }
                    if (!once_on_.empty() && cmd == once_on_) {
                        action = std::move(once_action_);
                        once_on_.clear();
                    }
                }
                if (action) {
                    action();
                }
                if (cut) {
                    // Let the driver reach its read() first, so the hang-up
                    // lands inside the read (EIO) and not before it.
                    std::this_thread::sleep_for(std::chrono::milliseconds(30));
                    pty_.sever();
                    return;
                }
                if (muted_.load()) {
                    continue;
                }
                if (const int hold = hold_ms_.load(); hold > 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(hold));
                }
                if (hash_acks_.load() && reply == "1") {
                    reply += '#';
                }
                if (!reply.empty()) {
                    alpacacore::test::pty_write_bounded(pty_.master_fd(), reply.c_str(), reply.size(), stop_);
                }
            }
        }
    }

    alpacacore::test::PtyPair pty_;
    std::atomic<bool> stop_{false};
    std::atomic<int> hold_ms_{0};
    std::atomic<bool> hash_acks_{false};
    std::atomic<bool> muted_{false};
    mutable std::mutex mutex_;
    std::string mute_on_;                         // under mutex_
    std::string once_on_;                         // under mutex_
    std::function<void()> once_action_;           // under mutex_
    std::map<std::string, std::string> replies_;  // under mutex_
    std::vector<std::string> commands_;
    std::string sever_on_;
    std::string sever_after_;  // under mutex_
    bool sever_next_ = false;  // under mutex_
    std::thread worker_;
};

// A by-id style symlink to a fake's pty. A removed link is never reissued,
// unlike a freed /dev/pts/N under ctest -j, so the driver connects through
// this and an unplug removes or re-points it (the QHY and Sky-Watcher shape).
struct PortLink {
    std::filesystem::path path;
    explicit PortLink(const std::string& target) {
        path = std::filesystem::temp_directory_path() /
               ("alpacacore-onstep1241-" + std::to_string(::getpid()) + "-" +
                std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_symlink(target, path);
    }
    void remove() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
    void repoint(const std::string& target) {
        remove();
        std::filesystem::create_symlink(target, path);
    }
    ~PortLink() { remove(); }
    PortLink(const PortLink&) = delete;
    PortLink& operator=(const PortLink&) = delete;
};

ConnectionInfo serial_info(const PortLink& link) {
    ConnectionInfo info;
    info.type = ConnectionType::Serial;
    info.port_path = link.path.string();
    info.response_timeout_ms = 2000;
    return info;
}

// Joins a thread on every way out of a scope, so a failed REQUIRE while it
// runs fails the case instead of terminating the test binary.
struct JoinOnExit {
    std::thread& thread;
    ~JoinOnExit() {
        if (thread.joinable()) {
            thread.join();
        }
    }
};

// A short reply timeout, so each read of a muted mount fails quickly.
ConnectionInfo quick_serial_info(const PortLink& link) {
    ConnectionInfo info = serial_info(link);
    info.response_timeout_ms = 200;
    return info;
}

// The status poll (#1783) is the only reader of the mount: the fault cases pause it and tick it by hand, so
// each failed tick is one they count.
void pause_poll(alpacacore::TelescopeDriver& driver) {
    alpacacore::vendor::onstep::set_status_poll_paused_for_testing(driver, true);
}
bool tick(alpacacore::TelescopeDriver& driver, bool full = true) {
    return alpacacore::vendor::onstep::poll_status_now_for_testing(driver, full);
}
// Three failed ticks latch the fault (decision 0009).
void latch_fault(alpacacore::TelescopeDriver& driver, FakeOnStepSerialMount& mount) {
    mount.mute(true);
    for (int i = 0; i < 3; ++i) {
        (void)tick(driver);
    }
    REQUIRE(driver.get_link_fault().find("not answering") != std::string::npos);
}

// Clears the link_alive() test hook on every way out of a case.
struct LossHookReset {
    ~LossHookReset() { alpacacore::vendor::onstep::detail::set_link_loss_hook(nullptr); }
};

}  // namespace

TEST_CASE("OnStep link loss - Connected drops when the adapter is pulled with no client I/O",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_link_fault().empty());

    mount.sever_link();
    link.remove();

    // The management listing alone notices the unplug: nothing has read
    // Connected or run an operation yet.
    CHECK(driver->get_link_fault().find("lost") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    const auto started = std::chrono::steady_clock::now();
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(std::chrono::steady_clock::now() - started < std::chrono::milliseconds(500));

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    // With no link at all the wrapper answers NotConnected too, not a
    // generic driver error.
    require_alpaca_error(
        [] {
            OnStepProtocolWrapper none;  // never connected
            (void)none.send_command(":GVP#");
        },
        alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("OnStep link loss - a reply cut off by the unplug fails NotConnected before the timeout",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    auto info = serial_info(link);
    info.response_timeout_ms = 5000;
    REQUIRE(protocol.connect(info));
    REQUIRE(protocol.link_alive());

    // The node is still there when the read starts; the read itself must
    // see the hang-up and give up, not wait out the 5 s response timeout.
    mount.sever_on(":GRa#");
    const auto started = std::chrono::steady_clock::now();
    require_alpaca_error([&] { (void)protocol.send_command(":GRa#"); }, alpacacore::AlpacaError::NotConnected);
    CHECK(std::chrono::steady_clock::now() - started < std::chrono::milliseconds(1000));
    // The pty reports the hang-up as EIO on that read. (Were it missed, the
    // next read returns 0 and the removed-node check would still catch it, so
    // the reason is what shows the read's own errno was acted on.)
    CHECK(protocol.link_lost_reason().find("read failed") != std::string::npos);
    CHECK_FALSE(protocol.link_alive());
    CHECK(protocol.consume_link_lost_at().has_value());
}

// Issue #2262: over serial the verdict is the shared util::SerialLink one. A hangup mid-reply is a lost link (the
// read's own errno text), and only the next connect on the same wrapper clears the loss and its reason, here to a
// replugged adapter behind the same path.
TEST_CASE("OnStep link loss - a hangup mid-reply is a lost link until the next connect",
          "[onstep][serial][connected][link-lost][issue2262]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    const auto info = serial_info(link);
    REQUIRE(protocol.connect(info));
    mount.sever_on(":GRa#");
    require_alpaca_error([&] { (void)protocol.send_command(":GRa#"); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(protocol.link_alive());
    CHECK(protocol.link_lost_reason().find("read failed") != std::string::npos);
    require_alpaca_error([&] { (void)protocol.send_command(":GU#"); }, alpacacore::AlpacaError::NotConnected);

    FakeOnStepSerialMount replugged;
    link.repoint(replugged.slave_path());
    REQUIRE(protocol.connect(info));
    CHECK(protocol.link_alive());
    CHECK(protocol.link_lost_reason().empty());
    CHECK_FALSE(protocol.send_command(":GRa#").empty());
    protocol.disconnect();
}

// Issue #2262: EBADF on the controller's own fd is a lost link, on the command's write and on its reply read alike
// (the util::SerialLink verdict; the wrapper's own errno list is gone), with the node still present, and a
// Disconnect then a Connect clears it.
TEST_CASE("OnStep link loss - EBADF on the controller's fd is a lost link until the next connect",
          "[onstep][serial][connected][link-lost][issue2262]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    OnStepProtocolWrapper protocol;
    const auto info = serial_info(link);
    const auto before = alpacacore::test::fds_open_on(mount.slave_path());
    REQUIRE(protocol.connect(info));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(mount.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE_FALSE(protocol.send_command(":GRa#").empty());

    const bool on_write = GENERATE(true, false);
    INFO((on_write ? "EBADF on the command's write" : "EBADF on the reply read"));
    REQUIRE(alpacacore::test::replace_fd_on_tty(fd, mount.slave_path(), on_write ? O_RDONLY : O_WRONLY));
    require_alpaca_error([&] { (void)protocol.send_command(":GRa#"); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(protocol.link_alive());
    CHECK(protocol.link_lost_reason().find(on_write ? "write failed" : "read failed") != std::string::npos);

    protocol.disconnect();
    CHECK(protocol.link_lost_reason().empty());
    REQUIRE(protocol.connect(info));
    CHECK(protocol.link_alive());
    CHECK_FALSE(protocol.send_command(":GRa#").empty());
    protocol.disconnect();
}

// #1430: FindHome reads :GE# right after :hC#. A link lost in between must
// fail that read (NotConnected), not read as "no code": FindHome would then
// report success on a dead link.
TEST_CASE("OnStep link loss - a link lost before the :GE# read fails it instead of reading no code",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    REQUIRE(protocol.connect(serial_info(link)));
    REQUIRE(protocol.link_alive());

    mount.sever_on(":GE#");
    protocol.find_home();
    require_alpaca_error([&] { (void)protocol.get_last_command_error(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(protocol.link_alive());
}

// #1430: on a link that is closed rather than lost, the :GE# read fails too,
// instead of reading as "no code".
TEST_CASE("OnStep link loss - the :GE# read fails NotConnected while disconnected", "[onstep][serial][connected]") {
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    REQUIRE_FALSE(protocol.is_connected());
    require_alpaca_error([&] { (void)protocol.get_last_command_error(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("OnStep link loss - Connected=true on a lost link reconnects instead of short-circuiting",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount first;
    PortLink link(first.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // A redundant connect on a live link sends nothing.
    const auto before = first.commands().size();
    driver->set_connected(true);
    CHECK(first.commands().size() == before);

    // Build the replugged mount before cutting the first, so its pty cannot
    // take over the freed /dev/pts index.
    FakeOnStepSerialMount replugged;
    first.sever_link();
    link.repoint(replugged.slave_path());
    REQUIRE_FALSE(driver->get_connected());

    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(replugged.received(":GVP#"));
    CHECK(driver->get_link_fault().empty());
    CHECK_NOTHROW((void)driver->get_right_ascension());
    driver->set_connected(false);
}

// #910: Connected is read lock-free from a flag raised only at the end of a
// connect. The relink drops it first, so the lost session's Connected cannot
// show through the new link's warm-up while Connecting is still true.
TEST_CASE("OnStep link loss - Connected stays false through the relink's warm-up", "[onstep][serial][connected]") {
    FakeOnStepSerialMount first;
    first.hash_acks(true);
    PortLink link(first.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    FakeOnStepSerialMount replugged;
    replugged.hash_acks(true);
    // A slow warm-up on the new link from the relink's last stop (:Qw#) on, so the firmware query that follows is
    // held; the stops before it are not (#3274).
    replugged.run_once_on(":Qw#", [&replugged] { replugged.hold_replies(300); });
    first.sever_link();
    link.repoint(replugged.slave_path());

    driver->connect();
    // The firmware query (:GVP#) is the first step of the warm-up on the new
    // link, and every reply takes 300 ms, so the warm-up still has seconds to
    // run when it arrives: one sample there sees the relink mid-way.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!replugged.received(":GVP#") && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(replugged.received(":GVP#"));
    REQUIRE(replugged.received(":Qw#"));  // the hold is armed: the :GVP# reply is held
    const bool connected_mid_relink = driver->get_connected();
    CHECK(driver->get_connecting());
    CHECK_FALSE(connected_mid_relink);
    replugged.hold_replies(0);  // sampled: the rest of the warm-up need not be slow (#3274)
    const auto done_by = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (driver->get_connecting() && std::chrono::steady_clock::now() < done_by) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    REQUIRE_FALSE(driver->get_connecting());
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// #1289 item 3: link_alive() checks the node with no mutex_ held. A Disconnect
// that lands between the stat() and the record must not leave a loss behind,
// or the next Connect sends the #521 stops to a mount nobody lost.
TEST_CASE("OnStep link loss - a Disconnect during the node check records no loss", "[onstep][serial][connected]") {
    LossHookReset hook_reset;
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    REQUIRE(protocol.connect(serial_info(link)));
    REQUIRE(protocol.link_alive());

    link.remove();  // the node is gone, so the next check finds a loss
    bool hook_ran = false;
    alpacacore::vendor::onstep::detail::set_link_loss_hook([&](LinkLossHookPoint point) {
        if (point == LinkLossHookPoint::AliveBeforeRecord && !hook_ran) {
            hook_ran = true;
            protocol.disconnect();  // the client's deliberate Disconnect
        }
    });
    CHECK_FALSE(protocol.link_alive());
    REQUIRE(hook_ran);
    CHECK(protocol.link_lost_reason().empty());
    CHECK_FALSE(protocol.consume_link_lost_at().has_value());
    CHECK_FALSE(protocol.consume_last_alive_before_loss().has_value());
}

// #3371: two checks that find the same removed node record one loss. The second one is held before its record until the
// first has recorded and not yet closed the port.
// Falsified by: onstep_protocol_wrapper.cpp note_loss_if_current() with `if (true)` for `if (recorded)` (the loss is
// logged twice).
TEST_CASE("OnStep link loss - a loss that two node checks find at once is logged once", "[onstep][serial][connected]") {
    LossHookReset hook_reset;
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    REQUIRE(protocol.connect(serial_info(link)));
    REQUIRE(protocol.link_alive());
    link.remove();

    std::atomic<int> logged{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.find("Link to the mount lost") != std::string_view::npos)
                                                     ++logged;
                                             });
    alpacacore::test::Latch recorded;
    std::atomic<bool> first_recorded{false};
    std::thread first;
    JoinOnExit join{first};
    const alpacacore::test::ReleaseLatchOnExit release{recorded};
    const auto second = std::this_thread::get_id();
    alpacacore::vendor::onstep::detail::set_link_loss_hook([&](LinkLossHookPoint point) {
        if (std::this_thread::get_id() != second) {
            if (point == LinkLossHookPoint::AliveBeforeClose) recorded.block();
        } else if (point == LinkLossHookPoint::AliveBeforeRecord) {
            first = std::thread([&] { static_cast<void>(protocol.link_alive()); });
            first_recorded = recorded.wait_entered();
        } else if (point == LinkLossHookPoint::AliveBeforeClose) {
            recorded.release();
        }
    });
    CHECK_FALSE(protocol.link_alive());
    CHECK(first_recorded.load());
    CHECK(logged.load() == 1);
    CHECK_FALSE(protocol.link_lost_reason().empty());
}

// The same race with the Disconnect still in progress: it has marked the link
// down but not yet closed the port when link_alive() goes to record. The
// snapshot link_alive() took before it must not match by then.
TEST_CASE("OnStep link loss - a Disconnect still closing the port records no loss", "[onstep][serial][connected]") {
    LossHookReset hook_reset;
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    REQUIRE(protocol.connect(serial_info(link)));
    REQUIRE(protocol.link_alive());
    link.remove();

    std::mutex m;
    std::condition_variable cv;
    bool disconnect_paused = false;
    bool release_disconnect = false;
    std::thread disconnector;
    JoinOnExit join{disconnector};
    alpacacore::vendor::onstep::detail::set_link_loss_hook([&](LinkLossHookPoint point) {
        if (point == LinkLossHookPoint::AliveBeforeRecord && !disconnector.joinable()) {
            // link_alive() has its snapshot; start a Disconnect and wait until
            // it is between marking the link down and closing the port.
            disconnector = std::thread([&] { protocol.disconnect(); });
            std::unique_lock<std::mutex> lock(m);
            cv.wait_for(lock, std::chrono::seconds(5), [&] { return disconnect_paused; });
        } else if (point == LinkLossHookPoint::DisconnectBeforeClose) {
            std::unique_lock<std::mutex> lock(m);
            disconnect_paused = true;
            cv.notify_all();
            cv.wait_for(lock, std::chrono::seconds(5), [&] { return release_disconnect; });
        }
    });
    CHECK_FALSE(protocol.link_alive());
    {
        std::lock_guard<std::mutex> lock(m);
        REQUIRE(disconnect_paused);
        release_disconnect = true;
    }
    cv.notify_all();
    disconnector.join();
    CHECK(protocol.link_lost_reason().empty());
    CHECK_FALSE(protocol.consume_link_lost_at().has_value());
    CHECK_FALSE(protocol.consume_last_alive_before_loss().has_value());
}

// A client's Disconnect that lands after the loss is recorded and before the liveness check closes the port takes the
// loss with it. Falsified by: onstep_protocol_wrapper.cpp disconnect() drop clear_loss() (the reason outlives the
// Disconnect). Dropping link_alive()'s own "connected_ &&" changes nothing: disconnect_locked() checks it again.
TEST_CASE("OnStep link loss - a Disconnect after the loss is recorded leaves no loss behind",
          "[onstep][serial][connected]") {
    LossHookReset hook_reset;
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    REQUIRE(protocol.connect(serial_info(link)));
    REQUIRE(protocol.link_alive());
    link.remove();

    bool recorded = false;
    alpacacore::vendor::onstep::detail::set_link_loss_hook([&](LinkLossHookPoint point) {
        if (point != LinkLossHookPoint::AliveBeforeClose) return;
        recorded = !protocol.link_lost_reason().empty();
        protocol.disconnect();
    });
    CHECK_FALSE(protocol.link_alive());
    CHECK(recorded);
    CHECK(protocol.link_lost_reason().empty());
}

// #1289 item 3, the relink half: a reconnect to the replugged adapter that
// lands in the same window must not see its new link marked lost and closed.
TEST_CASE("OnStep link loss - a reconnect during the node check keeps the new link", "[onstep][serial][connected]") {
    LossHookReset hook_reset;
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    FakeOnStepSerialMount first;
    PortLink link(first.slave_path());
    REQUIRE(protocol.connect(serial_info(link)));
    REQUIRE(protocol.link_alive());

    FakeOnStepSerialMount replugged;
    first.sever_link();
    link.repoint(replugged.slave_path());
    bool hook_ran = false;
    bool reconnected = false;
    alpacacore::vendor::onstep::detail::set_link_loss_hook([&](LinkLossHookPoint point) {
        if (point == LinkLossHookPoint::AliveBeforeRecord && !hook_ran) {
            hook_ran = true;
            protocol.disconnect();
            reconnected = protocol.connect(serial_info(link));
        }
    });
    // Checked the old node; the relink ran inside. The call reports the link
    // that is current now, which is the fresh one.
    CHECK(protocol.link_alive());
    REQUIRE(hook_ran);
    REQUIRE(reconnected);
    alpacacore::vendor::onstep::detail::set_link_loss_hook(nullptr);
    CHECK(protocol.link_lost_reason().empty());
    CHECK(protocol.is_connected());
    CHECK(protocol.link_alive());
    CHECK_NOTHROW((void)protocol.send_command(":GVP#"));
    CHECK(replugged.received(":GVP#"));
}

// The relink can also land after the loss is recorded and before link_alive()
// closes the port: the close must not take the fresh link down with it.
TEST_CASE("OnStep link loss - a reconnect after the loss is recorded keeps the new link",
          "[onstep][serial][connected]") {
    LossHookReset hook_reset;
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    FakeOnStepSerialMount first;
    PortLink link(first.slave_path());
    REQUIRE(protocol.connect(serial_info(link)));
    REQUIRE(protocol.link_alive());

    FakeOnStepSerialMount replugged;
    first.sever_link();
    link.repoint(replugged.slave_path());
    bool hook_ran = false;
    bool reconnected = false;
    alpacacore::vendor::onstep::detail::set_link_loss_hook([&](LinkLossHookPoint point) {
        if (point == LinkLossHookPoint::AliveBeforeClose && !hook_ran) {
            hook_ran = true;
            protocol.disconnect();
            reconnected = protocol.connect(serial_info(link));
        }
    });
    // The old link was lost and recorded; the call reports the fresh link that
    // replaced it before the close.
    CHECK(protocol.link_alive());
    REQUIRE(hook_ran);
    REQUIRE(reconnected);
    alpacacore::vendor::onstep::detail::set_link_loss_hook(nullptr);
    CHECK(protocol.is_connected());
    CHECK(protocol.link_alive());
    CHECK_NOTHROW((void)protocol.send_command(":GVP#"));
    CHECK(replugged.received(":GVP#"));
}

// #2406 (#2396 AB-9): a link lost while a GOTO or a MoveAxis ran leaves the mount moving with nobody in control, so
// the reconnect sends AbortSlew's stops whatever the outage length. The #521 window (5 s) no longer keeps motion
// alive after a short outage.
TEST_CASE("OnStep link loss - the reconnect after a link loss stops motion whatever the outage length",
          "[onstep][serial][connected][goto-safety]") {
    // The loss stamps read the driver's clock (decision 0005); declared before the driver.
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount first;
    first.hash_acks(true);
    PortLink link(first.slave_path());
    // A 200 ms reply timeout: the status-unreadable section's :GU# reads time out sooner (#3274).
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    // A first connect has no recorded loss, so it stops nothing.
    CHECK_FALSE(first.received_any_stop());

    FakeOnStepSerialMount replugged;
    replugged.hash_acks(true);
    first.sever_link();
    link.repoint(replugged.slave_path());

    SECTION("a reconnect at once after the loss: AbortSlew's stops are sent") {
        REQUIRE_FALSE(driver->get_connected());  // the loss is seen, and stamped, here
        driver->set_connected(true);             // no time has passed on the driver's clock
        REQUIRE(driver->get_connected());
        CHECK(replugged.received(":Q#"));
        CHECK(replugged.received(":Qn#"));
        CHECK(replugged.received(":Qs#"));
        CHECK(replugged.received(":Qe#"));
        CHECK(replugged.received(":Qw#"));
    }
    SECTION("the mount parks: the park is left to finish") {
        REQUIRE_FALSE(driver->get_connected());
        replugged.set_reply(":GU#", "nIEo190#");  // parking (#1289 item 5)
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK_FALSE(replugged.received_any_stop());  // :Q# would abort the park
    }
    SECTION("status unreadable: the stops are sent anyway") {
        REQUIRE_FALSE(driver->get_connected());
        replugged.set_reply(":GU#", "");  // no reply: whether it parks is unknown
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(replugged.received(":Q#"));
        CHECK(replugged.received(":Qe#"));
    }
    SECTION("the management listing alone notices the loss: the reconnect still stops") {
        REQUIRE_FALSE(driver->get_link_fault().empty());  // only the listing has looked
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(replugged.received(":Q#"));
        CHECK(replugged.received(":Qn#"));
    }
    SECTION("nobody looked for a long time: the reconnect stops, even after its own Connected read") {
        clock.advance(std::chrono::seconds(10));
        REQUIRE_FALSE(driver->get_connected());
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(replugged.received(":Q#"));
        CHECK(replugged.received(":Qn#"));
    }
    driver->set_connected(false);
}

// #2406: the reconnect's stops are checked like AbortSlew's. A mount that ignores them must not read as stopped: a
// GOTO (no 'N') or a guide move, a MoveAxis ('g', which Slewing does not read from :GU# in a new session).
TEST_CASE("OnStep link loss - stops the mount ignores on the reconnect are sent again, then Slewing raises",
          "[onstep][serial][connected][goto-safety]") {
    const std::string running = GENERATE(std::string("pEW180#"), std::string("NgpEW180#"));
    CAPTURE(running);
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount first;
    PortLink link(first.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    FakeOnStepSerialMount replugged;
    replugged.set_reply(":GU#", running);
    first.sever_link();
    link.repoint(replugged.slave_path());
    REQUIRE_FALSE(driver->get_connected());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_slewing());  // the stops are not verified yet
    const bool obeys = GENERATE(false, true);
    CAPTURE(obeys);
    if (obeys) replugged.set_reply(":GU#", "NpEW180#");
    REQUIRE(clock.wait_for_waiters(2, std::chrono::seconds(5)));  // the status poll and the stop check
    for (int i = 0; i < 20; ++i) {
        clock.advance(std::chrono::milliseconds(250));
        (void)clock.wait_for_woken_settled(std::chrono::seconds(5));
    }
    REQUIRE(alpacacore::vendor::onstep::poll_status_now_for_testing(*driver));
    std::string outcome;
    try {
        outcome = driver->get_slewing() ? "true" : "false";
    } catch (const alpacacore::AlpacaException& ex) {
        outcome = ex.what();
    }
    CAPTURE(outcome);
    const auto sent = replugged.commands();
    CHECK(std::count(sent.begin(), sent.end(), std::string(":Q#")) == (obeys ? 1 : 3));
    CHECK(outcome == (obeys ? "false" : alpacacore::util::kStopNotVerifiedText));
    driver->set_connected(false);
}

// #1460: a link takes its loss stamps on the clock of the telescope that holds
// it, and the stamps stay with that driver when it lets go (#2223). A stamp
// taken on one driver's clock means nothing on the next driver's, so it goes
// with that driver instead of being timed as an outage there.
TEST_CASE("OnStep link loss - a loss stamped on one driver's clock is not timed on the next driver's",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock first_clock;
    alpacacore::test::FakeTaskClock second_clock;
    FakeOnStepSerialMount first;
    FakeOnStepSerialMount replugged;
    PortLink link(first.slave_path());
    {
        auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link), first_clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        first.sever_link();
        link.repoint(replugged.slave_path());
        REQUIRE_FALSE(driver->get_connected());  // the loss is seen, and stamped on first_clock, here
    }
    // Any recorded loss would stop motion now.
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link), second_clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(replugged.received_any_stop());
    driver->set_connected(false);
}

// #1460: setting another clock, or releasing the one in use, forgets the
// loss and last-alive stamps taken on the old one.
TEST_CASE("OnStep link loss - a change of clock forgets the wrapper's loss stamps", "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock first_clock;
    alpacacore::test::FakeTaskClock second_clock;
    // A link of its own, outside the registry (#2223), declared after the clocks so it goes first.
    OnStepProtocolWrapper protocol;
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    protocol.set_task_clock(first_clock);
    REQUIRE(protocol.connect(serial_info(link)));
    mount.sever_link();
    REQUIRE_FALSE(protocol.link_alive());  // the loss is stamped on first_clock

    SECTION("another clock is set") { protocol.set_task_clock(second_clock); }
    SECTION("the clock in use is released") { protocol.release_task_clock(first_clock); }
    CHECK_FALSE(protocol.consume_link_lost_at().has_value());
    CHECK_FALSE(protocol.consume_last_alive_before_loss().has_value());
}

// #1460: only a change of the clock in use forgets the stamps. A driver that
// never connected, or one on the process clock, releases nothing, so the
// lost driver's own reconnect still times its outage.
TEST_CASE("OnStep link loss - a driver that does not own the clock leaves the loss stamps alone",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock fake_clock;
    alpacacore::test::FakeTaskClock other_clock;
    FakeOnStepSerialMount first;
    FakeOnStepSerialMount replugged;
    PortLink link(first.slave_path());

    const auto lose_then_reconnect = [&](alpacacore::util::TaskClock& own, alpacacore::util::TaskClock& other) {
        auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link), own);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        first.sever_link();
        link.repoint(replugged.slave_path());
        REQUIRE_FALSE(driver->get_connected());  // the loss is stamped here
        { auto bystander = alpacacore::vendor::onstep::create_onstep_telescope(1, serial_info(link), other); }
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(replugged.received(":Q#"));  // the loss stamp was still there
        driver->set_connected(false);
    };
    SECTION("a driver on another clock that never connected") { lose_then_reconnect(fake_clock, other_clock); }
    SECTION("two drivers on the process clock") {
        lose_then_reconnect(alpacacore::util::default_task_clock(), alpacacore::util::default_task_clock());
    }
}

TEST_CASE("OnStep link loss - a loss found during an exchange closes the fd once the exchange ends",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount first;
    FakeOnStepSerialMount second;
    PortLink link(first.slave_path());
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    REQUIRE(protocol.connect(serial_info(link)));

    // An exchange holds the link while the path is re-pointed to another
    // adapter: link_alive() finds the loss but cannot close the busy fd.
    first.hold_replies(300);
    std::thread exchange([&] {
        try {
            (void)protocol.send_command(":GRa#");
        } catch (...) {  // NOLINT(bugprone-empty-catch): only the held link matters
        }
    });
    JoinOnExit join_exchange{exchange};
    // The fake has the command only once the driver wrote it under the
    // wrapper mutex, which the exchange keeps until the held reply arrives.
    const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!first.received(":GRa#") && std::chrono::steady_clock::now() < give_up) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(first.received(":GRa#"));
    link.repoint(second.slave_path());
    CHECK_FALSE(protocol.link_alive());
    CHECK(protocol.is_connected());  // the fd is still open: the exchange holds it
    exchange.join();

    SECTION("the next link_alive() closes it") {
        CHECK_FALSE(protocol.link_alive());
        CHECK_FALSE(protocol.is_connected());
    }
    SECTION("the next exchange closes it and fails NotConnected") {
        require_alpaca_error([&] { (void)protocol.send_command(":GVP#"); }, alpacacore::AlpacaError::NotConnected);
        CHECK_FALSE(protocol.is_connected());
    }
    SECTION("the next connect closes it instead of refusing a second mount") {
        CHECK(protocol.connect(serial_info(link)));
        CHECK(protocol.link_alive());
    }
}

TEST_CASE("OnStep link loss - a reconnect that auto-detects a new port still stops motion after a link loss",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount first;
    PortLink old_port(first.slave_path());
    FakeOnStepSerialMount replugged;
    PortLink new_port(replugged.slave_path());
    // Auto-detect: the scan finds the old port first, and after the replug
    // the adapter answers under a new name (the held fd kept ttyUSB0 busy).
    int scans = 0;
    auto resolver = [&]() {
        auto info = serial_info(scans++ == 0 ? old_port : new_port);
        return info;
    };
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope_deferred(0, resolver);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    first.sever_link();
    old_port.remove();
    REQUIRE_FALSE(driver->get_connected());  // the router's read before a Connect
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(scans == 2);
    CHECK(replugged.received(":Q#"));
    CHECK(replugged.received(":Qn#"));
    driver->set_connected(false);
}

TEST_CASE("OnStep link loss - a command after an unnoticed unplug fails NotConnected at once",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    REQUIRE(protocol.connect(serial_info(link)));

    // Nothing has looked since the unplug; the path is still there (now
    // dangling). The check before the write finds the removed node.
    mount.sever_link();
    require_alpaca_error([&] { (void)protocol.send_command(":GVP#"); }, alpacacore::AlpacaError::NotConnected);
    CHECK(protocol.link_lost_reason().find("the adapter was removed") != std::string::npos);
    CHECK_FALSE(protocol.is_connected());
}

// #1414 (decision 0009): a mount that stops answering while its adapter stays
// plugged in was served from stale values for ever. Three failed poll ticks in
// a row latch a fault: Connected stays true and reads throw DriverException
// with the fault text instead of serving the frame; the next good tick clears it.
TEST_CASE("OnStep link loss - a mount that stops answering latches a fault and a reply clears it",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;  // the poll and the fault run on it (decision 0005)
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    driver->move_axis(0, 1.0);  // a MoveAxis runs when the mount goes silent
    const double ra = driver->get_right_ascension();
    const bool tracking = driver->get_tracking();

    mount.mute(true);
    // Two failed poll ticks: transient, the frame is still served.
    CHECK(tick(*driver));
    CHECK(tick(*driver));
    CHECK(driver->get_right_ascension() == ra);
    CHECK(driver->get_link_fault().empty());
    // The third latches the fault.
    CHECK(tick(*driver));
    try {
        (void)driver->get_right_ascension();
        FAIL("the frame was served during a fault");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
    }
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().find("not answering") != std::string::npos);
    // While faulted no frame is served, and a faulted DeviceState asks the mount nothing (the getters read
    // the frame; the #1626 back-off is gone with their reads). Writes throw too (decision 0009 rule 1).
    {
        const auto sent = mount.commands().size();
        (void)driver->get_device_state();
        CHECK(mount.commands().size() == sent);
    }
    const auto require_fault_error = [](const std::function<void()>& fn, const char* what) {
        try {
            fn();
            FAIL(what);
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        }
    };
    require_fault_error([&] { (void)driver->get_tracking(); }, "Tracking served the frame during a fault");
    require_fault_error([&] { (void)driver->get_side_of_pier(); }, "SideOfPier served the frame during a fault");
    require_fault_error([&] { driver->set_tracking(!tracking); }, "a Tracking write succeeded during a fault");
    // Every motion and state command is refused; the blind ones would
    // otherwise report success. The prefix names the refusing command.
    const auto require_refused = [](const std::function<void()>& fn, const std::string& what) {
        try {
            fn();
            FAIL(what + " succeeded during a fault");
        } catch (const alpacacore::AlpacaException& ex) {
            INFO(ex.what());
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).rfind(what + ": ", 0) == 0);
        }
    };
    // A bad argument is still InvalidValue while faulted: the arguments are
    // checked before the fault (#1478).
    const auto require_invalid = [](const std::function<void()>& fn, const char* what) {
        try {
            fn();
            FAIL(what);
        } catch (const alpacacore::AlpacaException& ex) {
            INFO(ex.what());
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidValue);
        }
    };
    require_invalid([&] { driver->pulse_guide(4, 100); }, "a bad PulseGuide direction succeeded during a fault");
    require_invalid([&] { driver->pulse_guide(0, 10000); }, "a long PulseGuide succeeded during a fault");
    require_invalid([&] { driver->sync_to_coordinates(24.0, 10.0); }, "a bad Sync RA succeeded during a fault");
    require_refused([&] { driver->pulse_guide(0, 100); }, "PulseGuide");
    require_refused([&] { driver->set_park(); }, "SetPark");
    require_refused([&] { driver->unpark(); }, "Unpark");
    require_refused([&] { driver->move_axis(1, 1.0); }, "MoveAxis");
    require_refused([&] { driver->sync_to_coordinates(2.0, 10.0); }, "SyncToCoordinates");
    require_refused([&] { driver->slew_to_alt_az_async(45.0, 180.0); }, "SlewToAltAzAsync");
    require_refused([&] { driver->slew_to_coordinates_async(2.0, 10.0); }, "SlewToCoordinatesAsync");
    require_refused([&] { driver->find_home(); }, "FindHome");
    require_refused([&] { driver->park(); }, "Park");
    // The site and time writes too, so a client that only writes sees the fault (#1626).
    require_refused([&] { driver->set_site_latitude(40.5); }, "SiteLatitude");
    require_refused([&] { driver->set_site_longitude(-85.5); }, "SiteLongitude");
    require_refused([&] { driver->set_utc_date(std::chrono::system_clock::now()); }, "UTCDate");

    SECTION("a MoveAxis stop is sent, then refused, and ends the move") {
        require_refused([&] { driver->move_axis(0, 0.0); }, "MoveAxis stop");
        CHECK(mount.received(":Qe#"));
        mount.mute(false);
        CHECK(tick(*driver));                // a good tick clears the fault
        CHECK_FALSE(driver->get_slewing());  // the stopped axis no longer counts as moving
        CHECK(driver->get_link_fault().empty());
    }
    SECTION("an AbortSlew is sent, then refused") {
        require_fault_error([&] { driver->abort_slew(); }, "AbortSlew reported success during a fault");
        CHECK(mount.received(":Q#"));  // the stop was still sent
    }
    SECTION("a good poll tick clears it") {
        mount.mute(false);
        CHECK(tick(*driver));
        CHECK(driver->get_right_ascension() == ra);
        CHECK(driver->get_link_fault().empty());
    }
    SECTION("a disconnect clears it") {
        driver->set_connected(false);
        CHECK(driver->get_link_fault().empty());
    }
    SECTION("a disconnect during the MoveAxis owes the next Connect its stop") {  // #3904
        // The link itself is up, so no loss is stamped, and the blind stop went to a mount that hears nothing.
        driver->set_connected(false);
        CHECK(mount.received(":Qe#"));
        CHECK_FALSE(mount.received(":Q#"));
        mount.mute(false);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(mount.received(":Q#"));
    }

    driver->set_connected(false);
}

// #1658 review: a site the connect could not read is fetched again by the
// site getters; while the fault is latched that fetch waited out the reply
// timeout under mutex_ and swallowed the failure. It throws the fault now, as
// the status and position reads do, without asking the mount.
TEST_CASE("OnStep link loss - a site the connect could not read throws the fault while faulted",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount mount;
    mount.set_reply(":Gt#", "x#");  // the connect's site read fails
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    clock.advance(std::chrono::milliseconds(2100));  // past the site retry delay

    latch_fault(*driver, mount);
    const auto site_reads = [&mount] {
        const auto all = mount.commands();
        return std::count_if(all.begin(), all.end(),
                             [](const std::string& c) { return c.rfind(":Gt", 0) == 0 || c.rfind(":Gg", 0) == 0; });
    };
    const auto before = site_reads();
    for (const auto& read : std::vector<std::function<void()>>{
             [&] { (void)driver->get_site_latitude(); }, [&] { (void)driver->get_site_longitude(); },
             [&] { (void)driver->get_sidereal_time(); }, [&] { (void)driver->get_destination_side_of_pier(2.0, 10.0); },
             [&] { (void)driver->get_side_of_pier(); }}) {
        try {
            read();
            FAIL("a site read answered during the fault");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        }
    }
    CHECK(site_reads() == before);  // nothing asked the mount
    // Once the mount answers, the poll's next full tick clears the fault and fetches the site (#1783).
    mount.mute(false);
    mount.set_reply(":Gt#", "+40*30#");
    REQUIRE(tick(*driver, true));
    CHECK(driver->get_link_fault().empty());
    CHECK(site_reads() > before);
    CHECK(driver->get_site_latitude() == 40.5);
    REQUIRE_NOTHROW((void)driver->get_side_of_pier());
    driver->set_connected(false);
}

// Decision 0009 rule 1: while faulted reads throw the fault. The reads that ask
// the mount nothing (the site, UTCDate, SiderealTime, DestinationSideOfPier,
// DoesRefraction) used to answer from the connect's values, and IsPulseGuiding
// and the rate getters from the driver's own state; they throw too now, as in
// Sky-Watcher, and answer again once a reply clears the fault.
TEST_CASE("OnStep link loss - the reads that ask the mount nothing throw the fault while faulted",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount mount;
    mount.set_reply(":GU#", "NpHEo190#");  // tracking: the pulse needs it
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    const double latitude = driver->get_site_latitude();  // the connect read the site
    driver->set_target_right_ascension(7.25);
    driver->set_target_declination(-30.25);
    driver->pulse_guide(0, 5000);  // commanded state the driver tracks
    REQUIRE(driver->get_is_pulse_guiding());

    latch_fault(*driver, mount);
    const auto sent = mount.commands().size();
    const std::vector<std::pair<const char*, std::function<void()>>> reads{
        {"SiteLatitude", [&] { (void)driver->get_site_latitude(); }},
        {"SiteLongitude", [&] { (void)driver->get_site_longitude(); }},
        {"UTCDate", [&] { (void)driver->get_utc_date(); }},
        {"SiderealTime", [&] { (void)driver->get_sidereal_time(); }},
        {"DestinationSideOfPier", [&] { (void)driver->get_destination_side_of_pier(2.0, 10.0); }},
        {"DoesRefraction", [&] { (void)driver->get_does_refraction(); }},
        {"IsPulseGuiding", [&] { (void)driver->get_is_pulse_guiding(); }},
        {"DeclinationRate", [&] { (void)driver->get_declination_rate(); }},
        {"RightAscensionRate", [&] { (void)driver->get_right_ascension_rate(); }},
        {"TrackingRate", [&] { (void)driver->get_tracking_rate(); }},
        {"TargetRightAscension", [&] { (void)driver->get_target_right_ascension(); }},
        {"TargetDeclination", [&] { (void)driver->get_target_declination(); }},
    };
    for (const auto& [name, read] : reads) {
        INFO(name);
        try {
            read();
            FAIL("answered during the fault");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        }
    }
    CHECK(mount.commands().size() == sent);  // they ask the mount nothing

    mount.mute(false);
    REQUIRE(tick(*driver));  // a good tick clears the fault
    REQUIRE_NOTHROW((void)driver->get_right_ascension());
    REQUIRE(driver->get_link_fault().empty());
    CHECK(driver->get_site_latitude() == latitude);
    CHECK_NOTHROW((void)driver->get_sidereal_time());
    CHECK_NOTHROW((void)driver->get_is_pulse_guiding());
    CHECK_NOTHROW((void)driver->get_tracking_rate());
    CHECK(driver->get_target_right_ascension() == 7.25);
    CHECK(driver->get_target_declination() == -30.25);
    driver->set_connected(false);
}

// Decision 0009 rule 1: within the 2 s slew grace Slewing answers true without
// asking the mount, so it refuses a latched fault itself, as its pending-Park
// answer does.
TEST_CASE("OnStep link loss - Slewing within the slew grace throws the fault", "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;  // not moved: the grace stays open
    FakeOnStepSerialMount mount;
    mount.set_reply(":GU#", "NpEo190#");  // tracking, idle: the slew goes out
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(2.0, 20.0));  // the grace starts
    REQUIRE(driver->get_slewing());

    latch_fault(*driver, mount);
    try {
        (void)driver->get_slewing();
        FAIL("Slewing answered from the grace during the fault");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
    }
    driver->set_connected(false);
}

// #4146: a kept failure must not hide that the link is down (decision 0009 rule 1), and it outlives the fault.
TEST_CASE("OnStep link loss - Slewing raises the link fault first, then the kept failure (#4146)",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount mount;
    mount.set_reply(":GU#", "NpEo190#");  // tracking, idle: the slew goes out
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(2.0, 20.0));
    alpacacore::vendor::onstep::seams_for_testing(*driver).abort_verify.set([](const char* where) {
        if (std::string(where) == "before_start") throw std::runtime_error("no thread");
    });
    REQUIRE_NOTHROW(driver->abort_slew());
    const auto slewing_error = [&] {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_slewing(); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        return message;
    };
    const std::string kept = slewing_error();
    REQUIRE(kept.find("the stop check did not start") != std::string::npos);

    latch_fault(*driver, mount);
    CHECK(slewing_error().find("communications compromised") != std::string::npos);
    mount.mute(false);
    CHECK(tick(*driver));
    REQUIRE(driver->get_link_fault().empty());
    CHECK(slewing_error() == kept);
    driver->set_connected(false);
}

// #1414: a read that finds the link gone (NotConnected) is a loss (#1241),
// not a silent mount: it does not count toward the fault.
TEST_CASE("OnStep link loss - a lost link during the failed reads is not latched as a fault",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    // The poll tick that finds the link gone (#1783: the poll is the only reader) ends the body as a loss,
    // whichever of its reads finds it, and the frame is not served past it.
    std::string command;
    SECTION("the position read") { command = ":GRa#"; }
    SECTION("the status read") { command = ":GU#"; }
    SECTION("the Alt/Az read") { command = ":GA#"; }

    mount.mute(true);
    CHECK(tick(*driver));  // two failed ticks: the frame is still served
    CHECK(tick(*driver));
    mount.mute(false);
    mount.sever_on(command);     // the third finds the adapter gone
    CHECK_FALSE(tick(*driver));  // the body would end here
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("not answering") == std::string::npos);
}

// #3474 (decision 0009 rule 2a): the stops a poll tick sends itself, at the 120 s GOTO bound, swallow the
// NotConnected of an adapter they find gone (send_stops_locked() only logs it). The tick still reports the loss to
// the poll in that cycle, whether its :GU# read showed the GOTO running or failed as a silent mount's does (#2406:
// the bound is enforced then too), so the poll ends there instead of counting a good reply or a failed poll.
// Falsified by: onstep_telescope_driver.cpp lose_link_if_gone_locked() without polled_.lose_link() (both sections:
// the stops' loss is never latched in PolledState, status_poll_link_lost_for_testing() reads false).
TEST_CASE("OnStep link loss - a GOTO bound stop that finds the adapter gone loses the link in that tick",
          "[onstep][serial][connected][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;  // the GOTO's bound and the frame's age run on it (decision 0005)
    FakeOnStepSerialMount mount;
    mount.set_reply(":GU#", "NpEo190#");  // tracking, idle: the slew goes out
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(2.0, 20.0));
    mount.set_reply(":GU#", "pEo190#");  // tracking, the GOTO running: it never ends
    // Fresh frames inside the 120 s bound: a frame no tick refreshes for 30 s is a lost link on its own (#2495).
    for (int i = 0; i < 4; ++i) {
        clock.advance(std::chrono::seconds(29));
        (void)clock.wait_for_woken_settled(std::chrono::seconds(5));
        REQUIRE(tick(*driver, false));
    }
    REQUIRE_FALSE(mount.received_any_stop());
    REQUIRE_FALSE(alpacacore::vendor::onstep::status_poll_link_lost_for_testing(*driver));

    mount.sever_on(":Q#");  // the bound's first stop finds the adapter gone
    SECTION("the tick reads the GOTO still running") {}
    SECTION("the tick's :GU# read fails as a silent mount's does") {
        mount.set_reply(":GU#", "");  // no reply: a failed read, not a lost link
    }
    clock.advance(std::chrono::seconds(5));  // 121 s: past the bound
    (void)clock.wait_for_woken_settled(std::chrono::seconds(5));
    CHECK_FALSE(tick(*driver, false));
    CHECK(mount.received(":Q#"));
    CHECK(alpacacore::vendor::onstep::status_poll_link_lost_for_testing(*driver));
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("not answering") == std::string::npos);
    driver->set_connected(false);
}

// #1414: the wrapper records a loss only for a link it still holds.
TEST_CASE("OnStep link loss - declaring a lost link while disconnected records nothing",
          "[onstep][serial][connected]") {
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)
    REQUIRE_FALSE(protocol.is_connected());
    protocol.declare_link_lost("test");
    CHECK(protocol.link_lost_reason().empty());
    CHECK_FALSE(protocol.consume_link_lost_at().has_value());
}

// #1414 (decision 0009): a fault that has stood for the staleness bound is a
// lost link: Connected false, NotConnected, the fault text kept; only the
// client's Connect relinks.
TEST_CASE("OnStep link loss - a fault standing past the staleness bound loses the link",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;  // the fault's age and the outage run on it (decision 0005)
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);

    latch_fault(*driver, mount);
    REQUIRE(driver->get_connected());  // faulted, not yet lost
    clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    CHECK(tick(*driver));  // another failed tick inside the bound
    try {
        (void)driver->get_right_ascension();
        FAIL("a read while faulted returned a value");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);  // still faulted, not lost
    }
    REQUIRE(driver->get_connected());
    clock.advance(std::chrono::seconds(2));  // the fault has now stood past the bound
    // A getter takes no operation lock, so it only throws the fault; the poll's next tick finds the bound.
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(tick(*driver));
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("lost") != std::string::npos);
    CHECK(driver->get_device_state().empty());
    require_alpaca_error([&] { (void)driver->get_tracking(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_alignment_mode(); }, alpacacore::AlpacaError::NotConnected);

    mount.mute(false);
    REQUIRE_FALSE(mount.received_any_stop());
    driver->set_connected(true);  // only the client relinks, here at once after the loss
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    // The loss was recorded as for a pulled adapter, so the relink sends the
    // stops, whatever the outage length (#2406).
    CHECK(mount.received_any_stop());

    driver->set_connected(false);
}

// #1414: a latched fault during a MoveAxis is reported by Slewing too, as by
// every read (decision 0009 rule 1); one failed read alone still keeps
// reporting the move.
TEST_CASE("OnStep link loss - Slewing reports a latched fault during a MoveAxis", "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));

    mount.mute(true);
    CHECK(tick(*driver));
    CHECK(driver->get_slewing());  // one failed tick: still the move
    CHECK(tick(*driver));
    CHECK(tick(*driver));  // the third latches the fault
    try {
        (void)driver->get_slewing();
        FAIL("Slewing hid a latched fault");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    mount.mute(false);
    driver->set_connected(false);
}

// #1414 / #1230: an AbortSlew refused for a latched fault still gives up the
// tracking restore of the GOTO it aborted, so a mount that answers again
// idle is not sent the tracking start (:ST60.164275#) at the next slew end
// the driver sees.
TEST_CASE("OnStep link loss - a faulted AbortSlew does not restore tracking later", "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount mount;
    mount.set_reply(":GU#", "NpEo190#");  // tracking, idle: a slew is refused while a GOTO runs (#1379)
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(2.0, 20.0));
    mount.set_reply(":GU#", "pEo190#");  // tracking, GOTO running

    clock.advance(std::chrono::milliseconds(2100));  // past the slew grace
    latch_fault(*driver, mount);
    try {
        driver->abort_slew();
        FAIL("AbortSlew reported success to a silent mount");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }

    const auto tracking_starts = [&mount] {
        const auto all = mount.commands();
        return std::count_if(all.begin(), all.end(), [](const std::string& c) { return c.rfind(":ST6", 0) == 0; });
    };
    const auto starts_before = tracking_starts();
    mount.set_reply(":GU#", "nNpEo190#");  // back, idle, not tracking
    mount.mute(false);
    for (int i = 0; i < 3; ++i) {
        (void)tick(*driver);  // the ticks that read the GOTO ended (#1783: the poll sends the restore)
        (void)driver->get_slewing();
    }
    CHECK(tracking_starts() == starts_before);
    driver->set_connected(false);
}

// #1414, #2495: a client that only writes after the fault latched sees the fault, and the link lost once the poll
// has found the bound: PolledState's probe judges it, not the write (before #2495 the refused write lost the link).
TEST_CASE("OnStep link loss - a write past the staleness bound throws the fault until the poll loses the link",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);

    latch_fault(*driver, mount);
    REQUIRE(driver->get_connected());
    try {
        driver->set_tracking(true);
        FAIL("a write while faulted returned success");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);  // faulted, not yet stale
    }
    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));  // no reads meanwhile
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(tick(*driver));  // the poll's next probe finds the bound
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("lost") != std::string::npos);
}

// #1414 (Diego's decision 0009 note on #1494): a mount that goes silent after
// :hC# leaves the :GE# read with no code, which firmware without :GE# does
// too. A :GU# read tells them apart: a silent mount fails FindHome instead
// of reporting it accepted.
TEST_CASE("OnStep link loss - FindHome fails when the mount goes silent after :hC#", "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    mount.hash_acks(true);
    mount.set_reply(":GU#", "nNpEo190#");  // not at home
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    SECTION("a silent mount") {
        mount.mute_on(":hC#");
        try {
            driver->find_home();
            FAIL("FindHome reported success to a mount that stopped answering");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("did not answer") != std::string::npos);
        }
        CHECK(mount.received(":GE#"));
        CHECK(driver->get_connected());  // one failed read: not yet a fault
    }
    SECTION("a link lost at the :GU# read fails NotConnected") {
        mount.set_reply(":hC#", "");
        mount.set_reply(":GE#", "");  // no code, so the :GU# read follows
        mount.sever_after(":GE#");    // the adapter goes as that :GU# is sent
        require_alpaca_error([&] { driver->find_home(); }, alpacacore::AlpacaError::NotConnected);
        CHECK_FALSE(driver->get_connected());
    }
    SECTION("firmware without :GE# still homes") {
        mount.set_reply(":hC#", "");
        mount.set_reply(":GE#", "");  // no reply: the read times out
        REQUIRE_NOTHROW(driver->find_home());
    }
    driver->set_connected(false);
}

// #1414: the same for Park. A :hP# answered 0 is followed by :GE#; a mount
// that goes silent there would leave no code and the park counted as
// retried in the background, so Park returned success to a silent mount.
TEST_CASE("OnStep link loss - Park fails when the mount goes silent after its :hP# reply",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    mount.set_reply(":GU#", "nNpEo190#");  // not parked
    mount.set_reply(":hP#", "0");
    mount.mute_on(":GE#");
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, quick_serial_info(link));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    try {
        driver->park();
        FAIL("Park reported success to a mount that stopped answering");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("did not answer") != std::string::npos);
    }
    CHECK(driver->get_connected());  // one failed read: not yet a fault
    driver->set_connected(false);
}

// #1783: AbortSlew decides the tracking restore of the GOTO it aborted (#1230). A link lost when that restore
// goes out used to be swallowed with every other failure, so AbortSlew reported success on a gone link; it is
// NotConnected now, as for any command.
TEST_CASE("OnStep link loss - AbortSlew reports a link lost at its tracking restore", "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;  // not moved: the status poll never ticks
    FakeOnStepSerialMount mount;
    mount.hash_acks(true);                // no idle-gap wait on the target writes
    mount.set_reply(":GU#", "NpEo190#");  // tracking, idle: the slew goes out and owes a restore
    auto link = std::make_shared<PortLink>(mount.slave_path());
    // This mount always answers. The short silence timeout can expire while the fake is recording the loss
    // below, making AbortSlew give up the status read before it ever attempts the restore.
    std::shared_ptr<alpacacore::TelescopeDriver> driver =
        alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(*link), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(2.0, 20.0));
    mount.set_reply(":GU#", "nNpEo190#");  // the GOTO ended with tracking off: the abort restores it
    // The adapter goes during AbortSlew's :GU# read, before the OnStepX restore (:Te#): the link
    // check another caller makes meanwhile (a Connected read) records the loss, so the restore's write finds it.
    // Keep both alive if a timeout unwinds the test before the fake runs the callback.
    mount.run_once_on(":GU#", [link, driver] {
        link->remove();
        (void)driver->get_connected();
    });
    require_alpaca_error([&] { driver->abort_slew(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(mount.received(":Q#"));                  // the stops went out first
    CHECK_FALSE(mount.received(":Te#"));           // the restore found the link gone
    CHECK_FALSE(mount.received(":ST60.164275#"));  // no legacy restore either
}

// #1895: the connect's first reads take each failure as a silent mount's, so a link lost during them used to
// leave a connect that returned success while Connected read false. It fails the connect now.
TEST_CASE("OnStep link loss - a link lost during the connect's first reads fails the connect",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link));
    mount.sever_on(":GRa#");  // the seed's position read: the adapter goes as it is sent
    std::string message;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find("lost during the connect") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    // The failed connect let go of the link, its only holder, so the link closed (#2223).
    CHECK(alpacacore::vendor::onstep::detail::registered_link_for_testing(serial_info(link)) == nullptr);
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
}

// Decision 0016 rule 3 and decision 0024: the name the connect read from :GVC# is published only once the connect
// can no longer fail on the link. Falsified by: onstep_telescope_driver.cpp storing model_cache_ before the
// link-lost check at the end of the connect.
TEST_CASE("OnStep link loss - a connect that loses the link keeps the earlier name", "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    mount.set_reply(":GVN#", "10.24a#");  // a release that answers :GVC# (10.23a is not asked)
    mount.set_reply(":GVC#", "Example Mount 7#");
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link));
    mount.sever_on(":GRa#");  // after the :GVC# read, before the connect's last link check
    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_connected());
    CHECK(mount.received(":GVC#"));  // the description was read, so the check below is not vacuous
    CHECK(driver->get_name() == "OnStep Telescope");
}

// #1895 with #521: failing the connect disconnects the link, which must not consume the loss stamp, or the next
// Connect would not time the outage and would leave the motion that ran unattended.
TEST_CASE("OnStep link loss - a link lost during the connect's first reads keeps its loss time for the next connect",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount first;
    PortLink link(first.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, serial_info(link), clock);
    first.sever_on(":GRa#");
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    REQUIRE_FALSE(driver->get_connected());

    clock.advance(std::chrono::milliseconds(2000));
    FakeOnStepSerialMount replugged;
    link.repoint(replugged.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(replugged.received(":Q#"));
    CHECK(replugged.received(":Qn#"));
    CHECK(replugged.received(":Qs#"));
    CHECK(replugged.received(":Qe#"));
    CHECK(replugged.received(":Qw#"));
    driver->set_connected(false);
}

// open-astro#2419: the adapter re-enumerates while Connected=true waits for the operation lock. The host clock re-sync
// the old session left waiting out a slew must end with that session, not write into the new one: the relink's own
// connect is the only time write.
TEST_CASE("OnStep host clock - a loss while Connect waits for the lock ends the old session's re-sync",
          "[onstep][serial][clock]") {
    LossHookReset hook_reset;
    alpacacore::test::HostClockTrustGuard trusted(true);
    alpacacore::test::FakeTaskClock clock;
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope_with_site(
        0, serial_info(link), std::nullopt, std::nullopt, std::nullopt, true, clock);
    pause_poll(*driver);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto time_writes = [&] {
        const auto all = mount.commands();
        return std::count_if(all.begin(), all.end(), [](const std::string& c) { return c.rfind(":SL", 0) == 0; });
    };
    REQUIRE(time_writes() == 1);  // the trusted connect's own

    // The mount slews, and a host clock step arrives: the re-sync waits out the motion on the task clock.
    mount.set_reply(":GU#", "npHEo190#");
    REQUIRE(tick(*driver));
    REQUIRE(driver->get_slewing());
    driver->on_host_clock_changed({alpacacore::util::HostClockEvent::Kind::Stepped, std::chrono::milliseconds(5000)});
    REQUIRE(clock.wait_for_waiters(1, std::chrono::milliseconds(5000)));
    REQUIRE(alpacacore::vendor::onstep::clock_resync_running_for_testing(*driver));
    mount.set_reply(":GU#", "nNpHEo190#");  // the slew has ended by the relink's seed

    // Connected=true finds the link lost under the lock; the node is back by the reopen.
    std::atomic<bool> removed{false};
    std::atomic<bool> repointed{false};
    alpacacore::vendor::onstep::seams_for_testing(*driver).connect_before_state_lock.set([&] {
        if (!removed.exchange(true)) {
            link.remove();
        }
    });
    alpacacore::vendor::onstep::detail::set_link_loss_hook([&](LinkLossHookPoint point) {
        if (point == LinkLossHookPoint::AliveBeforeClose && !repointed.exchange(true)) {
            link.repoint(mount.slave_path());
        }
    });
    driver->set_connected(true);
    alpacacore::vendor::onstep::seams_for_testing(*driver).connect_before_state_lock.set(nullptr);
    REQUIRE(repointed.load());  // the relink branch ran
    REQUIRE(driver->get_connected());
    REQUIRE(time_writes() == 2);  // the relink's own trusted write

    // A stale body would wake on this step and write the host clock into the new session.
    clock.advance(std::chrono::seconds(1));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (alpacacore::vendor::onstep::clock_resync_running_for_testing(*driver) &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::yield();
    }
    CHECK_FALSE(alpacacore::vendor::onstep::clock_resync_running_for_testing(*driver));
    CHECK(time_writes() == 2);
    driver->set_connected(false);
}

// ── Network link (#2220) ──────────────────────────────────────────────────────────────────────────────────────────

namespace {

// The scripted OnStepX, at home at 1h +10 and not tracking, on a TCP command channel. `port` 0 is ephemeral; a later
// instance can take an earlier one's port (the controller coming back).
struct NetworkRig {
    std::shared_ptr<alpacacore::test::ScriptedOnStep> mount =
        std::make_shared<alpacacore::test::ScriptedOnStep>(alpacacore::test::OnStepScenario{.product = "On-Step",
                                                                                            .version = "10.23a",
                                                                                            .coordinate_mode = "1",
                                                                                            .status = "nNpHEo190#",
                                                                                            .local_time = "10:20:30",
                                                                                            .local_date = "10/28/26",
                                                                                            .utc_offset = "+00:00"});
    alpacacore::test::FakeMountServer server;

    explicit NetworkRig(std::uint16_t port = 0)
        : server(alpacacore::test::onstep_responder(mount), INADDR_LOOPBACK, port) {
        mount->set_position(1.0, 10.0);
    }

    int port() const { return server.port(); }
    void set_status(const std::string& reply) { mount->set_status(reply); }
    bool received(const std::string& command) const { return mount->count(command) > 0; }
    bool received_any_stop() const { return received(":Q"); }
};

ConnectionInfo network_info(int port, int response_timeout_ms = 2000) {
    ConnectionInfo info;
    info.type = ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = response_timeout_ms;
    return info;
}

// The message and error code of a throwing call, and how long it took.
struct Thrown {
    std::string message;
    int code = 0;
    std::chrono::steady_clock::duration took{};
};
Thrown thrown_by(const std::function<void()>& fn) {
    Thrown t;
    const auto start = std::chrono::steady_clock::now();
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        t.message = e.what();
        t.code = e.error_code();
    }
    t.took = std::chrono::steady_clock::now() - start;
    return t;
}

const alpacacore::catalog::DeviceKey kOnStepTelescope{"onstep", alpacacore::DeviceType::Telescope};

alpacacore::catalog::DeviceCatalog onstep_catalog() {
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    alpacacore::catalog::register_builtin_factories(catalog);
    return catalog;
}

}  // namespace

// Falsified by: onstep_protocol_wrapper.cpp link_alive() not polling the socket for a hangup (the TCP link has no
// node, so it was never lost and Connected stayed true on a closed connection)
TEST_CASE("OnStep network - Connected drops when the controller hangs up with no client I/O",
          "[onstep][network][connected]") {
    NetworkRig mount;
    REQUIRE(mount.server.ok());
    // The fake clock is never advanced and the poll is paused, so no status tick runs: only link_alive() can see
    // the hangup (decision 0005 rule 2).
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, network_info(mount.port()), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);
    CHECK(std::fabs(driver->get_right_ascension() - 1.0) < 1e-6);
    REQUIRE(driver->get_link_fault().empty());

    REQUIRE(mount.server.drop_connections());

    // The management listing alone notices the hangup: no exchange runs. The real-time wait is for the kernel to
    // deliver the controller's FIN to the driver's socket, not for any driver timer.
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_link_fault().empty(); },
                                         std::chrono::milliseconds(2000)));
    const std::string fault = driver->get_link_fault();
    INFO("fault: " << fault);
    CHECK(fault.find("127.0.0.1:" + std::to_string(mount.port())) != std::string::npos);
    CHECK(fault.find("closed the connection") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    const auto t = thrown_by([&] { (void)driver->get_right_ascension(); });
    CHECK(t.code == alpacacore::AlpacaError::NotConnected);
    CHECK(t.took < std::chrono::milliseconds(500));

    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
}

// Falsified by: onstep_protocol_wrapper.cpp connect_network() waiting a fixed 7000 ms instead of the response
// timeout, or last_connect_error_ left empty (the refusal named neither the host nor the port)
TEST_CASE(
    "OnStep network - an unreachable controller fails Connect within the response timeout, naming the host "
    "and port",
    "[onstep][network][connected]") {
    alpacacore::test::SilentListener silent;
    REQUIRE(silent.ok());  // the accept queue filled: a connect to it gets no answer
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, network_info(silent.port(), 1000));
    const auto t = thrown_by([&] { driver->set_connected(true); });
    INFO("message: " << t.message);
    CHECK(t.took >= std::chrono::milliseconds(900));
    CHECK(t.took < std::chrono::milliseconds(2500));
    CHECK(t.message.find("127.0.0.1:" + std::to_string(silent.port())) != std::string::npos);
    CHECK(t.message.find("no answer within 1000 ms") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: onstep_protocol_wrapper.cpp connect_network() returning false without setting last_connect_error_
// (Connect failed with "Failed to connect to OnStep mount" alone)
TEST_CASE("OnStep network - a refused connect fails at once, naming the host and port",
          "[onstep][network][connected]") {
    int port = 0;
    {
        alpacacore::test::FakeMountServer gone;  // its port, now closed
        REQUIRE(gone.ok());
        port = gone.port();
    }
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, network_info(port, 3000));
    const auto t = thrown_by([&] { driver->set_connected(true); });
    INFO("message: " << t.message);
    CHECK(t.took < std::chrono::milliseconds(1000));
    CHECK(t.message.find("could not connect to 127.0.0.1:" + std::to_string(port)) != std::string::npos);
    CHECK(t.message.find("refused") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// The poll latches a loss while Connect waits for the lock (#3921). The poll body still owes its declaration to the
// link, so the relink must end it first: left running, it declares the new session's link lost, or finds no link at
// all.
TEST_CASE("OnStep link loss - a loss while Connect waits for the lock ends the old session's poll first",
          "[onstep][network][connected]") {
    std::atomic<bool> poll_held{false};
    std::atomic<bool> relinked{false};
    std::atomic<bool> poll_released{false};
    std::atomic<bool> outlived{false};  // the new session was up while the old poll still ran
    std::atomic<bool> raced{false};
    NetworkRig mount;
    REQUIRE(mount.server.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, network_info(mount.port(), 300), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked

    auto& seams = alpacacore::vendor::onstep::seams_for_testing(*driver);
    seams.poll_loss_before_declare.set([&] {
        if (poll_held.exchange(true)) return;  // the relink's own declaration
        // Until the relink cancels this poll, or the new session is up without having done so.
        (void)alpacacore::test::wait_until(
            [&] { return relinked.load() || !alpacacore::vendor::onstep::status_poll_running_for_testing(*driver); },
            std::chrono::seconds(10));
        outlived = relinked.load();
        poll_released = true;
    });
    seams.connect_before_state_lock.set([&] {
        if (raced.exchange(true)) return;
        mount.mount->mute = true;
        clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
        CHECK(alpacacore::test::wait_until([&] { return poll_held.load(); }, std::chrono::seconds(10)));
        mount.mount->mute = false;
        mount.mount->set_on_command([&](const std::string& c) {
            if (c == ":GU#") relinked = true;  // the driver reads the status of the new session
        });
    });
    CHECK_NOTHROW(driver->set_connected(true));
    REQUIRE(poll_held.load());
    REQUIRE(alpacacore::test::wait_until([&] { return poll_released.load(); }, std::chrono::seconds(10)));
    seams.connect_before_state_lock.set(nullptr);
    CHECK_FALSE(outlived.load());
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    seams.poll_loss_before_declare.set(nullptr);
    mount.mount->set_on_command({});
}

// Decision 0009 rule 2a and #521/#1289 over TCP: the hangup is a loss stamped at once, a reconnect the controller
// refuses keeps the stamps, and the reconnect that gets through stops the motion that ran unattended whatever the
// outage length (#2406; 21 s here, from the last time the link was seen alive, only logged), and never while the
// mount parks. A refused reconnect that dropped the stamps would stop nothing.
// Falsified by: onstep_protocol_wrapper.cpp link_alive() not polling the socket for a hangup (no stamp, so the
// reconnect stops nothing)
TEST_CASE("OnStep network - the reconnect after a hangup stops motion whatever the outage length, never while parking",
          "[onstep][network][connected]") {
    alpacacore::test::FakeTaskClock clock;
    auto first = std::make_unique<NetworkRig>();
    REQUIRE(first->server.ok());
    const int port = first->port();
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, network_info(port), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(first->received_any_stop());

    REQUIRE(first->server.drop_connections());
    REQUIRE_FALSE(driver->get_connected());  // the loss is seen, and stamped, here
    first.reset();                           // the controller is off the network: the reconnect is refused
    clock.advance(std::chrono::seconds(20));
    const auto refused = thrown_by([&] { driver->set_connected(true); });
    CHECK(refused.message.find("refused") != std::string::npos);
    REQUIRE_FALSE(driver->get_connected());

    NetworkRig back(static_cast<std::uint16_t>(port));  // the controller is back, on the same port
    REQUIRE(back.server.ok());
    clock.advance(std::chrono::seconds(1));  // the outage is now 21 s; 1 s since the refused reconnect
    SECTION("AbortSlew's stops are sent") {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(back.received(":Q#"));
        CHECK(back.received(":Qn#"));
        CHECK(back.received(":Qs#"));
        CHECK(back.received(":Qe#"));
        CHECK(back.received(":Qw#"));
    }
    SECTION("while the mount parks: the park is left to finish (#1289)") {
        back.set_status("nIEo190#");
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK_FALSE(back.received_any_stop());
    }
    driver->set_connected(false);
}

// Decisions 0007 and 0023: a reply is bounded in length. One that reaches the bound without its '#' fails its read at
// once (no wait for the response timeout), counts toward the decision 0009 fault latch like a silent reply (three in
// a row latch it; it is not a lost link), and its rest is discarded before the next command, so the next good reply
// clears the fault.
// Falsified by: onstep_protocol_wrapper.cpp kMaxReplyLen at 65536 (a 2000-byte unterminated reply waits out the 3 s
// response timeout on the first tick)
TEST_CASE("OnStep network - a reply that overruns the length bound fails at once and counts toward the link fault",
          "[onstep][network][connected]") {
    NetworkRig mount;
    REQUIRE(mount.server.ok());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, network_info(mount.port(), 3000));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    pause_poll(*driver);

    mount.set_status(std::string(2000, 'x'));  // no '#'
    const auto start = std::chrono::steady_clock::now();
    (void)tick(*driver);
    // The terminator counts toward the 1024-byte limit. These two failures must latch the fault.
    mount.set_status(std::string(1024, 'x') + "#");
    (void)tick(*driver);
    (void)tick(*driver);
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
    const std::string fault = driver->get_link_fault();
    INFO("fault: " << fault);
    CHECK(fault.find("not answering") != std::string::npos);  // PolledState's text, not the exchange's (#2495)
    CHECK(driver->get_connected());                           // a fault, not a loss

    mount.set_status("nNpHEo190#");
    CHECK(tick(*driver));
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// #2220 through the catalog: an API entry with the host and port connects to them; a saved entry with no host or a
// port out of range is normalized with a warning, builds its driver (it stays registered) and refuses to connect,
// naming the field.
// Falsified by: onstep_schema.cpp normalize_onstep() refusing "network" (the API entry is rejected), or
// onstep_catalog.cpp building a serial ConnectionInfo for it
TEST_CASE("OnStep network - a network entry from the catalog connects to its host and port",
          "[onstep][network][connected][catalog]") {
    NetworkRig mount;
    REQUIRE(mount.server.ok());
    const auto catalog = onstep_catalog();
    alpacacore::catalog::DeviceConfig config;
    config.set("connectionType", std::string{"network"});
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(mount.port()));
    const auto normalized = catalog.normalize(kOnStepTelescope, config, alpacacore::catalog::Source::Api);
    REQUIRE_FALSE(normalized.rejection.has_value());
    auto driver = catalog.create(kOnStepTelescope, normalized.config, 0);
    REQUIRE(driver != nullptr);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(mount.received(":GVP#"));
    driver->set_connected(false);
}

// The catalog factory injects the configured optics and site elevation (#2885): a connected telescope reads them.
TEST_CASE("OnStep network - a catalog entry's optics and site elevation reach the telescope",
          "[onstep][network][connected][catalog]") {
    NetworkRig mount;
    REQUIRE(mount.server.ok());
    const auto catalog = onstep_catalog();
    alpacacore::catalog::DeviceConfig config;
    config.set("connectionType", std::string{"network"});
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(mount.port()));
    config.set("apertureDiameter", 0.2);
    config.set("focalLength", 1.0);
    config.set("siteElevation", 120.0);
    const auto normalized = catalog.normalize(kOnStepTelescope, config, alpacacore::catalog::Source::Api);
    REQUIRE_FALSE(normalized.rejection.has_value());
    auto driver = catalog.create(kOnStepTelescope, normalized.config, 0);
    auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(driver.get());
    REQUIRE(telescope != nullptr);
    telescope->set_connected(true);
    REQUIRE(telescope->get_connected());
    CHECK(telescope->get_aperture_diameter() == 0.2);
    CHECK(telescope->get_focal_length() == 1.0);
    CHECK(telescope->get_site_elevation() == 120.0);
    telescope->set_connected(false);
}

// Falsified by: onstep_protocol_wrapper.cpp endpoint_fault() not checking the host or the port (an empty host reaches
// getaddrinfo, a port out of range is cast and tried)
TEST_CASE(
    "OnStep network - a saved entry with no host or a port out of range stays registered and refuses to "
    "connect",
    "[onstep][network][connected][catalog]") {
    const auto catalog = onstep_catalog();
    struct Case {
        const char* what;
        std::string host;
        std::int64_t port;
        const char* field;
    };
    for (const Case& c :
         {Case{"empty host", "", 9998, "(host)"}, Case{"port 0", "127.0.0.1", 0, "(tcpPort)"},
          Case{"port 65536", "127.0.0.1", 65536, "(tcpPort)"},
          Case{"port 2^32 + 1, which an int cast wraps to 1", "127.0.0.1", 4294967297LL, "(tcpPort)"}}) {
        INFO(c.what);
        alpacacore::catalog::DeviceConfig config;
        config.set("connectionType", std::string{"network"});
        config.set("host", c.host);
        config.set("tcpPort", c.port);
        const auto normalized = catalog.normalize(kOnStepTelescope, config, alpacacore::catalog::Source::Persisted);
        CHECK_FALSE(normalized.rejection.has_value());
        CHECK_FALSE(normalized.warnings.empty());
        auto driver = catalog.create(kOnStepTelescope, normalized.config, 0);
        REQUIRE(driver != nullptr);
        const auto t = thrown_by([&] { driver->set_connected(true); });
        INFO("message: " << t.message);
        CHECK(t.message.find(c.field) != std::string::npos);
        CHECK(t.took < std::chrono::milliseconds(500));
        CHECK_FALSE(driver->get_connected());
    }
}

// ── The protocol wrapper on its own (#2885): replies it refuses, arguments it refuses, the line settings, the
// failures of a write and the serial auto-detect scan. Each drives a standalone wrapper, outside the registry, unless
// it is about the registry. ─────────────────────────────────────────────────────────────────────────────────────

namespace {

// A loopback controller that answers each command from a table (exact command -> reply, "0#" for anything else) and
// logs what it got.
class WireFake {
public:
    WireFake()
        : state_(std::make_shared<State>()),
          server([state = state_](const std::string& chunk) { return state->reply(chunk); }) {}

    void answer(const std::string& command, const std::string& reply) {
        std::lock_guard<std::mutex> lock(state_->mutex);
        state_->replies[command] = reply;
    }
    std::size_t received() const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return state_->log.size();
    }
    bool got(const std::string& command) const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return std::find(state_->log.begin(), state_->log.end(), command) != state_->log.end();
    }
    ConnectionInfo info(int response_timeout_ms = 300) const {
        return network_info(server.port(), response_timeout_ms);
    }

private:
    struct State {
        std::mutex mutex;
        std::map<std::string, std::string> replies;
        std::vector<std::string> log;
        std::string reply(const std::string& chunk) {
            std::lock_guard<std::mutex> lock(mutex);
            log.push_back(chunk);
            const auto it = replies.find(chunk);
            return it == replies.end() ? std::string("0#") : it->second;
        }
    };
    std::shared_ptr<State> state_;

public:
    alpacacore::test::FakeMountServer server;
};

struct DisconnectOnExit {
    OnStepProtocolWrapper& wrapper;
    ~DisconnectOnExit() { wrapper.disconnect(); }
};

// A loopback listener that accepts one connection and never reads it, so a large enough write fills both socket
// buffers and the wrapper's send times out (SO_SNDTIMEO). reset() closes the accepted connection with a RST.
class DeafListener {
public:
    DeafListener() {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t len = sizeof(addr);
        if (listen_fd_ < 0 || ::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
            ::listen(listen_fd_, 1) != 0 || ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) != 0) {
            return;
        }
        port_ = ntohs(addr.sin_port);
        accept_thread_ = std::thread([this] { accepted_fd_ = ::accept(listen_fd_, nullptr, nullptr); });
    }
    ~DeafListener() {
        if (accept_thread_.joinable()) {
            ::shutdown(listen_fd_, SHUT_RDWR);
            accept_thread_.join();
        }
        reset();
        if (listen_fd_ >= 0) ::close(listen_fd_);
    }
    DeafListener(const DeafListener&) = delete;
    DeafListener& operator=(const DeafListener&) = delete;

    int port() const { return port_; }
    void wait_accepted() {
        if (accept_thread_.joinable()) accept_thread_.join();
    }
    void reset() {
        if (accepted_fd_ < 0) return;
        const linger hard{1, 0};
        ::setsockopt(accepted_fd_, SOL_SOCKET, SO_LINGER, &hard, sizeof(hard));
        ::close(accepted_fd_);
        accepted_fd_ = -1;
    }

private:
    int listen_fd_ = -1;
    int port_ = 0;
    int accepted_fd_ = -1;
    std::thread accept_thread_;
};

// Records the log lines while it lives; restores the previous sink.
class LogCapture {
public:
    LogCapture() : previous_(alpacacore::logging::get_log_sink()) {
        alpacacore::logging::set_log_sink([this](alpacacore::logging::LogLevel, std::string_view, std::string_view m) {
            std::lock_guard<std::mutex> lock(mutex_);
            lines_.emplace_back(m);
        });
    }
    ~LogCapture() { alpacacore::logging::set_log_sink(previous_); }
    LogCapture(const LogCapture&) = delete;
    LogCapture& operator=(const LogCapture&) = delete;
    bool saw(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::any_of(lines_.begin(), lines_.end(),
                           [&](const std::string& l) { return l.find(text) != std::string::npos; });
    }

private:
    alpacacore::logging::LogSink previous_;
    std::mutex mutex_;
    std::vector<std::string> lines_;  // under mutex_
};

// A command that cannot fit in the socket or pty buffers of a peer that does not read.
std::string oversized_command() { return ":" + std::string(std::size_t{32} << 20, 'x') + "#"; }

// Runs `action` once at the first `point` the hook reaches on any thread, then clears itself.
struct OneShotHook {
    OneShotHook(LinkLossHookPoint point, std::function<void()> action) {
        alpacacore::vendor::onstep::detail::set_link_loss_hook(
            [point, action = std::move(action),
             fired = std::make_shared<std::atomic<bool>>(false)](LinkLossHookPoint at) {
                if (at == point && !fired->exchange(true)) action();
            });
    }
    ~OneShotHook() { alpacacore::vendor::onstep::detail::set_link_loss_hook(nullptr); }
    OneShotHook(const OneShotHook&) = delete;
    OneShotHook& operator=(const OneShotHook&) = delete;
};

}  // namespace

TEST_CASE("OnStep protocol wrapper - a step count or decimal that does not fit its reply is no reading",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};
    fake.answer(":GXE9#", "-000009#");  // six digits, excluding the sign
    CHECK(wrapper.get_meridian_limit_minutes(true) == -9);
    fake.answer(":F1g#", "+1234567890#");  // ten digits, excluding the sign
    CHECK(wrapper.focuser_position(1) == 1234567890L);
    fake.answer(":F1g#", "-#");
    CHECK_FALSE(wrapper.focuser_position(1).has_value());
    fake.answer(":F1g#", "1234567890#");  // ten unsigned digits also fit
    CHECK(wrapper.focuser_position(1) == 1234567890L);
    fake.answer(":F1g#", "-12345678901#");  // eleven
    CHECK_FALSE(wrapper.focuser_position(1).has_value());
    fake.answer(":F1g#", "12a4#");
    CHECK_FALSE(wrapper.focuser_position(1).has_value());
    fake.answer(":F1t#", "+1.5#");
    CHECK(wrapper.focuser_temperature(1) == 1.5);
    fake.answer(":F1t#", ".#");
    CHECK_FALSE(wrapper.focuser_temperature(1).has_value());
    fake.answer(":F1u#", "0.00000000000000000000001#");  // 25 characters
    CHECK_FALSE(wrapper.focuser_microns_per_step(1).has_value());
    fake.answer(":F1u#", "0.0000000000000000000001#");  // 24
    CHECK(wrapper.focuser_microns_per_step(1).has_value());
}

// #3811: the reply to a :GRa# that timed out can arrive after the next :GU# is sent, where the discard before the
// command cannot see it. Read as the status it has no 'g', and it ended a MoveAxis the mount was still running.
TEST_CASE("OnStep protocol wrapper - a late reply to another command is not read as the status",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};
    // RA, low-precision RA, Dec, altitude, tracking rate, horizon limit
    for (const char* late : {"16:47:30.2773#", "16:47:30#", "-44*00:00.000#", "+79*51:24#", "60.16427#", "-10*#"}) {
        INFO("late reply: " << late);
        fake.answer(":GU#", late);
        CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.get_status(); }) != 0);
    }
    // ':' is error code 10 among the three closing code characters, and "/,~;^" are the PEC characters.
    for (const char* frame : {"nNpET1:0#", "nNpET18:#", "NpgET180#", "Np/ET180#", "Np;ET180#", "N(pEo190#"}) {
        INFO("status: " << frame);
        fake.answer(":GU#", frame);
        CHECK(alpacacore::test::error_code_of([&] { (void)wrapper.get_status(); }) == 0);
    }
}

TEST_CASE("OnStep protocol wrapper - accessory status preserves the rate digit and derotation flags",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};

    for (int rate : {0, 9}) {
        CAPTURE(rate);
        fake.answer(":F6T#", "S" + std::to_string(rate) + "#");
        const auto focus = wrapper.focuser_status(6);
        REQUIRE(focus);
        CHECK(focus->goto_rate == rate);
        fake.answer(":rT#", "S" + std::to_string(rate) + "#");
        const auto rotation = wrapper.rotator_status();
        REQUIRE(rotation);
        CHECK(rotation->goto_rate == rate);
        CHECK_FALSE(rotation->derotation_reversed);
    }
    for (bool derotating : {false, true}) {
        fake.answer(":rT#", derotating ? "SDR3#" : "SR3#");
        const auto rotation = wrapper.rotator_status();
        REQUIRE(rotation);
        CHECK(rotation->derotating == derotating);
        CHECK(rotation->derotation_reversed);
    }
}

TEST_CASE("OnStep protocol wrapper - an argument outside a command's table is refused before anything is sent",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};
    const std::size_t sent_before = fake.received();
    require_alpaca_error([&] { (void)wrapper.focuser_status(7); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)wrapper.focuser_status(0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)wrapper.aux_feature(9); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)wrapper.aux_feature_value(0); }, alpacacore::AlpacaError::InvalidValue);
    for (const auto& call : std::vector<std::function<void()>>{
             [&] { wrapper.set_tracking_rate(4); }, [&] { wrapper.set_tracking_rate(-1); },
             [&] { wrapper.move_axis_start(4, 0.5); }, [&] { wrapper.move_axis_stop(-1); },
             [&] { wrapper.pulse_guide(4, 100); }}) {
        CHECK_THROWS_AS(call(), alpacacore::AlpacaException);
    }
    CHECK(fake.received() == sent_before);
}

TEST_CASE("OnStep protocol wrapper - a set command the mount rejects throws", "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};
    fake.answer(":Gh#", "x#");  // no limit in the reply
    using Call = std::pair<std::string, std::function<void()>>;
    alpacacore::vendor::onstep::TimeInfo time;
    time.year = 2026;
    time.month = 11;
    time.day = 29;
    for (const auto& [text, call] :
         std::vector<Call>{{"Mount rejected target right ascension", [&] { wrapper.set_target_ra(1.0); }},
                           {"Mount rejected target declination", [&] { wrapper.set_target_dec(10.0); }},
                           {"Mount rejected site longitude", [&] { wrapper.set_longitude(-74.0); }},
                           {"Invalid OnStep altitude limit response", [&] { (void)wrapper.get_altitude_limits(); }}}) {
        CAPTURE(text);
        try {
            call();
            FAIL("no throw");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(std::string(e.what()) == text);
        }
    }
    // :SG# goes first (the firmware reads :SL#/:SC# through the stored zone): refused, nothing else is sent.
    fake.answer(":SG+0#", "0");
    const std::size_t sent_before_zone = fake.received();
    try {
        wrapper.set_time(time);
        FAIL("no throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "Mount rejected UTC offset");
    }
    CHECK(fake.received() == sent_before_zone + 1);
    fake.answer(":SG+0#", "1");
    // :SG# accepted, :SL# refused.
    fake.answer(":SL00:00:00#", "0");
    try {
        wrapper.set_time(time);
        FAIL("no throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "Mount rejected local time");
    }
    // :SL# accepted, :SC# with no reply at all: the date is refused.
    fake.answer(":SL00:00:00#", "1");
    fake.answer(":SC11/29/26#", "");
    try {
        wrapper.set_time(time);
        FAIL("no throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "Mount rejected local date");
    }
}

TEST_CASE("OnStep protocol wrapper - an invalid coordinate field raises DriverException",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};
    // WireFake answers 0# for each other field. Corrupt one field at a time.
    const auto check_field = [&](const std::string& command, auto read_pair) {
        CAPTURE(command);
        fake.answer(command, "invalid#");
        require_alpaca_error([&] { (void)(wrapper.*read_pair)(); }, alpacacore::AlpacaError::DriverException);
        fake.answer(command, "0#");
    };
    check_field(":GRa#", &OnStepProtocolWrapper::get_position);
    check_field(":GDe#", &OnStepProtocolWrapper::get_position);
    check_field(":GA#", &OnStepProtocolWrapper::get_alt_az);
    check_field(":GZ#", &OnStepProtocolWrapper::get_alt_az);
    check_field(":Gh#", &OnStepProtocolWrapper::get_altitude_limits);
    check_field(":Go#", &OnStepProtocolWrapper::get_altitude_limits);
    check_field(":Gt#", &OnStepProtocolWrapper::get_site_info);
    check_field(":Gg#", &OnStepProtocolWrapper::get_site_info);
}

TEST_CASE("OnStep protocol wrapper - get_time accepts midnight and both ends of the two-digit year range",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};

    fake.answer(":GL#", "00:00:00#");
    fake.answer(":GC#", "12/31/99#");
    fake.answer(":GG#", "+00:00#");
    const auto midnight = wrapper.get_time();
    CHECK(midnight.hour == 0);
    CHECK(midnight.minute == 0);
    CHECK(midnight.year == 99);
    fake.answer(":GC#", "01/01/00#");
    CHECK(wrapper.get_time().year == 0);
    fake.answer(":GG#", "invalid#");
    require_alpaca_error([&] { (void)wrapper.get_time(); }, alpacacore::AlpacaError::DriverException);
    fake.answer(":GG#", "+00:00#");
    for (const auto* time : {"24:00:00#", "invalid#"}) {
        fake.answer(":GL#", time);
        require_alpaca_error([&] { (void)wrapper.get_time(); }, alpacacore::AlpacaError::DriverException);
    }
}

// :SG# takes whole hours, or :30 or :45 past (Command.ino's integer parser): a fraction rounds into one of the three.
TEST_CASE("OnStep protocol wrapper - set_time sends the UTC offset as whole hours, :30 or :45",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};
    fake.answer(":SL00:00:00#", "1");
    fake.answer(":SC11/29/26#", "1");
    alpacacore::vendor::onstep::TimeInfo time;
    time.year = 2026;
    time.month = 11;
    time.day = 29;
    for (const auto& [offset, command] : std::vector<std::pair<double, std::string>>{
             {5.75, ":SG+5:45#"}, {-3.5, ":SG-3:30#"}, {2.2, ":SG+2#"}, {0.4, ":SG+0:30#"}, {0.7, ":SG+0:45#"}}) {
        CAPTURE(offset);
        fake.answer(command, "1");
        time.utc_offset_hours = offset;
        CHECK_NOTHROW(wrapper.set_time(time));
        CHECK(fake.got(command));
    }
}

TEST_CASE("OnStep protocol wrapper - replies the wrapper does not take as an answer read as none",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};
    // The base slew rate needs both readings above 0.
    fake.answer(":GX93#", "100.000#");
    fake.answer(":GXE4#", "0#");
    CHECK_FALSE(wrapper.get_base_slew_degrees_per_second().has_value());
    fake.answer(":GXE4#", "10000#");
    CHECK(wrapper.get_base_slew_degrees_per_second() == Catch::Approx(1.0));
    fake.answer(":GX93#", "0.0#");
    CHECK_FALSE(wrapper.get_base_slew_degrees_per_second().has_value());
    fake.answer(":GX90#", "0.0#");
    CHECK_FALSE(wrapper.get_pulse_guide_rate().has_value());
    fake.answer(":F1u#", "0.0#");
    CHECK_FALSE(wrapper.focuser_microns_per_step(1).has_value());
    fake.answer(":rD#", "0.0#");
    CHECK_FALSE(wrapper.rotator_degrees_per_step().has_value());
    // Temperature compensation: a bare 1 or 0, nothing else.
    fake.answer(":F1c#", "1");
    CHECK(wrapper.focuser_temp_comp(1) == true);
    fake.answer(":F1c#", "x");
    CHECK_FALSE(wrapper.focuser_temp_comp(1).has_value());
    // The rotator: a status flag set it does not know, an angle too short or without its digits.
    fake.answer(":rT#", "SX3#");
    CHECK_FALSE(wrapper.rotator_status().has_value());
    fake.answer(":rG#", "+1*#");
    CHECK_FALSE(wrapper.rotator_angle().has_value());
    fake.answer(":rG#", "+045:30#");
    CHECK_FALSE(wrapper.rotator_angle().has_value());
    fake.answer(":rG#", "+**:*#");
    CHECK_FALSE(wrapper.rotator_angle().has_value());
    // The auxiliary features: a bitmap with a character that is not 0 or 1, a slot with no purpose.
    fake.answer(":GXY0#", "100000001#");
    CHECK_FALSE(wrapper.aux_feature_slots().has_value());
    fake.answer(":GXY0#", "#");
    CHECK_FALSE(wrapper.aux_feature_slots().has_value());
    fake.answer(":GXY0#", "0120#");
    CHECK_FALSE(wrapper.aux_feature_slots().has_value());
    fake.answer(":GXY1#", "Camera#");
    CHECK_FALSE(wrapper.aux_feature(1).has_value());
    fake.answer(":GXY1#", "Camera,100#");
    CHECK_FALSE(wrapper.aux_feature(1).has_value());
    for (int purpose : {0, 99}) {
        fake.answer(":GXY8#", "Other," + std::to_string(purpose) + "#");
        const auto feature = wrapper.aux_feature(8);
        REQUIRE(feature);
        CHECK(feature->purpose == purpose);
    }
    fake.answer(":GXY1#", "Camera,1#");
    CHECK(wrapper.aux_feature(1).has_value());
}

TEST_CASE("OnStep protocol wrapper - a replacement network link forgets the failed and lost serial endpoints",
          "[onstep][network][serial][wrapper]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    DisconnectOnExit disconnect{wrapper};
    auto info = serial_info(link);
    info.port_path.clear();
    CHECK_FALSE(wrapper.connect(info));
    CHECK(wrapper.last_connect_error() == "no serial port path is configured");
    REQUIRE(wrapper.connect(serial_info(link)));
    CHECK(wrapper.last_connect_error().empty());
    link.remove();
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.is_connected());  // the idle port closes on the first check
    REQUIRE(wrapper.connect(fake.info()));
    CHECK(wrapper.link_alive());
    CHECK(wrapper.link_lost_reason().empty());
}

TEST_CASE("OnStep protocol wrapper - a second connect of a connected link is refused", "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info()));
    DisconnectOnExit disconnect{wrapper};
    try {
        (void)wrapper.connect(fake.info());
        FAIL("no throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "This OnStep link is already connected");
    }
    CHECK(wrapper.link_alive());
}

// A link set to a response timeout of 0 or less waits the 5 s default for a reply (ConnectionInfo), not 0: a command
// the controller does not answer fails no sooner than that. A lower bound only, so a slow runner cannot fail it.
TEST_CASE("OnStep protocol wrapper - a response timeout of 0 waits the default for a reply",
          "[onstep][network][wrapper]") {
    WireFake fake;
    REQUIRE(fake.server.ok());
    fake.answer(":GVC#", "");  // no reply at all, as a firmware without :GVC#
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(fake.info(0)));
    DisconnectOnExit disconnect{wrapper};
    const auto t = thrown_by([&] { (void)wrapper.get_product_description(); });
    CHECK(t.took >= std::chrono::milliseconds(4900));
}

// A send that cannot go out on a link that is still there (a controller that stopped reading) fails the command as a
// DriverException and keeps the link; one whose connection the controller reset meanwhile loses the link.
TEST_CASE("OnStep network - a send that times out fails the command, one the controller reset loses the link",
          "[onstep][network][wrapper]") {
    // A socket with no send timeout blocks its send to the deaf listener for good, on this thread: the case fails in
    // 60 s instead of hanging (#3274). It passes in about 3 s.
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    SECTION("a timed-out send keeps the link") {
        DeafListener deaf;
        REQUIRE(deaf.port() > 0);
        OnStepProtocolWrapper wrapper;
        REQUIRE(wrapper.connect(network_info(deaf.port())));
        DisconnectOnExit disconnect{wrapper};
        deaf.wait_accepted();
        auto t = thrown_by([&] { (void)wrapper.send_command(oversized_command()); });
        CHECK(t.message == "Failed to send command to mount");
        CHECK(t.code == alpacacore::AlpacaError::DriverException);
        CHECK(wrapper.link_alive());
        t = thrown_by([&] { wrapper.send_command_blind(oversized_command()); });  // a blind command, the same
        CHECK(t.message == "Failed to send command to mount");
        CHECK(wrapper.link_alive());
    }
    SECTION("a send the controller reset loses the link") {
        DeafListener deaf;
        REQUIRE(deaf.port() > 0);
        OnStepProtocolWrapper wrapper;
        REQUIRE(wrapper.connect(network_info(deaf.port())));
        DisconnectOnExit disconnect{wrapper};
        deaf.wait_accepted();
        // The send times out with nothing sent (EAGAIN) at once, through util::send_all()'s send seam: the section
        // above runs the real SO_SNDTIMEO timeout, whose partial send then waits out kPartialIoRetryBudget (#3274).
        struct RestoreSend {
            ~RestoreSend() { alpacacore::util::send_syscall_for_testing().store(nullptr); }
        } restore_send;
        alpacacore::util::send_syscall_for_testing().store([](int, const void*, std::size_t, int) -> ssize_t {
            errno = EAGAIN;
            return -1;
        });
        OneShotHook hook(LinkLossHookPoint::WriteFailed, [&] { deaf.reset(); });
        const auto t = thrown_by([&] { (void)wrapper.send_command(oversized_command()); });
        CHECK(t.code == alpacacore::AlpacaError::NotConnected);
        CHECK(t.message.find("closed the connection") != std::string::npos);
        CHECK_FALSE(wrapper.link_alive());
    }
    // A poll() of the socket can still show nothing when the send names the loss: the errno alone decides. Falsified
    // by: onstep_protocol_wrapper.cpp is_socket_loss_errno() returning false (a DriverException, and Connected stays
    // true).
    SECTION("a send whose errno names a dead connection loses the link, whatever poll() shows") {
        static std::atomic<int> send_errno{0};
        for (const int err : {EPIPE, ECONNRESET, ENOTCONN, ENOTSOCK, EBADF}) {
            CAPTURE(err);
            WireFake fake;
            REQUIRE(fake.server.ok());
            OnStepProtocolWrapper wrapper;
            REQUIRE(wrapper.connect(fake.info()));
            DisconnectOnExit disconnect{wrapper};
            struct RestoreSend {
                ~RestoreSend() { alpacacore::util::send_syscall_for_testing().store(nullptr); }
            } restore_send;
            send_errno = err;
            alpacacore::util::send_syscall_for_testing().store([](int, const void*, std::size_t, int) -> ssize_t {
                errno = send_errno.load();
                return -1;
            });
            const auto t = thrown_by([&] { (void)wrapper.send_command(":GVP#"); });
            CHECK(t.code == alpacacore::AlpacaError::NotConnected);
            CHECK(t.message.find("closed the connection") != std::string::npos);
            CHECK_FALSE(wrapper.link_alive());
        }
    }
}

// The configured baud rate reaches the line; one the wrapper does not know opens at 9600.
TEST_CASE("OnStep protocol wrapper - each supported baud rate reaches the line", "[onstep][serial][wrapper]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    for (const auto& [baud, speed] : std::vector<std::pair<int, speed_t>>{
             {19200, B19200}, {38400, B38400}, {57600, B57600}, {115200, B115200}, {230400, B230400}, {4800, B9600}}) {
        CAPTURE(baud);
        ConnectionInfo info = serial_info(link);
        info.baud_rate = baud;
        OnStepProtocolWrapper wrapper;
        REQUIRE(wrapper.connect(info));
        CHECK(mount.output_speed() == speed);
        CHECK(wrapper.get_product_name() == "On-Step");
        wrapper.disconnect();
    }
}

TEST_CASE("OnStep protocol wrapper - a device joining the open link at another baud rate is warned",
          "[onstep][serial][wrapper]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    LogCapture warns;
    const auto first = OnStepProtocolWrapper::acquire(serial_info(link));
    REQUIRE(first);
    FakeOnStepSerialMount sibling;
    PortLink other(sibling.slave_path());
    const auto second = OnStepProtocolWrapper::acquire(serial_info(other));
    REQUIRE(second);
    ConnectionInfo faster = serial_info(link);
    faster.port_path = mount.slave_path();  // the node and its alias still share one link
    faster.baud_rate = 19200;
    const auto joined = OnStepProtocolWrapper::acquire(faster);
    CHECK(joined == first);
    CHECK(warns.saw("Joining the open link on " + faster.port_path + " at its 9600 baud, not the 19200"));
}

// A serial write that times out on a pty nobody reads is a failed command; if the adapter's node went meanwhile, the
// link is lost (the node check behind every failed write).
TEST_CASE("OnStep link loss - a write that fails after the adapter's node went loses the link",
          "[onstep][serial][connected]") {
    alpacacore::test::PtyPair pty("OnStep #2885 deaf pty");
    PortLink link(pty.slave_path());
    OnStepProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(serial_info(link)));
    DisconnectOnExit disconnect{wrapper};
    // The write has timed out (nobody reads the pty); closing the master now removes the slave's node, with no
    // error on any call the wrapper has made.
    OneShotHook hook(LinkLossHookPoint::WriteFailed, [&] { pty.sever(); });
    const auto t = thrown_by([&] { (void)wrapper.send_command(oversized_command()); });
    CHECK(t.code == alpacacore::AlpacaError::NotConnected);
    CHECK(t.message.find("the adapter was removed") != std::string::npos);
    CHECK_FALSE(wrapper.link_alive());
}

// A serial read that ends on silence checks the adapter's node, as a failed write does: a node gone with no error on
// the read itself loses the link.
TEST_CASE("OnStep link loss - a read that times out after the adapter's node went loses the link",
          "[onstep][serial][connected]") {
    alpacacore::test::PtyPair pty("OnStep #2885 silent pty");
    PortLink link(pty.slave_path());
    OnStepProtocolWrapper wrapper;
    ConnectionInfo info = serial_info(link);
    info.response_timeout_ms = 50;
    REQUIRE(wrapper.connect(info));
    DisconnectOnExit disconnect{wrapper};
    // Nobody answers, so the reply's read times out; closing the master now removes the slave's node, after the read
    // returned and with no error on it.
    OneShotHook hook(LinkLossHookPoint::ReadEndedQuiet, [&] { pty.sever(); });
    const auto t = thrown_by([&] { (void)wrapper.send_command(":GVP#"); });
    CHECK(t.code == alpacacore::AlpacaError::NotConnected);
    CHECK(t.message.find("the adapter was removed") != std::string::npos);
    CHECK_FALSE(wrapper.link_alive());
}

// A second report of a loss already recorded changes nothing: the first detection keeps its reason and its stamp.
// The exchange's own node check reports the second loss, after link_alive() on another thread reported the first.
TEST_CASE("OnStep link loss - a second loss report keeps the first one's reason and stamp",
          "[onstep][serial][connected]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::PtyPair pty("OnStep record_loss silent pty");
    PortLink link(pty.slave_path());
    OnStepProtocolWrapper wrapper;  // a link of its own, outside the registry (#2223)
    wrapper.set_task_clock(clock);
    ConnectionInfo info = serial_info(link);
    info.response_timeout_ms = 50;
    REQUIRE(wrapper.connect(info));
    DisconnectOnExit disconnect{wrapper};
    clock.advance(std::chrono::seconds(1));  // distinguish the exchange from connect's last-alive stamp
    const auto first_stamp = clock.now();
    // The read ends on silence with mutex_ held. The node goes, and another thread's link_alive() records the loss
    // before the exchange's own node check reports it again.
    std::atomic<bool> alive_seen{true};
    OneShotHook hook(LinkLossHookPoint::ReadEndedQuiet, [&] {
        pty.sever();
        std::thread([&] { alive_seen.store(wrapper.link_alive()); }).join();
        clock.advance(std::chrono::seconds(5));
    });
    const auto t = thrown_by([&] { (void)wrapper.send_command(":GVP#"); });
    CHECK_FALSE(alive_seen.load());
    CHECK(t.code == alpacacore::AlpacaError::NotConnected);
    CHECK(t.message.find("the adapter was removed") != std::string::npos);
    CHECK(wrapper.link_lost_reason().find("re-enumerated") != std::string::npos);  // link_alive()'s, not the exchange's
    alpacacore::test::FakeTaskClock other_clock;
    wrapper.release_task_clock(other_clock);  // a bystander cannot clear this link's stamps
    CHECK(wrapper.consume_last_alive_before_loss() == first_stamp);
    CHECK_FALSE(wrapper.consume_last_alive_before_loss().has_value());
    CHECK(wrapper.consume_link_lost_at() == first_stamp);
    CHECK_FALSE(wrapper.consume_link_lost_at().has_value());
}

// A loss link_alive() found while an exchange held the port leaves the port open (it closes it once nothing holds
// it); acquire() on that key then closes the lost link before it opens a fresh one (decision 0009 rule 5).
TEST_CASE("OnStep link loss - acquire closes a lost link an exchange kept open before it opens a fresh one",
          "[onstep][serial][connected]") {
    FakeOnStepSerialMount mount;
    FakeOnStepSerialMount other;
    PortLink link(mount.slave_path());
    ConnectionInfo info = serial_info(link);
    info.response_timeout_ms = 5000;
    const auto lost = OnStepProtocolWrapper::acquire(info);
    REQUIRE(lost);

    // An exchange that holds the port until the case lets the reply go.
    alpacacore::test::Latch reply_may_go;
    mount.run_once_on(":GVN#", [&] { reply_may_go.block(); });
    std::atomic<bool> exchange_done{false};
    std::thread exchange([&] {
        try {
            (void)lost->get_version_number();
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the case checks the links, not this
        }
        exchange_done.store(true);
    });
    JoinOnExit join{exchange};
    REQUIRE(reply_may_go.wait_entered());

    // The adapter re-enumerates and comes back: link_alive() records the loss but cannot close the port.
    link.repoint(other.slave_path());
    CHECK_FALSE(lost->link_alive());
    link.repoint(mount.slave_path());

    // The exchange ends while acquire() holds the lost link, before it closes it.
    OneShotHook hook(LinkLossHookPoint::AcquireFoundLost, [&] {
        reply_may_go.release();
        CHECK(alpacacore::test::wait_until([&] { return exchange_done.load(); }));
    });
    const auto fresh = OnStepProtocolWrapper::acquire(info);
    REQUIRE(fresh);
    CHECK(fresh != lost);
    CHECK(fresh->link_alive());
    CHECK_FALSE(lost->link_alive());
}

// A connect that finds the last holder still closing the port waits for the close, instead of meeting that link's own
// port claim (#3922).
TEST_CASE("OnStep shared link - a connect waits for a link its last holder is still closing",
          "[onstep][serial][connected][shared-link]") {
    FakeOnStepSerialMount mount;
    PortLink link(mount.slave_path());
    const ConnectionInfo info = serial_info(link);
    auto closing = OnStepProtocolWrapper::acquire(info);
    REQUIRE(closing);

    alpacacore::test::Latch close_may_go;
    alpacacore::test::Latch waiting;
    waiting.release();  // records the wait, holds nothing
    std::atomic<bool> held{false};
    alpacacore::vendor::onstep::detail::set_link_loss_hook([&](LinkLossHookPoint at) {
        if (at == LinkLossHookPoint::DisconnectBeforeClose && !held.exchange(true)) close_may_go.block();
        if (at == LinkLossHookPoint::AcquireWaits) waiting.block();
    });
    std::thread last_holder([&] { closing.reset(); });
    JoinOnExit join_holder{last_holder};
    const alpacacore::test::ReleaseLatchOnExit release{close_may_go};
    REQUIRE(close_may_go.wait_entered());

    std::string error;
    auto next = std::async(std::launch::async, [&] { return OnStepProtocolWrapper::acquire(info, &error); });
    CHECK(waiting.wait_entered(std::chrono::seconds(5)));
    close_may_go.release();
    const auto fresh = next.get();
    INFO("acquire: " << error);
    REQUIRE(fresh);
    CHECK(fresh->link_alive());
    alpacacore::vendor::onstep::detail::set_link_loss_hook(nullptr);
}

// One controller that does not answer holds up neither a connect to another controller nor, once their own clients
// cancel, the connects to it: the one that opens the link and the one that waits for it (#3922).
TEST_CASE("OnStep shared link - a pending open holds up no other controller, and a cancel ends its opener and waiter",
          "[onstep][network][shared-link]") {
    alpacacore::test::SilentListener silent;
    REQUIRE(silent.ok());
    WireFake other;
    REQUIRE(other.server.ok());
    ConnectionInfo pending = other.info();
    pending.tcp_port = silent.port();
    pending.response_timeout_ms = 8000;

    alpacacore::test::Latch waiting;
    waiting.release();  // records the wait, holds nothing
    OneShotHook hook(LinkLossHookPoint::AcquireWaits, [&] { waiting.block(); });
    std::atomic<bool> cancel{false};
    std::string errors[2];
    const auto connect = [&](std::string& error) {
        return OnStepProtocolWrapper::acquire(pending, &error, &cancel) == nullptr;
    };
    // Either may be the opener; the other waits for it.
    auto one = std::async(std::launch::async, [&] { return connect(errors[0]); });
    auto two = std::async(std::launch::async, [&] { return connect(errors[1]); });
    CHECK(waiting.wait_entered(std::chrono::seconds(3)));

    auto elsewhere =
        std::async(std::launch::async, [&] { return OnStepProtocolWrapper::acquire(other.info()) != nullptr; });
    CHECK(elsewhere.wait_for(std::chrono::seconds(3)) == std::future_status::ready);
    CHECK(one.wait_for(std::chrono::seconds(0)) == std::future_status::timeout);
    CHECK(two.wait_for(std::chrono::seconds(0)) == std::future_status::timeout);

    cancel.store(true);
    CHECK(one.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    CHECK(two.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    CHECK(one.get());
    CHECK(two.get());
    CHECK(elsewhere.get());
    for (const auto& error : errors) {
        CAPTURE(error);
        CHECK(error.find("cancelled") != std::string::npos);
    }
}

// ── The serial auto-detect scan (#2885), over the scan seam: a temporary /dev, /dev/serial/by-id and sysfs tty tree
// whose nodes link to pseudo-terminals. ─────────────────────────────────────────────────────

namespace {

constexpr alpacacore::vendor::onstep::OnStepProbeWaits kNoResetWait{.boot = {}, .retry = {}};

}  // namespace

// Which candidates the scan probes, which it skips and which it lists without a probe, in scan order: the by-id
// names first, then the raw /dev nodes the by-id pass did not reach.
TEST_CASE("OnStep auto-detect - the scan probes each candidate once and lists the OnStep controllers",
          "[onstep][serial][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeOnStepSerialMount onstep_by_id;
    FakeOnStepSerialMount unrelated;
    FakeOnStepSerialMount lx200;
    lx200.set_reply(":GVP#", "On\rStep#");  // dropping the embedded CR would invent an OnStep identity
    alpacacore::test::PtyPair held_by_other_pty("OnStep #2885 held by another device");
    FakeOnStepSerialMount held_by_sibling;
    FakeOnStepSerialMount onstep_raw;
    FakeOnStepSerialMount no_version;
    no_version.set_reply(":GVN#", "#");
    FakeOnStepSerialMount raw_other;
    alpacacore::test::PtyPair no_descriptor_pty("OnStep #2885 raw node with no USB descriptor");

    // A port another kind of connected device holds, and one a connected OnStep link holds.
    std::string error;
    alpacacore::util::SerialLink other = alpacacore::util::SerialLink::open(
        held_by_other_pty.slave_path(), alpacacore::util::SerialClaimKind::Link, "Gemini focuser",
        [](struct termios&) {}, &error);
    REQUIRE(other);
    OnStepProtocolWrapper sibling;
    ConnectionInfo sibling_info;
    sibling_info.type = ConnectionType::Serial;
    sibling_info.port_path = held_by_sibling.slave_path();
    REQUIRE(sibling.connect(sibling_info));
    DisconnectOnExit sibling_disconnect{sibling};

    tree.add_by_id_link("usb-USB-Serial-if00-port0", onstep_by_id.slave_path());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00-port0", lx200.slave_path());
    tree.add_by_id_link("usb-Silicon_Labs_CP2102-if00-port0", held_by_other_pty.slave_path());
    tree.add_by_id_link("usb-Arduino__www.arduino.cc__Mega-if00", held_by_sibling.slave_path());
    tree.add_by_id_link("usb-Arduino_alias-if00", held_by_sibling.slave_path());
    tree.add_by_id_link("usb-Prolific_PL2303-if00-port0",
                        (tree.dev() / "gone").string());                // unplugged after the listing
    tree.add_by_id_link("usb-1a86_CH340_not_a_tty-if00", "/dev/null");  // opens, but is no serial port
    // A real tty that would answer if the name filter let a probe through.
    tree.add_by_id_link("usb-Garmin_GPS_18x-if00", unrelated.slave_path());
    tree.add_linked_port("ttyUSB0", onstep_by_id.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyACM10", no_version.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyACM2", onstep_raw.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyACM1", raw_other.slave_path(), "ffff", "", "USB-Serial");  // by-id token only
    std::filesystem::create_symlink(no_descriptor_pty.slave_path(), tree.dev() / "ttyUSB1");
    std::filesystem::create_symlink(tree.dev() / "gone", tree.dev() / "ttyUSB9");
    tree.add_linked_port("console", unrelated.slave_path(), "1a86", "", "USB Serial");

    const auto ports = alpacacore::vendor::onstep::enumerate_onstep_ports(tree.roots(), kNoResetWait);
    REQUIRE(ports.size() == 4);
    CHECK(ports[0].port_path == held_by_sibling.slave_path());
    CHECK(ports[0].version_string.empty());
    CHECK(ports[1].port_path == onstep_by_id.slave_path());
    CHECK(ports[1].version_string == "10.23a");
    CHECK(ports[1].device_id == "usb-USB-Serial-if00-port0");
    CHECK(ports[2].port_path == onstep_raw.slave_path());
    CHECK(ports[2].version_string == "10.23a");
    CHECK(ports[3].port_path == no_version.slave_path());
    CHECK(ports[3].version_string.empty());
    CHECK(no_version.commands() == std::vector<std::string>{":GVP#", ":GVN#"});
    CHECK(raw_other.commands().empty());
    CHECK(unrelated.commands().empty());
    CHECK(lx200.commands() == std::vector<std::string>{":GVP#", ":GVP#"});  // one retry, no version query
    CHECK(onstep_by_id.commands().size() == 2);  // :GVP# and :GVN#, once: the raw pass skipped the node
    CHECK(held_by_sibling.commands().empty());
}

// A controller unplugged at the probe's first :GVP#: that read sees the hangup and the retry's write fails, so the
// probe gives up on the port with no identity.
TEST_CASE("OnStep auto-detect - a port unplugged during its probe is not listed", "[onstep][serial][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeOnStepSerialMount mount;
    mount.sever_on(":GVP#");
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", mount.slave_path());
    // The fake boots immediately. Keep the real retry gap so the PTY hangup completes before the second write.
    auto waits = alpacacore::vendor::onstep::kDefaultOnStepProbeWaits;
    CHECK(waits.boot == std::chrono::milliseconds(2000));
    CHECK(waits.retry == std::chrono::milliseconds(1000));
    waits.boot = {};
    const auto ports = alpacacore::vendor::onstep::enumerate_onstep_ports(tree.roots(), waits);
    CHECK(ports.empty());
    CHECK(mount.commands().size() == 1);  // the first :GVP#; the retry's never reached the fake
}

// The probe flushes what the controller sent before the port opened (boot output after the DTR reset), so the
// :GVP# and :GVN# replies answer their own commands.
// Falsified by: probe_onstep_port() flushing a descriptor other than the link's (the stale frame answers :GVP#, the
// retry reads the first :GVP#'s reply and :GVN# reads the second's).
TEST_CASE("OnStep auto-detect - the probe drops bytes queued before the port opened", "[onstep][serial][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeOnStepSerialMount mount;
    mount.push_unasked("boot#");
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // let the line discipline queue it
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", mount.slave_path());
    const auto ports = alpacacore::vendor::onstep::enumerate_onstep_ports(tree.roots(), kNoResetWait);
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].version_string == "10.23a");
    CHECK(mount.commands() == std::vector<std::string>{":GVP#", ":GVN#"});
}

TEST_CASE("OnStep auto-detect - the mount index picks a found port, and a scan that finds none refuses",
          "[onstep][serial][autodetect]") {
    namespace os = alpacacore::vendor::onstep;
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::ScopedSerialScan scan(os::set_onstep_scan_for_testing, [roots = tree.roots()] {
        return os::enumerate_onstep_ports(roots, kNoResetWait);
    });
    try {
        (void)alpacacore::vendor::onstep::resolve_onstep_serial_auto(0);
        FAIL("no throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "No OnStep mount found on any serial port.");
    }
    FakeOnStepSerialMount mount;
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", mount.slave_path());
    const ConnectionInfo found = alpacacore::vendor::onstep::resolve_onstep_serial_auto(0);
    CHECK(found.type == ConnectionType::Serial);
    CHECK(found.port_path == mount.slave_path());
    const auto probes = mount.commands().size();
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope_auto(0, 1);
    CHECK(mount.commands().size() == probes);
    try {
        driver->set_connected(true);
        FAIL("The second mount is absent");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()) == "Mount index 1 out of range (found 1 mount(s))");
    }
    CHECK(mount.commands().size() > probes);
    CHECK_FALSE(driver->get_connected());
}
