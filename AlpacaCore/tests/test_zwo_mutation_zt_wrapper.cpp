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

// ZWO AM mount protocol wrapper cases for the Mull survivors of #3274: each pins one wire command, range edge, reply
// check, scan rule or transport rule of zwo_mount_protocol_wrapper.cpp that no other case told apart from its mutant.
// The mount is FakeZwoMount, a PtyResponder or a raw loopback peer; nothing here waits on a driver timer.

#include <alpacacore/util/command_unanswered.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "fake_zwo_mount.h"
#include "pty_responder.h"
#include "send_fault_guard.h"
#include "zwo_mutation_helpers.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeUsbSerialTree;
using alpacacore::test::FakeZwoMount;
using alpacacore::test::wait_until;
using alpacacore::vendor::zwo::ConnectionInfo;
using alpacacore::vendor::zwo::ConnectionType;
using alpacacore::vendor::zwo::enumerate_zwo_mounts;
using alpacacore::vendor::zwo::ParkStatus;
using alpacacore::vendor::zwo::SiteInfo;
using alpacacore::vendor::zwo::TimeInfo;
using alpacacore::vendor::zwo::ZWOMountProtocolWrapper;
using alpacacore::vendor::zwo::ZwoWifiTarget;
namespace detail = alpacacore::vendor::zwo::detail;
using namespace std::chrono_literals;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

struct BrokenPipe {
    alpacacore::util::SendFn previous = alpacacore::util::send_syscall_for_testing().load();
    BrokenPipe() {
        alpacacore::util::send_syscall_for_testing().store([](int, const void*, std::size_t, int) -> ssize_t {
            errno = EPIPE;
            return -1;
        });
    }
    ~BrokenPipe() { alpacacore::util::send_syscall_for_testing().store(previous); }
};

// A wrapper (no identity admission) on loopback TCP to a FakeZwoMount, with a short reply timeout.
struct MountRig {
    FakeTaskClock clock;
    FakeZwoMount mount{clock};
    ZWOMountProtocolWrapper wrapper;
    explicit MountRig(int response_timeout_ms = 1000) {
        REQUIRE(mount.ok());
        ConnectionInfo info;
        info.type = ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = mount.port();
        info.response_timeout_ms = response_timeout_ms;
        REQUIRE(wrapper.connect(info));
    }
    // The commands the mount has received, once it has received @p n of them.
    std::vector<std::string> commands(std::size_t n) {
        CHECK(wait_until([&] { return mount.commands().size() >= n; }));
        return mount.commands();
    }
};

// One accepted loopback connection the case drives by hand: what the wrapper sent, a reply, a graceful close (FIN).
class RawPeer {
public:
    RawPeer() {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        REQUIRE(::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
        REQUIRE(::listen(listen_fd_, 4) == 0);
        socklen_t len = sizeof(addr);
        REQUIRE(::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0);
        port_ = ntohs(addr.sin_port);
    }
    ~RawPeer() {
        for (const int fd : accepted_) ::close(fd);
        ::close(listen_fd_);
    }
    RawPeer(const RawPeer&) = delete;
    RawPeer& operator=(const RawPeer&) = delete;
    int port() const { return port_; }
    // Accepts the next connection (the wrapper's connect() has returned, so it is in the backlog).
    int accept_one() {
        pollfd pfd{listen_fd_, POLLIN, 0};
        REQUIRE(::poll(&pfd, 1, 5000) == 1);
        const int fd = ::accept(listen_fd_, nullptr, nullptr);
        REQUIRE(fd >= 0);
        accepted_.push_back(fd);
        return fd;
    }
    // Reads until @p text has arrived on @p fd (at most 5 s).
    static std::string read_until(int fd, const std::string& text) {
        std::string got;
        const auto end = std::chrono::steady_clock::now() + 5s;
        while (got.find(text) == std::string::npos && std::chrono::steady_clock::now() < end) {
            pollfd pfd{fd, POLLIN, 0};
            if (::poll(&pfd, 1, 50) != 1) continue;
            char buf[256];
            const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
            if (n <= 0) break;
            got.append(buf, static_cast<std::size_t>(n));
        }
        return got;
    }
    // True once the wrapper's side has closed @p fd's connection (recv() reads end of stream) within @p wait.
    static bool closed_by_peer(int fd, std::chrono::milliseconds wait) {
        const auto end = std::chrono::steady_clock::now() + wait;
        while (std::chrono::steady_clock::now() < end) {
            pollfd pfd{fd, POLLIN, 0};
            if (::poll(&pfd, 1, 20) != 1) continue;
            char buf[256];
            const ssize_t n = ::recv(fd, buf, sizeof(buf), MSG_DONTWAIT);
            if (n == 0) return true;
            if (n < 0 && errno != EAGAIN) return true;
        }
        return false;
    }

private:
    int listen_fd_ = -1;
    int port_ = 0;
    std::vector<int> accepted_;
};

ConnectionInfo loopback(int port, int response_timeout_ms = 1000) {
    ConnectionInfo info;
    info.type = ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = response_timeout_ms;
    return info;
}

// A pty mount that answers the discovery probe as an AM5.
std::string answer_probe(const std::string& chunk) {
    std::string out;
    if (chunk.find(":GVP#") != std::string::npos) out += "AM5#";
    if (chunk.find(":GMA#") != std::string::npos) out += "0123456789AB#";
    return out;
}

// The same unused loopback endpoint as the other ZWO scan fixtures.
ZwoWifiTarget no_wifi() { return {"127.0.0.1", 1}; }

}  // namespace

// ---- Wire commands ---------------------------------------------------------------------------------------------

TEST_CASE("ZWO wrapper - each jog, stop, park, home and tracking rate command goes out as its own command",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    rig.wrapper.start_move_east();
    rig.wrapper.stop_move_east();
    rig.wrapper.start_move_west();
    rig.wrapper.stop_move_west();
    rig.wrapper.start_move_north();
    rig.wrapper.stop_move_north();
    rig.wrapper.start_move_south();
    rig.wrapper.stop_move_south();
    rig.wrapper.abort_motion();
    rig.wrapper.go_home();
    rig.wrapper.park();
    rig.wrapper.set_tracking_rate(0);
    rig.wrapper.set_tracking_rate(1);
    rig.wrapper.set_tracking_rate(2);
    const std::vector<std::string> expected = {":Me", ":Qe", ":Mw", ":Qw", ":Mn", ":Qn", ":Ms",
                                               ":Qs", ":Q",  ":hC", ":hP", ":TQ", ":TL", ":TS"};
    CHECK(rig.commands(expected.size()) == expected);
}

TEST_CASE("ZWO wrapper - the range edges of a move rate, pulse, target, sync, site and time write are sent",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    rig.wrapper.set_move_rate_sidereal_multiple(0.0);
    rig.wrapper.set_move_rate_sidereal_multiple(1440.0);
    rig.wrapper.pulse_guide(0, 0);
    rig.wrapper.set_target_ra(0.0);
    rig.wrapper.set_target_dec(-90.0);
    rig.wrapper.set_target_dec(90.0);
    rig.wrapper.sync_target_equatorial(0.0, -90.0);
    rig.wrapper.sync_target_equatorial(12.0, 90.0);
    rig.wrapper.set_site_info(SiteInfo{-90.0, -180.0});
    rig.wrapper.set_site_info(SiteInfo{90.0, 180.0});
    TimeInfo time;
    time.minute = 59;
    time.timezone_offset_minutes = -14 * 60;
    rig.wrapper.set_time_info(time);
    time.timezone_offset_minutes = 14 * 60;
    rig.wrapper.set_time_info(time);
    const auto sent = rig.commands(12);
    REQUIRE(sent.size() == 12);
    CHECK(sent[0] == ":Rv0000.00");
    CHECK(sent[1] == ":Rv1440.00");
    CHECK(sent[2] == ":Mgn0000");
    CHECK(sent[3].rfind(":Sr", 0) == 0);
    CHECK(sent[6].rfind(":SMMC", 0) == 0);
    CHECK(sent[8].rfind(":SMGE", 0) == 0);
    CHECK(sent[10] == ":SMTI01/01/00&00:59:00&+14:00");
    CHECK(sent[11] == ":SMTI01/01/00&00:59:00&-14:00");
}

TEST_CASE("ZWO wrapper - a value that is not a number, or RA 24 in a sync, is refused before anything is sent",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    CHECK(error_code_of([&] { rig.wrapper.set_move_rate_sidereal_multiple(kNaN); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { (void)rig.wrapper.set_guide_rate(kNaN); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.wrapper.set_target_ra(kNaN); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.wrapper.set_target_dec(kNaN); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.wrapper.sync_target_equatorial(kNaN, 0.0); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.wrapper.sync_target_equatorial(24.0, 0.0); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.wrapper.sync_target_equatorial(1.0, kNaN); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.wrapper.set_site_info(SiteInfo{kNaN, 0.0}); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { rig.wrapper.set_site_info(SiteInfo{0.0, kNaN}); }) == AlpacaError::InvalidValue);
    rig.wrapper.abort_motion();  // a marker: everything before it was refused unsent
    CHECK(rig.commands(1) == std::vector<std::string>{":Q"});
}

TEST_CASE("ZWO wrapper - a pulse past 9999 ms logs that it was cut, and one within it does not",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::zwo::Messages log;
    MountRig rig;
    rig.wrapper.pulse_guide(2, 9999);
    CHECK(log.all().empty());
    rig.wrapper.pulse_guide(2, 10000);
    const auto warnings = log.all();
    REQUIRE(warnings.size() == 1);
    CHECK(has(warnings[0], "clamping to 9999ms"));
}

// ---- Replies ---------------------------------------------------------------------------------------------------

TEST_CASE("ZWO wrapper - a mount error reply is raised with its code by every query and write",
          "[zwo][telescope][unit][wrapper][mutation]") {
    // One rig per read: e2 answered where a query expected a value leaves nothing owed, but a fresh rig keeps each
    // exchange apart from the last.
    struct Call {
        const char* prefix;
        std::function<void(ZWOMountProtocolWrapper&)> run;
    };
    const std::vector<Call> calls = {
        {":GVP", [](ZWOMountProtocolWrapper& w) { (void)w.get_mount_info(); }},
        {":GR", [](ZWOMountProtocolWrapper& w) { (void)w.get_current_equatorial(); }},
        {":GD", [](ZWOMountProtocolWrapper& w) { (void)w.get_current_equatorial(); }},
        {":GZ", [](ZWOMountProtocolWrapper& w) { (void)w.get_current_horizontal(); }},
        {":GA", [](ZWOMountProtocolWrapper& w) { (void)w.get_current_horizontal(); }},
        {":Sr", [](ZWOMountProtocolWrapper& w) { w.set_target_ra(1.0); }},
        {":Sd", [](ZWOMountProtocolWrapper& w) { w.set_target_dec(1.0); }},
        {":SMMC", [](ZWOMountProtocolWrapper& w) { w.sync_target_equatorial(1.0, 1.0); }},
        {":MS", [](ZWOMountProtocolWrapper& w) { (void)w.goto_target(); }},
        {":CM", [](ZWOMountProtocolWrapper& w) { w.sync_target(); }},
        {":GU", [](ZWOMountProtocolWrapper& w) { (void)w.get_status(); }},
        {":Te", [](ZWOMountProtocolWrapper& w) { w.set_tracking_enabled(true); }},
        {":GT", [](ZWOMountProtocolWrapper& w) { (void)w.get_tracking_rate(); }},
        {":GMGE", [](ZWOMountProtocolWrapper& w) { (void)w.get_site_info(); }},
        {":SMGE", [](ZWOMountProtocolWrapper& w) { w.set_site_info(SiteInfo{1.0, 1.0}); }},
        {":GMTI", [](ZWOMountProtocolWrapper& w) { (void)w.get_time_info(); }},
        {":SMTI", [](ZWOMountProtocolWrapper& w) { w.set_time_info(TimeInfo{}); }},
        {":Gm", [](ZWOMountProtocolWrapper& w) { (void)w.get_mount_direction(); }},
        {":Sp01", [](ZWOMountProtocolWrapper& w) { (void)w.set_custom_park_here(); }},
        {":Spu", [](ZWOMountProtocolWrapper& w) { (void)w.unpark(); }},
        {":Gps", [](ZWOMountProtocolWrapper& w) { (void)w.get_park_status(); }},
    };
    for (const auto& call : calls) {
        INFO(call.prefix);
        MountRig rig;
        rig.mount.override_reply(call.prefix, "e2", 1);
        std::string message;
        CHECK(error_code_of([&] { call.run(rig.wrapper); }, &message) == AlpacaError::InvalidValue);
        CHECK(message == std::string(call.prefix) + " failed with mount error e2 (parameter format error)");
    }
}

TEST_CASE("ZWO wrapper - an empty or unexpected reply to a GOTO, sync, target, site, time or unpark",
          "[zwo][telescope][unit][wrapper][mutation]") {
    std::string message;
    {
        MountRig rig;
        rig.mount.reject_goto("2", 1);
        CHECK_FALSE(rig.wrapper.goto_target());  // refused, not unconfirmed
    }
    {
        MountRig rig;
        rig.mount.override_reply(":MS", "", 1);
        CHECK(error_code_of([&] { (void)rig.wrapper.goto_target(); }, &message) == AlpacaError::DriverException);
        CHECK(has(message, "(\":MS\" got no reply)"));
    }
    {
        MountRig rig;
        rig.mount.override_reply(":MS", "N/A", 1);
        CHECK(error_code_of([&] { (void)rig.wrapper.goto_target(); }, &message) == AlpacaError::DriverException);
        CHECK(has(message, "(\":MS\" got \"N/A\")"));
    }
    {
        MountRig rig;
        rig.mount.override_reply(":SMMC", "", 1);
        CHECK_NOTHROW(rig.wrapper.sync_target_equatorial(1.0, 1.0));
        rig.mount.override_reply(":CM", "", 1);
        CHECK_NOTHROW(rig.wrapper.sync_target());
        rig.mount.override_reply(":SMGE", "", 1);
        CHECK_NOTHROW(rig.wrapper.set_site_info(SiteInfo{1.0, 1.0}));
        rig.mount.override_reply(":SMTI", "", 1);
        CHECK_NOTHROW(rig.wrapper.set_time_info(TimeInfo{}));
        rig.mount.override_reply(":Sr", "0", 1);
        CHECK(error_code_of([&] { rig.wrapper.set_target_ra(1.0); }, &message) == AlpacaError::InvalidValue);
        CHECK(message == "ZWO mount rejected target RA");
        rig.mount.override_reply(":SMGE", "0", 1);
        CHECK(error_code_of([&] { rig.wrapper.set_site_info(SiteInfo{1.0, 1.0}); }, &message) ==
              AlpacaError::InvalidOperation);
        CHECK(message == "Failed to set site coordinates");
        rig.mount.override_reply(":SMGE", "0", 1);
        CHECK(error_code_of([&] { (void)rig.wrapper.set_site_info_if([] { return SiteInfo{1.0, 1.0}; }); }, &message) ==
              AlpacaError::InvalidOperation);
        CHECK(message == "Failed to set site coordinates");
        rig.mount.override_reply(":Spu", "1", 1);
        CHECK(rig.wrapper.unpark());
        CHECK(rig.wrapper.get_park_status() == ParkStatus::NotParked);
    }
}

TEST_CASE("ZWO wrapper - each status flag is read from its own letter", "[zwo][telescope][unit][wrapper][mutation]") {
    const auto none = detail::parse_status("G");
    CHECK_FALSE(none.low_power);
    CHECK_FALSE(none.ra_stall);
    CHECK_FALSE(none.dec_stall);
    CHECK_FALSE(none.ra_guiding);
    CHECK_FALSE(none.dec_guiding);
    const auto all = detail::parse_status("LSsTtG");
    CHECK(all.low_power);
    CHECK(all.ra_stall);
    CHECK(all.dec_stall);
    CHECK(all.ra_guiding);
    CHECK(all.dec_guiding);
    CHECK_FALSE(detail::parse_status("SG").dec_stall);  // the RA stall letter is not the Dec one
    CHECK_FALSE(detail::parse_status("tG").ra_guiding);
}

TEST_CASE("ZWO wrapper - a site reply with one unreadable coordinate is refused",
          "[zwo][telescope][unit][wrapper][mutation]") {
    for (const char* reply : {"abc&+010*00:00", "+10*00:00&abc"}) {
        INFO(reply);
        std::string message;
        CHECK(error_code_of([&] { (void)detail::parse_site_info(reply); }, &message) == AlpacaError::DriverException);
        CHECK(message == "Unable to parse site coordinates");
    }
}

TEST_CASE("ZWO wrapper - a guide rate of exactly 1 is a multiple and 15 is the x15 encoding of 1",
          "[zwo][telescope][unit][wrapper][mutation]") {
    CHECK(detail::parse_guide_rate("1.0") == 1.0);
    CHECK(detail::parse_guide_rate("15.0") == 1.0);
}

TEST_CASE("ZWO wrapper - a guide rate the mount reads back as sent goes out once",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    CHECK(rig.wrapper.set_guide_rate(0.5) == 0.5);
    CHECK(rig.mount.count(":Rg") == 1);
    CHECK(rig.mount.guide_rate() == "0.50");
}

TEST_CASE("ZWO wrapper - a time zone goes out with the protocol's inverted sign and its hours and minutes",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    TimeInfo time;
    time.timezone_offset_minutes = 90;  // UTC+1:30 is "-01:30" on the wire
    rig.wrapper.set_time_info(time);
    CHECK(rig.commands(1).back() == ":SMTI01/01/00&00:00:00&-01:30");
}

TEST_CASE("ZWO wrapper - a two-digit year up to 79 is this century and from 80 the last",
          "[zwo][telescope][unit][wrapper][mutation]") {
    CHECK(detail::parse_time_info("01/02/79&03:04:05&+00:00").year == 2079);
    CHECK(detail::parse_time_info("01/02/80&03:04:05&+00:00").year == 1980);
    // 64 characters, the longest reply read: spaces before the zone, which its pattern allows.
    const std::string longest = "01/02/26&03:04:05&" + std::string(40, ' ') + "+00:00";
    REQUIRE(longest.size() == 64);
    CHECK(detail::parse_time_info(longest).year == 2026);
}

TEST_CASE("ZWO wrapper - a serial refusal quotes the identity reply cut and cleaned, and none when there is none",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    rig.mount.override_reply(":GMA", "bad");
    std::string message;
    CHECK(error_code_of([&] { (void)rig.wrapper.get_mount_serial_number(""); }, &message) ==
          AlpacaError::DriverException);
    CHECK_FALSE(has(message, "answered"));
    CHECK(error_code_of([&] { (void)rig.wrapper.get_mount_serial_number(std::string(60, 'A')); }, &message) ==
          AlpacaError::DriverException);
    CHECK(has(message, "answered '" + std::string(48, 'A') + "'"));
    CHECK(error_code_of([&] { (void)rig.wrapper.get_mount_serial_number("A M\x7f"); }, &message) ==
          AlpacaError::DriverException);
    CHECK(has(message, "answered 'A M?'"));
}

// #4115: the driver keeps an owed stop over a GOTO that never went out, and drops it for one that went out with no
// answer (util::send_new_motion()).
TEST_CASE("ZWO wrapper - a :MS that cannot be written is not an unanswered command (#4115)",
          "[zwo][telescope][unit][wrapper][goto-safety]") {
    const bool written = GENERATE(false, true);
    CAPTURE(written);
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string(); });
    REQUIRE(server.ok());
    server.hang_up_on(":MS");
    ZWOMountProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(loopback(server.port())));
    alpacacore::test::SendFaultGuard<ZWOMountProtocolWrapper> fault(
        EHOSTUNREACH, [&](const std::string& command) { return !written && command.rfind(":MS", 0) == 0; });
    fault.arm();
    bool unanswered = false;
    std::string message;
    try {
        (void)wrapper.goto_target();
    } catch (const alpacacore::util::CommandUnanswered& e) {
        unanswered = true;
        message = e.what();
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
    }
    CAPTURE(message);
    CHECK_FALSE(message.empty());
    CHECK(unanswered == written);
    CHECK(fault.failed() == (written ? 0 : 1));
}

// ---- Connect, close and cancel ---------------------------------------------------------------------------------

TEST_CASE("ZWO wrapper - the port release after a loss closes an idle link",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    REQUIRE(rig.wrapper.is_connected());
    rig.wrapper.try_disconnect();
    CHECK_FALSE(rig.wrapper.is_connected());
}

TEST_CASE("ZWO wrapper - a cancelled link sends no query or blind command and fails the identity check",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    rig.wrapper.cancel_pending_io();
    CHECK(error_code_of([&] { (void)rig.wrapper.send_command(":GU"); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { rig.wrapper.send_command_blind(":Q"); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { rig.wrapper.finish_identity_check(); }) == AlpacaError::NotConnected);
    // Nothing reaches the mount: a write would be recorded within this bound (a wire event, not a driver timer).
    CHECK_FALSE(wait_until([&] { return !rig.mount.commands().empty(); }, 300ms));
}

TEST_CASE("ZWO wrapper - a lost link fails the identity check", "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    REQUIRE_FALSE(rig.wrapper.send_command(":GU").empty());  // the mount has accepted the link before it drops it
    REQUIRE(rig.mount.drop_link());
    CHECK(error_code_of([&] { (void)rig.wrapper.send_command(":GU"); }) != 0);
    REQUIRE(rig.wrapper.link_lost());
    std::string message;
    CHECK(error_code_of([&] { rig.wrapper.finish_identity_check(); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "ZWO mount transport lost during identity check");
}

TEST_CASE("ZWO wrapper - a send that fails with a closed-socket error marks the link lost",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    BrokenPipe broken;
    CHECK(error_code_of([&] { (void)rig.wrapper.send_command(":GU"); }) != 0);
    CHECK(rig.wrapper.link_lost());
}

TEST_CASE("ZWO wrapper - a blind send that fails with a closed-socket error marks the link lost",
          "[zwo][telescope][unit][wrapper][mutation]") {
    MountRig rig;
    BrokenPipe broken;
    CHECK(error_code_of([&] { rig.wrapper.send_command_blind(":Q"); }) != 0);
    CHECK(rig.wrapper.link_lost());
}

TEST_CASE("ZWO wrapper - a host name that does not resolve fails the connect with the lookup's reason",
          "[zwo][telescope][unit][wrapper][mutation]") {
    ZWOMountProtocolWrapper wrapper(false, {}, {}, [](const std::string&, int, int) {
        alpacacore::util::TcpLookup lookup;
        lookup.error = "zt-lookup-refused";
        return lookup;
    });
    ConnectionInfo info = loopback(1);
    info.host = "zwo-mount.invalid";
    CHECK_FALSE(wrapper.connect(info));
    CHECK(has(wrapper.last_connect_error(), "zt-lookup-refused"));
}

TEST_CASE("ZWO wrapper - an empty port or host is refused without a connect error, and a good connect clears one",
          "[zwo][telescope][unit][wrapper][mutation]") {
    ZWOMountProtocolWrapper wrapper;
    ConnectionInfo serial;
    serial.type = ConnectionType::Serial;
    CHECK_FALSE(wrapper.connect(serial));
    CHECK(wrapper.last_connect_error().empty());
    ConnectionInfo network;
    network.type = ConnectionType::Network;
    CHECK_FALSE(wrapper.connect(network));
    CHECK(wrapper.last_connect_error().empty());

    CHECK_FALSE(wrapper.connect(loopback(1)));
    CHECK_FALSE(wrapper.last_connect_error().empty());
    FakeTaskClock clock;
    FakeZwoMount mount(clock);
    REQUIRE(mount.ok());
    REQUIRE(wrapper.connect(loopback(mount.port())));
    CHECK(wrapper.last_connect_error().empty());
}

TEST_CASE("ZWO wrapper - a reconnect and the destructor close the old link",
          "[zwo][telescope][unit][wrapper][mutation]") {
    RawPeer first;
    RawPeer second;
    std::optional<ZWOMountProtocolWrapper> wrapper;
    wrapper.emplace();
    REQUIRE(wrapper->connect(loopback(first.port())));
    const int first_fd = first.accept_one();
    REQUIRE(wrapper->connect(loopback(second.port())));
    const int second_fd = second.accept_one();
    CHECK(RawPeer::closed_by_peer(first_fd, 2000ms));
    wrapper.reset();
    CHECK(RawPeer::closed_by_peer(second_fd, 2000ms));
}

TEST_CASE("ZWO wrapper - Auto that finds no mount leaves no cancel text", "[zwo][telescope][unit][wrapper][mutation]") {
    FakeUsbSerialTree tree;
    alpacacore::test::PtyResponder device(answer_probe, "ZWO mount");
    // A raw tty without a USB descriptor is never a candidate, even if it would answer the probe.
    std::filesystem::create_symlink(device.slave_path(), tree.dev() / "ttyACM0");
    ZWOMountProtocolWrapper wrapper(false, tree.roots(), no_wifi());
    ConnectionInfo info;
    info.type = ConnectionType::Auto;
    CHECK_FALSE(wrapper.connect(info));
    CHECK(wrapper.last_connect_error().empty());
}

TEST_CASE("ZWO wrapper - Auto names the USB serial port it connected on", "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::zwo::Messages log(alpacacore::logging::LogLevel::Debug);
    alpacacore::test::PtyResponder device(answer_probe, "ZWO mount");
    FakeUsbSerialTree tree;
    tree.add_linked_port("ttyACM0", device.slave_path(), "03c3", "ZWO Systems", "ZWO Device");
    ZWOMountProtocolWrapper wrapper(false, tree.roots(), no_wifi());
    ConnectionInfo info;
    info.type = ConnectionType::Auto;
    REQUIRE(wrapper.connect(info));
    CHECK(log.any_contains("Auto-detect: AM5 on USB " + device.slave_path()));
    CHECK(log.any_contains("Auto-connected to AM5 via USB serial " + device.slave_path()));
}

TEST_CASE("ZWO wrapper - each serial baud rate is set on the line", "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::PtyResponder device([](const std::string&) { return std::string{}; }, "ZWO mount");
    const std::vector<std::pair<int, speed_t>> rates = {{1200, B1200},   {2400, B2400},     {4800, B4800},
                                                        {9600, B9600},   {19200, B19200},   {38400, B38400},
                                                        {57600, B57600}, {115200, B115200}, {12345, B9600}};
    for (const auto& [baud, speed] : rates) {
        INFO(baud);
        ZWOMountProtocolWrapper wrapper;
        ConnectionInfo info;
        info.type = ConnectionType::Serial;
        info.port_path = device.slave_path();
        info.baud_rate = baud;
        REQUIRE(wrapper.connect(info));
        termios tty{};
        REQUIRE(::tcgetattr(device.keepalive_fd(), &tty) == 0);
        CHECK(::cfgetospeed(&tty) == speed);
        wrapper.disconnect();
    }
}

// ---- The owed-reply fence and the background yield -------------------------------------------------------------

TEST_CASE("ZWO wrapper - a mount that closes the link while a reply is owed fails the next query at once",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    RawPeer peer;
    ZWOMountProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(loopback(peer.port(), 100)));
    const int fd = peer.accept_one();
    CHECK(wrapper.send_command(":GD", false, 100).empty());  // no reply: one is owed
    REQUIRE(RawPeer::read_until(fd, ":GD#") == ":GD#");
    ::shutdown(fd, SHUT_WR);  // a graceful close: the wrapper reads end of stream
    const auto start = std::chrono::steady_clock::now();
    std::string message;
    CHECK(error_code_of([&] { (void)wrapper.send_command(":GU", false, 2000); }, &message) ==
          AlpacaError::NotConnected);
    CHECK(message == "ZWO mount transport lost");
    // The fence saw the end of stream and threw; it did not wait out its 600 ms bound.
    CHECK(std::chrono::steady_clock::now() - start < 500ms);
    CHECK(wrapper.link_lost());
}

TEST_CASE("ZWO wrapper - an unterminated reply ends at the first quiet read slice",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    MountRig rig(1000);
    rig.mount.override_wire_reply(":GU", "GN", 1);
    // Past the start of the first read slice, so that slice ends on its deadline holding the bytes and the next one
    // finds the line quiet (a wire delay, not a driver timer).
    rig.mount.delay_next(":GU", 50ms);
    CHECK(rig.wrapper.send_command(":GU", false, 1000) == "GN");
}

TEST_CASE("ZWO wrapper - a reply of exactly 64 KiB with no hash is refused as too long, not timed out",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    MountRig rig(2000);
    rig.mount.override_wire_reply(":GU", std::string(65536, 'N'), 1);
    std::string message;
    CHECK(error_code_of([&] { (void)rig.wrapper.send_command(":GU", true, 2000); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "ZWO mount response too long");
}

// open-astro#2165: a background (poll) exchange waits while a client exchange waits for the I/O lock, and goes as
// soon as the last waiting client has it, not at its 1 s bound.
TEST_CASE("ZWO wrapper - a background exchange goes as soon as the last waiting client has the I/O lock",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    std::unique_ptr<MountRig> rig;
    std::future<std::string> first, second, background;
    const auto background_waits = [&] {
        rig = std::make_unique<MountRig>(10000);
        rig->mount.hold_reply(":GD");
        first = std::async(std::launch::async, [&] { return rig->wrapper.send_command(":GD", true, 10000); });
        REQUIRE(rig->mount.wait_until_held(5s));
        second = alpacacore::test::async_running([&] { return rig->wrapper.send_command(":GU", false, 2000); });
        REQUIRE(second.wait_for(50ms) == std::future_status::timeout);
        background = alpacacore::test::async_running([&] {
            const ZWOMountProtocolWrapper::BackgroundIoScope scope;
            return rig->wrapper.send_command(":GR", true, 2000);
        });
        REQUIRE(background.wait_for(50ms) == std::future_status::timeout);
    };
    // The 1 s timeout must not fire.
    CHECK(alpacacore::test::returns_within(
        800ms,
        [&] {
            rig->mount.release();
            CHECK_FALSE(background.get().empty());
            CHECK_FALSE(first.get().empty());
            CHECK_FALSE(second.get().empty());
        },
        background_waits));
}

// Falsified by: zwo_mount_protocol_wrapper.cpp exchange() without its closing_ check (the waiting commands go out
// while the driver disconnects).
TEST_CASE("ZWO wrapper - a link closed while a client waits fails the waiting client and the poll, sending neither",
          "[zwo][telescope][unit][wrapper][interleaving]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    alpacacore::test::Latch deciding;
    std::atomic<int> clients{0};
    std::atomic<int> polls{0};
    MountRig rig;
    const alpacacore::test::ReleaseLatchOnExit release{deciding};
    rig.wrapper.set_io_wait_hook_for_testing([&](bool background) { ++(background ? polls : clients); });
    // Holds the I/O lock with nothing on the wire, so closing the link cannot end it first.
    auto first = std::async(std::launch::async, [&] {
        return rig.wrapper.set_time_info_if([&]() -> std::optional<TimeInfo> {
            deciding.block();
            return std::nullopt;
        });
    });
    REQUIRE(deciding.wait_entered());
    auto client = std::async(std::launch::async,
                             [&] { return error_code_of([&] { (void)rig.wrapper.send_command(":GU", false); }); });
    REQUIRE(wait_until([&] { return clients.load() == 2; }));  // the holder, then the waiting client
    rig.wrapper.cancel_pending_io();
    auto poll = std::async(std::launch::async, [&] {
        const ZWOMountProtocolWrapper::BackgroundIoScope scope;
        return error_code_of([&] { (void)rig.wrapper.send_command(":GR"); });
    });
    // The yield ends on the closing link while the client still waits; the poll then waits for the I/O lock.
    CHECK(wait_until([&] { return polls.load() == 1; }));
    deciding.release();
    CHECK_FALSE(first.get());
    CHECK(client.get() == AlpacaError::NotConnected);
    CHECK(poll.get() == AlpacaError::NotConnected);
    CHECK(rig.mount.commands().empty());
}

// open-astro#2165: while a client waits for the I/O lock, a poll waits before it even asks for the lock; it goes once
// the client has had it.
// Falsified by: zwo_mount_protocol_wrapper.cpp:757 lock_exchange() reading foreground_waiting_ as 0 (the poll asks for
// the I/O lock at once, beside the waiting client)
TEST_CASE("ZWO wrapper - a poll does not ask for the I/O lock while a client waits for it",
          "[zwo][telescope][unit][wrapper][interleaving]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    alpacacore::test::Latch deciding;
    std::atomic<int> clients{0};
    std::atomic<int> polls{0};
    MountRig rig;
    const alpacacore::test::ReleaseLatchOnExit release{deciding};
    rig.wrapper.set_io_wait_hook_for_testing([&](bool background) { ++(background ? polls : clients); });
    // Holds the I/O lock with nothing on the wire.
    auto first = std::async(std::launch::async, [&] {
        return rig.wrapper.set_time_info_if([&]() -> std::optional<TimeInfo> {
            deciding.block();
            return std::nullopt;
        });
    });
    REQUIRE(deciding.wait_entered());
    auto client = std::async(std::launch::async, [&] { return rig.wrapper.send_command(":GU", false, 2000); });
    REQUIRE(wait_until([&] { return clients.load() == 2; }));  // the holder, then the waiting client
    auto poll = std::async(std::launch::async, [&] {
        const ZWOMountProtocolWrapper::BackgroundIoScope scope;
        return rig.wrapper.send_command(":GR", true, 2000);
    });
    // Well inside the poll's 1 s yield bound: it still yields to the waiting client.
    CHECK_FALSE(wait_until([&] { return polls.load() != 0; }, 300ms));
    deciding.release();
    CHECK_FALSE(first.get());
    CHECK_FALSE(client.get().empty());
    CHECK_FALSE(poll.get().empty());
    CHECK(polls.load() == 1);
}

// Falsified by: zwo_mount_protocol_wrapper.cpp send_command_blind() without its connected_ check (AbortSlew reports
// a serial error, not NotConnected).
TEST_CASE("ZWO wrapper - a blind command on a wrapper that never connected is NotConnected",
          "[zwo][telescope][unit][wrapper][interleaving]") {
    ZWOMountProtocolWrapper wrapper;
    std::string message;
    CHECK(error_code_of([&] { wrapper.abort_motion(); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Not connected to ZWO mount");
}

// Falsified by: zwo_mount_protocol_wrapper.cpp read_reply() without `now() < end` in its return of a quiet,
// unterminated reply (half a position is taken as the whole reply).
TEST_CASE("ZWO wrapper - an unterminated reply still quiet at the read's deadline is owed, not returned",
          "[zwo][telescope][unit][wrapper][interleaving]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    // A host that begins the read more than 25 ms late sees the whole 100 ms gap after the bytes: one try in time is
    // enough.
    CHECK(alpacacore::test::one_good_try([] {
        MountRig rig(1000);
        rig.mount.override_wire_reply(":GU", "GN", 1);
        // The bytes come late inside the first 100 ms read slice; the 150 ms deadline then ends the quiet second one.
        rig.mount.delay_next(":GU", 75ms);
        return rig.wrapper.send_command(":GU", false, 150).empty();
    }));
}

// ---- The scan --------------------------------------------------------------------------------------------------

TEST_CASE("ZWO wrapper - a USB probe keeps its reply bytes, reads past the first hash and caps a runaway reply",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    const auto scan_one = [](const std::string& model_reply) {
        alpacacore::test::PtyResponder device(
            [model_reply](const std::string& chunk) {
                std::string out;
                if (chunk.find(":GVP#") != std::string::npos) out += model_reply;
                if (chunk.find(":GMA#") != std::string::npos) out += "0123456789AB#";
                return out;
            },
            "ZWO mount");
        FakeUsbSerialTree tree;
        tree.add_linked_port("ttyACM0", device.slave_path(), "03c3", "ZWO Systems", "ZWO Device");
        return enumerate_zwo_mounts(1500, tree.roots(), no_wifi());
    };
    auto found = scan_one("AM\r5#");  // a CR inside the model is kept, then shown as '?'
    REQUIRE(found.size() == 1);
    CHECK(found[0].model_name == "AM?5");
    found = scan_one("AM5#junk#");  // the whole answer is the probe's; the serial read starts clean
    REQUIRE(found.size() == 1);
    CHECK(found[0].model_name == "AM5");
    CHECK(scan_one(std::string(4096, 'A') + "#").empty());  // 4096 bytes with no '#' are not a reply
}

TEST_CASE("ZWO wrapper - an empty model reply stops the probe before it asks for a serial number",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    using alpacacore::test::FakeMountServer;
    std::atomic<int> models{0}, serials{0};
    FakeMountServer server(FakeMountServer::hash_terminated([&](const std::string& command) {
        if (command == ":GVP#") ++models;
        if (command == ":GMA#") ++serials;
        return std::string{"#"};
    }));
    REQUIRE(server.ok());
    FakeUsbSerialTree tree;
    const ZwoWifiTarget wifi{"127.0.0.1", server.port()};
    CHECK(enumerate_zwo_mounts(1500, tree.roots(), wifi).empty());
    CHECK(models.load() == 1);
    CHECK(serials.load() == 0);
}

TEST_CASE("ZWO wrapper - a USB probe puts a cooked line into raw mode before it asks",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    alpacacore::test::PtyResponder device(answer_probe, "ZWO mount");
    termios tty{};
    REQUIRE(::tcgetattr(device.keepalive_fd(), &tty) == 0);
    tty.c_lflag |= ICANON | ECHO;  // a line another program left cooked: no reply without a newline reaches a read
    REQUIRE(::tcsetattr(device.keepalive_fd(), TCSANOW, &tty) == 0);
    FakeUsbSerialTree tree;
    tree.add_linked_port("ttyACM0", device.slave_path(), "03c3", "ZWO Systems", "ZWO Device");
    const auto found = enumerate_zwo_mounts(1500, tree.roots(), no_wifi());
    REQUIRE(found.size() == 1);
    CHECK(found[0].model_name == "AM5");
}

TEST_CASE("ZWO wrapper - a probe and a connection can use socket zero and close it",
          "[zwo][telescope][unit][wrapper][mutation]") {
    // A background accept() could reserve descriptor zero before the client opens its socket.
    // Leave the silent probe in the backlog and accept it once the second connection owns zero.
    alpacacore::test::CaseWatchdog watchdog(60s);
    alpacacore::test::zwo::StdinSlot input;
    RawPeer peer;
    FakeUsbSerialTree tree;
    const ZwoWifiTarget wifi{"127.0.0.1", peer.port()};
    REQUIRE(input.release());
    REQUIRE(enumerate_zwo_mounts(200, tree.roots(), wifi).empty());
    REQUIRE(::fcntl(0, F_GETFD) == -1);
    ZWOMountProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(loopback(peer.port())));
    REQUIRE(::fcntl(0, F_GETFD) != -1);
    CHECK(RawPeer::read_until(peer.accept_one(), ":GVP#") == ":GVP#");
    wrapper.disconnect();
    CHECK(::fcntl(0, F_GETFD) == -1);
}

TEST_CASE("ZWO wrapper - a Wi-Fi probe whose serial query is never answered finds no mount",
          "[zwo][telescope][unit][wrapper][mutation]") {
    alpacacore::test::CaseWatchdog watchdog(60s);
    alpacacore::test::FakeMountServer server([](const std::string& chunk) {
        return chunk.find(":GVP#") != std::string::npos ? std::string("AM5#") : std::string{};
    });
    REQUIRE(server.ok());
    FakeUsbSerialTree tree;
    const ZwoWifiTarget wifi{"127.0.0.1", server.port()};
    CHECK(enumerate_zwo_mounts(200, tree.roots(), wifi).empty());
}

// Falsified by: zwo_mount_protocol_wrapper.cpp exchange() without its connected_ and closing_ check (the closed wrapper
// fails with DriverException, and the cancelled one sends the query).
TEST_CASE("ZWO mount wrapper - a query on a closed or cancelled link is NotConnected and sends nothing",
          "[zwo][mount][unit][interleaving]") {
    MountRig rig;
    REQUIRE_NOTHROW((void)rig.wrapper.get_status());
    const int sent = rig.mount.count(":GU");
    SECTION("closed") { rig.wrapper.disconnect(); }
    SECTION("cancelled, with the link still open") { rig.wrapper.cancel_pending_io(); }
    CHECK(error_code_of([&] { (void)rig.wrapper.get_status(); }) == AlpacaError::NotConnected);
    CHECK(rig.mount.count(":GU") == sent);
}
