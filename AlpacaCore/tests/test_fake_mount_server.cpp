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

// FakeMountServer (fake_mount_server.h) and the command logs of the fakes behind it (#4024). A raw client talks to each
// fake over its socket, so these cases pin the fakes, not a driver. The mount fakes answer some commands with nothing,
// so a driver goes on before the fake has read them: a log read must wait for them.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_mount_motion_model.h"
#include "fake_mount_server.h"
#include "fake_onstep_mount.h"
#include "fake_onstep_scripted.h"
#include "fake_task_clock.h"
#include "fake_zwo_mount.h"
#include "mount_sequence.h"

#ifdef ALPACACORE_ENABLE_ONSTEP
#include "onstep_controller_model.h"
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#include "fake_ioptron_mount.h"
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
#include "fake_rainbowastro_mount.h"
#endif

namespace {

using alpacacore::test::FakeMountMotionModel;
using alpacacore::test::FakeMountServer;
using alpacacore::test::FakeOnStepMount;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZwoMount;
using alpacacore::test::FaultyWire;
using alpacacore::test::Latch;
using alpacacore::test::ScriptedOnStep;
using namespace std::chrono_literals;

constexpr int kPastTheWait = 2200;  // ms: a hold longer than wait_received() waits

class Client {
public:
    explicit Client(int port) : fd_(::socket(AF_INET, SOCK_STREAM, 0)) {
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(static_cast<std::uint16_t>(port));
        REQUIRE(::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
        const timeval timeout{5, 0};
        ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    }
    ~Client() { ::close(fd_); }
    Client(const Client&) = delete;
    Client& operator=(const Client&) = delete;

    // Returns once the server's socket has the bytes: a busy kernel can deliver them after send() returns.
    void send(const std::string& bytes) const {
        REQUIRE(::send(fd_, bytes.data(), bytes.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(bytes.size()));
        REQUIRE(alpacacore::test::wait_until([this] {
            int unacknowledged = -1;
            return ::ioctl(fd_, TIOCOUTQ, &unacknowledged) == 0 && unacknowledged == 0;
        }));
    }
    // Sends `command` and returns its reply up to the '#'.
    std::string ask(const std::string& command) const {
        send(command);
        std::string reply;
        char ch = 0;
        while ((reply.empty() || reply.back() != '#') && ::recv(fd_, &ch, 1, 0) == 1) reply += ch;
        return reply;
    }

private:
    int fd_;
};

std::set<pid_t> thread_ids() {
    std::set<pid_t> ids;
    for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task")) {
        ids.insert(static_cast<pid_t>(std::stol(entry.path().filename().string())));
    }
    return ids;
}

// SIGUSR1 does nothing, and a blocked accept() goes on after it (SA_RESTART). poll() is never restarted.
class IgnoredUserSignal {
public:
    IgnoredUserSignal() {
        struct sigaction action {};
        action.sa_handler = [](int) {};
        action.sa_flags = SA_RESTART;
        REQUIRE(::sigaction(SIGUSR1, &action, &previous_) == 0);
    }
    ~IgnoredUserSignal() { ::sigaction(SIGUSR1, &previous_, nullptr); }
    IgnoredUserSignal(const IgnoredUserSignal&) = delete;
    IgnoredUserSignal& operator=(const IgnoredUserSignal&) = delete;

private:
    struct sigaction previous_ {};
};

// Runs `release` 50 ms from now, on its own thread, and joins it.
class ReleaseSoon {
public:
    explicit ReleaseSoon(std::function<void()> release)
        : thread_([release = std::move(release)] {
              std::this_thread::sleep_for(50ms);
              release();
          }) {}
    ~ReleaseSoon() { thread_.join(); }
    ReleaseSoon(const ReleaseSoon&) = delete;
    ReleaseSoon& operator=(const ReleaseSoon&) = delete;

private:
    std::thread thread_;
};

// Serves `respond` with the server thread stopped in front of it for one blind command: the client has sent the command
// and goes on, and the fake has not seen it yet. Returns what `read` gives at that time; the thread goes on 50 ms
// later.
template <typename Read>
auto read_while_a_command_is_late(FakeMountServer::Responder respond, const std::string& command, Read read) {
    Latch late;
    std::atomic<bool> armed{false};
    FakeMountServer server([&, respond = std::move(respond)](const std::string& chunk) {
        if (armed.load()) late.block();
        return respond(chunk);
    });
    REQUIRE(server.ok());
    const Client client(server.port());
    REQUIRE(client.ask(":GVP#") == "On-Step#");  // the connect: the fake has answered on this link
    armed = true;
    client.send(command);
    REQUIRE(late.wait_entered());
    const ReleaseSoon release([&] { late.release(); });
    return read();
}

std::shared_ptr<ScriptedOnStep> scripted_onstep() {
    return std::make_shared<ScriptedOnStep>(alpacacore::test::OnStepScenario{.product = "On-Step",
                                                                             .version = "10.23a",
                                                                             .coordinate_mode = "1",
                                                                             .status = "NpEW180#",
                                                                             .local_time = "10:20:30",
                                                                             .local_date = "10/28/26",
                                                                             .utc_offset = "+00:00"});
}

}  // namespace

TEST_CASE("FakeMountServer - a signal with no client waiting neither blocks nor ends the server",
          "[fake][mount-server][unit]") {
    const IgnoredUserSignal ignored;
    const auto before = thread_ids();
    FakeMountServer server;
    REQUIRE(server.ok());
    pid_t accept_thread = 0;
    for (const pid_t id : thread_ids()) {
        if (before.count(id) == 0) accept_thread = id;
    }
    REQUIRE(accept_thread != 0);
    for (int i = 0; i < 50; ++i) {  // each one ends a poll() of the accept thread
        REQUIRE(::syscall(SYS_tgkill, ::getpid(), accept_thread, SIGUSR1) == 0);
        std::this_thread::sleep_for(1ms);
    }

    auto received = std::async(std::launch::async, [&] { return server.wait_received(); });
    const bool returned = received.wait_for(5s) == std::future_status::ready;
    const Client client(server.port());  // also ends an accept() that holds the server's mutex
    CHECK(returned);
    CHECK(received.get());
    CHECK(client.ask(":GVP#") == "0#");
}

TEST_CASE("FakeMountServer - a hang-up armed while a blind command is on its way hits the next command",
          "[fake][mount-server][unit]") {
    Latch busy;
    std::mutex mutex;
    std::vector<std::string> seen;
    FakeMountServer server([&](const std::string& chunk) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            seen.push_back(chunk);
        }
        if (chunk == ":GVP#") busy.block();
        return std::string();
    });
    REQUIRE(server.ok());
    const Client client(server.port());
    client.send(":GVP#");
    REQUIRE(busy.wait_entered());
    client.send(":Me#");  // the server is still at the first command
    const ReleaseSoon release([&] { busy.release(); });
    server.hang_up_on(":Qe#");
    client.send(":Qe#");
    REQUIRE(server.wait_received());
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(seen == std::vector<std::string>{":GVP#", ":Me#"});
}

// #4129: most callers drop the result, so the line is the only sign that the state they read can be incomplete.
TEST_CASE("FakeMountServer - a wait that times out writes one line", "[fake][mount-server][unit]") {
    std::ostringstream lines;
    struct CerrTo {
        explicit CerrTo(std::ostream& to) : saved(std::cerr.rdbuf(to.rdbuf())) {}
        ~CerrTo() { std::cerr.rdbuf(saved); }
        std::streambuf* saved;
    } const redirected(lines);
    Latch busy;
    FakeMountServer server([&](const std::string&) {
        busy.block();
        return std::string();
    });
    REQUIRE(server.ok());
    const Client client(server.port());
    client.send(":GVP#");
    REQUIRE(busy.wait_entered());
    client.send(":Me#");  // the server is still at the first command
    const bool in_own_bound = server.wait_received(100ms);
    const std::string after_own_bound = lines.str();
    const bool in_time = server.wait_received();
    const std::string after_timeout = lines.str();
    busy.release();
    const bool at_last = server.wait_received();
    CHECK_FALSE(in_own_bound);
    CHECK(after_own_bound.empty());
    CHECK_FALSE(in_time);
    CHECK(after_timeout == "FakeMountServer (port " + std::to_string(server.port()) +
                               "): wait_received() timed out after 2000 ms. Not taken by the responder: 1 chunk(s) "
                               "read, 4 byte(s) unread. The state read next can be incomplete.\n");
    CHECK(at_last);
    CHECK(lines.str() == after_timeout);
}

TEST_CASE("FakeOnStepMount - the log and the motion wait for a command that is still on its way",
          "[onstep][fake][mount-server][unit]") {
    FakeOnStepMount mount;
    SECTION("count()") {
        CHECK(read_while_a_command_is_late(mount.responder(), ":Qe#", [&] { return mount.count(":Qe"); }) == 1);
    }
    SECTION("commands()") {
        CHECK(read_while_a_command_is_late(mount.responder(), ":Qe#", [&] { return mount.commands(); }) ==
              std::vector<std::string>{":GVP#", ":Qe#"});
    }
    SECTION("state()") {
        CHECK(read_while_a_command_is_late(mount.responder(), ":Me#", [&] { return mount.state().axis_moving[0]; }));
    }
    SECTION("motion()") {
        CHECK(read_while_a_command_is_late(mount.responder(), ":Me#", [&] { return mount.motion().pulse_active(); }));
    }
    CHECK(mount.count(":GVP") == 1);  // the server is gone: nothing to wait for
}

TEST_CASE("FakeMountServer under ScriptedOnStep - the log waits for a command that is still on its way",
          "[onstep][fake][mount-server][unit]") {
    const auto mount = scripted_onstep();
    const auto respond = alpacacore::test::onstep_responder(mount);
    SECTION("count()") {
        CHECK(read_while_a_command_is_late(respond, ":Qe#", [&] { return mount->count(":Qe"); }) == 1);
    }
    SECTION("commands()") {
        CHECK(read_while_a_command_is_late(respond, ":Qe#", [&] { return mount->commands(); }) ==
              std::vector<std::string>{":GVP#", ":Qe#"});
    }
    SECTION("clear_log() clears it too") {
        CHECK(read_while_a_command_is_late(respond, ":Qe#", [&] {
            mount->clear_log();
            return true;
        }));
        CHECK(mount->commands().empty());
    }
}

TEST_CASE("FakeMountServer under ScriptedOnStep - the log does not wait for a reply the mount holds",
          "[onstep][fake][mount-server][unit]") {
    const auto mount = scripted_onstep();
    FakeMountServer server(alpacacore::test::onstep_responder(mount));
    REQUIRE(server.ok());
    const Client client(server.port());
    Latch hook;
    SECTION("a held status") {
        mount->block_status = true;
        client.send(":GU#");
        CHECK(server.wait_received());
        mount->block_status = false;
    }
    SECTION("a slow reply") {
        mount->latency_ms = kPastTheWait;
        client.send(":GVP#");
        CHECK(server.wait_received());
    }
    SECTION("a hook, and the command behind it in the same chunk") {
        mount->set_on_command([&](const std::string& command) {
            if (command == ":GVP#") hook.block();
        });
        client.send(":GVP#:Qe#");
        REQUIRE(hook.wait_entered());
        CHECK_FALSE(server.wait_received(100ms));  // :Qe# is read and not in the log
        hook.release();
        CHECK(mount->count(":Qe") == 1);
        CHECK(mount->count(":GVP") == 1);
    }
}

TEST_CASE("FakeMountServer under FaultyWire - the taken commands hold the one that is still on its way",
          "[fake][mount-server][unit]") {
    Latch busy;
    FaultyWire wire([&](const std::string& command) {
        if (command == ":GVP#") busy.block();
        return std::string("0#");
    });
    const Client client(wire.server().port());
    client.send(":GVP#");
    REQUIRE(busy.wait_entered());
    client.send(":Q#");  // the mount is still at the first command
    {
        const ReleaseSoon release([&] { busy.release(); });
        CHECK(wire.take_commands() == std::vector<std::string>{":GVP#", ":Q#"});
    }
    // The rule a command is sent under also applies to it when it comes late.
    const std::string rule = GENERATE(as<std::string>{}, "swallow", "pass_only");
    CAPTURE(rule);
    Latch late;
    std::atomic<bool> mount_saw_stop{false};
    FaultyWire faulty([&](const std::string& command) {
        if (command == ":GVP#") late.block();
        if (command == ":Q#") mount_saw_stop = true;
        return std::string();
    });
    const Client sender(faulty.server().port());
    if (rule == "swallow") {
        faulty.swallow({":Q"}, {});
    } else {
        faulty.pass_only({":GVP"});
    }
    sender.send(":GVP#");
    REQUIRE(late.wait_entered());
    sender.send(":Q#");
    {
        const ReleaseSoon release([&] { late.release(); });
        if (rule == "swallow") {
            faulty.swallow({}, {});
        } else {
            faulty.pass_only({});
        }
    }
    CHECK(faulty.take_commands() == std::vector<std::string>{":GVP#", ":Q#"});
    CHECK_FALSE(mount_saw_stop.load());
    // A late reply is not waited for.
    wire.arm(FaultyWire::Fault::Late, ":GVN#", std::chrono::milliseconds(kPastTheWait));
    client.send(":GVN#");
    CHECK(wire.server().wait_received());
}

TEST_CASE("FakeMountServer under WireSequence - the motion state holds a command that is still on its way",
          "[fake][mount-server][unit]") {
    struct Sequence : alpacacore::test::WireSequence {
        using WireSequence::state;
        using WireSequence::WireSequence;
    };
    Latch busy;
    int port = 0;
    Sequence sequence([&](FakeTaskClock&) {
        auto model = std::make_shared<FakeMountMotionModel>(FakeMountMotionModel::Config{});
        return alpacacore::test::WireMount{.fake = model,
                                           .model = model.get(),
                                           .respond =
                                               [&busy, model](const std::string& command) {
                                                   if (command == ":GVP#") busy.block();
                                                   if (command == ":Td#") model->set_tracking(false);
                                                   return std::string();
                                               },
                                           .make_driver =
                                               [&port](int server_port, FakeTaskClock&) {
                                                   port = server_port;
                                                   return std::unique_ptr<alpacacore::TelescopeDriver>();
                                               },
                                           .poll_reads = {},
                                           .stops = {},
                                           .stop_reply = {},
                                           .go_to = {},
                                           .reply_timeout = 0ms};
    });
    REQUIRE(sequence.state().tracking);
    const Client client(port);
    client.send(":GVP#");
    REQUIRE(busy.wait_entered());
    client.send(":Td#");  // the mount is still at the first command
    const ReleaseSoon release([&] { busy.release(); });
    CHECK_FALSE(sequence.state().tracking);
}

TEST_CASE("FakeZwoMount - the log waits for a blind command, not for a held reply", "[zwo][fake][mount-server][unit]") {
    FakeTaskClock clock;
    FakeZwoMount mount(clock);
    const Client client(mount.port());
    SECTION("a blind command") {
        const bool counts = GENERATE(true, false);
        const Client blind(mount.port());
        mount.hold_reply(":GU");
        client.send(":GU#");
        REQUIRE(mount.wait_until_held(5s));  // the mount takes no other command until the release
        blind.send(":Q#");
        const ReleaseSoon release([&] { mount.release(); });
        if (counts) {
            CHECK(mount.count(":Q") == 1);
        } else {
            CHECK(mount.commands() == std::vector<std::string>{":GU", ":Q"});
        }
    }
    SECTION("a held reply") {
        mount.hold_reply(":GU");
        client.send(":GU#");
        CHECK(mount.wait_received());
        mount.release();
    }
    SECTION("a delay before every reply") {
        mount.set_reply_delay(std::chrono::milliseconds(kPastTheWait));
        client.send(":GU#");
        CHECK(mount.wait_received());
    }
    SECTION("a delay before the next reply") {
        mount.delay_next(":GU", std::chrono::milliseconds(kPastTheWait));
        client.send(":GU#");
        CHECK(mount.wait_received());
    }
}

TEST_CASE("FakeZwoMount - a state read waits for a blind command that is still on its way",
          "[zwo][fake][mount-server][unit]") {
    struct Read {
        const char* command;
        std::function<bool(FakeZwoMount&)> shows;
        bool modelled = false;
    };
    const Read read =
        GENERATE(Read{":Me#", [](FakeZwoMount& m) { return m.jogging(); }},
                 Read{":Me#", [](FakeZwoMount& m) { return m.jogging_axes() == 1; }},
                 Read{":Me#", [](FakeZwoMount& m) { return m.slewing(); }},
                 Read{":hP#", [](FakeZwoMount& m) { return m.park_state() == 1; }},
                 Read{":TL#", [](FakeZwoMount& m) { return m.tracking_rate() == 1; }},
                 Read{":Rv0720.00#", [](FakeZwoMount& m) { return m.move_rate() == 720.0; }},
                 Read{":Rg0.30#", [](FakeZwoMount& m) { return m.guide_rate() == "0.30"; }},
                 Read{":Rv0720.00#:Me#", [](FakeZwoMount& m) { return m.motion()->state().axis_moving[0]; }, true});
    FakeTaskClock clock;
    const auto mount = read.modelled ? std::make_unique<FakeZwoMount>(clock, FakeZwoMount::conformu_motion_config())
                                     : std::make_unique<FakeZwoMount>(clock);
    CAPTURE(read.command, read.modelled);
    const Client client(mount->port());
    const Client blind(mount->port());
    mount->hold_reply(":GU");
    client.send(":GU#");
    REQUIRE(mount->wait_until_held(5s));  // the mount takes no other command until the release
    blind.send(read.command);
    const ReleaseSoon release([&] { mount->release(); });
    CHECK(read.shows(*mount));
}

#ifdef ALPACACORE_ENABLE_ONSTEP
TEST_CASE("FakeMountServer under OnStepXController - the log waits for a command that is still on its way",
          "[onstep][fake][mount-server][unit]") {
    alpacacore::test::onstep_controller::OnStepXController controller;
    const auto respond = controller.responder();
    SECTION("count()") {
        CHECK(read_while_a_command_is_late(respond, ":F1Q#", [&] { return controller.count(":F1Q"); }) == 1);
    }
    SECTION("commands(), two of them in one chunk") {
        CHECK(read_while_a_command_is_late(respond, ":F1Q#:rQ#", [&] { return controller.commands(); }) ==
              std::vector<std::string>{":GVP#", ":F1Q#", ":rQ#"});
    }
    SECTION("a slow focuser reply is not waited for") {
        FakeMountServer server(respond);
        const Client client(server.port());
        controller.focuser_latency_ms = kPastTheWait;
        client.send(":F1T#");
        CHECK(server.wait_received());
    }
}
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
TEST_CASE("FakeIoptronMount - the motion state and set_position() wait for a command that is still on its way",
          "[ioptron][fake][mount-server][unit]") {
    alpacacore::test::FakeIoptronMount mount("0025", 0.0);
    mount.ignore_stops(0);  // the fake models motion
    const Client client(mount.port());
    SECTION("moving()") {
        for (int i = 1; i <= 200; ++i) {  // read right after each send, as the Rainbow Astro cases below
            const bool on = i % 2 == 1;
            client.send(on ? ":mw#" : ":Q#");
            CAPTURE(i);
            REQUIRE(mount.moving() == on);
        }
    }
    SECTION("the position") {
        mount.set_pulse_acks(false);  // send() can return on a reply, and by then the fake has the command
        for (int i = 1; i <= 200; ++i) {
            mount.set_position(10.0, 20.0);
            client.send(":ZS01000#");
            CAPTURE(i);
            REQUIRE(mount.ra_hours() == 0.0);  // the fake's GOTO target
            client.send(":ZS01000#");
            mount.set_position(11.0, 20.0);
            REQUIRE(mount.ra_hours() == Catch::Approx(11.0).epsilon(0).margin(1e-6));
        }
    }
}
#endif

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
TEST_CASE("FakeRainbowAstroMount - the log waits for a blind command", "[rainbowastro][fake][mount-server][unit]") {
    FakeTaskClock clock;
    alpacacore::test::FakeRainbowAstroMount mount(clock);
    const Client client(mount.port());
    // Nothing outside the fake can hold its server thread before the log, so read right after each send: without the
    // wait, one of the first few reads comes too early.
    const bool counts = GENERATE(true, false);
    for (int i = 1; i <= 200; ++i) {
        client.send(":Q#");
        CAPTURE(i);
        REQUIRE((counts ? mount.count(":Q") : static_cast<int>(mount.commands().size())) == i);
    }
}

TEST_CASE("FakeRainbowAstroMount - a state read waits for a blind command",
          "[rainbowastro][fake][mount-server][unit]") {
    FakeTaskClock clock;
    alpacacore::test::FakeRainbowAstroMount mount(clock);
    const Client client(mount.port());
    const bool jogs = GENERATE(true, false);
    for (int i = 1; i <= 200; ++i) {  // read right after each send, as the case above
        const bool on = i % 2 == 1;
        client.send(jogs ? (on ? ":Me#" : ":Qe#") : (on ? ":RG#" : ":RC#"));
        CAPTURE(i);
        if (jogs) {
            REQUIRE(mount.motion().state().axis_moving[0] == on);
        } else {
            REQUIRE(mount.selected_rate_slot() == (on ? 0 : 1));
        }
    }
}
#endif
