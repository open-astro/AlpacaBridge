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

// Reply synchronization of the ZWO mount wrapper (issue #1527): a reply that
// arrives after its command timed out, and after the next command flushed its
// input, must not be read as that next command's reply. The fake mount is
// in-order like the real one: it handles one command at a time, so a slow
// command's late reply is written before the next command is looked at. Each
// case runs over a pty (serial) and over loopback TCP.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "pty_responder.h"

namespace {

using alpacacore::vendor::zwo::ConnectionInfo;
using alpacacore::vendor::zwo::ConnectionType;
using alpacacore::vendor::zwo::ZWOMountProtocolWrapper;
using Clock = std::chrono::steady_clock;
using Responder = std::function<std::string(const std::string&)>;

constexpr int kQueryTimeoutMs = 250;
constexpr auto kLateBy = std::chrono::milliseconds(700);

// A mount that answers :GD and :GR late (kLateBy after it sees the command),
// and everything else at once. mute_late=true never answers them at all.
Responder slow_position_mount(bool mute_late = false) {
    return [mute_late](const std::string& chunk) {
        std::string out;
        std::size_t pos = 0;
        while (pos < chunk.size()) {
            const std::size_t end = chunk.find('#', pos);
            if (end == std::string::npos) break;
            const std::string cmd = chunk.substr(pos, end - pos);
            pos = end + 1;
            if (cmd == ":GD" || cmd == ":GR") {
                if (mute_late) continue;
                std::this_thread::sleep_for(kLateBy);
                out += cmd == ":GD" ? "+45*30:15#" : "02:30:15#";
            } else if (cmd == ":GU") {
                out += "GN#";
            } else if (cmd == ":GAT") {
                out += "1#";
            } else if (cmd.rfind(":Sr", 0) == 0) {
                out += "1";
            }  // blind commands (:Mg.., :Q) get no reply
        }
        return out;
    };
}

using Push = std::function<void(const std::string&)>;

// Runs `body` against a connected wrapper whose mount is `responder`, once over a pty and once over TCP.
void on_both_transports(const Responder& responder,
                        const std::function<void(ZWOMountProtocolWrapper&, const Push&)>& body) {
    SECTION("serial") {
        alpacacore::test::PtyResponder device(responder, "ZWO mount");
        ZWOMountProtocolWrapper wrapper;
        ConnectionInfo info;
        info.type = ConnectionType::Serial;
        info.port_path = device.slave_path();
        REQUIRE(wrapper.connect(info));
        body(wrapper, [&device](const std::string& bytes) { device.push(bytes); });
        wrapper.disconnect();
    }
    SECTION("tcp") {
        alpacacore::test::FakeMountServer server(responder);
        REQUIRE(server.ok());
        ZWOMountProtocolWrapper wrapper;
        ConnectionInfo info;
        info.type = ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = server.port();
        REQUIRE(wrapper.connect(info));
        body(wrapper, [&server](const std::string& bytes) { server.push(bytes); });
        wrapper.disconnect();
    }
}

void on_both_transports(const Responder& responder, const std::function<void(ZWOMountProtocolWrapper&)>& body) {
    on_both_transports(responder, std::function<void(ZWOMountProtocolWrapper&, const Push&)>(
                                      [&body](ZWOMountProtocolWrapper& wrapper, const Push&) { body(wrapper); }));
}

long ms_since(Clock::time_point t) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t).count();
}

}  // namespace

TEST_CASE("ZWO mount reply sync - unplug while waiting for an owed serial reply marks the transport lost",
          "[zwo][reply-sync]") {
    alpacacore::test::PtyResponder device([](const std::string&) { return std::string{}; }, "ZWO mount");
    ZWOMountProtocolWrapper wrapper;
    ConnectionInfo info;
    info.type = ConnectionType::Serial;
    info.port_path = device.slave_path();
    REQUIRE(wrapper.connect(info));
    REQUIRE_THROWS_AS(wrapper.send_command(":GD", true, 50), alpacacore::AlpacaException);
    REQUIRE_FALSE(wrapper.link_lost());
    device.unplug();
    try {
        (void)wrapper.send_command(":GU", false, 250);
        FAIL("The lost mount accepted another status query");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == static_cast<int>(alpacacore::AlpacaError::NotConnected));
        CHECK(std::string(e.what()) == "ZWO mount transport lost");
    }
    CHECK(wrapper.link_lost());
}

TEST_CASE("ZWO mount reply sync - a late Dec reply is not read as the next status", "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(), [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        CHECK(wrapper.send_command(":GU", false) == "GN");
    });
}

TEST_CASE("ZWO mount reply sync - a late RA reply starting with 0 does not read as tracking off",
          "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(), [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GR", true, kQueryTimeoutMs));
        CHECK(wrapper.get_tracking_enabled());
    });
}

TEST_CASE("ZWO mount reply sync - a late reply after a blind guide pulse is not read by the next query",
          "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(), [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        wrapper.pulse_guide(2, 100);
        CHECK(wrapper.send_command(":GU", false) == "GN");
    });
}

TEST_CASE("ZWO mount reply sync - a reply that never comes delays the next query by the fence bound only",
          "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(true), [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        const auto start = Clock::now();
        CHECK(wrapper.send_command(":GU", false) == "GN");
        CHECK(ms_since(start) < 800);
        // The fence is spent: the query after it waits for nothing.
        const auto second = Clock::now();
        CHECK(wrapper.send_command(":GU", false) == "GN");
        CHECK(ms_since(second) < 150);
    });
}

TEST_CASE("ZWO mount reply sync - a query with nothing owed is not delayed", "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(), [](ZWOMountProtocolWrapper& wrapper) {
        const auto start = Clock::now();
        CHECK(wrapper.send_command(":GU", false) == "GN");
        CHECK(ms_since(start) < 150);
    });
}

TEST_CASE("ZWO mount reply sync - the abort is not held by the fence", "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(true), [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        const auto start = Clock::now();
        wrapper.abort_motion();
        CHECK(ms_since(start) < 350);
    });
}

TEST_CASE("ZWO mount reply sync - an ordinary write after a timed-out query reads its own ack",
          "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(), [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        CHECK_NOTHROW(wrapper.set_target_ra(2.5));
    });
}

TEST_CASE("ZWO mount reply sync - a disconnect during the fence ends it and writes nothing",
          "[zwo][reply-sync][issue1527]") {
    std::atomic<bool> saw_slew{false};
    const Responder inner = slow_position_mount(true);
    const Responder responder = [&saw_slew, inner](const std::string& chunk) {
        if (chunk.find(":MS#") != std::string::npos) saw_slew = true;
        return inner(chunk);
    };
    on_both_transports(responder, [&saw_slew](ZWOMountProtocolWrapper& wrapper) {
        saw_slew = false;
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        std::atomic<bool> not_connected{false};
        std::atomic<long> returned_after_cancel_ms{-1};
        std::atomic<Clock::rep> cancel_at{0};
        std::thread sender([&] {
            try {
                (void)wrapper.send_command(":MS", true, 2000);
            } catch (const alpacacore::AlpacaException& e) {
                not_connected = e.error_code() == alpacacore::AlpacaError::NotConnected;
            }
            returned_after_cancel_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                           Clock::now().time_since_epoch() - Clock::duration(cancel_at.load()))
                                           .count();
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        cancel_at = Clock::now().time_since_epoch().count();
        wrapper.cancel_pending_io();
        sender.join();
        CHECK(not_connected);
        CHECK(returned_after_cancel_ms.load() < 150);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        CHECK_FALSE(saw_slew);
    });
}

TEST_CASE("ZWO mount reply sync - a silent mount does not slow queued guide pulses", "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(true), [](ZWOMountProtocolWrapper& wrapper) {
        // The pulse worker's shape: a blind pulse, then a best-effort 250 ms position read that times out.
        const auto start = Clock::now();
        for (int i = 0; i < 5; ++i) {
            wrapper.pulse_guide(2, 50);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            CHECK_THROWS(wrapper.get_current_equatorial(kQueryTimeoutMs));
        }
        // Without the fence this loop takes 2.3 s (pty) and 3.4 s (tcp); the fence adds only a
        // margin because it spends the read's own timeout (a fence on the full bound took 4.1 s on the pty).
        CHECK(ms_since(start) < 3800);
    });
}

TEST_CASE("ZWO mount reply sync - a line that keeps sending after the reply ends the fence at its cap",
          "[zwo][reply-sync][issue1527]") {
    on_both_transports(slow_position_mount(true), [](ZWOMountProtocolWrapper& wrapper, const Push& push) {
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        // The reply ends with '#', then a byte every 10 ms (under the 30 ms quiet window) for 2 s.
        std::atomic<bool> stop{false};
        std::thread talker([&] {
            push("+45*30:15#");
            for (int i = 0; i < 200 && !stop; ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                push("x");
            }
        });
        const auto start = Clock::now();
        // The cap is this exchange's own timeout (300 ms); without the cap after '#' the fence holds until 2 s.
        try {
            (void)wrapper.send_command(":GU", false, 300);
        } catch (const std::exception&) {
            // The noise may leave this exchange without a clean reply; only the time it took is asserted.
        }
        const long took = ms_since(start);
        stop = true;
        talker.join();
        CHECK(took < 900);
    });
}

TEST_CASE("ZWO mount reply sync - a blind pulse that eats the owed reply leaves nothing owed",
          "[zwo][reply-sync][issue1527]") {
    // :GD answers 20 ms after its 250 ms timeout; every other command answers at once.
    const Responder mount = [](const std::string& chunk) {
        std::string out;
        std::size_t pos = 0;
        while (pos < chunk.size()) {
            const std::size_t end = chunk.find('#', pos);
            if (end == std::string::npos) break;
            const std::string cmd = chunk.substr(pos, end - pos);
            pos = end + 1;
            if (cmd == ":GD") {
                std::this_thread::sleep_for(std::chrono::milliseconds(kQueryTimeoutMs + 20));
                out += "+45*30:15#";
            } else if (cmd == ":GR") {
                out += "02:30:15#";
            }
        }
        return out;
    };
    on_both_transports(mount, [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        // The reply is already queued when the pulse flushes, so the flush peek eats it; the next query must
        // not wait for it.
        wrapper.pulse_guide(2, 10);
        const auto start = Clock::now();
        std::string ra;
        CHECK_NOTHROW(ra = wrapper.send_command(":GR", true, kQueryTimeoutMs));
        CHECK(ra == "02:30:15");
        CHECK(ms_since(start) < 150);
    });
}

TEST_CASE("ZWO mount reply sync - a reply that arrives during the blind drain leaves nothing owed",
          "[zwo][reply-sync][issue1527]") {
    // :GU never answers on its own; the owed reply is emitted only once the pulse command (:Mg..) is seen,
    // so it arrives after the pulse's flush, inside its 40 ms drain. It is short (3 bytes) so the drain
    // reads all of it within its window.
    const Responder mount = [](const std::string& chunk) {
        std::string out;
        std::size_t pos = 0;
        while (pos < chunk.size()) {
            const std::size_t end = chunk.find('#', pos);
            if (end == std::string::npos) break;
            const std::string cmd = chunk.substr(pos, end - pos);
            pos = end + 1;
            if (cmd.rfind(":Mg", 0) == 0) {
                out += "GN#";
            } else if (cmd == ":GR") {
                out += "02:30:15#";
            }
        }
        return out;
    };
    on_both_transports(mount, [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GU", true, kQueryTimeoutMs));
        wrapper.pulse_guide(2, 10);
        const auto start = Clock::now();
        std::string ra;
        CHECK_NOTHROW(ra = wrapper.send_command(":GR", true, kQueryTimeoutMs));
        CHECK(ra == "02:30:15");
        CHECK(ms_since(start) < 150);
    });
}

namespace {

// :GU never answers on its own (its reply is pushed by the case), :GR answers after `ra_delay`, and blind
// commands (:Q) get no reply.
Responder silent_status_mount(std::chrono::milliseconds ra_delay) {
    return [ra_delay](const std::string& chunk) {
        std::string out;
        std::size_t pos = 0;
        while (pos < chunk.size()) {
            const std::size_t end = chunk.find('#', pos);
            if (end == std::string::npos) break;
            const std::string cmd = chunk.substr(pos, end - pos);
            pos = end + 1;
            if (cmd == ":GR") {
                std::this_thread::sleep_for(ra_delay);  // real-time mount latency
                out += "02:30:15#";
            }
        }
        return out;
    };
}

}  // namespace

TEST_CASE("ZWO mount reply sync - a blind command on a silent line returns at the end of its 40 ms drain",
          "[zwo][reply-sync][issue3676]") {
    on_both_transports(slow_position_mount(), [](ZWOMountProtocolWrapper& wrapper) {
        // No late-byte grace after the drain: before #3676 this took 140 ms over serial and 240 ms over TCP.
        const auto start = Clock::now();
        CHECK_NOTHROW(wrapper.send_command_blind(":Q"));
        CHECK(ms_since(start) < 100);  // 40 ms drain plus room for a loaded runner; before the fix 140 or 240 ms
    });
}

TEST_CASE("ZWO mount reply sync - an owed reply whose '#' comes 20 ms into the blind drain leaves nothing owed",
          "[zwo][reply-sync][issue3676]") {
    on_both_transports(silent_status_mount(std::chrono::milliseconds(0)),
                       [](ZWOMountProtocolWrapper& wrapper, const Push& push) {
                           CHECK_THROWS(wrapper.send_command(":GU", true, kQueryTimeoutMs));
                           std::thread late([&] {
                               std::this_thread::sleep_for(std::chrono::milliseconds(20));
                               push("GN#");
                           });
                           CHECK_NOTHROW(wrapper.send_command_blind(":Q"));
                           late.join();
                           // The drain read the '#': the next query has no owed reply to wait for.
                           const auto start = Clock::now();
                           std::string ra;
                           CHECK_NOTHROW(ra = wrapper.send_command(":GR", true, kQueryTimeoutMs));
                           CHECK(ra == "02:30:15");
                           CHECK(ms_since(start) < 150);
                       });
}

TEST_CASE("ZWO mount reply sync - an owed reply that comes after the blind drain is settled by the next query",
          "[zwo][reply-sync][issue3676]") {
    // :GR answers 100 ms after it is sent, so an owed "GN#" landing 70 ms after the blind command, past its drain,
    // would be read as the RA reply if nothing were still owed.
    on_both_transports(silent_status_mount(std::chrono::milliseconds(100)),
                       [](ZWOMountProtocolWrapper& wrapper, const Push& push) {
                           CHECK_THROWS(wrapper.send_command(":GU", true, kQueryTimeoutMs));
                           const auto start = Clock::now();
                           std::thread late([&] {
                               std::this_thread::sleep_for(std::chrono::milliseconds(70));
                               push("GN#");
                           });
                           CHECK_NOTHROW(wrapper.send_command_blind(":Q"));
                           CHECK(ms_since(start) < 70);
                           std::string ra;
                           CHECK_NOTHROW(ra = wrapper.send_command(":GR", true, kQueryTimeoutMs));
                           late.join();
                           CHECK(ra == "02:30:15");
                       });
}

TEST_CASE("ZWO mount reply sync - a query the fence left no time for returns no reply, not its first byte",
          "[zwo][reply-sync][issue2103]") {
    on_both_transports(slow_position_mount(true), [](ZWOMountProtocolWrapper& wrapper) {
        CHECK_THROWS(wrapper.send_command(":GD", true, kQueryTimeoutMs));
        // The owed :GD reply never comes, so the fence spends this exchange's whole 250 ms. The status answer
        // "GN#" is then already on the line, and only its first byte would fit in the late slice.
        const auto start = Clock::now();
        CHECK(wrapper.send_command(":GU", false, kQueryTimeoutMs).empty());
        CHECK(ms_since(start) >= 240);
        // The cut status is owed and fenced: the next query reads its own whole reply.
        CHECK(wrapper.send_command(":GU", false) == "GN");
    });
}

TEST_CASE("ZWO mount reply sync - a query reply cut by its own deadline is not returned",
          "[zwo][reply-sync][issue2103]") {
    // The first :GU gets no reply from the responder; the test pushes it in two parts that straddle the
    // 250 ms deadline. Later :GU queries answer at once.
    auto first_seen = std::make_shared<std::atomic<bool>>(false);
    const Responder mount = [first_seen](const std::string& chunk) {
        std::string out;
        std::size_t pos = 0;
        while (pos < chunk.size()) {
            const std::size_t end = chunk.find('#', pos);
            if (end == std::string::npos) break;
            const std::string cmd = chunk.substr(pos, end - pos);
            pos = end + 1;
            if (cmd == ":GU" && !first_seen->exchange(true)) continue;
            if (cmd == ":GU") out += "GN#";
        }
        return out;
    };
    on_both_transports(mount, [first_seen](ZWOMountProtocolWrapper& wrapper, const Push& push) {
        // Real-time transport latency: "nN" at 200 ms (inside the deadline, no 100 ms idle gap before it
        // ends), the rest at 300 ms (inside the late slice of both transports).
        std::thread late([&] {
            const auto give_up = Clock::now() + std::chrono::seconds(2);  // a query never sent fails, not hangs
            while (!first_seen->load() && Clock::now() < give_up) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            push("nN");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            push("HGM#");
        });
        std::string cut = "not read";
        CHECK_NOTHROW(cut = wrapper.send_command(":GU", false, kQueryTimeoutMs));
        late.join();
        CHECK(cut.empty());
        CHECK(wrapper.send_command(":GU", false) == "GN");
    });
}

TEST_CASE("ZWO mount reply sync - a write ack in the late slice is still its reply", "[zwo][reply-sync][issue2103]") {
    // :Sr acks 300 ms after it is sent: past the 250 ms timeout, inside the late slice.
    const Responder mount = [](const std::string& chunk) {
        if (chunk.rfind(":Sr", 0) != 0) return std::string{};
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        return std::string{"1"};
    };
    on_both_transports(mount, [](ZWOMountProtocolWrapper& wrapper) {
        CHECK(wrapper.send_command(":Sr02:30:00", false, kQueryTimeoutMs) == "1");
    });
}

// ---- Reply parsing and refusals (#2895) ----------------------------------------------------------------------
// The wrapper's public calls over a mount whose replies each case scripts. Every command gets the reply of the
// longest scripted prefix it starts with, and no reply when none matches (a mount that does not answer).

namespace {

using alpacacore::vendor::zwo::SiteInfo;
using alpacacore::vendor::zwo::TimeInfo;
using alpacacore::vendor::zwo::ZWODeviceInfo;
using alpacacore::vendor::zwo::ZwoMountScanPaths;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;

class ScriptedMount {
public:
    ScriptedMount() : rules_(std::make_shared<Rules>()) {}
    void set(const std::string& prefix, std::string reply) {
        std::lock_guard<std::mutex> lock(rules_->mutex);
        rules_->replies[prefix] = std::move(reply);
    }
    Responder responder() const {
        return [rules = rules_](const std::string& chunk) {
            std::string out;
            std::size_t pos = 0;
            while (pos < chunk.size()) {
                const std::size_t end = chunk.find('#', pos);
                if (end == std::string::npos) break;
                const std::string cmd = chunk.substr(pos, end - pos);
                pos = end + 1;
                std::lock_guard<std::mutex> lock(rules->mutex);
                const std::string* best = nullptr;
                std::size_t best_len = 0;
                for (const auto& [prefix, reply] : rules->replies) {
                    if (cmd.rfind(prefix, 0) == 0 && prefix.size() >= best_len) {
                        best = &reply;
                        best_len = prefix.size();
                    }
                }
                if (best != nullptr) out += *best;
            }
            return out;
        };
    }

private:
    struct Rules {
        std::mutex mutex;
        std::map<std::string, std::string> replies;
    };
    std::shared_ptr<Rules> rules_;
};

// A wrapper connected over loopback TCP to a ScriptedMount, with a short reply timeout so an unanswered query
// returns in 200 ms.
struct ScriptedRig {
    ScriptedMount mount;
    alpacacore::test::FakeMountServer server{mount.responder()};
    ZWOMountProtocolWrapper wrapper;
    explicit ScriptedRig(int response_timeout_ms = 200) {
        REQUIRE(server.ok());
        ConnectionInfo info;
        info.type = ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = server.port();
        info.response_timeout_ms = response_timeout_ms;
        REQUIRE(wrapper.connect(info));
    }
};

int code_of(const std::function<void()>& fn, std::string* message = nullptr) {
    try {
        fn();
    } catch (const AlpacaException& e) {
        if (message != nullptr) *message = e.what();
        return e.error_code();
    }
    return 0;
}

// A mount on a pty that answers the discovery probe as an AM5.
std::string answer_probe(const std::string& chunk) {
    std::string out;
    if (chunk.find(":GVP#") != std::string::npos) out += "AM5#";
    if (chunk.find(":GMA#") != std::string::npos) out += "0123456789AB#";
    return out;
}

// A fresh temporary directory, removed with everything in it at the end of the case.
struct TempDir {
    std::filesystem::path path;
    TempDir() {
        char pattern[] = "/tmp/zwo-scan-XXXXXX";
        const char* made = ::mkdtemp(pattern);
        REQUIRE(made != nullptr);
        path = made;
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
};

}  // namespace

TEST_CASE("ZWO mount wrapper - each mount error code is named and mapped", "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    const std::vector<std::pair<int, std::pair<int, const char*>>> codes = {
        {1, {AlpacaError::DriverException, "parameter beyond range"}},
        {2, {AlpacaError::InvalidValue, "parameter format error"}},
        {3, {AlpacaError::InvalidOperation, "mount busy (homing/slewing/goto)"}},
        {4, {AlpacaError::InvalidOperation, "equipment moving"}},
        {5, {AlpacaError::InvalidValue, "target under horizon"}},
        {6, {AlpacaError::InvalidValue, "target under height limitation"}},
        {7, {AlpacaError::InvalidOperation, "time and position not synchronized"}},
        {8, {AlpacaError::InvalidValue, "meridian limit reached while tracking"}},
        {9, {AlpacaError::InvalidOperation, "sync coordinates are on opposite sides of meridian"}},
        {10, {AlpacaError::InvalidOperation, "mount is parked"}},
        {11, {AlpacaError::InvalidOperation, "GOTO limit reached"}},
        {12, {AlpacaError::InvalidOperation, "altitude limit reached"}},
        {13, {AlpacaError::DriverException, "unknown mount error"}},
    };
    for (const auto& [code, expected] : codes) {
        INFO("e" << code);
        rig.mount.set(":Ggr", "e" + std::to_string(code) + "#");
        std::string message;
        CHECK(code_of([&] { (void)rig.wrapper.get_guide_rate(); }, &message) == expected.first);
        CHECK(message == ":Ggr failed with mount error e" + std::to_string(code) + " (" + expected.second + ")");
    }
}

TEST_CASE("ZWO mount wrapper - replies that start with e but carry no error code are answers",
          "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    rig.mount.set(":Gm", "E#");  // a bare letter: east, not an error
    CHECK(rig.wrapper.get_mount_direction() == 'E');
    rig.mount.set(":Gm", "e99999999999#");  // a code too long for an int is no code
    CHECK(rig.wrapper.get_mount_direction() == 'e');
    rig.mount.set(":Gm", "e7W#");  // the code ends at the first non-digit
    std::string message;
    CHECK(code_of([&] { (void)rig.wrapper.get_mount_direction(); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message.find("mount error e7 ") != std::string::npos);
    rig.mount.set(":Gm", "");  // no reply: the north default
    CHECK(rig.wrapper.get_mount_direction() == 'N');
}

TEST_CASE("ZWO mount wrapper - the mount clock reply is parsed or refused", "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    rig.mount.set(":GMTI", "11/29/26&22:05:01&+05:30#");  // the protocol's inverted sign: UTC-05:30
    TimeInfo info = rig.wrapper.get_time_info();
    CHECK(info.year == 2026);
    CHECK(info.month == 11);
    CHECK(info.day == 29);
    CHECK(info.hour == 22);
    CHECK(info.timezone_offset_minutes == -330);
    rig.mount.set(":GMTI", "11/29/26&22:05:01&-08:00#");  // UTC+8
    CHECK(rig.wrapper.get_time_info().timezone_offset_minutes == 480);
    rig.mount.set(":GMTI", "11/29/26&22:05:01&Z#");  // an offset the pattern does not read is UTC
    CHECK(rig.wrapper.get_time_info().timezone_offset_minutes == 0);
    std::string message;
    rig.mount.set(":GMTI", "11/29/26&22:05:01#");
    CHECK(code_of([&] { (void)rig.wrapper.get_time_info(); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Invalid time response from ZWO mount");
    rig.mount.set(":GMTI", "11/29/26&22-05-01&+00#");
    CHECK(code_of([&] { (void)rig.wrapper.get_time_info(); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Invalid clock response from ZWO mount");
}

TEST_CASE("ZWO mount wrapper - an overlong clock reply is refused before a pattern reads it",
          "[zwo][telescope][unit][wrapper]") {
    std::string message;
    const auto refused = [&](const std::string& reply) {
        return code_of([&] { (void)alpacacore::vendor::zwo::detail::parse_time_info(reply); }, &message) ==
               AlpacaError::DriverException;
    };
    // The date pattern alone would accept the spaces; 60000 of them, a reply the wrapper still reads whole, overflow
    // the stack inside std::regex.
    CHECK(refused("11/29/26" + std::string(100, ' ') + "&22:05:01&+05:30"));
    CHECK(message == "Invalid time response from ZWO mount");
}

TEST_CASE("ZWO mount wrapper - a guide rate that is not a finite number is refused",
          "[zwo][telescope][unit][wrapper]") {
    for (const char* reply : {"nan", "inf", "-inf"}) {
        std::string message;
        CHECK(code_of([&] { (void)alpacacore::vendor::zwo::detail::parse_guide_rate(reply); }, &message) ==
              AlpacaError::DriverException);
        CHECK(message == std::string("Invalid guide rate response: '") + reply + "'");
    }
    CHECK(alpacacore::vendor::zwo::detail::parse_guide_rate("0.50") == 0.5);
}

TEST_CASE("ZWO mount wrapper - invalid site and time writes are InvalidValue and send nothing",
          "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    rig.mount.set(":SMGE", "1#");
    rig.mount.set(":SMTI", "1#");
    std::string message;
    CHECK(code_of([&] { (void)rig.wrapper.set_site_info_if([] { return SiteInfo{91.0, 0.0}; }); }, &message) ==
          AlpacaError::InvalidValue);
    CHECK(message == "Latitude must be in [-90,+90]");
    CHECK(code_of([&] { (void)rig.wrapper.set_site_info_if([] { return SiteInfo{0.0, 181.0}; }); }, &message) ==
          AlpacaError::InvalidValue);
    CHECK(message == "Longitude must be in [-180,+180]");
    TimeInfo bad;
    bad.month = 13;
    CHECK(code_of([&] { (void)rig.wrapper.set_time_info_if([&] { return bad; }); }, &message) ==
          AlpacaError::InvalidValue);
    CHECK(message == "Invalid date/time values");
    CHECK(rig.wrapper.set_site_info_if([] { return std::optional<SiteInfo>{}; }) == false);
}

TEST_CASE("ZWO mount wrapper - tracking replies", "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    rig.mount.set(":GAT", "e2#");  // an abnormal tracking-off state
    CHECK_FALSE(rig.wrapper.get_tracking_enabled());
    rig.mount.set(":GAT", "0#");
    CHECK_FALSE(rig.wrapper.get_tracking_enabled());
    rig.mount.set(":GAT", "x#");
    std::string message;
    CHECK(code_of([&] { (void)rig.wrapper.get_tracking_enabled(); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Unknown tracking state response: x");
    rig.mount.set(":GAT", "");
    CHECK(code_of([&] { (void)rig.wrapper.get_tracking_enabled(); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Invalid tracking state response");
    rig.mount.set(":Te", "");  // no reply: taken as done
    CHECK_NOTHROW(rig.wrapper.set_tracking_enabled(true));
    rig.mount.set(":Te", "2#");
    CHECK(code_of([&] { rig.wrapper.set_tracking_enabled(true); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message == "Failed to enable tracking");
}

TEST_CASE("ZWO mount wrapper - tracking rate replies and writes", "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    rig.mount.set(":GT", "3#");  // 3 is read as 2
    CHECK(rig.wrapper.get_tracking_rate() == 2);
    rig.mount.set(":GT", "7#");  // out of range reads as sidereal
    CHECK(rig.wrapper.get_tracking_rate() == 0);
    std::string message;
    CHECK(code_of([&] { rig.wrapper.set_tracking_rate(3); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Tracking rate must be 0, 1, or 2");
}

TEST_CASE("ZWO mount wrapper - motion and guide arguments are checked before anything is sent",
          "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    std::string message;
    CHECK(code_of([&] { rig.wrapper.set_move_rate_sidereal_multiple(-1.0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Move rate multiplier must be in [0,1440]");
    CHECK(code_of([&] { rig.wrapper.pulse_guide(0, -1); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Pulse guide duration must be >= 0 ms");
    CHECK(code_of([&] { rig.wrapper.pulse_guide(4, 10); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Pulse guide direction must be 0..3");
    CHECK(code_of([&] { (void)rig.wrapper.set_guide_rate(0.05); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Guide rate must be in [0.10,0.90]");
    CHECK(code_of([&] { rig.wrapper.set_target_ra(24.0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "RA must be in [0,24) hours");
    CHECK(code_of([&] { rig.wrapper.set_target_dec(91.0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Dec must be in [-90,+90] degrees");
    CHECK(code_of([&] { rig.wrapper.sync_target_equatorial(-1.0, 0.0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "RA must be in [0,24) hours");
    CHECK(code_of([&] { rig.wrapper.sync_target_equatorial(1.0, 91.0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Dec must be in [-90,+90] degrees");
    CHECK(code_of([&] { (void)rig.wrapper.send_command(""); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Command cannot be empty");
    CHECK(code_of([&] { rig.wrapper.send_command_blind(""); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "Command cannot be empty");
}

TEST_CASE("ZWO mount wrapper - a guide pulse past 9999 ms goes out at 9999 ms and west is w",
          "[zwo][telescope][unit][wrapper]") {
    std::mutex m;
    std::string seen;
    alpacacore::test::FakeMountServer server([&](const std::string& chunk) {
        std::lock_guard<std::mutex> lock(m);
        seen += chunk;
        return std::string{};
    });
    REQUIRE(server.ok());
    ZWOMountProtocolWrapper wrapper;
    ConnectionInfo info;
    info.type = ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server.port();
    REQUIRE(wrapper.connect(info));
    wrapper.pulse_guide(3, 12000);
    wrapper.start_move_west();
    wrapper.start_move_south();
    CHECK(alpacacore::test::wait_until([&] {
        std::lock_guard<std::mutex> lock(m);
        return seen.find(":Ms#") != std::string::npos;
    }));
    std::lock_guard<std::mutex> lock(m);
    CHECK(seen == ":Mgw9999#:Mw#:Ms#");
}

TEST_CASE("ZWO mount wrapper - write refusals the mount answers", "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    std::string message;
    rig.mount.set(":Sd", "0#");
    CHECK(code_of([&] { rig.wrapper.set_target_dec(10.0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "ZWO mount rejected target Dec");
    rig.mount.set(":SMMC", "0#");
    CHECK(code_of([&] { rig.wrapper.sync_target_equatorial(1.0, 10.0); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message == "ZWO mount rejected sync request");
    rig.mount.set(":CM", "0#");
    CHECK(code_of([&] { rig.wrapper.sync_target(); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message == "ZWO mount rejected sync request");
}

TEST_CASE("ZWO mount wrapper - unreadable guide rate, site and altitude replies are DriverException",
          "[zwo][telescope][unit][wrapper]") {
    // One rig per read: a query the mount leaves unanswered is owed, and its fence would eat the next reply.
    std::string message;
    {
        ScriptedRig rig;
        rig.mount.set(":Ggr", "#");
        CHECK(code_of([&] { (void)rig.wrapper.get_guide_rate(); }, &message) == AlpacaError::DriverException);
        CHECK(message == "Invalid guide rate response");
    }
    {
        ScriptedRig rig;
        rig.mount.set(":GMGE", "abc&def#");
        CHECK(code_of([&] { (void)rig.wrapper.get_site_info(); }, &message) == AlpacaError::DriverException);
        CHECK(message == "Unable to parse site coordinates");
    }
    {
        ScriptedRig rig;
        rig.mount.set(":GZ", "120*30:00#");
        rig.mount.set(":GA", "xx#");
        CHECK(code_of([&] { (void)rig.wrapper.get_current_horizontal(); }, &message) == AlpacaError::DriverException);
        CHECK(message == "Invalid Altitude response from ZWO mount");
    }
}

TEST_CASE("ZWO mount wrapper - a reply that never ends is cut at 64 KiB", "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig(2000);
    rig.mount.set(":GU", std::string(70000, 'N'));
    std::string message;
    CHECK(code_of([&] { (void)rig.wrapper.send_command(":GU"); }, &message) == AlpacaError::DriverException);
    CHECK(message == "ZWO mount response too long");
}

TEST_CASE("ZWO mount wrapper - a reply timeout of 0 means the 5 s default", "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig(0);
    rig.mount.set(":GU", "GN#");
    CHECK(rig.wrapper.send_command(":GU") == "GN");
}

TEST_CASE("ZWO mount wrapper - connect refusals and a reconnect over a live link", "[zwo][telescope][unit][wrapper]") {
    ZWOMountProtocolWrapper wrapper;
    ConnectionInfo serial;
    serial.type = ConnectionType::Serial;
    CHECK_FALSE(wrapper.connect(serial));  // no port path
    ConnectionInfo network;
    network.type = ConnectionType::Network;
    CHECK_FALSE(wrapper.connect(network));  // no host
    std::string message;
    CHECK(code_of([&] { wrapper.finish_identity_check(); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "ZWO mount transport lost during identity check");

    ScriptedMount first_mount;
    first_mount.set(":GVP", "AM5#");
    ScriptedMount second_mount;
    second_mount.set(":GVP", "AM7#");
    alpacacore::test::FakeMountServer first(first_mount.responder());
    alpacacore::test::FakeMountServer second(second_mount.responder());
    REQUIRE(first.ok());
    REQUIRE(second.ok());
    network.host = "127.0.0.1";
    network.tcp_port = first.port();
    REQUIRE(wrapper.connect(network));
    REQUIRE(wrapper.get_mount_info() == "AM5");  // the first fake has accepted and answered before reconnect
    network.tcp_port = second.port();
    REQUIRE(wrapper.connect(network));  // closes the first link, opens the second
    REQUIRE(wrapper.get_mount_info() == "AM7");
    CHECK(second.accepted_connections() == 1);
    // The first link finished its handshake in the listen backlog and nothing ever crossed it, so the first
    // server's accept thread may count it only after the round trip on the second link (#3099).
    CHECK(alpacacore::test::wait_until([&] { return first.accepted_connections() == 1; }));
}

TEST_CASE("ZWO mount wrapper - every supported serial baud rate opens the port", "[zwo][telescope][unit][wrapper]") {
    alpacacore::test::PtyResponder device(
        [](const std::string& chunk) {
            return chunk.find(":GU#") != std::string::npos ? std::string("GN#") : std::string{};
        },
        "ZWO mount");
    for (const int baud : {1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 12345}) {
        INFO(baud);
        ZWOMountProtocolWrapper wrapper;
        ConnectionInfo info;
        info.type = ConnectionType::Serial;
        info.port_path = device.slave_path();
        info.baud_rate = baud;
        REQUIRE(wrapper.connect(info));
        CHECK(wrapper.send_command(":GU") == "GN");
        wrapper.disconnect();
    }
}

TEST_CASE("ZWO mount wrapper - a blind command to an unplugged port fails and marks the link lost",
          "[zwo][telescope][unit][wrapper]") {
    alpacacore::test::PtyResponder device([](const std::string&) { return std::string{}; }, "ZWO mount");
    ZWOMountProtocolWrapper wrapper;
    ConnectionInfo info;
    info.type = ConnectionType::Serial;
    info.port_path = device.slave_path();
    REQUIRE(wrapper.connect(info));
    device.unplug();
    std::string message;
    CHECK(code_of([&] { wrapper.send_command_blind(":Q"); }, &message) != 0);
    // The input flush before the write is the first call to meet the closed port.
    CHECK(message == "Failed to discard ZWO mount serial input");
    CHECK(wrapper.link_lost());
}

// #2895 (issue #1202): a port a connected ZWO mount holds is listed at its scan position, unprobed and with no model.
TEST_CASE("ZWO mount wrapper - the scan lists a port a connected ZWO mount holds without probing it",
          "[zwo][telescope][unit][wrapper]") {
    alpacacore::test::PtyResponder device(answer_probe, "ZWO mount");
    std::string error;
    auto held = alpacacore::util::SerialLink::open(
        device.slave_path(), alpacacore::util::SerialClaimKind::Link, "ZWO mount", [](struct termios&) {}, &error);
    REQUIRE(held);
    ZWODeviceInfo candidate;
    candidate.type = ConnectionType::Serial;
    candidate.port_path = device.slave_path();
    candidate.label = "by-id test";
    const auto found = alpacacore::vendor::zwo::enumerate_zwo_mounts({candidate}, 300);
    REQUIRE(found.size() == 1);
    CHECK(found.front().port_path == device.slave_path());
    CHECK(found.front().model_name.empty());
    CHECK(found.front().label == "by-id test");
}

TEST_CASE("ZWO mount wrapper - Auto over a live link reconnects and names the serial port",
          "[zwo][telescope][unit][wrapper]") {
    alpacacore::test::PtyResponder device(answer_probe, "ZWO mount");
    ZWODeviceInfo candidate;
    candidate.type = ConnectionType::Serial;
    candidate.port_path = device.slave_path();
    candidate.label = "by-id test";
    ZWOMountProtocolWrapper wrapper(false, std::vector<ZWODeviceInfo>{candidate});
    ConnectionInfo info;
    info.type = ConnectionType::Auto;
    REQUIRE(wrapper.connect(info));
    REQUIRE(wrapper.connect(info));  // a second Auto closes the first link before it scans
    CHECK(wrapper.is_connected());
}

TEST_CASE("ZWO mount wrapper - the scan skips a port another device holds and one that will not open",
          "[zwo][telescope][unit][wrapper]") {
    alpacacore::test::PtyResponder device(answer_probe, "ZWO mount");
    std::string error;
    auto held = alpacacore::util::SerialLink::open(
        device.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other device", [](struct termios&) {}, &error);
    REQUIRE(held);
    ZWODeviceInfo held_port;
    held_port.type = ConnectionType::Serial;
    held_port.port_path = device.slave_path();
    ZWODeviceInfo missing = held_port;
    missing.port_path = "/nonexistent/zwo-mount";
    ZWODeviceInfo unknown;
    unknown.type = ConnectionType::Auto;  // neither serial nor network: not probed
    CHECK(alpacacore::vendor::zwo::enumerate_zwo_mounts({held_port, missing, unknown}, 300).empty());
}

TEST_CASE("ZWO mount wrapper - the scan finds a mount by its by-id name, then on the fallback ports and Wi-Fi",
          "[zwo][telescope][unit][wrapper]") {
    alpacacore::test::PtyResponder by_id_mount(answer_probe, "ZWO mount");
    alpacacore::test::PtyResponder acm_mount(answer_probe, "ZWO mount");
    alpacacore::test::FakeMountServer wifi([](const std::string& chunk) { return answer_probe(chunk); });
    REQUIRE(wifi.ok());
    TempDir by_id;
    TempDir acm;
    const auto link = [](const std::string& target, const std::filesystem::path& at) {
        REQUIRE(::symlink(target.c_str(), at.c_str()) == 0);
    };
    link(by_id_mount.slave_path(), by_id.path / "usb-ZWO_Systems_ZWO_Device_1-if00");
    link(acm_mount.slave_path(), by_id.path / "usb-Other_Vendor_Serial-if00");   // not named ZWO: never probed
    link("/nonexistent/zwo", by_id.path / "usb-ZWO_Systems_ZWO_Device_2-if00");  // dangling: skipped
    link(acm_mount.slave_path(), acm.path / "ttyACM1");

    ZwoMountScanPaths paths;
    paths.serial_by_id = by_id.path.string();
    paths.acm_prefix = (acm.path / "ttyACM").string();
    paths.wifi_host = "127.0.0.1";
    paths.wifi_port = wifi.port();

    std::error_code ec;
    const std::string by_id_port = std::filesystem::canonical(by_id_mount.slave_path(), ec).string();
    auto found = alpacacore::vendor::zwo::enumerate_zwo_mounts(300, paths);
    REQUIRE(found.size() == 2);  // by-id found one, so the fallback ports are not probed
    CHECK(found[0].type == ConnectionType::Serial);
    CHECK(found[0].port_path == by_id_port);
    CHECK(found[0].model_name == "AM5");
    CHECK(found[0].label == "usb-ZWO_Systems_ZWO_Device_1-if00");
    CHECK(found[1].type == ConnectionType::Network);
    CHECK(found[1].host == "127.0.0.1");
    CHECK(found[1].tcp_port == wifi.port());
    CHECK(found[1].label == "WiFi AP");

    std::filesystem::remove(by_id.path / "usb-ZWO_Systems_ZWO_Device_1-if00");
    found = alpacacore::vendor::zwo::enumerate_zwo_mounts(300, paths);
    REQUIRE(found.size() == 2);
    CHECK(found[0].port_path == (acm.path / "ttyACM1").string());
    CHECK(found[0].label == (acm.path / "ttyACM1").string());
    CHECK(found[1].type == ConnectionType::Network);
}

// #2895: some firmware answers ":Td" with 0; when ":GAT" then still reads tracking on, the refusal is taken as
// transient and not raised. The same 0 to ":Te" with tracking still off is raised.
TEST_CASE("ZWO mount wrapper - a 0 reply to a Tracking write is checked against the tracking read",
          "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    rig.mount.set(":Td", "0#");
    rig.mount.set(":Te", "0#");
    rig.mount.set(":GAT", "1#");
    CHECK_NOTHROW(rig.wrapper.set_tracking_enabled(false));
    rig.mount.set(":GAT", "0#");
    std::string message;
    CHECK(code_of([&] { rig.wrapper.set_tracking_enabled(true); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message == "Failed to enable tracking");
}

TEST_CASE("ZWO mount wrapper - a refused date and time write is InvalidOperation", "[zwo][telescope][unit][wrapper]") {
    ScriptedRig rig;
    rig.mount.set(":SMTI", "0#");
    TimeInfo info;
    std::string message;
    CHECK(code_of([&] { rig.wrapper.set_time_info(info); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message == "Failed to set mount date/time");
}
