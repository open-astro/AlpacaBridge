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

// RainbowAstroProtocolWrapper on its own against FakeRainbowAstroMount: the connect refusals, the identity check's
// failure texts, an exchange's admission, the reply and ack reads' loss and cancel paths, and the auto-detect probe
// and scan. The driver files cover the paths a driver reaches; these pin the ones only the wire meets.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <stdlib.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace ra = alpacacore::vendor::rainbowastro;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::test::FakeRainbowAstroMount;
using alpacacore::test::FakeRainbowAstroOptions;
using alpacacore::test::FakeTaskClock;
using ra::ExchangeStatus;
using namespace std::chrono_literals;

FakeRainbowAstroOptions serial() {
    FakeRainbowAstroOptions options;
    options.transport = FakeRainbowAstroOptions::Transport::Serial;
    return options;
}

// One fake mount and one wrapper on it (not connected). The endpoint is read once, here: the fake's serial thread
// clears the pty path when a case unplugs it, and a later read on this thread would race that.
struct Wired {
    FakeTaskClock clock;
    FakeRainbowAstroMount mount;
    ra::RainbowAstroProtocolWrapper wire;
    ra::ConnectionInfo info;
    explicit Wired(FakeRainbowAstroOptions options = {}) : mount(clock, options), info(mount.connection_info(50)) {
        wire.set_task_clock(clock);
    }
    bool connect(int response_timeout_ms = 50) {
        ra::ConnectionInfo timed = info;
        timed.response_timeout_ms = response_timeout_ms;
        return wire.connect(timed);
    }
};

bool contains(const std::string& text, const std::string& part) {
    UNSCOPED_INFO("text: " << text);
    return text.find(part) != std::string::npos;
}

// A temporary directory removed at scope exit.
struct TempDir {
    std::filesystem::path root;
    TempDir() {
        std::string tmpl = (std::filesystem::temp_directory_path() / "rainbowastro-wire-XXXXXX").string();
        root = ::mkdtemp(tmpl.data());
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(root, ec);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
};

}  // namespace

// Falsified by: rainbowastro_protocol_wrapper.cpp set_tracking_rate(), write_guide_preset() or write_speed_preset()
// sending an argument outside the protocol's range, or an exchange before connect() reaching the wire.
TEST_CASE("Rainbow Astro wrapper - argument guards and an exchange before connect", "[rainbowastro][telescope][unit]") {
    ra::RainbowAstroProtocolWrapper wire;
    const auto invalid = [](const auto& call) {
        try {
            (void)call();
        } catch (const AlpacaException& e) {
            return e.error_code() == AlpacaError::InvalidValue;
        }
        return false;
    };
    CHECK(invalid([&] { return wire.set_tracking_rate(ra::TrackingRateCode::User); }));
    CHECK(invalid([&] { return wire.write_guide_preset(5.0); }));
    CHECK(invalid([&] { return wire.write_speed_preset(ra::RateSlot::Guide, 5); }));
    CHECK(invalid([&] { return wire.write_speed_preset(ra::RateSlot::Max, 0); }));

    const auto before = wire.read_tracking();
    CHECK(before.status == ExchangeStatus::NotOpen);
    CHECK(contains(before.detail, "not connected"));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp open_serial_locked() or open_network_locked() opening an empty
// endpoint, a cancelled host lookup reading as a stale endpoint instead of a cancel, or open_network_locked()
// reporting a cancel at the endpoint claim as "already in use by another entry".
TEST_CASE("Rainbow Astro wrapper - connect refuses an empty endpoint and a cancelled lookup",
          "[rainbowastro][telescope][unit]") {
    ra::RainbowAstroProtocolWrapper wire;
    ra::ConnectionInfo info;
    info.type = ra::ConnectionType::Serial;
    info.port_path.clear();
    CHECK_FALSE(wire.connect(info));
    CHECK(wire.last_connect_error() == "Serial port path is required");

    info.type = ra::ConnectionType::Network;
    info.host.clear();
    CHECK_FALSE(wire.connect(info));
    CHECK(wire.last_connect_error() == "Host IP address is required");

    info.host = "rainbow-mount.invalid";  // a name, so the lookup runs and meets the cancel
    const std::atomic<bool> cancel{true};
    CHECK_FALSE(wire.connect(info, &cancel));
    CHECK(contains(wire.last_connect_error(), "cancelled"));
    CHECK_FALSE(wire.last_connect_failure_is_stale());

    info.host = "127.0.0.1";  // a literal: no lookup runs, so the endpoint claim is what meets the cancel
    info.tcp_port = 7100;
    CHECK_FALSE(wire.connect(info, &cancel));
    CHECK(contains(wire.last_connect_error(), "cancelled"));
    CHECK_FALSE(wire.last_connect_failure_is_stale());
}

// Falsified by: rainbowastro_protocol_wrapper.cpp open_network_locked() leaving out the "no Rainbow Astro mount
// answered on a USB serial port" lead of an Auto entry's refused connect, or adding it to an entry with a set address.
TEST_CASE("Rainbow Astro wrapper - a refused TCP connect says whether Auto found no USB mount first",
          "[rainbowastro][telescope][unit]") {
    FakeTaskClock clock;
    int closed_port = 0;
    {
        FakeRainbowAstroMount gone(clock);  // a loopback listener that closes again: its port refuses
        REQUIRE(gone.ok());
        closed_port = gone.port();
    }
    ra::RainbowAstroProtocolWrapper wire;
    ra::ConnectionInfo info;
    info.type = ra::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = closed_port;
    const std::string endpoint = "127.0.0.1:" + std::to_string(closed_port);

    CHECK_FALSE(wire.connect(info));
    CHECK(wire.last_connect_error().rfind("could not connect to " + endpoint + ": ", 0) == 0);
    CHECK(contains(wire.last_connect_error(), "joined to the mount's WiFi access point"));
    CHECK(wire.last_connect_failure_is_stale());

    info.auto_resolved = true;
    CHECK_FALSE(wire.connect(info));
    CHECK(wire.last_connect_error().rfind(
              "no Rainbow Astro mount answered on a USB serial port, and could not connect to " + endpoint + ": ", 0) ==
          0);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp identify_locked() accepting a reply that is not a firmware date,
// reading a link lost during the check as a silent device, keeping more than kIdentityQuoteCap bytes of a stranger's
// reply, or failing to tell a silent device from one that answered something else.
TEST_CASE("Rainbow Astro wrapper - the identity check's failures", "[rainbowastro][telescope][unit]") {
    SECTION("an :AV# reply that is not a firmware date") {
        Wired w;
        w.mount.override_reply(":AV#", ":AVabc#");
        CHECK_FALSE(w.connect());
        CHECK(contains(w.wire.last_connect_error(), "did not identify as a Rainbow Astro mount (reply 'abc')"));
        CHECK(w.wire.last_connect_failure_is_stale());
    }
    SECTION("the link drops at :AV#") {
        Wired w(serial());
        w.mount.unplug_on([](const std::string& chunk) { return chunk.find(":AV#") != std::string::npos; });
        CHECK_FALSE(w.connect());
        CHECK_FALSE(w.wire.last_connect_error().empty());
        CHECK_FALSE(w.wire.last_connect_failure_is_stale());
    }
    SECTION("a device silent through the mode recovery") {
        Wired w;
        w.mount.go_silent(":AV#");
        CHECK_FALSE(w.connect());
        CHECK(contains(w.wire.last_connect_error(), "did not answer the Rainbow protocol identity query"));
        CHECK(w.wire.last_connect_failure_is_stale());
        CHECK(w.mount.count(":AW#") == 1);
        CHECK(w.mount.count(":AR#") == 1);
        CHECK(w.mount.count(":AV#") == 4);
    }
    SECTION("a device answering something else: the last kIdentityQuoteCap bytes are quoted") {
        Wired w;
        w.mount.override_reply(":AV#", "0123456789abcdefghij");
        CHECK_FALSE(w.connect());
        const std::string error = w.wire.last_connect_error();
        CHECK(contains(error, "did not identify as a Rainbow Astro mount (reply '"));
        CHECK_FALSE(contains(error, "0123456789abcdefghij0123456789abcdefghij0123456789abcdefghij"));
        CHECK(w.wire.last_connect_failure_is_stale());
    }
    SECTION("the link closes during the mode recovery") {
        Wired w;
        w.mount.go_silent(":AV#");
        w.mount.hang_up_on(":AW#");
        CHECK_FALSE(w.connect());
        CHECK_FALSE(w.wire.last_connect_error().empty());
        CHECK_FALSE(contains(w.wire.last_connect_error(), "did not answer"));
        CHECK_FALSE(w.wire.last_connect_failure_is_stale());
    }
}

// Falsified by: rainbowastro_protocol_wrapper.cpp admit_locked() letting an exchange through after an interrupt()
// or after link_alive() latched a removed or re-enumerated adapter.
TEST_CASE("Rainbow Astro wrapper - admission after an interrupt and after the adapter goes",
          "[rainbowastro][telescope][unit]") {
    SECTION("interrupt") {
        Wired w;
        REQUIRE(w.connect());
        w.wire.interrupt();
        CHECK(w.wire.read_tracking().status == ExchangeStatus::Cancelled);
        w.wire.clear_interrupt();
        CHECK(w.wire.read_tracking().ok());
    }
    SECTION("a removed or re-enumerated adapter") {
        const bool replaced = GENERATE(false, true);
        CAPTURE(replaced);
        Wired w(serial());
        FakeTaskClock other_clock;
        FakeRainbowAstroMount other(other_clock, serial());
        TempDir dir;
        const auto link = dir.root / "ttyUSB-rainbow";
        std::filesystem::create_symlink(w.mount.slave_path(), link);
        ra::ConnectionInfo info = w.mount.connection_info(50);
        info.port_path = link.string();
        REQUIRE(w.wire.connect(info));
        REQUIRE(w.wire.link_alive());
        std::filesystem::remove(link);
        if (replaced) {
            std::filesystem::create_symlink(other.slave_path(), link);
        }
        CHECK_FALSE(w.wire.link_alive());
        CHECK(contains(w.wire.link_lost_reason(), replaced ? "was re-enumerated" : "was removed"));
        const auto after = w.wire.read_tracking();
        CHECK(after.status == ExchangeStatus::LinkLost);
        CHECK(after.detail == w.wire.link_lost_reason());
        // The transport closed: the next exchange reads the kept reason without reaching the wire.
        CHECK(w.wire.read_tracking().status == ExchangeStatus::LinkLost);
    }
}

// Falsified by: rainbowastro_protocol_wrapper.cpp write_locked() reading a failed write on an unplugged adapter or a
// reset socket as a timed-out exchange instead of a lost link.
TEST_CASE("Rainbow Astro wrapper - a write on a dead link is a loss", "[rainbowastro][telescope][unit]") {
    SECTION("USB") {
        Wired w(serial());
        REQUIRE(w.connect());
        w.mount.unplug();
        const auto sent = w.wire.set_tracking(true);
        CHECK(sent.status == ExchangeStatus::LinkLost);
        CHECK_FALSE(w.wire.link_alive());
    }
    SECTION("WiFi, a blind command and an acknowledged one") {
        const bool acknowledged = GENERATE(false, true);
        CAPTURE(acknowledged);
        Wired w;
        REQUIRE(w.connect());
        REQUIRE(w.mount.drop_link());
        std::this_thread::sleep_for(50ms);  // the reset reaches the socket
        auto status = ExchangeStatus::Ok;
        for (int i = 0; i < 3 && status != ExchangeStatus::LinkLost; ++i) {
            status = acknowledged ? w.wire.set_target_ra(1.0).status : w.wire.set_tracking(true).status;
        }
        CHECK(status == ExchangeStatus::LinkLost);
        CHECK(contains(w.wire.link_lost_reason(), "Rainbow Astro network link lost"));
    }
}

// Falsified by: rainbowastro_protocol_wrapper.cpp read_clock() parsing a malformed :GC#/:GL#/:GG# reply into a
// clock, query_locked() taking an overlong frame for no reply, or route_locked() handing a late reply of a timed-out
// query, a frame read during an ack wait or junk to a waiter, or growing the event mailbox past kMailboxCap.
TEST_CASE("Rainbow Astro wrapper - malformed, overlong, late and extra frames", "[rainbowastro][telescope][unit]") {
    Wired w;
    REQUIRE(w.connect());

    w.mount.override_reply(":GG#", ":GGx#", 1);
    const auto clock = w.wire.read_clock();
    CHECK(clock.status == ExchangeStatus::Malformed);
    CHECK(contains(clock.detail, "is not valid"));

    w.mount.override_reply(":GR#", ":GR" + std::string(ra::kMaxFrameLen, '1') + "#", 1);
    const auto overlong = w.wire.read_right_ascension();
    CHECK(overlong.status == ExchangeStatus::Overflow);
    CHECK(contains(overlong.detail, "longer than"));

    // A late :GR# reply lands inside the next query's read: dropped, the :GD# reply still taken.
    w.mount.delay_reply(":GR#", 120ms, 1);
    CHECK(w.wire.read_right_ascension().status == ExchangeStatus::NoReply);
    std::this_thread::sleep_for(150ms);
    CHECK(w.wire.read_declination().ok());
    CHECK(w.wire.read_right_ascension().ok());

    // From here on every reply comes, so a link with a long reply timeout: a loaded sanitizer build does not read a
    // reply, a byte at a time, within 50 ms (#3996).
    Wired patient;
    REQUIRE(patient.connect(10000));

    // Junk before the reply and a frame after it: the reply still taken, the rest dropped.
    patient.mount.override_reply(":AT#", "zz:AT1#:GR01:00:00.0#", 1);
    const auto tracking = patient.wire.read_tracking();
    REQUIRE(tracking.ok());
    CHECK(tracking.value);

    // A frame read during an ack wait (no waiter): dropped, the ack after it still taken.
    patient.mount.override_reply(":Sr", ":GR01:00:00.0#1", 1);
    CHECK(patient.wire.set_target_ra(1.0).ok());

    // More events than the mailbox holds before one take_events(): the oldest go.
    std::string flood;
    for (int i = 0; i < 300; ++i) flood += ":MM0#";
    patient.mount.override_reply(":AT#", flood + ":AT1#", 1);
    REQUIRE(patient.wire.read_tracking().ok());
    CHECK(patient.wire.take_events().size() == 256);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp send_with_ack_locked() letting an earlier command's owed ack
// satisfy the next one, waiting on it past its fence, or not ending the wait on a cancel or a lost link; or
// admit_locked() keeping an owed ack past kOwedReplyBound.
TEST_CASE("Rainbow Astro wrapper - an owed ack is read out, expires and ends on a cancel or a loss",
          "[rainbowastro][telescope][unit]") {
    using AckMode = FakeRainbowAstroMount::AckMode;
    Wired w;
    REQUIRE(w.connect());
    w.mount.set_ack_mode(AckMode::Missing, 1);
    REQUIRE(w.wire.set_target_ra(1.0).status == ExchangeStatus::NoReply);

    SECTION("the next :Sr waits out the fence, then is acknowledged") { CHECK(w.wire.set_target_ra(1.5).ok()); }
    SECTION("past the fence, any exchange expires the owed ack") {
        std::this_thread::sleep_for(ra::kOwedReplyBound + 100ms);
        CHECK(w.wire.read_tracking().ok());
        CHECK(w.wire.set_target_ra(1.5).ok());
    }
    SECTION("a cancel or a loss while the owed ack is read out") {
        const bool lose = GENERATE(false, true);
        CAPTURE(lose);
        std::thread cut([&] {
            std::this_thread::sleep_for(100ms);
            if (lose) {
                (void)w.mount.drop_link();
            } else {
                w.wire.interrupt();
            }
        });
        const auto sent = w.wire.set_target_ra(1.5);
        cut.join();
        CHECK(sent.status == (lose ? ExchangeStatus::LinkLost : ExchangeStatus::Cancelled));
    }
}

// Falsified by: rainbowastro_protocol_wrapper.cpp query_locked(), send_locked() or send_with_ack_locked() not logging
// its exchange at TRACE (a slow client write could then not be matched to the poll exchange it waited behind), or
// logging it above TRACE.
TEST_CASE("Rainbow Astro wrapper - each exchange is logged at TRACE with its round trip",
          "[rainbowastro][telescope][unit]") {
    Wired w;
    REQUIRE(w.connect());
    std::mutex log_mutex;
    std::vector<std::string> trace_lines;  // the RainbowAstro lines logged at Trace
    const auto exchanges = [&] {
        REQUIRE(w.wire.read_right_ascension().ok());
        REQUIRE(w.wire.set_tracking(false).ok());
        REQUIRE(w.wire.set_target_ra(5.5).ok());
    };
    const auto logged = [&](std::string_view prefix, std::string_view suffix) {
        const std::lock_guard<std::mutex> lock(log_mutex);
        return std::count_if(trace_lines.begin(), trace_lines.end(), [&](const std::string& line) {
            return line.starts_with(prefix) && line.ends_with(suffix);
        });
    };
    {
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Trace,
            [&](alpacacore::logging::LogLevel level, std::string_view tag, std::string_view message) {
                if (level != alpacacore::logging::LogLevel::Trace || tag != "RainbowAstro") return;
                const std::lock_guard<std::mutex> lock(log_mutex);
                trace_lines.emplace_back(message);
            });
        exchanges();
    }
    CHECK(logged("CMD :GR# RESP :GR", " ms") == 1);
    CHECK(logged("CMD :CtL# (blind)", "") == 1);
    CHECK(logged("CMD :Sr", " ms") == 1);  // the :Sr ack's round trip
    {
        const std::lock_guard<std::mutex> lock(log_mutex);
        trace_lines.clear();
    }
    {
        // At DEBUG nothing reaches the sink at Trace.
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Debug,
            [&](alpacacore::logging::LogLevel level, std::string_view tag, std::string_view message) {
                if (level != alpacacore::logging::LogLevel::Trace || tag != "RainbowAstro") return;
                const std::lock_guard<std::mutex> lock(log_mutex);
                trace_lines.emplace_back(message);
            });
        exchanges();
    }
    const std::lock_guard<std::mutex> lock(log_mutex);
    CHECK(trace_lines.empty());
}

// Falsified by: rainbowastro_protocol_wrapper.cpp send_with_ack_locked() waiting out its full deadline on a cancel or
// a lost link instead of ending the wait at once.
TEST_CASE("Rainbow Astro wrapper - a cancel or a loss ends an ack wait", "[rainbowastro][telescope][unit]") {
    const bool lose = GENERATE(false, true);
    CAPTURE(lose);
    Wired w;
    REQUIRE(w.connect(5000));
    w.mount.set_ack_mode(FakeRainbowAstroMount::AckMode::Missing, 1);
    std::thread cut([&] {
        if (w.mount.wait_for_count(":Sr", 1, 2000ms)) {
            std::this_thread::sleep_for(20ms);
        }
        if (lose) {
            (void)w.mount.drop_link();
        } else {
            w.wire.interrupt();
        }
    });
    const auto started = std::chrono::steady_clock::now();
    const auto sent = w.wire.set_target_ra(1.5);
    cut.join();
    CHECK(sent.status == (lose ? ExchangeStatus::LinkLost : ExchangeStatus::Cancelled));
    CHECK(std::chrono::steady_clock::now() - started < 4000ms);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp probe_rainbowastro_port() answering for a port it could not open or
// one that never sent :AV#, or scan_rainbowastro_mounts() passing an owner other than kSerialOwner (the connected
// entry's port would read as held by another device and drop out), dropping the counted port a connected Rainbow
// Astro entry holds or moving it out of scan order, or ordering raw nodes by name (ttyUSB10 before ttyUSB2) instead of
// by number, passing no log tag (the scan's Found and Counted lines go under the owner), or logging a second Found or
// Counted line of its own. Skipping a port another device holds is util/serial_scan.h's, pinned by
// test_serial_scan.cpp.
TEST_CASE("Rainbow Astro wrapper - the probe and the scan's held ports", "[rainbowastro][telescope][unit]") {
    CHECK_FALSE(ra::probe_rainbowastro_port("/nonexistent/ttyUSB-rainbow", 50).has_value());

    FakeTaskClock clock;
    FakeRainbowAstroMount silent(clock, serial());
    silent.go_silent(":AV#");
    CHECK_FALSE(ra::probe_rainbowastro_port(silent.slave_path(), 50).has_value());

    FakeRainbowAstroMount held(clock, serial());
    FakeRainbowAstroMount sibling(clock, serial());
    FakeRainbowAstroMount second(clock, serial());
    FakeRainbowAstroMount tenth(clock, serial());
    alpacacore::test::FakeUsbSerialTree tree;
    tree.add_linked_port("ttyUSB0", held.slave_path(), "0403", "FTDI", "FT232R USB UART");
    tree.add_linked_port("ttyUSB1", sibling.slave_path(), "0403", "FTDI", "FT232R USB UART");
    tree.add_linked_port("ttyUSB2", second.slave_path(), "0403", "FTDI", "FT232R USB UART");
    tree.add_linked_port("ttyUSB10", tenth.slave_path(), "0403", "FTDI", "FT232R USB UART");

    std::string error;
    const auto configure = [](struct termios&) {};
    alpacacore::util::SerialLink other = alpacacore::util::SerialLink::open(
        held.slave_path(), alpacacore::util::SerialClaimKind::Link, "Another device", configure, &error);
    REQUIRE(other);
    ra::RainbowAstroProtocolWrapper connected;
    connected.set_task_clock(clock);
    REQUIRE(connected.connect(sibling.connection_info(50)));
    const int sibling_identities = sibling.count(":AV#");

    std::mutex log_mutex;
    std::vector<std::string> log_lines;  // "<tag>|<message>", at Debug and above
    std::optional<alpacacore::test::CaseLogSink> log_sink;
    log_sink.emplace(alpacacore::logging::LogLevel::Debug,
                     [&](alpacacore::logging::LogLevel, std::string_view tag, std::string_view message) {
                         std::string line(tag);
                         line.append("|").append(message);
                         const std::lock_guard<std::mutex> lock(log_mutex);
                         log_lines.push_back(std::move(line));
                     });
    const auto mounts = ra::scan_rainbowastro_mounts(tree.roots(), 50);
    log_sink.reset();
    const auto logged = [&](std::string_view prefix) {
        return std::count_if(log_lines.begin(), log_lines.end(),
                             [prefix](const std::string& line) { return line.starts_with(prefix); });
    };

    CHECK(held.count(":AV#") == 0);
    CHECK(sibling.count(":AV#") == sibling_identities);  // counted, never probed
    REQUIRE(mounts.size() == 3);
    CHECK(mounts[0] == std::filesystem::canonical(sibling.slave_path()).string());
    CHECK(mounts[1] == std::filesystem::canonical(second.slave_path()).string());
    CHECK(mounts[2] == std::filesystem::canonical(tenth.slave_path()).string());
    // One Found line per mount and one Counted line, all under the vendor tag; the firmware is a debug line.
    CHECK(logged("RainbowAstro|Found a Rainbow Astro mount on " + mounts[1]) == 1);
    CHECK(logged("RainbowAstro|Counted " + mounts[0] + " without probing") == 1);
    CHECK(logged("RainbowAstro|Rainbow Astro mount on " + mounts[1] + " reports firmware ") == 1);
    CHECK(logged("Rainbow Astro mount|") == 0);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp scan_rainbowastro_mounts() passing a raw-node filter that admits a
// non-FTDI adapter (the Prolific PL2303 of a SynScan V4 handset would be opened and probed) or one that drops an FTDI
// raw node whose by-id name carries no FTDI token, dropping a probed mount from its result or reordering it, or
// passing by-id tokens other than rainbowastro_usb_tokens(). One probe per canonical path is util/serial_scan.h's,
// pinned by test_serial_scan.cpp.
TEST_CASE("Rainbow Astro wrapper - the scan probes FTDI ports once and never a Prolific one",
          "[rainbowastro][telescope][unit]") {
    FakeTaskClock clock;
    FakeRainbowAstroMount named(clock, serial());
    FakeRainbowAstroMount prolific(clock, serial());
    FakeRainbowAstroMount raw_only(clock, serial());
    FakeRainbowAstroMount custom(clock, serial());
    FakeRainbowAstroMount acm(clock, serial());
    alpacacore::test::FakeUsbSerialTree tree;
    // The highest raw node, so only its by-id name puts it first.
    tree.add_linked_port("ttyUSB4", named.slave_path(), "0403", "FTDI", "FT232R USB UART",
                         "usb-FTDI_FT232R_USB_UART_A1-if00-port0");
    tree.add_linked_port("ttyUSB1", prolific.slave_path(), "067b", "Prolific Technology Inc.", "USB-Serial Controller",
                         "usb-Prolific_Technology_Inc._USB-Serial_Controller-if00-port0");
    tree.add_linked_port("ttyUSB2", raw_only.slave_path(), "0403", "", "FT232R USB UART");
    // An FTDI chip whose by-id name carries no FTDI token: skipped as a by-id link, found through its raw node.
    tree.add_linked_port("ttyUSB3", custom.slave_path(), "0403", "Rainbow Astro", "HUBO-i",
                         "usb-Rainbow_Astro_HUBO-i-if00-port0");
    tree.add_linked_port("ttyACM0", acm.slave_path(), "0403", "", "");

    const auto mounts = ra::scan_rainbowastro_mounts(tree.roots(), 50);

    const auto canonical = [](const std::string& p) { return std::filesystem::canonical(p).string(); };
    REQUIRE(mounts.size() == 4);
    CHECK(mounts[0] == canonical(named.slave_path()));  // by-id first
    CHECK(mounts[1] == canonical(raw_only.slave_path()));
    CHECK(mounts[2] == canonical(custom.slave_path()));
    CHECK(mounts[3] == canonical(acm.slave_path()));
    CHECK(named.count(":AV#") == 1);
    CHECK(prolific.count(":AV#") == 0);
    CHECK(prolific.junk().empty());  // never opened: not even the 9600 echo guard reached it
    CHECK(ra::rainbowastro_usb_tokens() == std::vector<std::string>{"FTDI", "0403"});
}
