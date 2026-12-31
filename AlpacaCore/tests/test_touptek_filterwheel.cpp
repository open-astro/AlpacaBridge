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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/touptek/touptek_filterwheel_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_filterwheel_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_touptek_sdk.h"
#include "locked_touptek_sdk.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("ToupTek AFW Filter Wheel Driver - Defaults", "[touptek][filterwheel][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::FilterWheel);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);
    CHECK(driver->get_name() == "ToupTek AFW");
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - Device metadata", "[touptek][filterwheel][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "ToupTek AFW Filter Wheel Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore ToupTek AFW Filter Wheel Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "TOUPTEK_AFW_3");
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - Disconnected behavior", "[touptek][filterwheel][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(1, 0);

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_supported_actions().empty());

    // Position read/write require a connection.
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_position(0); }, alpacacore::AlpacaError::NotConnected);

    // Names/offsets are configurable while disconnected (the slot count is not
    // yet known, so no length validation is imposed).
    REQUIRE(driver->get_focus_offsets().empty());
    REQUIRE(driver->get_names().empty());
    REQUIRE_NOTHROW(driver->set_focus_offsets({0, 10}));
    REQUIRE_NOTHROW(driver->set_names({"L", "R"}));
    REQUIRE(driver->get_focus_offsets() == std::vector<int>{0, 10});
    REQUIRE(driver->get_names() == std::vector<std::string>{"L", "R"});
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - Platform 7 DeviceState", "[touptek][filterwheel][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0);

    // While disconnected, Position throws and is omitted, and TimeStamp itself
    // is withheld too, leaving the ASCOM-required empty list; the
    // non-compliant "Connected" entry must not appear.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - Unsupported actions", "[touptek][filterwheel][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - Device number assignment", "[touptek][filterwheel][unit]") {
    auto d0 = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0);
    auto d1 = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(1, 0);
    auto d5 = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(5, 0);

    CHECK(d0->get_device_number() == 0);
    CHECK(d1->get_device_number() == 1);
    CHECK(d5->get_device_number() == 5);
    CHECK(d0->get_unique_id() != d1->get_unique_id());
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - Create by id", "[touptek][filterwheel][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(7, "tp-afw-test-id");

    CHECK(driver->get_device_number() == 7);
    CHECK(driver->get_unique_id() == "TOUPTEK_AFW_tp-afw-test-id");
    CHECK(driver->get_connected() == false);
    CHECK(driver->get_device_type() == alpacacore::DeviceType::FilterWheel);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - Set position validation path", "[touptek][filterwheel][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0);

    // ASCOM precedence (per driver-lifecycle.instructions.md): range validation precedes the connection
    // check. A negative position is unconditionally invalid, so it is InvalidValue
    // even while disconnected. The upper bound depends on the slot count (unknown
    // until connect), so an in-range-but-unverifiable index reports NotConnected;
    // ConformU covers the connected out-of-range InvalidValue path on hardware.
    require_alpaca_error([&]() { driver->set_position(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_position(99); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - homing poll sleeps on the task clock",
          "[touptek][filterwheel][unit][taskclock]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    alpacacore::test::FakeToupTekSDK::ToupFilterWheelInfo wheel;
    wheel.id = "fake-afw-0";
    wheel.name = "FakeAFW";
    wheel.model_name = "AFW-M";
    fake.wheels.push_back(wheel);
    fake.wheel_position_script = {-1, 0, 0, 0};  // moving, then three settled reads

    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
    auto connect = std::async(std::launch::async, [&] { driver->set_connected(true); });

    // Four polls of 100 ms: -1 resets, then three consecutive real slots.
    for (int poll = 1; poll <= 4; ++poll) {
        REQUIRE(clock.wait_for_wait_count(static_cast<std::uint64_t>(poll), 5s));
        CHECK(fake.call_count("get_filter_wheel_position") == poll - 1);
        clock.advance(99ms);
        CHECK(fake.call_count("get_filter_wheel_position") == poll - 1);
        clock.advance(1ms);
        REQUIRE(clock.wait_for_woken_settled(5s));
    }
    // No open settle in the connect (#3420): it returns once the slot reads settled.
    for (int step = 0; step < 100 && connect.wait_for(1ms) != std::future_status::ready; ++step) clock.advance(100ms);
    REQUIRE(connect.wait_for(5s) == std::future_status::ready);
    connect.get();
    CHECK(driver->get_connected());
    CHECK(fake.call_count("get_filter_wheel_position") == 4);
}

// --- Position served through util::TtlStatusCache (issue #1072) ---
// The cache TTL is 100 ms and reads the driver's task clock (decision 0005): kPastTtl is a FakeTaskClock
// advance(), never a sleep. The connect polls for a slot on that clock (see connect()), and every case counts
// get_filter_wheel_position from after the connect.

namespace {

using namespace std::chrono_literals;
constexpr auto kPastTtl = 150ms;
// The driver's settle after a move first reads its slot (#3420): Position reads -1 until it has passed.
constexpr auto kMoveSettle = 2s;
constexpr const char* kPositionCall = "get_filter_wheel_position";

struct ConnectedAfw {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    std::unique_ptr<alpacacore::FilterWheelDriver> driver;
    int base = 0;

    ConnectedAfw() {
        alpacacore::test::FakeToupTekSDK::ToupFilterWheelInfo wheel;
        wheel.id = "fake-afw-0";
        wheel.name = "FakeAFW";
        wheel.model_name = "AFW-M";
        fake.wheels.push_back(wheel);
        driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
        connect();
    }
    // Connect, each slot poll's sleep (100 ms) stepping the fake clock itself, so the connect takes the same clock time
    // on a loaded machine. Then step past the open settle (#3420) unless @p in_open_settle, so a move is sent at once.
    void connect(bool in_open_settle = false) {
        clock.set_sleeps_advance(true);
        driver->set_connected(true);
        clock.set_sleeps_advance(false);
        if (!in_open_settle) clock.advance(6s);
        base = fake.call_count(kPositionCall);
    }
    // Connect a wheel that still turns when the connect's ten slot polls end. Each poll is stepped only once it is
    // parked on the clock, so the clock stands exactly 1 s after the open, however slow the host is; connect() steps
    // on real time and can overshoot. Returns the open's time.
    alpacacore::util::TaskClock::clock::time_point connect_turning() {
        const auto opened = clock.now();
        const auto waits = clock.wait_count();
        auto done = std::async(std::launch::async, [this] { driver->set_connected(true); });
        for (std::uint64_t poll = 1; poll <= 10 && clock.wait_for_wait_count(waits + poll, 5s); ++poll) {
            clock.advance(100ms);
        }
        // A connect that polls on is stepped to its end, so a wrong driver fails the case and does not hang it.
        if (done.wait_for(5s) != std::future_status::ready) {
            while (done.wait_for(1ms) != std::future_status::ready) clock.advance(100ms);
        }
        done.get();
        base = fake.call_count(kPositionCall);
        return opened;
    }
    ~ConnectedAfw() {
        try {
            driver->set_connected(false);
        } catch (...) {
        }
    }
    int reads() const { return fake.call_count(kPositionCall) - base; }
};

}  // namespace

// Falsified by: touptek_filterwheel_driver.cpp get_position() calling the SDK on every read (two SDK reads
// inside the TTL, not one), or a cache that never expires (no second SDK read after the TTL).
TEST_CASE("ToupTek AFW Filter Wheel Driver - two Position reads inside the TTL cost one SDK call",
          "[touptek][filterwheel][unit][position-cache]") {
    ConnectedAfw wheel;
    wheel.driver->set_position(3);
    CHECK(wheel.driver->get_position() == -1);  // landed: the settle starts
    wheel.clock.advance(kMoveSettle);
    wheel.base = wheel.fake.call_count(kPositionCall);

    CHECK(wheel.driver->get_position() == 3);
    CHECK(wheel.driver->get_position() == 3);
    CHECK(wheel.reads() == 1);

    wheel.clock.advance(kPastTtl);
    CHECK(wheel.driver->get_position() == 3);
    CHECK(wheel.reads() == 2);
}

// Falsified by: touptek_filterwheel_driver.cpp building status_cache_ without the driver's task clock (the frame
// ages on the real clock: the read after advance(100ms) is served from the cache, one SDK read, not two).
TEST_CASE("ToupTek AFW Filter Wheel Driver - the Position TTL follows the injected task clock",
          "[touptek][filterwheel][unit][position-cache][taskclock]") {
    ConnectedAfw wheel;
    CHECK(wheel.driver->get_position() == 0);
    wheel.clock.advance(99ms);
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.reads() == 1);
    wheel.clock.advance(1ms);
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.reads() == 2);
}

// Falsified by: touptek_filterwheel_driver.cpp set_position() without status_cache_.invalidate() after the SDK
// move (the read after the move is served from the pre-move frame: position 0, one SDK read).
TEST_CASE("ToupTek AFW Filter Wheel Driver - a Position read after set_position goes to the SDK",
          "[touptek][filterwheel][unit][position-cache]") {
    ConnectedAfw wheel;
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.driver->get_position() == 0);

    wheel.driver->set_position(4);
    CHECK(wheel.driver->get_position() == -1);  // the SDK's 4, held as moving for the settle: not the cached 0
    CHECK(wheel.reads() == 2);
    wheel.clock.advance(kMoveSettle);
    CHECK(wheel.driver->get_position() == 4);
}

// The connect waits about 300 ms for a settled slot, longer than the TTL, so a stale frame cannot outlive a
// reconnect here; the link-health record can. Two failures before the reconnect and two after must not add up to
// the three that latch the fault. The connect's slot poll reads the SDK directly, never through
// status_cache_: a good slot read through the cache would clear the count and hide a missing reset().
// Falsified by: touptek_filterwheel_driver.cpp connect or disconnect without status_cache_.reset() (the fourth
// failed read in all, the second after the reconnect, throws "communications compromised").
// Passes before the cache exists: it guards the reset once the cache does.
TEST_CASE("ToupTek AFW Filter Wheel Driver - a reconnect clears the Position link-health count",
          "[touptek][filterwheel][unit][position-cache]") {
    ConnectedAfw wheel;
    wheel.fake.throw_from.insert(kPositionCall);
    CHECK_THROWS(wheel.driver->get_position());
    CHECK_THROWS(wheel.driver->get_position());
    wheel.fake.throw_from.erase(kPositionCall);

    wheel.driver->set_connected(false);
    wheel.connect();
    wheel.fake.throw_from.insert(kPositionCall);
    CHECK_THROWS(wheel.driver->get_position());
    try {
        wheel.driver->get_position();
        FAIL("a failed read must throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("communications compromised") == std::string::npos);
    }
    wheel.fake.throw_from.erase(kPositionCall);
}

// Falsified by: touptek_filterwheel_driver.cpp reading Position without the cache's fault threshold (the third
// failed read throws the raw injected failure, not "ToupTek AFW communications compromised"), or serving the
// last good frame after a failed refill (the first failed read returns 0), or dropping its get_link_fault()
// override (decision 0009 rule 5: the latched fault text reads empty).
TEST_CASE("ToupTek AFW Filter Wheel Driver - failed Position reads are not served and latch a link fault",
          "[touptek][filterwheel][unit][position-cache]") {
    ConnectedAfw wheel;
    CHECK(wheel.driver->get_position() == 0);
    wheel.clock.advance(kPastTtl);

    wheel.fake.throw_from.insert(kPositionCall);
    for (int i = 0; i < 2; ++i) {  // below the threshold the raw failure comes through, not the latch
        try {
            wheel.driver->get_position();
            FAIL("a failed read must throw");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(std::string(ex.what()).find("communications compromised") == std::string::npos);
        }
    }
    try {
        wheel.driver->get_position();
        FAIL("third consecutive failure must throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        // Decision 0009 rule 5: get_link_fault() is the one fault text, the one the getter throws.
        REQUIRE_FALSE(wheel.driver->get_link_fault().empty());
        CHECK(std::string(ex.what()).find(wheel.driver->get_link_fault()) != std::string::npos);
    }

    // A good refill clears the latch with no reconnect, and its frame is served again.
    wheel.fake.throw_from.erase(kPositionCall);
    const int before = wheel.reads();
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.driver->get_link_fault().empty());
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.reads() == before + 1);
}

TEST_CASE("ToupTek AFW refuses immediate and deferred moves during a link fault",
          "[touptek][filterwheel][unit][link][4168]") {
    using alpacacore::test::latch_status_fault;
    using alpacacore::test::thrown_by;
    ConnectedAfw wheel;
    if (GENERATE(false, true)) {  // also try while the wheel would hold a move
        wheel.driver->set_connected(false);
        wheel.connect(true);
    }
    wheel.fake.throw_from.insert(kPositionCall);
    const auto fault = latch_status_fault(*wheel.driver, [&] { wheel.driver->get_position(); });
    wheel.fake.throw_from.clear();

    CHECK(thrown_by([&] { wheel.driver->set_position(1); }) == fault);
    wheel.clock.advance(6s);
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 0);
    wheel.driver->set_position(1);
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 1);
}

// Decision 0009 rule 2(b), issue #3253: a latched Position fault that has stood for util::kLinkStalenessBound on the
// task clock is a lost link, found by the next failed read (the driver has no poll).
// Falsified by: touptek_filterwheel_driver.cpp get_position() without lose_link_if_fault_stale_locked() in its catch
// (the fault stands for ever with Connected true), or that function passing link_.mark_lost() another time than
// clock_.now() (a wrong loss stamp), or not closing the wheel at the loss (close_filter_wheel not called), or a
// Connect that leaves the loss reason in get_link_fault().
TEST_CASE("ToupTek AFW Filter Wheel Driver - a Position fault standing for the staleness bound loses the link",
          "[touptek][filterwheel][unit][position-cache][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    using alpacacore::vendor::touptek::consume_link_lost_at_for_testing;
    ConnectedAfw wheel;
    wheel.fake.throw_from.insert(kPositionCall);
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(wheel.driver->get_position());
    }
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound - 1s);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, AlpacaError::DriverException);
    CHECK(wheel.driver->get_connected());  // just under the bound: a fault (rule 1)

    wheel.clock.advance(1s);
    const auto lost_at = wheel.clock.now();
    const int closes = wheel.fake.call_count("close_filter_wheel");
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(wheel.driver->get_connected());
    CHECK(wheel.driver->get_device_state().empty());
    CHECK(wheel.driver->get_link_fault().find("gave no good status reply for 30 s") != std::string::npos);
    CHECK(wheel.fake.call_count("close_filter_wheel") == closes + 1);  // the wheel may still be attached
    require_alpaca_error([&] { wheel.driver->set_position(1); }, AlpacaError::NotConnected);
    wheel.clock.advance(5s);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(consume_link_lost_at_for_testing(*wheel.driver) == lost_at);  // stamped once, at the loss (rule 3)
    CHECK(wheel.fake.call_count("open_filter_wheel_by_id") == 1);       // nothing reopened it (rule 4)

    // The next Connect relinks with a fresh open and clears the reason and the stamp.
    wheel.fake.throw_from.erase(kPositionCall);
    wheel.clock.advance(1s);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, AlpacaError::NotConnected);
    wheel.connect();
    REQUIRE(wheel.driver->get_connected());
    CHECK(wheel.fake.call_count("open_filter_wheel_by_id") == 2);
    CHECK(wheel.driver->get_link_fault().empty());
    CHECK(wheel.driver->get_position() == 0);
}

// Issue #3635: a pulled device can answer its reads from the open handle with success (a pulled AAF reads 0), so the
// refill's device check is what fails; the fault latches and the staleness bound loses the link.
// Falsified by: touptek_filterwheel_driver.cpp fetch_status() without its sdk_.check_device_answers(handle) call
// (Position reads 0 with Connected true for ever).
TEST_CASE("ToupTek AFW Filter Wheel Driver - a pulled wheel latches the fault and is lost after the bound",
          "[touptek][filterwheel][unit][position-cache][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    ConnectedAfw wheel;
    wheel.fake.set_device_pulled(true);
    wheel.clock.advance(150ms);
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        require_alpaca_error([&] { (void)wheel.driver->get_position(); }, AlpacaError::DriverException);
    }
    CHECK(wheel.driver->get_connected());  // a fault first (rule 1)
    CHECK(wheel.driver->get_link_fault().find("E_GEN_FAILURE") != std::string::npos);

    wheel.clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(wheel.driver->get_connected());

    wheel.fake.set_device_pulled(false);
    wheel.connect();
    REQUIRE(wheel.driver->get_connected());
    CHECK(wheel.driver->get_position() == 0);
}

// Issue #3635: a wheel that refuses the firmware read at connect is never checked again.
// Falsified by: touptek_filterwheel_driver.cpp fetch_status() calling sdk_.check_device_answers(handle) without its
// device_check_ guard (every refill fails with NotImplemented and the fault latches).
TEST_CASE("ToupTek AFW Filter Wheel Driver - a wheel that refuses the device check at connect is read without it",
          "[touptek][filterwheel][unit][position-cache][link]") {
    ConnectedAfw wheel;
    wheel.driver->set_connected(false);
    wheel.fake.refuses_device_check = true;
    wheel.connect();
    REQUIRE(wheel.driver->get_connected());
    const int checks = wheel.fake.call_count("check_device_answers");
    for (int i = 0; i < 4; ++i) {
        wheel.clock.advance(150ms);
        CHECK(wheel.driver->get_position() == 0);
    }
    CHECK(wheel.fake.call_count("check_device_answers") == checks);
    CHECK(wheel.driver->get_link_fault().empty());
}

// Falsified by: touptek_filterwheel_driver.cpp set_connected(false) returning early on a lost link (Connected already
// reads false), so the kept loss reason outlives the Disconnect (decision 0009 rule 5); or a Connect that does not
// consume the loss stamp (link_.begin_connect(): the stamp kept across the Disconnect is still there after it).
TEST_CASE("ToupTek AFW Filter Wheel Driver - a Disconnect of a lost wheel clears the loss reason and Connect the stamp",
          "[touptek][filterwheel][unit][position-cache][link]") {
    ConnectedAfw wheel;
    wheel.fake.throw_from.insert(kPositionCall);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(wheel.driver->get_position());
    }
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(wheel.driver->get_link_fault().empty());
    const int closes = wheel.fake.call_count("close_filter_wheel");

    wheel.driver->set_connected(false);
    CHECK(wheel.driver->get_link_fault().empty());
    CHECK(wheel.fake.call_count("close_filter_wheel") == closes);  // closed once, at the loss
    wheel.fake.throw_from.erase(kPositionCall);
    wheel.connect();  // the stamp outlived the Disconnect (decision 0009 Alternative E); this Connect consumes it
    REQUIRE(wheel.driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::touptek::consume_link_lost_at_for_testing(*wheel.driver).has_value());
}

// Falsified by: touptek_filterwheel_driver.cpp lose_link_if_fault_stale_locked() letting a close_filter_wheel failure
// escape (the loss would surface as the close error, not NotConnected), or not marking the link lost before the close.
TEST_CASE("ToupTek AFW Filter Wheel Driver - a failing close at the loss does not undo the loss",
          "[touptek][filterwheel][unit][position-cache][link]") {
    ConnectedAfw wheel;
    wheel.fake.throw_from.insert(kPositionCall);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(wheel.driver->get_position());
    }
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound);
    wheel.fake.throw_from.insert("close_filter_wheel");
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wheel.driver->get_connected());
    CHECK_FALSE(wheel.driver->get_link_fault().empty());
    wheel.fake.throw_from.erase("close_filter_wheel");
}

// A read that began before a Disconnect finds a stale fault after it: the loss is refused and the next Connect is
// clean. Order, by signals and not by sleeps (#3443): the read waits inside the SDK call holding the cache and I/O
// locks; the Disconnect closes the link word and is held by the hook before it resets the status cache (the reset
// clears the fault, so a reset that ran first would leave the refused-loss branch unreached); only then the read fails.
// Falsified by: link_epoch.h mark_lost() storing the reason before its CAS check on the captured word
// (a refused loss leaves the old session's reason on the new one: the read says NotConnected, not DriverException).
TEST_CASE("ToupTek AFW Filter Wheel Driver - a stale fault met by a read from before a relink keeps the new link",
          "[touptek][filterwheel][unit][position-cache][link]") {
    ConnectedAfw wheel;
    wheel.fake.throw_from.insert(kPositionCall);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(wheel.driver->get_position());
    }
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound);
    std::atomic<bool> release_read{false};
    std::atomic<bool> link_closed{false};
    std::atomic<bool> release_disconnect{false};
    wheel.fake.before_call = [&](const std::string& fn) {  // the read holds the cache and I/O locks until released
        if (fn == kPositionCall) (void)alpacacore::test::wait_until([&] { return release_read.load(); });
    };
    alpacacore::vendor::touptek::seams_for_testing(*wheel.driver).after_link_closed.set([&] {
        link_closed.store(true);
        (void)alpacacore::test::wait_until([&] { return release_disconnect.load(); });
    });
    const int before = wheel.fake.call_count(kPositionCall);
    auto read = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { (void)wheel.driver->get_position(); });
    });
    const bool in_call = alpacacore::test::wait_until([&] { return wheel.fake.call_count(kPositionCall) > before; });
    auto disconnect = std::async(std::launch::async, [&] { wheel.driver->set_connected(false); });
    const bool closed = in_call && alpacacore::test::wait_until([&] { return link_closed.load(); });
    release_read.store(true);
    CHECK(read.get() == alpacacore::AlpacaError::DriverException);  // not the loss: that link was already gone
    release_disconnect.store(true);
    disconnect.get();
    REQUIRE(in_call);
    REQUIRE(closed);
    wheel.fake.before_call = nullptr;
    alpacacore::vendor::touptek::seams_for_testing(*wheel.driver).after_link_closed.set(nullptr);
    wheel.fake.throw_from.erase(kPositionCall);
    wheel.connect();
    CHECK(wheel.driver->get_connected());
    CHECK(wheel.driver->get_link_fault().empty());
}

// Falsified by: touptek_filterwheel_driver.cpp caching a -1 frame (the second poll is served -1 from the cache:
// one SDK read for two polls), or mapping -1 to a slot (Position reads 0, not the ASCOM moving sentinel).
TEST_CASE("ToupTek AFW Filter Wheel Driver - Position reads -1 while moving and the move end is seen at once",
          "[touptek][filterwheel][unit][position-cache]") {
    ConnectedAfw wheel;
    wheel.driver->set_position(4);
    wheel.fake.wheel_position_script = {-1, -1, 4};  // after the move command, which clears any script
    wheel.base = wheel.fake.call_count(kPositionCall);

    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.driver->get_position() == -1);  // no sleep: the slot read is seen at once and starts the settle
    CHECK(wheel.reads() == 3);
    wheel.clock.advance(kMoveSettle);
    CHECK(wheel.driver->get_position() == 4);
}

// Falsified by: touptek_filterwheel_driver.cpp judge_move_locked() ending a move at its first slot read (Position
// reads the slot at once), or timing the settle from set_position() rather than the slot read (Position reads 4
// 1 s after the slot read), or ending the settle on a -1 read.
TEST_CASE("ToupTek AFW Filter Wheel Driver - a landed move reads -1 until the wheel has centred",
          "[touptek][filterwheel][unit][move-settle]") {
    // The rig AFW-M reports the slot before its back-and-forth centring ends, and a move sent then loses its
    // position (#3420, 2026-12-18): Position holds -1 (moving) for kMoveSettle from the first slot read.
    ConnectedAfw wheel;
    wheel.driver->set_position(4);
    wheel.fake.wheel_position_script = {-1, -1, 4};
    CHECK(wheel.driver->get_position() == -1);
    wheel.clock.advance(1s);
    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.driver->get_position() == -1);  // the slot read: the settle starts here, not at the move
    wheel.clock.advance(kMoveSettle - 1ms);
    CHECK(wheel.driver->get_position() == -1);
    wheel.clock.advance(1ms);
    CHECK(wheel.driver->get_position() == 4);
    CHECK(wheel.driver->get_position() == 4);  // the move is over: no settle again
}

// --- A move that never lands (#3420) ---
// The AFW can drop the first move after an open: the SDK then reads -1 for ever. The driver gives a move 15 s, then
// Position raises the failure until the next accepted move or a reconnect (the failed-async rule).

namespace {

// Position's error text, checked to be a DriverException; empty when the read returns.
std::string position_failure(const alpacacore::FilterWheelDriver& driver) {
    std::string message;
    const int code = alpacacore::test::error_code_of([&] { (void)driver.get_position(); }, &message);
    if (code == 0) return {};
    CHECK(code == alpacacore::AlpacaError::DriverException);
    return message;
}

constexpr const char* kStuckMoveText =
    "Filter wheel move to position 3 did not finish within 15 s; disconnect and connect the wheel, then move it again";

}  // namespace

TEST_CASE("ToupTek AFW Filter Wheel Driver - a move inside the open settle is held until it ends",
          "[touptek][filterwheel][unit][stuck-move]") {
    // The rig AFW-M dropped a move sent within seconds of Toupcam_Open although it read slot 0 and its home read
    // settled at once (#3420). Connect must stay under ConformU's 5 s, so the driver holds the move instead.
    ConnectedAfw wheel;
    wheel.fake.wheel_clock = [&] { return wheel.clock.now(); };
    wheel.fake.wheel_busy_after_open = 5900ms;
    wheel.fake.wheel_slot_count = 7;  // the AFW-M; each reconnect below publishes it
    for (int target : {4, 5, 3, 6}) {
        wheel.driver->set_connected(false);
        const auto before = wheel.clock.now();
        wheel.connect(true);
        CHECK(wheel.clock.now() - before < 1s);
        const int sends = wheel.fake.call_count("set_filter_wheel_position");
        CHECK(wheel.driver->get_position() == -1);  // no move held: the open settle itself (#3913)
        wheel.driver->set_position(target);
        CHECK(wheel.fake.call_count("set_filter_wheel_position") == sends);
        wheel.clock.advance(kPastTtl);
        CHECK(wheel.driver->get_position() == -1);  // held
        wheel.clock.advance(6s);
        CHECK(wheel.driver->get_position() == -1);  // the refill sends it
        CHECK(wheel.fake.call_count("set_filter_wheel_position") == sends + 1);
        wheel.clock.advance(kPastTtl);
        CHECK(wheel.driver->get_position() == -1);  // landed: the move settle
        wheel.clock.advance(kMoveSettle);
        CHECK(wheel.driver->get_position() == target);
    }
}

// Issue #3913: right after an open the SDK reads slot 0 wherever the wheel sits, and Position passed that on.
// Falsified by: touptek_filterwheel_driver.cpp fetch_status() reporting the read made inside the open settle (Position
// reads 0), sampling the settle after the read instead of before it (the read that straddles its end reads 0), or
// get_position() caching the -1 (the first Position after the settle is still -1).
TEST_CASE("ToupTek AFW Filter Wheel Driver - Position reads -1 inside the open settle, then the slot of a new read",
          "[touptek][filterwheel][unit][open-settle]") {
    ConnectedAfw wheel;
    wheel.driver->set_connected(false);
    wheel.connect(true);
    wheel.fake.wheel_position_script = {0};
    CHECK(wheel.driver->get_position() == -1);
    wheel.clock.advance(5500ms);
    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.reads() == 2);  // the wheel is still read: a lost one is found inside the settle too

    SECTION("a read after the settle is the slot") {
        wheel.clock.advance(500ms);
        wheel.fake.wheel_position_script = {3};
        CHECK(wheel.driver->get_position() == 3);  // at once, not a TTL later
        CHECK(wheel.reads() == 3);
    }
    SECTION("a read that starts inside the settle and ends after it is not the slot") {
        std::atomic<bool> armed{true};
        wheel.fake.before_call = [&](const std::string& fn) {
            if (fn == kPositionCall && armed.exchange(false)) wheel.clock.advance(1s);
        };
        wheel.clock.advance(kPastTtl);
        CHECK(wheel.driver->get_position() == -1);
        wheel.fake.before_call = nullptr;
        wheel.fake.wheel_position_script = {3};
        CHECK(wheel.driver->get_position() == 3);
    }
    SECTION("a reconnect starts a new settle") {
        wheel.clock.advance(1s);
        CHECK(wheel.driver->get_position() == 0);
        wheel.driver->set_connected(false);
        wheel.connect(true);
        CHECK(wheel.driver->get_position() == -1);
    }
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a held move the SDK refuses fails Position",
          "[touptek][filterwheel][unit][stuck-move]") {
    ConnectedAfw wheel;
    wheel.driver->set_connected(false);
    wheel.connect(true);
    wheel.driver->set_position(3);
    wheel.fake.throw_from.insert("set_filter_wheel_position");
    wheel.clock.advance(7s);
    CHECK(position_failure(*wheel.driver).rfind("Filter wheel move to position 3 failed", 0) == 0);
    CHECK(wheel.driver->get_connected());
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a move that never lands fails Position at its deadline",
          "[touptek][filterwheel][unit][stuck-move]") {
    ConnectedAfw wheel;
    wheel.fake.wheel_dropped_moves = 1;
    wheel.driver->set_position(3);
    CHECK(wheel.driver->get_position() == -1);
    wheel.clock.advance(15s - 1ms);
    CHECK(wheel.driver->get_position() == -1);

    wheel.clock.advance(1ms);
    CHECK(position_failure(*wheel.driver) == kStuckMoveText);
    // Kept: raised again, and the wheel is still connected and healthy.
    wheel.clock.advance(60s);
    CHECK(position_failure(*wheel.driver) == kStuckMoveText);
    CHECK(wheel.driver->get_connected());
    CHECK(wheel.driver->get_link_fault().empty());
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - the next accepted move clears a failed one",
          "[touptek][filterwheel][unit][stuck-move]") {
    ConnectedAfw wheel;
    wheel.fake.wheel_dropped_moves = 1;
    wheel.driver->set_position(3);
    wheel.clock.advance(15s);
    REQUIRE(position_failure(*wheel.driver) == kStuckMoveText);

    SECTION("another slot lands") {
        wheel.driver->set_position(2);
        CHECK(wheel.driver->get_position() == -1);  // landed: the move settle
        wheel.clock.advance(kMoveSettle);
        CHECK(wheel.driver->get_position() == 2);
    }
    SECTION("the same slot is a no-op in the SDK and fails again at its own deadline") {
        wheel.driver->set_position(3);
        CHECK(wheel.driver->get_position() == -1);
        wheel.clock.advance(15s - 1ms);
        CHECK(wheel.driver->get_position() == -1);
        wheel.clock.advance(1ms);
        CHECK(position_failure(*wheel.driver) == kStuckMoveText);
    }
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a move the SDK refuses keeps the earlier failure",
          "[touptek][filterwheel][unit][stuck-move]") {
    ConnectedAfw wheel;
    wheel.fake.wheel_dropped_moves = 1;
    wheel.driver->set_position(3);
    wheel.clock.advance(15s);
    REQUIRE(position_failure(*wheel.driver) == kStuckMoveText);

    wheel.fake.throw_from.insert("set_filter_wheel_position");
    require_alpaca_error([&] { wheel.driver->set_position(2); }, alpacacore::AlpacaError::DriverException);
    CHECK(position_failure(*wheel.driver) == kStuckMoveText);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a reconnect clears a failed move and a running deadline",
          "[touptek][filterwheel][unit][stuck-move]") {
    ConnectedAfw wheel;
    wheel.fake.wheel_dropped_moves = 1;
    wheel.driver->set_position(3);
    SECTION("failed") {
        wheel.clock.advance(15s);
        REQUIRE(position_failure(*wheel.driver) == kStuckMoveText);
    }
    SECTION("still inside its deadline") { CHECK(wheel.driver->get_position() == -1); }
    wheel.driver->set_connected(false);
    wheel.connect();
    wheel.clock.advance(20s);
    wheel.fake.wheel_position_script = {-1, 0};  // a moving frame the old deadline must not judge
    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.driver->get_position() == 0);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a landed move ends its deadline",
          "[touptek][filterwheel][unit][stuck-move]") {
    ConnectedAfw wheel;
    wheel.driver->set_position(4);
    CHECK(wheel.driver->get_position() == -1);  // landed: the move settle
    wheel.clock.advance(kMoveSettle);
    CHECK(wheel.driver->get_position() == 4);
    wheel.clock.advance(20s);
    wheel.fake.wheel_position_script = {-1, 4};  // turned by hand, or by its own button: no move of ours
    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.driver->get_position() == 4);
}

// The failure is raised after the device read, so a wheel that is then unplugged still becomes a lost link.
TEST_CASE("ToupTek AFW Filter Wheel Driver - a failed move does not hide a lost link",
          "[touptek][filterwheel][unit][stuck-move][link]") {
    ConnectedAfw wheel;
    wheel.fake.wheel_dropped_moves = 1;
    wheel.driver->set_position(3);
    wheel.clock.advance(15s);
    REQUIRE(position_failure(*wheel.driver) == kStuckMoveText);

    wheel.fake.throw_from.insert(kPositionCall);
    for (int i = 0; i < 3; ++i) CHECK_THROWS(wheel.driver->get_position());  // the third latches the fault
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wheel.driver->get_connected());
}

// Decision 0016: a member that needs no device access never waits behind a Position refill.
// Falsified by: touptek_filterwheel_driver.cpp get_position() holding mutex_ across the SDK read (get_names()
// waits the whole 400 ms delay).
TEST_CASE("ToupTek AFW Filter Wheel Driver - get_names does not wait behind a slow Position refill",
          "[touptek][filterwheel][unit][position-cache][timing]") {
    ConnectedAfw wheel;
    auto slow = std::make_shared<std::atomic<bool>>(false);
    wheel.fake.before_call = [slow](const std::string& fn) {
        if (slow->load() && fn == kPositionCall) std::this_thread::sleep_for(400ms);
    };
    slow->store(true);
    auto refill = std::async(std::launch::async, [&] { return wheel.driver->get_position(); });
    for (int i = 0; i < 500 && wheel.reads() == 0; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(wheel.reads() == 1);

    const auto start = std::chrono::steady_clock::now();
    CHECK(wheel.driver->get_names().size() == 5);
    CHECK(wheel.driver->get_name() == "ToupTek FakeAFW");
    CHECK(std::chrono::steady_clock::now() - start < 150ms);
    refill.get();
    slow->store(false);
}

// A move command that throws leaves the cached frame untrusted.
// Falsified by: touptek_filterwheel_driver.cpp set_position() skipping status_cache_.invalidate() when the SDK
// move throws (the read after the failed move is served from the old frame: no second SDK read).
TEST_CASE("ToupTek AFW Filter Wheel Driver - a failed set_position invalidates the cached Position",
          "[touptek][filterwheel][unit][position-cache]") {
    ConnectedAfw wheel;
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.driver->get_position() == 0);
    REQUIRE(wheel.reads() == 1);

    wheel.fake.throw_from.insert("set_filter_wheel_position");
    require_alpaca_error([&] { wheel.driver->set_position(3); }, alpacacore::AlpacaError::DriverException);
    wheel.fake.throw_from.erase("set_filter_wheel_position");
    CHECK(wheel.driver->get_position() == 0);
    CHECK(wheel.reads() == 2);
}

// Decision 0016 rules 1 and 4: the connect (open and handshake) runs off the state lock.
// Falsified by: touptek_filterwheel_driver.cpp set_connected(true) holding mutex_ across open_filter_wheel_by_id
// (get_names() and get_name() wait the whole 400 ms open).
TEST_CASE("ToupTek AFW Filter Wheel Driver - get_names does not wait behind a held connect",
          "[touptek][filterwheel][unit][position-cache][timing]") {
    alpacacore::test::FakeToupTekSDK fake;
    alpacacore::test::FakeToupTekSDK::ToupFilterWheelInfo info;
    info.id = "fake-afw-0";
    info.name = "FakeAFW";
    info.model_name = "AFW-M";
    fake.wheels.push_back(info);
    fake.before_call = [](const std::string& fn) {
        if (fn == "open_filter_wheel_by_id") std::this_thread::sleep_for(400ms);
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake);
    auto connect = std::async(std::launch::async, [&] { driver->set_connected(true); });
    for (int i = 0; i < 500 && fake.call_count("open_filter_wheel_by_id") == 0; ++i) {
        std::this_thread::sleep_for(2ms);
    }
    REQUIRE(fake.call_count("open_filter_wheel_by_id") == 1);

    const auto start = std::chrono::steady_clock::now();
    CHECK_NOTHROW(driver->get_names());
    CHECK_NOTHROW(driver->get_name());
    CHECK(std::chrono::steady_clock::now() - start < 150ms);
    connect.get();
    driver->set_connected(false);
}

// Falsified by: touptek_filterwheel_driver.cpp set_connected(false) not calling slots_.clear_slot_count(), so a
// Disconnect keeps the slot count and a names list of another length is still refused.
TEST_CASE("ToupTek AFW Filter Wheel Driver - Names follow the slot count only while connected",
          "[touptek][filterwheel][unit]") {
    ConnectedAfw wheel;  // 5 slots
    REQUIRE(wheel.driver->get_names().size() == 5);

    const auto before = wheel.driver->get_names();
    require_alpaca_error([&] { wheel.driver->set_names({"L", "R"}); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(wheel.driver->get_names() == before);

    wheel.driver->set_names({"LRGBH"});
    CHECK(wheel.driver->get_names() == std::vector<std::string>{"L", "R", "G", "B", "H"});

    wheel.driver->set_connected(false);
    REQUIRE_NOTHROW(wheel.driver->set_names({"L", "R"}));
    REQUIRE_NOTHROW(wheel.driver->set_focus_offsets({1, 2, 3}));
    CHECK(wheel.driver->get_names() == std::vector<std::string>{"L", "R"});
    CHECK(wheel.driver->get_focus_offsets() == std::vector<int>{1, 2, 3});
}

// --- Line coverage (#2892): each case reaches its lines through FakeToupTekSDK ---

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::wait_until;
using alpacacore::test::worker_code_of;

alpacacore::test::FakeToupTekSDK::ToupFilterWheelInfo fake_wheel() {
    alpacacore::test::FakeToupTekSDK::ToupFilterWheelInfo wheel;
    wheel.id = "fake-afw-0";
    wheel.name = "FakeAFW";
    wheel.model_name = "AFW-M";
    return wheel;
}

// set_connected(true) on a worker, stepping the 100 ms slot polls on the fake clock until it returns; the
// Alpaca code it threw (its text in @p message), 0 when it connected.
int connect_stepping(alpacacore::FilterWheelDriver& driver, alpacacore::test::FakeTaskClock& clock,
                     std::string* message = nullptr) {
    auto done = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { driver.set_connected(true); }, message);
    });
    while (done.wait_for(1ms) != std::future_status::ready) clock.advance(100ms);
    const int code = done.get();
    clock.advance(6s);  // past the open settle (#3420), so a move is sent at once
    return code;
}

}  // namespace

TEST_CASE("ToupTek AFW Filter Wheel Driver - the destructor of a connected wheel whose close throws does not throw",
          "[touptek][filterwheel][unit][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
    REQUIRE(connect_stepping(*driver, clock) == 0);
    fake.fail_from("close_filter_wheel");
    driver.reset();  // a throw out of the destructor would terminate the run
    CHECK(fake.call_count("close_filter_wheel") == 1);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - the connected UniqueID is built from the wheel's SDK id",
          "[touptek][filterwheel][unit][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(4, 0, fake, clock);
    CHECK(driver->get_unique_id() == "TOUPTEK_AFW_4");
    REQUIRE(connect_stepping(*driver, clock) == 0);
    CHECK(driver->get_unique_id() == "TOUPTEK_AFW_fake-afw-0");
    driver->set_connected(false);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - an SDK version the library cannot name is no version",
          "[touptek][filterwheel][unit][coverage]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0, fake);
    fake.sdk_version = "unknown";
    CHECK(driver->get_device_sdk_version() == std::nullopt);
    fake.sdk_version = "";
    CHECK(driver->get_device_sdk_version() == std::nullopt);
    fake.sdk_version = "60.31488.20260519";
    CHECK(driver->get_device_sdk_version() == std::optional<std::string>("60.31488.20260519"));
}

TEST_CASE("FakeToupTekSDK via LockedToupTekSDK - filter wheel version hooks return during open",
          "[touptek][filterwheel][unit][timing]") {
    alpacacore::test::Latch open;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    std::optional<std::string> expected;
    SECTION("a known library version") {
        fake.sdk_version = "60.31488.20260519";
        expected = fake.sdk_version;
    }
    SECTION("an unknown library version") { fake.sdk_version = "unknown"; }

    fake.before_call = [&](const std::string& name) {
        if (name == "open_filter_wheel_by_id") open.block();
    };
    alpacacore::test::LockedToupTekSDK sdk(fake);
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0, sdk);
    CHECK(driver->get_device_sdk_version() == expected);

    auto connect = std::async(std::launch::async, [&] { driver->set_connected(true); });
    REQUIRE(open.wait_entered());
    const auto start = std::chrono::steady_clock::now();
    const auto firmware = driver->get_device_firmware();
    const auto version = driver->get_device_sdk_version();
    const auto elapsed = std::chrono::steady_clock::now() - start;
    CHECK(elapsed < 100ms);
    CHECK_FALSE(firmware.has_value());
    CHECK(version == expected);
    CHECK(fake.call_count("get_filter_wheel_slot_count") == 0);
    open.release();
    REQUIRE_NOTHROW(connect.get());
    CHECK(driver->get_connected());
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a sync Disconnect before an async connect runs keeps the wheel down",
          "[touptek][filterwheel][unit][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);

    // Park the async connect's thread in its first log line, before it reaches set_connected(true): the window
    // where only AsyncConnectable knows a connect is in flight.
    alpacacore::test::Latch parked;
    const auto previous_sink = alpacacore::logging::get_log_sink();
    const auto previous_level = alpacacore::logging::get_log_level();
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Trace);
    alpacacore::logging::set_log_sink(
        [&parked](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
            if (message == "run_connection_task: entry connect=true") parked.block();
        });
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->set_connected(false);  // recorded against the in-flight connect, returns at once
    parked.release();
    alpacacore::logging::set_log_sink(previous_sink);
    alpacacore::logging::set_log_level(previous_level);
    REQUIRE(entered);

    // Step the clock: a connect that wrongly ran waits on its slot polls.
    REQUIRE(wait_until([&] {
        clock.advance(100ms);
        return !driver->get_connecting();
    }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("open_filter_wheel_by_id") == 0);  // the newer Disconnect superseded the connect
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a Disconnect during the sync connect's homing poll keeps the wheel down",
          "[touptek][filterwheel][unit][taskclock][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    fake.wheel_position_script = {-1, 0, 0, 0};  // moving, then three settled reads
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);

    auto connect = std::async(std::launch::async, [&] { return worker_code_of([&] { driver->set_connected(true); }); });
    // The first slot poll is parked on the clock: the wheel is open, connected_ is still false and
    // waiting_for_slot_ is set, so only the driver's own gate can see the connect.
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    auto disconnect =
        std::async(std::launch::async, [&] { return worker_code_of([&] { driver->set_connected(false); }); });
    // Recorded at once, without waiting out the slot wait that holds transition_mutex_.
    CHECK(disconnect.wait_for(5s) == std::future_status::ready);
    CHECK(fake.call_count("get_filter_wheel_position") == 0);  // still inside the first slot poll

    // Step the slot wait to its end (also on failure, so neither worker is left waiting on the clock).
    REQUIRE(wait_until([&] {
        clock.advance(100ms);
        return connect.wait_for(1ms) == std::future_status::ready &&
               disconnect.wait_for(0ms) == std::future_status::ready;
    }));
    CHECK(disconnect.get() == 0);
    CHECK(connect.get() == 0);  // superseded, not failed
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("close_filter_wheel") == 1);
    CHECK(fake.ref_count("fake-afw-0") == 0);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a wheel that reports no slots fails the connect and closes",
          "[touptek][filterwheel][unit][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    fake.wheel_slot_count = 0;
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
    CHECK(connect_stepping(*driver, clock) == AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.ref_count("fake-afw-0") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
}

// --- The wheel's own turn after the open (#4153) ---

TEST_CASE("ToupTek AFW Filter Wheel Driver - a wheel that turns after the open does not hold the connect",
          "[touptek][filterwheel][unit][taskclock][open-turn]") {
    // The newer AFW (USB 0547:bf11) turns to slot 0 on each open and reads -1 for 5.7 s (#4119).
    ConnectedAfw wheel;
    wheel.driver->set_connected(false);
    wheel.fake.wheel_clock = [&] { return wheel.clock.now(); };
    wheel.fake.wheel_turn_after_open = 5715ms;
    const auto opened = wheel.connect_turning();
    CHECK(wheel.driver->get_connected());
    CHECK(wheel.clock.now() - opened < 2s);  // ConformU allows a Connect 5 s
    CHECK(wheel.driver->get_position() == -1);

    wheel.clock.advance(opened + 5700ms - wheel.clock.now());
    CHECK(wheel.driver->get_position() == -1);
    wheel.clock.advance(100ms);
    CHECK(wheel.driver->get_position() == -1);  // the first slot read: it still centres
    wheel.clock.advance(kMoveSettle - 1ms);
    CHECK(wheel.driver->get_position() == -1);
    wheel.clock.advance(1ms);
    CHECK(wheel.driver->get_position() == 0);
}

// Only a wheel that turns on its own after the open holds a move: one that replaces the driver's own move goes out at
// once.
TEST_CASE("ToupTek AFW Filter Wheel Driver - a move that replaces one in flight is sent at once",
          "[touptek][filterwheel][unit][taskclock]") {
    ConnectedAfw wheel;
    wheel.driver->set_position(2);
    REQUIRE(wheel.fake.call_count("set_filter_wheel_position") == 1);
    wheel.driver->set_position(3);
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 2);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a move sent while the wheel turns after the open is held until it settles",
          "[touptek][filterwheel][unit][taskclock][open-turn]") {
    // The turn outlasts the 6 s open settle, so only the turn itself can hold the move.
    ConnectedAfw wheel;
    wheel.driver->set_connected(false);
    wheel.fake.wheel_clock = [&] { return wheel.clock.now(); };
    wheel.fake.wheel_turn_after_open = 8s;
    const auto opened = wheel.connect_turning();
    wheel.driver->set_position(2);
    wheel.clock.advance(opened + 7s - wheel.clock.now());
    CHECK(wheel.driver->get_position() == -1);
    wheel.driver->set_position(3);  // replaces the held one, and is held too
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 0);

    wheel.clock.advance(1s);
    CHECK(wheel.driver->get_position() == -1);  // the first slot read
    wheel.clock.advance(kMoveSettle - 1ms);
    CHECK(wheel.driver->get_position() == -1);
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 0);
    wheel.clock.advance(1ms);
    CHECK(wheel.driver->get_position() == -1);  // the refill sends the move
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 1);
    CHECK(wheel.driver->get_position() == -1);  // landed: the move settle
    wheel.clock.advance(kMoveSettle);
    CHECK(wheel.driver->get_position() == 3);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a wheel that never reads a slot fails Position 15 s after the open",
          "[touptek][filterwheel][unit][taskclock][coverage][open-turn]") {
    constexpr const char* kNoSlotText =
        "Filter wheel did not report a slot within 15 s of connecting; check that the wheel turns freely, then "
        "disconnect and connect it";
    ConnectedAfw wheel;
    wheel.driver->set_connected(false);
    wheel.fake.wheel_clock = [&] { return wheel.clock.now(); };
    wheel.fake.wheel_turn_after_open = 1h;
    const int before = wheel.fake.call_count(kPositionCall);
    const auto opened = wheel.connect_turning();
    CHECK(wheel.base - before == 10);  // the connect's own polls
    CHECK(wheel.driver->get_connected());
    const bool move_held = GENERATE(false, true);
    if (move_held) wheel.driver->set_position(3);
    wheel.clock.advance(opened + 15s - 1ms - wheel.clock.now());
    CHECK(wheel.driver->get_position() == -1);
    wheel.clock.advance(1ms);
    CHECK(position_failure(*wheel.driver) == kNoSlotText);
    wheel.clock.advance(kPastTtl);
    CHECK(position_failure(*wheel.driver) == kNoSlotText);           // kept
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 0);  // a held move is dropped with the turn
    CHECK(wheel.driver->get_connected());

    // A reconnect clears it.
    wheel.driver->set_connected(false);
    wheel.fake.wheel_turn_after_open = 0ms;
    wheel.connect();
    CHECK(wheel.driver->get_position() == 0);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a connected slot past the last is InvalidValue",
          "[touptek][filterwheel][unit][coverage]") {
    ConnectedAfw wheel;  // five slots
    require_alpaca_error([&] { wheel.driver->set_position(5); }, AlpacaError::InvalidValue);
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 0);
    wheel.driver->set_position(4);
    CHECK(wheel.fake.call_count("set_filter_wheel_position") == 1);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - the connect refuses a missing, unknown or unnamed wheel",
          "[touptek][filterwheel][unit][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    {
        auto none = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0, fake, clock);
        CHECK(connect_stepping(*none, clock) == AlpacaError::NotConnected);
    }
    fake.wheels.push_back(fake_wheel());
    auto unknown = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "no-such-wheel", fake, clock);
    CHECK(connect_stepping(*unknown, clock) == AlpacaError::NotConnected);
    auto past_end = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 1, fake, clock);
    CHECK(connect_stepping(*past_end, clock) == AlpacaError::InvalidValue);
    auto negative = alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, -1, fake, clock);
    CHECK(connect_stepping(*negative, clock) == AlpacaError::InvalidValue);
    auto unnamed = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "", fake, clock);
    CHECK(connect_stepping(*unnamed, clock) == AlpacaError::InvalidValue);
    CHECK(fake.call_count("open_filter_wheel_by_id") == 0);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a move that waits out a disconnect for the I/O lock is NotConnected",
          "[touptek][filterwheel][unit][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
    REQUIRE(connect_stepping(*driver, clock) == 0);

    // The seam runs after the move passed its checks under the state lock and before it takes the I/O lock: a
    // whole disconnect lands there, so the move must find the wheel closed under the I/O lock (#2037).
    int disconnects = 0;
    alpacacore::vendor::touptek::seams_for_testing(*driver).move_io_wait.set([&] {
        if (disconnects++ == 0) driver->set_connected(false);
    });
    std::string message;
    CHECK(error_code_of([&] { driver->set_position(2); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Filter wheel not connected");
    CHECK(disconnects == 1);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("set_filter_wheel_position") == 0);  // the closed wheel was never moved
    CHECK(fake.ref_count("fake-afw-0") == 0);
}

TEST_CASE("ToupTek AFW Filter Wheel Driver - a Position refill that waits out a disconnect is NotConnected",
          "[touptek][filterwheel][unit][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    alpacacore::test::Latch move;
    std::atomic<bool> hold{false};
    fake.before_call = [&](const std::string& fn) {
        if (fn == "set_filter_wheel_position" && hold.exchange(false)) move.block();
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
    REQUIRE(connect_stepping(*driver, clock) == 0);

    hold = true;
    auto holder = std::async(std::launch::async, [&] { return worker_code_of([&] { driver->set_position(1); }); });
    REQUIRE(move.wait_entered());  // the move holds the I/O lock inside the SDK call
    const auto now_calls = clock.now_calls();
    const int reads = fake.call_count("get_filter_wheel_position");
    auto reader = std::async(std::launch::async, [&] { return worker_code_of([&] { (void)driver->get_position(); }); });
    // The refill reads the cache clock under the cache mutex, then waits for the I/O lock.
    REQUIRE(clock.wait_for_now_calls(now_calls + 1, 5s));
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    move.release();

    CHECK(holder.get() == 0);
    CHECK(reader.get() == AlpacaError::NotConnected);
    disconnect.get();
    CHECK(fake.call_count("get_filter_wheel_position") == reads);  // the closed wheel was never read
    CHECK(fake.ref_count("fake-afw-0") == 0);
}

// --- Mutation survivors (#2959) ---

namespace {

// Parks the async connect's thread in its first log line, before it reaches set_connected(true).
class ParkConnectTask {
public:
    ParkConnectTask()
        : previous_sink_(alpacacore::logging::get_log_sink()), previous_level_(alpacacore::logging::get_log_level()) {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Trace);
        alpacacore::logging::set_log_sink([this](alpacacore::logging::LogLevel, std::string_view, std::string_view m) {
            if (m == "run_connection_task: entry connect=true") latch_.block();
        });
    }
    ~ParkConnectTask() { restore(); }
    ParkConnectTask(const ParkConnectTask&) = delete;
    ParkConnectTask& operator=(const ParkConnectTask&) = delete;
    bool wait_entered() { return latch_.wait_entered(); }
    void release() {
        latch_.release();
        restore();
    }

private:
    void restore() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    alpacacore::test::Latch latch_;
    alpacacore::logging::LogSink previous_sink_;
    alpacacore::logging::LogLevel previous_level_;
};

}  // namespace

// Falsified by: touptek_filterwheel_driver.cpp:97 treating an empty filterwheelId as a name (TOUPTEK_AFW_ with no
// suffix).
TEST_CASE("ToupTek AFW Filter Wheel Driver - an empty wheel id names the UniqueID by device number",
          "[touptek][filterwheel][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(3, "", fake);
    CHECK(driver->get_unique_id() == "TOUPTEK_AFW_3");
}

// Falsified by: touptek_filterwheel_driver.cpp:144 the disconnect gate's `connected_.load()` replaced with false (a
// sync Disconnect during a no-op connect returns without closing the wheel).
TEST_CASE("ToupTek AFW Filter Wheel Driver - a sync Disconnect during an in-flight no-op connect disconnects at once",
          "[touptek][filterwheel][unit]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
    REQUIRE(connect_stepping(*driver, clock) == 0);

    ParkConnectTask parked;
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->set_connected(false);
    const bool connected_after = driver->get_connected();
    parked.release();
    REQUIRE(entered);
    CHECK_FALSE(connected_after);
    CHECK(fake.call_count("close_filter_wheel") == 1);

    REQUIRE(wait_until([&] {
        clock.advance(100ms);
        return !driver->get_connecting();
    }));
    CHECK_FALSE(driver->get_connected());  // the recorded Disconnect also stops the connect task
}

// Falsified by: touptek_filterwheel_driver.cpp:210 the slot-wait flag left set after a good connect (the second
// Disconnect is recorded as pending and drops the next connect).
TEST_CASE("ToupTek AFW Filter Wheel Driver - a repeated Disconnect after a connect does not drop the next connect",
          "[touptek][filterwheel][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
    REQUIRE(connect_stepping(*driver, clock) == 0);
    driver->set_connected(false);
    driver->set_connected(false);
    CHECK(connect_stepping(*driver, clock) == 0);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Falsified by: touptek_filterwheel_driver.cpp:243 the slot-wait flag left set after a failed connect (the later
// Disconnect is recorded as pending), or :249 the failed connect not consuming the Disconnect recorded during it;
// either way the retry is dropped and the wheel stays down.
TEST_CASE("ToupTek AFW Filter Wheel Driver - a Disconnect during or after a failed connect does not drop the retry",
          "[touptek][filterwheel][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    fake.wheel_slot_count = 0;
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);
    std::atomic<bool> disconnect_inside{true};
    fake.before_call = [&](const std::string& fn) {
        // Inside the connect's slot-wait window: recorded as pending, returns at once.
        if (fn == "get_filter_wheel_slot_count" && disconnect_inside.exchange(false)) driver->set_connected(false);
    };
    REQUIRE(connect_stepping(*driver, clock) == AlpacaError::DriverException);
    REQUIRE_FALSE(disconnect_inside.load());
    fake.before_call = nullptr;
    driver->set_connected(false);  // a client's redundant Disconnect after the failure

    fake.wheel_slot_count = 5;
    CHECK(connect_stepping(*driver, clock) == 0);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Falsified by: touptek_filterwheel_driver.cpp:283 get_position() without ensure_connected(), or :384
// ensure_connected() that never throws (a Position read during the connect's slot wait blocks on its I/O lock).
TEST_CASE("ToupTek AFW Filter Wheel Driver - Position refuses at once while the connect homes the wheel",
          "[touptek][filterwheel][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.wheels.push_back(fake_wheel());
    fake.wheel_position_script = {-1, 0, 0, 0};  // moving, then three settled reads
    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake, clock);

    auto connect = std::async(std::launch::async, [&] { return worker_code_of([&] { driver->set_connected(true); }); });
    // The first slot poll is parked on the clock, holding the I/O lock; the clock stays put until the read is done.
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    auto reader = std::async(std::launch::async, [&] { return worker_code_of([&] { (void)driver->get_position(); }); });
    const bool refused_at_once = reader.wait_for(2s) == std::future_status::ready;

    REQUIRE(wait_until([&] {
        clock.advance(100ms);
        return connect.wait_for(1ms) == std::future_status::ready && reader.wait_for(0ms) == std::future_status::ready;
    }));
    CHECK(refused_at_once);
    CHECK(reader.get() == AlpacaError::NotConnected);
    CHECK(connect.get() == 0);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("ToupTek AFW Filter Wheel Driver - the test seams refuse another vendor's driver",
          "[touptek][filterwheel][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_filterwheel(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::touptek::seams_for_testing(*other), std::bad_cast);
}
#endif

// Issue #3922: the newer Disconnect wins, and of a lost link it still drops the reason (decision 0009 rule 5).
// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call.
TEST_CASE(
    "ToupTek AFW Filter Wheel Driver - a Disconnect that overtakes a lost wheel's Connect clears the loss (#3922)",
    "[touptek][filterwheel][unit][link][issue3922]") {
    ConnectedAfw wheel;
    wheel.fake.throw_from.insert(kPositionCall);
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(wheel.driver->get_position());
    }
    wheel.clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)wheel.driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(wheel.driver->get_link_fault().empty());
    const int closes = wheel.fake.call_count("close_filter_wheel");

    alpacacore::test::disconnect_overtakes_connect(*wheel.driver);
    CHECK(wheel.driver->get_link_fault().empty());
    CHECK(wheel.fake.call_count("close_filter_wheel") == closes);
}
