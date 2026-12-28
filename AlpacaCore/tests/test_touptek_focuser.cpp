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
#include <alpacacore/vendor/touptek/touptek_focuser_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_focuser_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <stdexcept>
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
#include "getter_stall_probe.h"

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::worker_code_of;

void wait_past_status_ttl() { std::this_thread::sleep_for(std::chrono::milliseconds(150)); }

std::unique_ptr<alpacacore::FocuserDriver> make_connected(alpacacore::test::FakeToupTekSDK& fake) {
    alpacacore::test::FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    focuser.name = "FakeAAF";
    focuser.model_name = "AAF";
    fake.focusers.push_back(focuser);
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake);
    driver->set_connected(true);
    return driver;
}

std::unique_ptr<alpacacore::FocuserDriver> make_connected_on(alpacacore::test::FakeToupTekSDK& fake,
                                                             alpacacore::test::FakeTaskClock& clock) {
    alpacacore::test::FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    focuser.name = "FakeAAF";
    fake.focusers.push_back(focuser);
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake, clock);
    driver->set_connected(true);
    return driver;
}

// Blocks the named SDK call for `delay` once armed, so a test holds a device transaction open. `entered` is set
// when the call is in flight. Set before the driver call starts and cleared after it is joined (the fake's rule).
void delay_call(alpacacore::test::FakeToupTekSDK& fake, const std::string& name, std::chrono::milliseconds delay,
                std::atomic<bool>& entered) {
    fake.before_call = [name, delay, &entered](const std::string& call) {
        if (call == name) {
            entered.store(true);
            std::this_thread::sleep_for(delay);
        }
    };
}

void wait_entered(const std::atomic<bool>& entered) {
    for (int i = 0; i < 400 && !entered.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(entered.load());
}

// `timed` that swallows an AlpacaException: only the latency matters here.
template <typename Fn>
std::chrono::microseconds elapsed_of(Fn&& fn) {
    return alpacacore::test::timed([&] {
        try {
            fn();
        } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): only the latency matters
        }
    });
}

constexpr std::chrono::milliseconds kDeviceDelay{300};

// answers_while_held() for a getter that may throw an AlpacaException: only the latency matters.
bool answers_while_held(const std::function<void()>& getter) {
    return alpacacore::test::answers_while_held([&] { (void)elapsed_of(getter); }, kDeviceDelay);
}

} // namespace

TEST_CASE("ToupTek AAF Focuser Driver - no-I/O getters do not wait on a status refill",
          "[touptek][focuser][unit][io-lock]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    std::atomic<bool> entered{false};
    delay_call(fake, "aaf_get", kDeviceDelay, entered);

    std::thread refill([&] { (void)elapsed_of([&] { (void)driver->get_position(); }); });
    wait_entered(entered);

    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held([&] { (void)driver->get_max_step(); }));
    CHECK(answers_while_held([&] { (void)driver->get_max_increment(); }));
    CHECK(answers_while_held([&] { (void)driver->get_connected(); }));
    CHECK(answers_while_held([&] { (void)driver->get_unique_id(); }));

    refill.join();
    fake.before_call = nullptr;
}

TEST_CASE("ToupTek AAF Focuser Driver - no-I/O getters do not wait on a connect", "[touptek][focuser][unit][io-lock]") {
    alpacacore::test::FakeToupTekSDK fake;
    alpacacore::test::FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    focuser.name = "FakeAAF";
    fake.focusers.push_back(focuser);
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake);
    std::atomic<bool> entered{false};
    delay_call(fake, "aaf_range", kDeviceDelay, entered);

    std::thread connect([&] { (void)elapsed_of([&] { driver->set_connected(true); }); });
    wait_entered(entered);

    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held([&] { (void)driver->get_connected(); }));
    CHECK(answers_while_held([&] { (void)driver->get_unique_id(); }));

    connect.join();
    fake.before_call = nullptr;
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("ToupTek AAF Focuser Driver - disconnect with a refill in flight returns and closes after it",
          "[touptek][focuser][unit][io-lock]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    std::atomic<bool> entered{false};
    delay_call(fake, "aaf_get", kDeviceDelay, entered);

    std::atomic<int> outcome{-1};
    std::thread refill([&] { outcome = worker_code_of([&] { (void)driver->get_position(); }); });
    wait_entered(entered);

    CHECK(elapsed_of([&] { driver->set_connected(false); }) < std::chrono::seconds(5));
    refill.join();
    fake.before_call = nullptr;
    // A disconnect racing the read may refuse it with NotConnected, but never fails it on a closed handle
    // (the fake raises DriverException).
    CHECK((outcome == 0 || outcome == alpacacore::AlpacaError::NotConnected));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek AAF Focuser Driver - disconnect with a move in flight closes the handle after the move",
          "[touptek][focuser][unit][io-lock]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    std::atomic<bool> entered{false};
    delay_call(fake, "aaf_set", kDeviceDelay, entered);

    std::atomic<int> outcome{-1};
    std::thread mover([&] { outcome = worker_code_of([&] { driver->move(10); }); });
    wait_entered(entered);

    CHECK(elapsed_of([&] { driver->set_connected(false); }) < std::chrono::seconds(5));
    mover.join();
    fake.before_call = nullptr;
    // The close waits for the write: it never lands on a closed handle (the fake raises DriverException).
    CHECK((outcome == 0 || outcome == alpacacore::AlpacaError::NotConnected));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: touptek_focuser_driver.cpp connected_max_step() MUTATION: replaced the NotConnected throw with
// return max_step_current_.load(), MaxStep and MaxIncrement then answer the stale limit instead of NotConnected
// (move() clamps to it and still meets ensure_connected() under the I/O lock). The race itself is covered by the
// [stress] case "ToupTek AAF focuser - concurrent connect/disconnect/operate stress".
TEST_CASE("ToupTek AAF Focuser Driver - a disconnected move or limit read is NotConnected, never out of range",
          "[touptek][focuser][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    driver->set_connected(false);

    require_alpaca_error([&]() { driver->move(1000000000); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_max_step(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_max_increment(); }, alpacacore::AlpacaError::NotConnected);
}

// Decision 0024. Falsified by: touptek_focuser_driver.cpp get_name() returning info_.name without the brand.
TEST_CASE("ToupTek AAF Focuser Driver - the connected Name is ToupTek and the SDK name", "[touptek][focuser][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    CHECK(driver->get_name() == "ToupTek FakeAAF");
    driver->set_connected(false);
}

TEST_CASE("ToupTek AAF Focuser Driver - Defaults", "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "ToupTek AAF");
    // open-astro#309: TempCompAvailable and TempComp are properties, so a
    // disconnected read refuses rather than answering. These used to assert
    // the value, which is what let the missing connection check survive.
    CHECK(driver->get_absolute() == true);
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek AAF Focuser Driver - Device metadata", "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_index(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "ToupTek AAF Focuser Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore ToupTek AAF Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "TOUPTEK_AAF_3");
}

TEST_CASE("ToupTek AAF Focuser Driver - Not connected throws", "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0);

    REQUIRE(driver->get_connected() == false);

    require_alpaca_error([&]() { driver->get_is_moving(); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_step(); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_increment(); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_position(); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_temperature(); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt(); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(0); },
                         alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek AAF Focuser Driver - Unsupported actions", "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0);

    CHECK(driver->get_supported_actions() == std::vector<std::string>{"SetZero"});
    CHECK(driver->can_action("anything") == false);

    require_alpaca_error([&]() { driver->action("noop", ""); },
                         alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("ToupTek AAF Focuser Driver - The SetZero action makes the current position 0 without moving",
          "[touptek][focuser][unit]") {
    auto disconnected = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0);
    CHECK(disconnected->can_action("SETZERO"));
    require_alpaca_error([&]() { disconnected->action("SetZero", ""); }, alpacacore::AlpacaError::NotConnected);

    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    driver->move(1234);
    CHECK(driver->get_position() == 1234);  // cached frame: SetZero must drop it
    const int writes = fake.call_count("aaf_set");

    SECTION("an idle focuser is zeroed in place") {
        CHECK(driver->action("setzero", "") == "");
        CHECK(fake.call_count("aaf_set") == writes + 1);  // SETZERO only, no SETPOSITION
        CHECK(driver->get_position() == 0);
    }
    SECTION("a moving focuser is refused and keeps its position") {
        fake.set_aaf_moving(true);
        require_alpaca_error([&]() { driver->action("SetZero", ""); }, alpacacore::AlpacaError::InvalidOperation);
        CHECK(fake.call_count("aaf_set") == writes);
        fake.set_aaf_moving(false);
        wait_past_status_ttl();
        CHECK(driver->get_position() == 1234);
    }
}

TEST_CASE("ToupTek AAF Focuser Driver - Absolute focuser semantics",
          "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_index(2, 0);

    // Absolute focuser, no temperature compensation, step size unsupported.
    // Disconnected, the two TempComp properties refuse rather than answer
    // (open-astro#309).
    CHECK(driver->get_absolute() == true);
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek AAF Focuser Driver - Value range validation",
          "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0);

    // Move() validates the connection first: when not connected, NotConnected
    // is reported whatever the position. The disconnected path runs on the real
    // SDK here; the connected clamp runs below over FakeToupTekSDK.
    require_alpaca_error([&]() { driver->move(-1); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(100000000); },
                         alpacacore::AlpacaError::NotConnected);

    // Connected over the fake: a position outside 0..MaxStep goes to that limit
    // (ConformU moves below 0 and above MaxStep and expects the focuser there; issue #2028).
    alpacacore::test::FakeToupTekSDK fake;
    auto connected = make_connected(fake);
    const int max_step = connected->get_max_step();
    connected->move(-1);
    CHECK(connected->get_position() == 0);  // the limit, not the request
    connected->move(max_step + 1);
    CHECK(connected->get_position() == max_step);
    CHECK(fake.call_count("aaf_set") == 2);

    // Set temp comp is unsupported, but the connection check answers first
    // while disconnected (open-astro#309). The NotImplemented answer on a
    // connected focuser is unchanged.
    require_alpaca_error([&]() { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek AAF Focuser Driver - State machine", "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0);

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_connecting() == false);

    // Platform 7 DeviceState: while disconnected the operational getters throw
    // and are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list; the old non-compliant "Connected"
    // entry is gone.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);

    // Disconnected reads return NotConnected, never a generic driver error.
    require_alpaca_error([&]() { driver->get_is_moving(); },
                         alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek AAF Focuser Driver - unsupported methods refuse while disconnected", "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0);

    // Step size is not exposed because the AAF firmware does not report a
    // mechanically-valid microns-per-step value for arbitrary focuser setups.
    // Disconnected, the connection check answers first (open-astro#309): the
    // driver does not report on a capability of hardware it has not opened.
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::NotConnected);

    // Temperature compensation is not implemented (no AAF action exists for
    // it) and must report NotImplemented rather than DriverException on a
    // CONNECTED focuser. Disconnected, as here, the connection check answers
    // first (open-astro#309).
    require_alpaca_error([&]() { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek AAF Focuser Driver - Device number assignment",
          "[touptek][focuser][unit]") {
    auto driver0 = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0);
    auto driver1 = alpacacore::vendor::touptek::create_touptek_focuser_by_index(1, 0);
    auto driver5 = alpacacore::vendor::touptek::create_touptek_focuser_by_index(5, 0);

    CHECK(driver0->get_device_number() == 0);
    CHECK(driver1->get_device_number() == 1);
    CHECK(driver5->get_device_number() == 5);
    CHECK(driver0->get_unique_id() != driver1->get_unique_id());
}

TEST_CASE("ToupTek AAF Focuser Driver - Create by id", "[touptek][focuser][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(7,
                                                                              "tp-aaf-test-id");

    CHECK(driver->get_device_number() == 7);
    CHECK(driver->get_unique_id() == "TOUPTEK_AAF_tp-aaf-test-id");
    CHECK(driver->get_connected() == false);
}

// open-astro#309 follow-up: the connection check now answers first while
// disconnected, so the not-implemented answers these methods give a CONNECTED
// focuser are no longer reachable from the disconnected cases above. Without
// this, deleting either throw would leave the whole suite green -- which is
// exactly what a review of that PR caught.
TEST_CASE("ToupTek AAF Focuser Driver - connected, StepSize and TempComp are not implemented",
          "[touptek][focuser][unit][fake]") {
    alpacacore::test::FakeToupTekSDK fake;
    alpacacore::test::FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    focuser.name = "FakeAAF";
    focuser.model_name = "AAF";
    fake.focusers.push_back(focuser);

    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // .github/instructions/touptek.instructions.md pins the AAF rule: NotImplemented, not DriverException.
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotImplemented);

    // The two getters answer honestly once there is a connection to answer about.
    CHECK(driver->get_temp_comp_available() == false);
    CHECK(driver->get_temp_comp() == false);

    driver->set_connected(false);
}

// open-astro#294: DeviceState and each getter used to call aaf_get once per property.
// Falsified by: touptek_focuser_driver.cpp read_status() calling the SDK on every
// read instead of through status_cache_.get() (aaf_get delta 6, not 3).
TEST_CASE("ToupTek AAF Focuser Driver - DeviceState is one status read, served from the TTL cache",
          "[touptek][focuser][unit][fake]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    const int base = fake.call_count("aaf_get");

    CHECK(driver->get_device_state().size() == 4);  // IsMoving, Position, Temperature, TimeStamp
    CHECK(fake.call_count("aaf_get") - base == 3);  // one refill: IsMoving, GetPosition, GetTemp

    (void)driver->get_device_state();
    (void)driver->get_position();
    (void)driver->get_is_moving();
    (void)driver->get_temperature();
    CHECK(fake.call_count("aaf_get") - base == 3);  // inside the TTL: no device I/O

    wait_past_status_ttl();
    (void)driver->get_device_state();
    CHECK(fake.call_count("aaf_get") - base == 6);
}

// Falsified by: touptek_focuser_driver.cpp get_max_step() calling sdk_.aaf_get()
// instead of returning max_step_current_ (aaf_get delta 3 after the reads, not 0).
TEST_CASE("ToupTek AAF Focuser Driver - Static members cost no device read", "[touptek][focuser][unit][fake]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    const int base = fake.call_count("aaf_get");
    for (int i = 0; i < 3; ++i) {
        (void)driver->get_max_step();
        (void)driver->get_max_increment();
        (void)driver->get_name();
    }
    CHECK(fake.call_count("aaf_get") == base);
}

// Falsified by: touptek_focuser_driver.cpp move() dropping its
// status_cache_.invalidate() (Position keeps the pre-move value for a TTL).
TEST_CASE("ToupTek AAF Focuser Driver - A move and a halt drop the cached frame", "[touptek][focuser][unit][fake]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    CHECK(driver->get_position() == 0);
    driver->move(900);
    CHECK(driver->get_position() == 900);
    const int before = fake.call_count("aaf_get");
    driver->halt();
    (void)driver->get_position();
    CHECK(fake.call_count("aaf_get") - before == 3);  // halt() forced a refill inside the TTL
}

// Falsified by: ttl_status_cache.h get() dropping its health_.faulted() throw
// (the third failure reports the raw SDK error, not "communications compromised"), or touptek_focuser_driver.cpp
// dropping its get_link_fault() override (decision 0009 rule 5: the latched fault text reads empty).
TEST_CASE("ToupTek AAF Focuser Driver - A dead link refuses reads instead of serving the cache",
          "[touptek][focuser][unit][fake]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    (void)driver->get_position();

    fake.throw_from.insert("aaf_get");
    wait_past_status_ttl();
    for (int i = 0; i < 2; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    try {
        (void)driver->get_position();
        FAIL("expected a throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        // Decision 0009 rule 5: get_link_fault() is the one fault text, the one the getter throws.
        REQUIRE_FALSE(driver->get_link_fault().empty());
        CHECK(std::string(ex.what()).find(driver->get_link_fault()) != std::string::npos);
    }
    CHECK(driver->get_connected() == true);
    CHECK(driver->get_device_state().empty());

    fake.throw_from.clear();
    CHECK(driver->get_position() == 0);
    CHECK(driver->get_link_fault().empty());
}

TEST_CASE("ToupTek AAF refuses Move and SetZero but sends Halt during a link fault",
          "[touptek][focuser][unit][link][4168]") {
    using alpacacore::test::latch_status_fault;
    using alpacacore::test::thrown_by;
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    fake.throw_from.insert("aaf_get");
    const auto fault = latch_status_fault(*driver, [&] { driver->get_position(); });
    fake.throw_from.clear();

    CHECK(thrown_by([&] { driver->move(42); }) == fault);
    CHECK(thrown_by([&] { driver->action("SetZero", ""); }) == fault);
    CHECK(fake.call_count("aaf_set") == 0);
    driver->halt();
    CHECK(fake.call_count("aaf_set") == 1);
    CHECK(driver->get_position() == 0);
    driver->move(42);
    CHECK(fake.call_count("aaf_set") == 2);
}

// Decision 0009 rule 2(b), issue #3253: a latched status fault that has stood for util::kLinkStalenessBound on the
// task clock is a lost link, found by the next failed read (the driver has no poll).
// Falsified by: touptek_focuser_driver.cpp read_status() without lose_link_if_fault_stale_locked() in its catch
// (the fault stands for ever with Connected true), or that function passing link_.mark_lost() another time than
// clock_.now() (a wrong loss stamp), or not closing the focuser at the loss (close_focuser not called), or a Connect
// that leaves the loss reason in get_link_fault().
TEST_CASE("ToupTek AAF Focuser Driver - a status fault standing for the staleness bound loses the link",
          "[touptek][focuser][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    alpacacore::test::FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    focuser.name = "FakeAAF";
    fake.focusers.push_back(focuser);
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake, clock);
    driver->set_connected(true);
    CHECK(driver->get_position() == 0);

    fake.throw_from.insert("aaf_get");
    clock.advance(std::chrono::milliseconds(150));
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());  // just under the bound: a fault (rule 1)

    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();
    const int closes = fake.call_count("close_focuser");
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("gave no good status reply for 30 s") != std::string::npos);
    CHECK(fake.call_count("close_focuser") == closes + 1);  // the focuser may still be attached
    require_alpaca_error([&] { driver->move(100); }, AlpacaError::NotConnected);
    clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(alpacacore::vendor::touptek::consume_link_lost_at_for_testing(*driver) == lost_at);  // once (rule 3)
    CHECK(fake.call_count("open_focuser_by_id") == 1);  // nothing reopened it (rule 4)

    // The next Connect relinks with a fresh open and clears the reason.
    fake.throw_from.clear();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("open_focuser_by_id") == 2);
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_position() == 0);
    driver->set_connected(false);
}

// Issue #3635: a pulled AAF answers its reads from the open handle with S_OK and 0 (the rig probe of 2026-12-13), so
// only the device check fails; the refill counts it, the fault latches at once and the staleness bound loses the
// link. A replug does not revive the dead handle; the client's Disconnect and Connect relink.
// Falsified by: touptek_focuser_driver.cpp fetch_status() without its sdk_.check_device_answers(handle) call
// (Position reads 0 with Connected true for ever).
TEST_CASE("ToupTek AAF Focuser Driver - a pulled focuser that reads 0 latches the fault and is lost after the bound",
          "[touptek][focuser][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected_on(fake, clock);
    driver->move(500);
    CHECK(driver->get_position() == 500);

    fake.set_device_pulled(true);
    clock.advance(std::chrono::milliseconds(150));
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::DriverException);
    }
    CHECK(driver->get_connected());  // a fault first (rule 1)
    CHECK(driver->get_link_fault().find("E_GEN_FAILURE") != std::string::npos);
    require_alpaca_error([&] { (void)driver->get_is_moving(); }, AlpacaError::DriverException);
    CHECK(driver->get_device_state().empty());

    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());

    fake.set_device_pulled(false);  // the replug: the session stays lost until the client relinks (rule 4)
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK(fake.call_count("open_focuser_by_id") == 1);
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("open_focuser_by_id") == 2);
    CHECK(driver->get_position() == 500);
    driver->set_connected(false);
}

// Issue #3635: a model that refuses the firmware read at connect is never checked again, so its refusal is never
// taken for a pulled cable and its reads keep answering.
// Falsified by: touptek_focuser_driver.cpp fetch_status() calling sdk_.check_device_answers(handle) without its
// device_check_ guard (every refill fails with NotImplemented and the fault latches).
TEST_CASE("ToupTek AAF Focuser Driver - a focuser that refuses the device check at connect is read without it",
          "[touptek][focuser][unit][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.refuses_device_check = true;
    auto driver = make_connected_on(fake, clock);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("check_device_answers") == 1);  // asked once, at connect
    for (int i = 0; i < 4; ++i) {
        clock.advance(std::chrono::milliseconds(150));
        CHECK(driver->get_position() == 0);
    }
    CHECK(fake.call_count("check_device_answers") == 1);
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Falsified by: touptek_focuser_driver.cpp lose_link_if_fault_stale_locked() letting a close_focuser failure escape
// (the loss would surface as the close error, not NotConnected), or not marking the link lost before the close.
TEST_CASE("ToupTek AAF Focuser Driver - a failing close at the loss does not undo the loss",
          "[touptek][focuser][unit][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected_on(fake, clock);
    fake.throw_from.insert("aaf_get");
    clock.advance(std::chrono::milliseconds(150));
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    fake.throw_from.insert("close_focuser");
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    fake.throw_from.clear();
}

// A read that began before a Disconnect and Connect finds a stale fault after them: the new link stays up.
// Falsified by: link_epoch.h mark_lost() storing the reason before its CAS check on the captured word
// (a refused loss leaves the old session's reason on the new one: the read says NotConnected, not DriverException).
TEST_CASE("ToupTek AAF Focuser Driver - a stale fault met by a read from before a relink keeps the new link",
          "[touptek][focuser][unit][link][timing]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected_on(fake, clock);
    fake.throw_from.insert("aaf_get");
    clock.advance(std::chrono::milliseconds(150));
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    std::atomic<bool> slow{true};
    fake.before_call = [&](const std::string& fn) {  // the read holds the I/O lock for the delay, then fails
        if (fn == "aaf_get" && slow.load()) std::this_thread::sleep_for(kDeviceDelay);
    };
    const int before = fake.call_count("aaf_get");
    auto read = std::async(std::launch::async, [&] { return worker_code_of([&] { (void)driver->get_position(); }); });
    REQUIRE(alpacacore::test::wait_until([&] { return fake.call_count("aaf_get") > before; }));
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });  // new epoch at once
    CHECK(read.get() == alpacacore::AlpacaError::DriverException);  // not the loss: that link was already gone
    disconnect.get();
    slow.store(false);
    fake.throw_from.clear();
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    fake.before_call = nullptr;
}

// A read whose refill failed finds a stale fault only after a Disconnect and Connect ran in its gap (the read-gap
// seam): the fault is the new session's own, but mark_lost() refuses the word the read captured, so the new session
// stays up. The [timing] case above reaches that refusal only when its read wins the I/O lock over the Disconnect's
// reset (CI run 48690993813 missed it); this one reaches it on every run.
TEST_CASE("ToupTek AAF Focuser Driver - a stale fault met after a relink in the read's gap keeps the new link",
          "[touptek][focuser][unit][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected_on(fake, clock);
    bool relinked = false;
    int closes = 0;
    alpacacore::vendor::touptek::seams_for_testing(*driver).read_gap.set([&] {
        if (relinked) return;  // the new session's own failed reads below pass through here too
        relinked = true;
        fake.throw_from.clear();
        driver->set_connected(false);
        driver->set_connected(true);
        fake.throw_from.insert("aaf_get");
        clock.advance(std::chrono::milliseconds(150));  // past a frame the connect may have left
        // The third failed read latches the new session's fault.
        for (int i = 0; i < 3; ++i) {
            CHECK_THROWS(driver->get_position());
        }
        clock.advance(alpacacore::util::kLinkStalenessBound);
        closes = fake.call_count("close_focuser");
    });
    fake.throw_from.insert("aaf_get");
    clock.advance(std::chrono::milliseconds(150));
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(relinked);
    CHECK(driver->get_connected());
    // The new session's own fault stands, but no loss reason: the refused loss left the link alone.
    CHECK(driver->get_link_fault().find("gave no good status reply") == std::string::npos);
    CHECK(fake.call_count("close_focuser") == closes);  // the new session's focuser stays open
    CHECK_FALSE(alpacacore::vendor::touptek::consume_link_lost_at_for_testing(*driver).has_value());
    alpacacore::vendor::touptek::seams_for_testing(*driver).read_gap.set(nullptr);
    fake.throw_from.clear();
    CHECK(driver->get_position() == 0);
    driver->set_connected(false);
}

// Decision 0009 rule 5, issue #3253: a Disconnect of a lost link still runs although Connected already reads false;
// it drops the kept loss reason and does not close the focuser a second time.
// Falsified by: touptek_focuser_driver.cpp set_connected() early return without
// `&& (connected || link_.reason().empty())` (the Disconnect returns at once and get_link_fault() keeps the loss
// reason).
TEST_CASE("ToupTek AAF Focuser Driver - a Disconnect of a lost link clears the loss reason",
          "[touptek][focuser][unit][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected_on(fake, clock);
    fake.throw_from.insert("aaf_get");
    clock.advance(std::chrono::milliseconds(150));
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int closes = fake.call_count("close_focuser");

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("close_focuser") == closes);  // the loss already closed it

    fake.throw_from.clear();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 0);
    driver->set_connected(false);
}

// --- Line coverage (#2892): each case reaches its lines through FakeToupTekSDK ---

namespace {

alpacacore::test::FakeToupTekSDK::ToupFocuserInfo fake_focuser() {
    alpacacore::test::FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    focuser.name = "FakeAAF";
    focuser.model_name = "AAF";
    return focuser;
}

}  // namespace

TEST_CASE("ToupTek AAF Focuser Driver - the destructor of a connected focuser whose close throws does not throw",
          "[touptek][focuser][unit][coverage]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    REQUIRE(driver->get_connected());
    fake.fail_from("close_focuser");
    driver.reset();  // a throw out of the destructor would terminate the run
    CHECK(fake.call_count("close_focuser") == 1);
}

TEST_CASE("ToupTek AAF Focuser Driver - a temperature read that throws fails only Temperature, with its code",
          "[touptek][focuser][unit][coverage]") {
    namespace ToupAAF = alpacacore::vendor::touptek::ToupAAF;
    {
        // An SDK error keeps its mapped code.
        alpacacore::test::FakeToupTekSDK fake;
        fake.aaf_get_fault[ToupAAF::GetTemp] = [] {
            throw alpacacore::AlpacaException("Toupcam_AAF(GETTEMP): E_NOTIMPL",
                                              alpacacore::AlpacaError::NotImplemented);
        };
        auto driver = make_connected(fake);
        std::string message;
        CHECK(error_code_of([&] { (void)driver->get_temperature(); }, &message) ==
              alpacacore::AlpacaError::NotImplemented);
        CHECK(message == "Focuser temperature is not available: Toupcam_AAF(GETTEMP): E_NOTIMPL");
        CHECK(driver->get_position() == 0);  // the same frame still answers
        driver->set_connected(false);
    }
    {
        // Any other failure is a DriverException.
        alpacacore::test::FakeToupTekSDK fake;
        fake.aaf_get_fault[ToupAAF::GetTemp] = [] { throw std::runtime_error("sensor unplugged"); };
        auto driver = make_connected(fake);
        std::string message;
        CHECK(error_code_of([&] { (void)driver->get_temperature(); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message == "Focuser temperature is not available: sensor unplugged");
        CHECK_FALSE(driver->get_is_moving());
        driver->set_connected(false);
    }
}

TEST_CASE("ToupTek AAF Focuser Driver - the connect refuses a missing, unknown or unnamed focuser",
          "[touptek][focuser][unit][coverage]") {
    alpacacore::test::FakeToupTekSDK fake;
    {
        auto none = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0, fake);
        require_alpaca_error([&] { none->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    }
    fake.focusers.push_back(fake_focuser());
    auto unknown = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "no-such-aaf", fake);
    require_alpaca_error([&] { unknown->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    auto past_end = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 1, fake);
    require_alpaca_error([&] { past_end->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    auto negative = alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, -1, fake);
    require_alpaca_error([&] { negative->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    auto unnamed = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "", fake);
    require_alpaca_error([&] { unnamed->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(fake.call_count("open_focuser_by_id") == 0);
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

// Falsified by: touptek_focuser_driver.cpp:90 fallback_unique_id() ignoring the SDK id (a focuser connected by index
// keeps TOUPTEK_AAF_<n>), or :93 treating an empty focuserId as a name (TOUPTEK_AAF_ with no suffix).
TEST_CASE(
    "ToupTek AAF Focuser Driver - the UniqueID is the SDK id once connected and the device number for an empty id",
    "[touptek][focuser][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.focusers.push_back(fake_focuser());
    auto by_index = alpacacore::vendor::touptek::create_touptek_focuser_by_index(4, 0, fake);
    CHECK(by_index->get_unique_id() == "TOUPTEK_AAF_4");
    by_index->set_connected(true);
    CHECK(by_index->get_unique_id() == "TOUPTEK_AAF_fake-aaf-0");
    by_index->set_connected(false);

    auto unnamed = alpacacore::vendor::touptek::create_touptek_focuser_by_id(3, "", fake);
    CHECK(unnamed->get_unique_id() == "TOUPTEK_AAF_3");
}

// Falsified by: touptek_focuser_driver.cpp:125 the disconnect gate's `connected_.load()` replaced with false (a sync
// Disconnect during a no-op connect returns without closing the focuser).
TEST_CASE("ToupTek AAF Focuser Driver - a sync Disconnect during an in-flight no-op connect disconnects at once",
          "[touptek][focuser][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    REQUIRE(driver->get_connected());

    ParkConnectTask parked;
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->set_connected(false);
    const bool connected_after = driver->get_connected();
    parked.release();
    REQUIRE(entered);
    CHECK_FALSE(connected_after);
    CHECK(fake.call_count("close_focuser") == 1);

    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());  // the recorded Disconnect also stops the connect task
}

// Falsified by: touptek_focuser_driver.cpp:128 the connect gate's `connected_.load()` replaced with true (a connect
// that a newer Disconnect superseded still opens the focuser).
TEST_CASE("ToupTek AAF Focuser Driver - a sync Disconnect before an async connect runs keeps the focuser closed",
          "[touptek][focuser][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.focusers.push_back(fake_focuser());
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake);

    ParkConnectTask parked;
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->set_connected(false);  // recorded against the in-flight connect, returns at once
    parked.release();
    REQUIRE(entered);

    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("open_focuser_by_id") == 0);
}

// Falsified by: touptek_focuser_driver.cpp:128 the connect gate's `connected_.load()` replaced with false (a no-op
// connect on a connected focuser consumes the Disconnect recorded against it, so the task tail never runs it).
TEST_CASE("ToupTek AAF Focuser Driver - an async Disconnect during an in-flight no-op connect still disconnects",
          "[touptek][focuser][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    REQUIRE(driver->get_connected());

    ParkConnectTask parked;
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->disconnect();  // recorded against the in-flight connect
    parked.release();
    REQUIRE(entered);

    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("close_focuser") == 1);
}

// Falsified by: touptek_focuser_driver.cpp:146 the backlash range query replaced with a constant (the connect makes one
// AAF range query, not two).
TEST_CASE("ToupTek AAF Focuser Driver - the connect queries the MaxStep and backlash ranges once each",
          "[touptek][focuser][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected(fake);
    CHECK(fake.call_count("aaf_range") == 2);
    driver->set_connected(false);
}

// Falsified by: touptek_focuser_driver.cpp:257 (Halt), :286 (SetZero) or :327 (the status read) dropping the first
// ensure_connected(), so a disconnected call waits for the connect's I/O lock instead of refusing at once.
TEST_CASE("ToupTek AAF Focuser Driver - Halt SetZero and Position refuse at once while a connect holds the device",
          "[touptek][focuser][unit][io-lock]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.focusers.push_back(fake_focuser());
    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake);
    std::atomic<bool> entered{false};
    delay_call(fake, "aaf_range", kDeviceDelay, entered);

    std::thread connect([&] { (void)elapsed_of([&] { driver->set_connected(true); }); });
    wait_entered(entered);

    // Half the device delay: a call that waits for the I/O lock takes the rest of it.
    constexpr auto bound = std::chrono::duration_cast<std::chrono::microseconds>(kDeviceDelay / 2);
    int halt_code = -1;
    int zero_code = -1;
    int position_code = -1;
    CHECK(alpacacore::test::timed([&] { halt_code = error_code_of([&] { driver->halt(); }); }) < bound);
    CHECK(alpacacore::test::timed([&] { zero_code = error_code_of([&] { (void)driver->action("SetZero", ""); }); }) <
          bound);
    CHECK(alpacacore::test::timed([&] { position_code = error_code_of([&] { (void)driver->get_position(); }); }) <
          bound);

    connect.join();
    fake.before_call = nullptr;
    CHECK(halt_code == alpacacore::AlpacaError::NotConnected);
    CHECK(zero_code == alpacacore::AlpacaError::NotConnected);
    CHECK(position_code == alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Falsified by: touptek_focuser_driver.cpp:345 the GETTEMP scaling `/ 10.0` becomes `* 10.0` (235 reads 2350).
TEST_CASE("ToupTek AAF Focuser Driver - Temperature is the AAF reading in tenths of a degree",
          "[touptek][focuser][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.set_aaf_temperature_deciC(235);
    auto driver = make_connected(fake);
    CHECK(driver->get_temperature() == 23.5);  // 235 / 10.0 is exact in binary floating point
    driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("ToupTek AAF Focuser Driver - the test seams refuse another vendor's driver",
          "[touptek][focuser][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_focuser(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::touptek::seams_for_testing(*other), std::bad_cast);
}
#endif

// Issue #3922: the newer Disconnect wins, and of a lost link it still drops the reason (decision 0009 rule 5).
// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call.
TEST_CASE("ToupTek AAF Focuser Driver - a Disconnect that overtakes a lost focuser's Connect clears the loss (#3922)",
          "[touptek][focuser][unit][link][issue3922]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = make_connected_on(fake, clock);
    fake.throw_from.insert("aaf_get");
    clock.advance(std::chrono::milliseconds(150));
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(driver->get_position());
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int closes = fake.call_count("close_focuser");

    alpacacore::test::disconnect_overtakes_connect(*driver);
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("close_focuser") == closes);
}

// #3922: the frame is younger than its lifetime and from before the command, so it must not answer after one whose
// reply was lost.
TEST_CASE("ToupTek AAF Focuser Driver - a Move or a Halt whose reply is lost drops the cached frame",
          "[touptek][focuser][unit]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    fake.aaf_moving_reads = 2;
    auto driver = make_connected_on(fake, clock);
    REQUIRE_FALSE(driver->get_is_moving());
    SECTION("Move") {
        fake.aaf_lose_set_reply = true;
        require_alpaca_error([&] { driver->move(1500); }, alpacacore::AlpacaError::DriverException);
        CHECK(driver->get_is_moving());
        clock.advance(std::chrono::milliseconds(150));
        CHECK(driver->get_is_moving());
        clock.advance(std::chrono::milliseconds(150));
    }
    SECTION("Halt") {
        driver->move(1500);
        REQUIRE(driver->get_is_moving());
        fake.aaf_lose_set_reply = true;
        require_alpaca_error([&] { driver->halt(); }, alpacacore::AlpacaError::DriverException);
    }
    CHECK_FALSE(driver->get_is_moving());
}
