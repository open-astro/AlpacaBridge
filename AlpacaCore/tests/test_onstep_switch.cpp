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

// The OnStepX auxiliary features as a Switch (#2222) on the controller's shared link: the telescope and the switch
// over one loopback FakeMountServer (the Network transport, onstep_controller.h). Replies follow OnStepX
// Features.command.cpp at af1d26bf (.github/instructions/onstep.instructions.md). The [stress] cases are in
// test_onstep_concurrency_stress.cpp.

#include <alpacacore/switch_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_switch_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"
#include "onstep_controller.h"

namespace onstep = alpacacore::vendor::onstep;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::DeviceType;
using alpacacore::test::require_alpaca_error;

namespace {

std::unique_ptr<alpacacore::SwitchDriver> make_offline_switch(int device_number) {
    onstep::ConnectionInfo conn;
    conn.type = onstep::ConnectionType::Serial;
    conn.port_path = "/dev/null";
    return onstep::create_onstep_switch(device_number, conn);
}

}  // namespace

TEST_CASE("OnStep Switch Driver - Defaults", "[onstep][switch][unit]") {
    auto driver = make_offline_switch(0);
    REQUIRE(driver->get_device_type() == DeviceType::Switch);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE_FALSE(driver->get_connecting());
    CHECK(driver->get_name() == "OnStep Switch");
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK(driver->get_device_state().empty());
}

TEST_CASE("OnStep Switch Driver - Device metadata", "[onstep][switch][unit]") {
    auto driver = make_offline_switch(3);
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "OnStepX auxiliary features (LX200 protocol)");
    CHECK(driver->get_driver_info() == "AlpacaCore OnStep Switch Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "OnStep_Switch_3");
}

// The slots are read at connect, so MaxSwitch and every per-id member are NotConnected while disconnected.
// Falsified by: onstep_switch_driver.cpp ensure_connected() throwing InvalidOperation while disconnected.
TEST_CASE("OnStep Switch Driver - Unsupported members", "[onstep][switch][unit]") {
    auto driver = make_offline_switch(0);
    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("anything"));
    require_alpaca_error([&] { (void)driver->action("anything", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)driver->command_blind(":GXY0#", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_bool(":GXY0#", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string(":GXY0#", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->get_max_switch(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_switch(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_can_write(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_switch_name(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_switch(0, true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_switch_value(0, 1.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_async(0, true); }, AlpacaError::NotConnected);
}

// An id no OnStepX controller can have (slots 1-8: ids 0-7) and a value that is not a number are InvalidValue before
// the connection check. Falsified by: onstep_switch_driver.cpp check_static_id() accepting id 8.
TEST_CASE("OnStep Switch Driver - an id outside 0-7 or a non-finite value is InvalidValue while disconnected",
          "[onstep][switch][unit]") {
    auto driver = make_offline_switch(0);
    for (const int id : {-1, 8, 100}) {
        CAPTURE(id);
        require_alpaca_error([&] { (void)driver->get_switch(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_switch_name(id); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_switch_value(id, 0.0); }, AlpacaError::InvalidValue);
    }
    require_alpaca_error([&] { driver->set_switch_value(0, std::numeric_limits<double>::quiet_NaN()); },
                         AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(0, std::numeric_limits<double>::infinity()); },
                         AlpacaError::InvalidValue);
}

// The purpose table (Constants.h): 1 switch and 3 dew heater 0/1, 2 analog output 0-255, the rest left out.
// Falsified by: onstep_switch_driver.cpp aux_switch_kind() serving purpose 4 (intervalometer) as a 0/1 switch.
TEST_CASE("OnStep Switch Driver - which purposes a Switch serves", "[onstep][switch][unit]") {
    using onstep::detail::aux_switch_kind;
    REQUIRE(aux_switch_kind(1).has_value());
    CHECK(aux_switch_kind(1)->max == 1.0);
    REQUIRE(aux_switch_kind(2).has_value());
    CHECK(aux_switch_kind(2)->max == 255.0);
    REQUIRE(aux_switch_kind(3).has_value());
    CHECK(aux_switch_kind(3)->max == 1.0);
    for (const int purpose : {0, 4, 5, 6, 7, 8, -1}) {
        CAPTURE(purpose);
        CHECK_FALSE(aux_switch_kind(purpose).has_value());
    }
}

namespace {

using alpacacore::test::onstep_controller::Controller;
using alpacacore::test::onstep_controller::ge_pairs_after;
using alpacacore::test::onstep_controller::run_with_a_sibling_at_every_exchange;

std::string connect_error(alpacacore::AlpacaDriver& driver) {
    try {
        driver.set_connected(true);
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

int count_writes(Controller& controller) { return controller.state->count(":SXX"); }

}  // namespace

// Ids 0..N-1 are the included slots in slot order (1 Camera, 2 Dew 1, 3 Flat; the intervalometer in 5 and the hidden
// switch in 6 are left out), under the firmware's names, with each purpose's range; values are the first field of
// :GXX<n>#, the power telemetry and the dew heater's other fields not read.
// Falsified by: onstep_protocol_wrapper.cpp aux_feature_value() parsing the whole reply (the ";12.1,..." suffix fails
// it).
TEST_CASE("OnStep Switch Driver - Device specifics once connected", "[onstep][switch][unit]") {
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_max_switch() == 3);
    CHECK(driver->get_switch_name(0) == "Camera");
    CHECK(driver->get_switch_name(1) == "Dew 1");
    CHECK(driver->get_switch_name(2) == "Flat");
    CHECK(driver->get_switch_description(0) == "OnStepX auxiliary feature 1: on/off output");
    CHECK(driver->get_switch_description(1) == "OnStepX auxiliary feature 2: dew heater, enabled or disabled");
    CHECK(driver->get_switch_description(2) == "OnStepX auxiliary feature 3: PWM output, 0-255");
    for (int id = 0; id < 3; ++id) {
        CAPTURE(id);
        CHECK(driver->get_can_write(id));
        CHECK_FALSE(driver->get_can_async(id));
        CHECK(driver->get_min_switch_value(id) == 0.0);
        CHECK(driver->get_switch_step(id) == 1.0);
        CHECK(driver->get_state_change_complete(id));
    }
    CHECK(driver->get_max_switch_value(0) == 1.0);
    CHECK(driver->get_max_switch_value(1) == 1.0);
    CHECK(driver->get_max_switch_value(2) == 255.0);
    CHECK(driver->get_switch_value(0) == 0.0);
    CHECK_FALSE(driver->get_switch(0));
    CHECK(driver->get_switch_value(1) == 1.0);
    CHECK(driver->get_switch(1));
    CHECK(driver->get_switch_value(2) == 128.0);
    CHECK(driver->get_switch(2));
    CHECK(driver->get_device_firmware() == std::optional<std::string>("On-Step 10.23a"));
    const auto state = driver->get_device_state();
    const auto has = [&](const std::string& name) {
        return std::any_of(state.begin(), state.end(), [&](const auto& e) { return e.name == name; });
    };
    CHECK(has("GetSwitchValue2"));
    CHECK(has("TimeStamp"));
    CHECK_FALSE(has("GetSwitchValue3"));
    driver->set_connected(false);
}

// A slot whose purpose the Switch does not serve is left out, an unknown code with an INFO naming the slot; a
// controller with nothing to serve is refused. Falsified by: onstep_switch_driver.cpp check_controller() without its
// slots.empty() refusal (Connect succeeds with MaxSwitch 0).
TEST_CASE("OnStep Switch Driver - features a Switch cannot serve are left out", "[onstep][switch][unit]") {
    Controller controller;
    SECTION("an unnamed slot uses the firmware slot number") {
        {
            std::lock_guard<std::mutex> lock(controller.state->mutex);
            controller.state->features.erase(1);
            controller.state->features.at(2).name.clear();
        }
        auto driver = controller.aux_switch();
        driver->set_connected(true);
        CHECK(driver->get_switch_name(0) == "Feature 2");
        driver->set_connected(false);
    }
    SECTION("an unknown purpose is left out") {
        {
            std::lock_guard<std::mutex> lock(controller.state->mutex);
            controller.state->features[4] = {"Future", 9, 0, ""};
        }
        auto driver = controller.aux_switch();
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(driver->get_max_switch() == 3);
        CHECK(controller.state->count(":GXX4#") == 0);  // never polled
        driver->set_connected(false);
    }
    SECTION("nothing to serve") {
        {
            std::lock_guard<std::mutex> lock(controller.state->mutex);
            controller.state->features = {{5, {"Intervalom", 4, 0, ""}}, {6, {"Hidden", 6, 1, ""}}};
        }
        auto driver = controller.aux_switch();
        CHECK(connect_error(*driver).find("no auxiliary feature a Switch can drive") != std::string::npos);
        CHECK_FALSE(driver->get_connected());
    }
}

// A write sends :SXX<slot>,V<v># for the id's slot (id 2 is slot 3), SetSwitch writes the maximum or 0, and the value
// is written through. Falsified by: onstep_switch_driver.cpp write_value() sending the switch id instead of
// slot.slot.
TEST_CASE("OnStep Switch Driver - writes go to the id's slot", "[onstep][switch][unit]") {
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*driver, true);
    driver->set_switch_value(2, 200.0);
    CHECK(controller.state->count(":SXX3,V200#") == 1);
    CHECK(driver->get_switch_value(2) == 200.0);
    driver->set_switch(2, false);
    CHECK(controller.state->count(":SXX3,V0#") == 1);
    CHECK(driver->get_switch_value(2) == 0.0);
    driver->set_switch(0, true);
    CHECK(controller.state->count(":SXX1,V1#") == 1);
    CHECK(driver->get_switch(0));
    driver->set_switch_value(1, 0.0);
    CHECK(controller.state->count(":SXX2,V0#") == 1);
    CHECK_FALSE(driver->get_switch(1));
    driver->set_switch_value(2, 99.6);  // the step is 1: rounded, as the firmware rounds
    CHECK(controller.state->count(":SXX3,V100#") == 1);
    driver->set_connected(false);
}

// A value outside the slot's range, and an id past MaxSwitch, are InvalidValue with nothing sent.
// Falsified by: onstep_switch_driver.cpp write_value() without its range check (sends :SXX1,V2#).
TEST_CASE("OnStep Switch Driver - a value outside the range is InvalidValue with nothing sent",
          "[onstep][switch][unit]") {
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    require_alpaca_error([&] { driver->set_switch_value(0, 2.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(1, -1.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_switch_value(2, 256.0); }, AlpacaError::InvalidValue);
    const auto [error, message] =
        alpacacore::test::onstep_controller::thrown_by([&] { driver->set_switch_value(3, 0.0); });
    CHECK(error == AlpacaError::InvalidValue);
    CHECK(message.find("MaxSwitch is 3") != std::string::npos);
    require_alpaca_error([&] { (void)driver->get_switch(3); }, AlpacaError::InvalidValue);
    CHECK(count_writes(controller) == 0);
    // Async control and renaming are not supported, after the id and connection checks.
    require_alpaca_error([&] { driver->set_async(0, true); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->set_async_value(0, 1.0); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->set_switch_name(0, "x"); }, AlpacaError::MethodNotImplemented);
    driver->set_connected(false);
}

// A write the controller refuses ('0') throws InvalidOperation with the :GE# reason, read right after it.
// Falsified by: onstep_switch_driver.cpp write_value() ignoring the refused set_aux_feature_value() reply.
TEST_CASE("OnStep Switch Driver - a refused write reports the controller's reason", "[onstep][switch][unit]") {
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    {
        std::lock_guard<std::mutex> lock(controller.state->mutex);
        controller.state->feature_set_reply = "0";
        controller.state->ge_code = "04#";  // CE_PARAM_RANGE
    }
    std::string message;
    try {
        driver->set_switch(0, true);
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::InvalidOperation);
        message = e.what();
    }
    CHECK(message.find("parameter out of range") != std::string::npos);
    CHECK_FALSE(driver->get_switch(0));
    const auto log = controller.state->commands();
    const auto write_at = std::find(log.begin(), log.end(), ":SXX1,V1#");
    REQUIRE(write_at != log.end());
    REQUIRE(write_at + 1 != log.end());
    CHECK(*(write_at + 1) == ":GE#");
    driver->set_connected(false);
}

// A change made at the controller (the OnStepX web page, a momentary switch turning itself off) shows up at the next
// poll. Falsified by: onstep_switch_driver.cpp probe() keeping the connect's values instead of reading :GXX<n>#.
TEST_CASE("OnStep Switch Driver - a change at the controller shows up after the poll", "[onstep][switch][unit]") {
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*driver, true);
    CHECK(driver->get_switch_value(2) == 128.0);
    {
        std::lock_guard<std::mutex> lock(controller.state->mutex);
        controller.state->features[3].value = 17;
        controller.state->features[1].value = 1;
    }
    onstep::poll_onstep_switch_now_for_testing(*driver);
    CHECK(driver->get_switch_value(2) == 17.0);
    CHECK(driver->get_switch(0));
    driver->set_connected(false);
}

// Connect refuses OnStep 4.x and holds no link after.
// Falsified by: onstep_switch_driver.cpp check_controller() without its is_onstepx_version() check.
// A write that lands during a poll keeps the poll's older frame out, and the served frame keeps its age. The poll was
// still answered, so a frame past the staleness bound is served and the link stays up.
// Falsified by: util/polled_state.h link_silent() without its answered_at_ check (GetSwitchValue throws NotConnected on
// a link that has just answered).
TEST_CASE("OnStep Switch Driver - a poll answered across a write keeps the link up", "[onstep][switch][unit]") {
    alpacacore::test::FakeTaskClock clock;
    Controller controller;
    auto driver = onstep::create_onstep_switch(0, controller.info(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*driver, true);
    bool wrote = false;
    onstep::detail::set_link_loss_hook([&, me = std::this_thread::get_id()](onstep::detail::LinkLossHookPoint point) {
        if (point != onstep::detail::LinkLossHookPoint::BeforeExchange || std::this_thread::get_id() != me) return;
        if (std::exchange(wrote, true)) return;
        std::async(std::launch::async, [&] { driver->set_switch_value(2, 17.0); }).get();
        clock.advance(alpacacore::util::kLinkStalenessBound);
    });
    onstep::poll_onstep_switch_now_for_testing(*driver);
    onstep::detail::set_link_loss_hook({});
    REQUIRE(wrote);
    double value = 0.0;
    CHECK_NOTHROW(value = driver->get_switch_value(2));
    CHECK(value == 17.0);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("OnStep Switch Driver - Connect refuses OnStep 4.x", "[onstep][switch][unit]") {
    Controller controller;
    {
        std::lock_guard<std::mutex> lock(controller.state->mutex);
        controller.state->version = "4.24s";
    }
    auto driver = controller.aux_switch();
    const auto message = connect_error(*driver);
    CHECK(message.find("requires OnStepX firmware") != std::string::npos);
    CHECK(message.find("version 4.24s") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(controller.state->count(":GXY") == 0);  // nothing sent to a firmware the driver has not checked
    CHECK(onstep::detail::registered_link_for_testing(controller.info()) == nullptr);
}

// Decision 0010: DeviceState's TimeStamp is when the served frame was measured. Falsified by:
// onstep_switch_driver.cpp device_state_age() delete the override (the TimeStamp is the request time).
TEST_CASE("OnStep Switch Driver - DeviceState TimeStamp is when the frame was measured",
          "[onstep][switch][snapshot][unit]") {
    alpacacore::test::FakeTaskClock clock;
    Controller controller;
    auto driver = onstep::create_onstep_switch(0, controller.info(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*driver, true);
    onstep::poll_onstep_switch_now_for_testing(*driver);  // a frame measured at the fake clock's now
    clock.advance(std::chrono::milliseconds(1500));       // paused: no poll, the frame ages

    std::string stamp;
    for (const auto& entry : driver->get_device_state()) {
        if (entry.name == "TimeStamp") stamp = std::get<std::string>(entry.value);
    }
    const auto taken = std::chrono::system_clock::now();
    REQUIRE_FALSE(stamp.empty());
    const auto stamped = alpacacore::test::parse_timestamp(stamp);
    const auto behind = std::chrono::duration_cast<std::chrono::milliseconds>(taken - stamped);
    INFO("TimeStamp is " << behind.count() << " ms behind now");
    CHECK(behind >= std::chrono::milliseconds(1400));  // the 1500 ms frame age; a request-time stamp is ~0
    CHECK(behind < std::chrono::milliseconds(5000));
    driver->set_connected(false);
}

// A member whose connection check passed just before a Disconnect answers NotConnected, never an id range or a
// count against the slot set the Disconnect cleared (the #2387 TSan storm: "Switch id 0 is out of range (MaxSwitch
// is 0)"). Falsified by: onstep_switch_driver.cpp require_slots_locked() never throwing (InvalidValue).
TEST_CASE("OnStep Switch Driver - a member racing a Disconnect answers NotConnected", "[onstep][switch][unit]") {
    using alpacacore::test::onstep_controller::code_with_disconnect_after_check;
    Controller controller;
    auto driver = controller.aux_switch();
    const std::vector<std::pair<const char*, std::function<void()>>> members{
        {"MaxSwitch", [&] { (void)driver->get_max_switch(); }},
        {"GetSwitch", [&] { (void)driver->get_switch(0); }},
        {"GetSwitchName", [&] { (void)driver->get_switch_name(1); }},
        {"MaxSwitchValue", [&] { (void)driver->get_max_switch_value(2); }},
        {"CanWrite", [&] { (void)driver->get_can_write(0); }},
        {"SetSwitchValue", [&] { driver->set_switch_value(2, 10.0); }},
    };
    for (const auto& [name, member] : members) {
        CAPTURE(name);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        CHECK(code_with_disconnect_after_check(*driver, member) == AlpacaError::NotConnected);
        CHECK_FALSE(driver->get_connected());
    }
}

// ── The shared link (#2222) ──────────────────────────────────────────────────────────────────────────────────────

// Falsified by: onstep_switch_driver.cpp release_link() calling link->disconnect() before letting go (the telescope
// loses the link with the switch's Disconnect).
TEST_CASE("OnStep shared link - telescope then switch share one link", "[onstep][switch][shared-link]") {
    Controller controller;
    auto telescope = controller.telescope();
    auto aux = controller.aux_switch();
    telescope->set_connected(true);
    REQUIRE(telescope->get_connected());
    aux->set_connected(true);
    REQUIRE(aux->get_connected());
    CHECK(controller.server.accepted_connections() == 1);
    CHECK(aux->get_switch_value(2) == 128.0);

    aux->set_connected(false);
    CHECK_FALSE(aux->get_connected());
    CHECK(telescope->get_connected());
    const int polls = controller.state->count(":GU#");
    CHECK(alpacacore::test::wait_until([&] { return controller.state->count(":GU#") >= polls + 1; },
                                       std::chrono::milliseconds(3000)));
    CHECK_NOTHROW((void)telescope->get_right_ascension());

    aux->set_connected(true);
    CHECK(aux->get_connected());
    CHECK(controller.server.accepted_connections() == 1);
    telescope->set_connected(false);
    aux->set_connected(false);
    CHECK(onstep::detail::registered_link_for_testing(controller.info()) == nullptr);
}

// Falsified by: onstep_switch_driver.cpp open_locked() opening its own link (OnStepProtocolWrapper{} and connect())
// instead of acquire().
TEST_CASE("OnStep shared link - switch then telescope share one link", "[onstep][switch][shared-link]") {
    Controller controller;
    auto telescope = controller.telescope();
    auto aux = controller.aux_switch();
    aux->set_connected(true);
    REQUIRE(aux->get_connected());
    telescope->set_connected(true);
    REQUIRE(telescope->get_connected());
    CHECK(controller.server.accepted_connections() == 1);

    telescope->set_connected(false);
    CHECK_FALSE(telescope->get_connected());
    CHECK(aux->get_connected());
    const int polls = controller.state->count(":GXX1#");
    // The poll keeps going with the telescope gone: two more polls, counted before the Disconnect below, which may
    // cancel the poll it holds before that poll's :GXX1# goes out.
    CHECK(alpacacore::test::wait_until([&] { return controller.state->count(":GXX1#") >= polls + 2; },
                                       std::chrono::milliseconds(4000)));
    aux->set_switch(0, true);
    CHECK(controller.state->count(":SXX1,V1#") == 1);
    CHECK(controller.server.accepted_connections() == 1);

    // The Disconnect lands while the next poll is on the wire, held for 200 ms: the Disconnect joins the poll before
    // it lets go of the link, so no poll outlives it holding the link (#3274; a teardown without the poll's join
    // left the link registered only when a poll happened to be in flight).
    const auto me = std::this_thread::get_id();
    std::atomic<bool> polling{false};
    std::atomic<bool> poll_held{false};
    onstep::detail::set_link_loss_hook([&](onstep::detail::LinkLossHookPoint point) {
        if (point != onstep::detail::LinkLossHookPoint::BeforeExchange || std::this_thread::get_id() == me ||
            polling.exchange(true)) {
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        poll_held = true;
    });
    struct ClearHook {
        ~ClearHook() { onstep::detail::set_link_loss_hook({}); }
    } clear_hook;
    REQUIRE(alpacacore::test::wait_until([&] { return polling.load(); }, std::chrono::milliseconds(4000)));
    aux->set_connected(false);
    CHECK(poll_held.load());  // the Disconnect waited for the poll on the wire
    CHECK(onstep::detail::registered_link_for_testing(controller.info()) == nullptr);
    (void)alpacacore::test::wait_until([&] { return poll_held.load(); });  // a poll still held leaves before its locals
}

// A hangup is a lost link for every device on it (decision 0009 rule 2a).
// Falsified by: onstep_switch_driver.cpp link_up() reading only the poll's loss latch, not the link's link_alive().
TEST_CASE("OnStep shared link - a link loss reaches the telescope and the switch", "[onstep][switch][shared-link]") {
    Controller controller;
    auto telescope = controller.telescope();
    auto aux = controller.aux_switch();
    telescope->set_connected(true);
    aux->set_connected(true);
    REQUIRE(telescope->get_connected());
    REQUIRE(aux->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*aux, true);

    REQUIRE(controller.server.drop_connections());
    CHECK(alpacacore::test::wait_until([&] { return !telescope->get_connected(); }, std::chrono::milliseconds(2000)));
    CHECK_FALSE(aux->get_connected());
    CHECK(aux->get_link_fault().find("lost") != std::string::npos);
    require_alpaca_error([&] { (void)aux->get_switch_value(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { aux->set_switch(0, true); }, AlpacaError::NotConnected);

    aux->set_connected(true);
    REQUIRE(aux->get_connected());
    telescope->set_connected(true);
    REQUIRE(telescope->get_connected());
    CHECK(controller.server.accepted_connections() == 2);
    telescope->set_connected(false);
    aux->set_connected(false);
}

// A refused switch write (:SXX answered 0) and its :GE# stay together on the shared link.
// Falsified by: onstep_switch_driver.cpp write_value() without its hold_sequence().
TEST_CASE("OnStep shared link - no other exchange lands between a switch write and its :GE#",
          "[onstep][switch][shared-link]") {
    Controller controller;
    auto telescope = controller.telescope();
    auto aux = controller.aux_switch();
    telescope->set_connected(true);
    aux->set_connected(true);
    REQUIRE(telescope->get_connected());
    REQUIRE(aux->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*aux, true);
    onstep::set_status_poll_paused_for_testing(*telescope, true);
    {
        std::lock_guard<std::mutex> lock(controller.state->mutex);
        controller.state->feature_set_reply = "0#";  // a '#' ends the bare digit at once
        controller.state->ge_code = "04#";
    }
    constexpr int kWrites = 10;
    int refused = 0;
    const auto log = run_with_a_sibling_at_every_exchange(controller, kWrites, [&] {
        try {
            aux->set_switch_value(2, 50.0);
        } catch (const alpacacore::AlpacaException& e) {
            if (e.error_code() == AlpacaError::InvalidOperation) ++refused;
        }
    });
    CHECK(refused == kWrites);
    CHECK(ge_pairs_after(log, ":SXX3") == kWrites);
    telescope->set_connected(false);
    aux->set_connected(false);
}

// ── Coverage of the refusals, the poll's failures, the reconnect races and the destructor (#2885) ───────────────

namespace {

using alpacacore::test::onstep_controller::thrown_by;
using alpacacore::test::onstep_controller::ThrowOnceLog;

void override_reply(Controller& controller, const std::string& prefix, const std::string& reply) {
    std::lock_guard<std::mutex> lock(controller.state->mutex);
    controller.state->reply_overrides[prefix] = reply;
}

// Runs `member` on this thread with `between` run once at its `nth` connection check (the AfterConnectionCheck hook,
// this thread only, no driver lock held there). Returns what the member threw.
template <typename Member>
std::pair<int, std::string> thrown_with_action_at_check(int nth, const std::function<void()>& between,
                                                        Member&& member) {
    const auto me = std::this_thread::get_id();
    std::atomic<int> checks{0};
    onstep::detail::set_link_loss_hook([&](onstep::detail::LinkLossHookPoint point) {
        if (point == onstep::detail::LinkLossHookPoint::AfterConnectionCheck && std::this_thread::get_id() == me &&
            ++checks == nth) {
            between();
        }
    });
    auto result = thrown_by(std::forward<Member>(member));
    onstep::detail::set_link_loss_hook({});
    CHECK(checks.load() >= nth);
    return result;
}

}  // namespace

TEST_CASE("OnStep Switch Driver - each :GE# code of a refused write names its reason", "[onstep][switch][unit]") {
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    for (const auto& [code, reason] :
         std::vector<std::pair<std::string, std::string>>{{"02#", "(unknown command)"},
                                                          {"04#", "(parameter out of range)"},
                                                          {"05#", "(bad parameter format)"},
                                                          {"13#", "(error code 13)"}}) {
        CAPTURE(code);
        {
            std::lock_guard<std::mutex> lock(controller.state->mutex);
            controller.state->feature_set_reply = "0";
            controller.state->ge_code = code;
        }
        const auto [error, message] = thrown_by([&] { driver->set_switch(0, true); });
        CHECK(error == AlpacaError::InvalidOperation);
        CHECK(message == "Switch 0 write refused by the controller " + reason);
    }
    driver->set_connected(false);
}

TEST_CASE(
    "OnStep Switch Driver - Connect refuses a controller that is not OnStep, features it cannot read and a "
    "first poll that fails",
    "[onstep][switch][unit]") {
    for (const auto& [prefix, reply, text] : std::vector<std::tuple<std::string, std::string, std::string>>{
             {":GVP", "LX200#", "The device on this port is not an OnStep controller (:GVP# answered \"LX200\")"},
             {":GXY0", "x#", "OnStepX did not report its auxiliary features (:GXY0#)"},
             {":GXY2", "Dew 1#", "OnStepX auxiliary feature 2 did not report its name and purpose (:GXY2#)"},
             {":GXX1", "x#", "The OnStepX auxiliary features did not answer the first state poll"}}) {
        CAPTURE(prefix);
        Controller controller;
        override_reply(controller, prefix, reply);
        auto driver = controller.aux_switch();
        const auto [error, message] = thrown_by([&] { driver->set_connected(true); });
        CHECK(error != 0);
        CHECK(message == text);
        CHECK_FALSE(driver->get_connected());
        CHECK(onstep::detail::registered_link_for_testing(controller.info()) == nullptr);
    }
}

TEST_CASE("OnStep Switch Driver - a serial port that does not open refuses the connect with the reason",
          "[onstep][switch][unit]") {
    onstep::ConnectionInfo conn;
    conn.type = onstep::ConnectionType::Serial;
    conn.port_path = "/dev/null";  // a node that is there and is not a serial port
    auto driver = onstep::create_onstep_switch(0, conn);
    const auto [error, message] = thrown_by([&] { driver->set_connected(true); });
    CHECK(error != 0);
    CHECK(message.rfind("Failed to connect to the OnStep controller: ", 0) == 0);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("OnStep Switch Driver - a poll that loses the link drops Connected, one that fails a read does not",
          "[onstep][switch][unit]") {
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*driver, true);

    override_reply(controller, ":GXX2", "x#");  // a value that does not read: a failed poll on a live link
    onstep::poll_onstep_switch_now_for_testing(*driver);
    CHECK(driver->get_connected());
    {
        std::lock_guard<std::mutex> lock(controller.state->mutex);
        controller.state->reply_overrides.clear();
    }

    controller.server.hang_up_on(":GXX1#");  // the controller closes the connection inside the poll's exchange
    onstep::poll_onstep_switch_now_for_testing(*driver);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*driver, true);
    REQUIRE(controller.server.drop_connections());
    const int polls_before = controller.state->count(":GXX1#");
    onstep::poll_onstep_switch_now_for_testing(*driver);  // the link is already down: nothing is sent
    CHECK(controller.state->count(":GXX1#") == polls_before);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK(driver->get_link_fault().empty());
}

// A Disconnect and a Connect to a controller whose features changed, landed between a member's slot lookup and its
// next step: a read finds the id past the new frame (NotConnected), a write finds the id on another slot
// (InvalidOperation) and sends nothing.
TEST_CASE("OnStep Switch Driver - a reconnect to other features between a member's steps refuses it",
          "[onstep][switch][unit]") {
    // The reconnect runs inside the member's own call, on this thread, so a member that never returns blocks the
    // case with no wait to bound it. It fails in 60 s instead (#3274); it passes in well under a second.
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const auto reconnect_with_slot_1_off = [&] {
        driver->set_connected(false);
        {
            std::lock_guard<std::mutex> lock(controller.state->mutex);
            controller.state->features[1].purpose = 0;  // switch id 0 is now slot 2, and there are two ids
        }
        driver->set_connected(true);
    };

    // GetSwitchValue: the slot lookup, then the frame (the second connection check).
    auto [error, message] =
        thrown_with_action_at_check(2, reconnect_with_slot_1_off, [&] { (void)driver->get_switch_value(2); });
    CHECK(error == AlpacaError::NotConnected);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_max_switch() == 2);

    // SetSwitchValue: the slot lookup, the fault check (the second connection check), then the slot again.
    {
        std::lock_guard<std::mutex> lock(controller.state->mutex);
        controller.state->features[1].purpose = 1;
    }
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_max_switch() == 3);
    std::tie(error, message) =
        thrown_with_action_at_check(2, reconnect_with_slot_1_off, [&] { driver->set_switch_value(0, 1.0); });
    CHECK(error == AlpacaError::InvalidOperation);
    CHECK(message == "OnStep switch reconnected to another feature set; read the switches again");
    CHECK(count_writes(controller) == 0);
    driver->set_connected(false);
}

TEST_CASE("OnStep Switch Driver - a destructor whose disconnect throws logs it and lets go of the link",
          "[onstep][switch][unit]") {
    Controller controller;
    auto driver = controller.aux_switch();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    ThrowOnceLog log("OnStep switch disconnected");
    driver.reset();
    CHECK(log.thrown());
    CHECK(log.saw("Error during OnStep switch destruction: log sink refused"));
    CHECK(onstep::detail::registered_link_for_testing(controller.info()) == nullptr);
}

// Decision 0009 rule 3: the driver stamps the loss it finds on its own task clock (the shared wrapper's stamp reads the
// telescope's clock or the process clock, and no Connect of this device clears it). A hangup is the loss; the second
// failure while lost does not move the stamp; the next Connect consumes it.
// Falsified by: onstep_switch_driver.cpp link_up() delete the link_lost_at_.note(clock_.now()) call (no stamp at the
// loss), or set_connected() not consuming the stamp on Connect (the last case finds the second loss's stamp).
TEST_CASE("OnStep Switch Driver - a lost link is stamped once on the task clock and the next Connect clears it",
          "[onstep][switch][unit][link]") {
    using onstep::consume_link_lost_at_for_testing;
    alpacacore::test::FakeTaskClock clock;  // first: it outlives the driver
    Controller controller;
    auto driver = onstep::create_onstep_switch(0, controller.info(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*driver, true);
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());  // a Connect stamps nothing

    const auto lost_at = clock.now();
    REQUIRE(controller.server.drop_connections());
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());  // Connected reads the loss, never stamps
    require_alpaca_error([&] { (void)driver->get_max_switch(); }, AlpacaError::NotConnected);  // an operation stamps it
    clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { (void)driver->get_max_switch(); }, AlpacaError::NotConnected);  // the second sight
    CHECK(consume_link_lost_at_for_testing(*driver) == lost_at);  // the second sight did not move it

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    onstep::set_onstep_switch_poll_paused_for_testing(*driver, true);
    REQUIRE(controller.server.drop_connections());
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    require_alpaca_error([&] { (void)driver->get_max_switch(); }, AlpacaError::NotConnected);  // an operation stamps it
    driver->set_connected(true);                                         // the relink after a second loss, stamped
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());  // the Connect consumed it
    driver->set_connected(false);
}
