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
#include <alpacacore/util/logging.h>
#include <alpacacore/util/power_port_switch_driver.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "power_port_test_dir.h"

// The shared power-port Switch driver over a test-local port wrapper, so these cases run in
// every build, vendors on or off. The per-board behaviour is covered in each vendor's switch tests.

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::util::PowerPortProfile;
using alpacacore::util::PowerPortProfilePort;
using alpacacore::util::PowerPortSwitchDriver;

// An in-memory port wrapper with a stated port count; close() throws when asked to.
class ScriptedPorts {
public:
    explicit ScriptedPorts(std::size_t count, bool throw_on_close = false, bool throw_on_set = false)
        : count_(count), throw_on_close_(throw_on_close), throw_on_set_(throw_on_set), values_(count, 1) {}

    void open() { open_ = true; }
    void close() {
        open_ = false;
        if (throw_on_close_) throw AlpacaException("scripted close failure", AlpacaError::DriverException);
    }
    bool is_open() const { return open_; }
    std::size_t port_count() const { return count_; }
    int get_value(std::size_t index) const { return values_.at(index); }
    void set_value(std::size_t index, int value) {
        if (throw_on_set_) throw AlpacaException("scripted set failure", AlpacaError::DriverException);
        values_.at(index) = value;
    }

private:
    std::size_t count_;
    bool throw_on_close_;
    bool throw_on_set_;
    bool open_{false};
    std::vector<int> values_;
};

using ScriptedDriver = PowerPortSwitchDriver<ScriptedPorts>;

// One port that, like the SynLink's heaters, sets its output first and records the value it reports after that.
struct TwoStepOutput {
    std::atomic<int> output{0};
    std::atomic<int> reported{0};
    std::function<void()> between = nullptr;  // on the writer's thread, after the output changed
};

class TwoStepPorts {
public:
    explicit TwoStepPorts(TwoStepOutput& state) : state_(state) {}
    void open() { open_ = true; }
    void close() { open_ = false; }
    bool is_open() const { return open_; }
    std::size_t port_count() const { return 1; }
    int get_value(std::size_t /*index*/) const { return state_.reported; }
    void set_value(std::size_t /*index*/, int value) {
        state_.output = value;
        if (state_.between) state_.between();
        state_.reported = value;
    }

private:
    TwoStepOutput& state_;
    std::atomic<bool> open_{false};
};

// A profile of n on/off ports.
PowerPortProfile make_profile(std::size_t n) {
    PowerPortProfile profile;
    profile.name = "Test Board";
    profile.description = "Test power-port board";
    profile.driver_info = "AlpacaCore test power-port board";
    profile.unique_id_prefix = "Test_PowerPort_";
    profile.log_category = "PP_TEST";
    profile.not_connected_message = "Test board not connected";
    profile.destruction_warning = "Error during test destruction: ";
    for (std::size_t i = 0; i < n; ++i) {
        PowerPortProfilePort port;
        port.name = "Port " + std::to_string(i + 1);
        port.description = "Test port";
        port.range_error = "Switch value out of range [0,1]";
        profile.ports.push_back(std::move(port));
    }
    return profile;
}

// Every WARN logged while it lives, as (component, message).
struct WarnCapture {
    std::vector<std::pair<std::string, std::string>> warns;
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    WarnCapture() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) warns.emplace_back(component, message);
            });
    }
    ~WarnCapture() { alpacacore::logging::set_log_sink(previous); }
    WarnCapture(const WarnCapture&) = delete;
    WarnCapture& operator=(const WarnCapture&) = delete;
    WarnCapture(WarnCapture&&) = delete;
    WarnCapture& operator=(WarnCapture&&) = delete;
};

}  // namespace

// Falsified by: power_port_switch_driver.h constructor dropping the port_count() comparison (a mismatched wrapper
// is accepted and indexed past its table).
TEST_CASE("PowerPortSwitchDriver - a wrapper whose port count differs from the profile is refused",
          "[util][switch][power-port][unit]") {
    const auto profile = make_profile(4);
    bool thrown = false;
    std::string message;
    int code = 0;
    try {
        ScriptedDriver driver(0, profile, std::size_t{2});
    } catch (const AlpacaException& ex) {
        thrown = true;
        message = ex.what();
        code = ex.error_code();
    }
    REQUIRE(thrown);
    CHECK(code == AlpacaError::InvalidValue);
    CHECK(message == profile.name + ": the port wrapper has 2 ports but the profile lists 4");
}

// Falsified by: power_port_switch_driver.h constructor dropping the sensor-port check (a writable sensor port is
// accepted, and a write would reach a wrapper that has no output for it).
TEST_CASE("PowerPortSwitchDriver - a sensor port that is writable is refused", "[util][switch][power-port][unit]") {
    auto profile = make_profile(2);
    profile.ports[1].reading = alpacacore::util::PowerPortReadingRange{0.0, 30.0, 0.01};
    bool thrown = false;
    std::string message;
    int code = 0;
    try {
        ScriptedDriver driver(0, profile, std::size_t{2});
    } catch (const AlpacaException& ex) {
        thrown = true;
        message = ex.what();
        code = ex.error_code();
    }
    REQUIRE(thrown);
    CHECK(code == AlpacaError::InvalidValue);
    CHECK(message == profile.name + ": sensor port Port 2 must be read-only");
}

// A pin against the comparison written with the wrong sense; it passes on the code before the check too.
// Falsified by: power_port_switch_driver.h constructor comparing with == instead of != (a matching wrapper is
// refused).
TEST_CASE("PowerPortSwitchDriver - a wrapper whose port count matches the profile is accepted",
          "[util][switch][power-port][unit]") {
    std::unique_ptr<ScriptedDriver> driver;
    REQUIRE_NOTHROW(driver = std::make_unique<ScriptedDriver>(0, make_profile(4), std::size_t{4}));
    CHECK(driver->get_max_switch() == 4);
}

// Falsified by: power_port_switch_driver.h ~PowerPortSwitchDriver logging a fixed text or a category other than
// profile_.log_category.
TEST_CASE("PowerPortSwitchDriver - a close that throws in the destructor logs the profile's warning",
          "[util][switch][power-port][unit]") {
    auto driver = std::make_unique<ScriptedDriver>(0, make_profile(2), std::size_t{2}, /*throw_on_close=*/true);
    WarnCapture capture;
    driver.reset();
    REQUIRE(capture.warns.size() == 1);
    CHECK(capture.warns[0].first == "PP_TEST");
    CHECK(capture.warns[0].second == "Error during test destruction: scripted close failure");
}

// open-astro#2896
TEST_CASE("PowerPortSwitchDriver - a power-on write that throws is logged and the start goes on",
          "[util][switch][power-port][unit]") {
    alpacacore::test::TempPowerPortDir dir;
    PowerPortProfile profile = make_profile(2);
    profile.power_on_state = alpacacore::util::PowerOnState::Off;
    for (auto& port : profile.ports) {
        port.writable = true;
        port.has_line = true;
    }
    ScriptedDriver driver(0, profile, std::size_t{2}, /*throw_on_close=*/false, /*throw_on_set=*/true);
    WarnCapture capture;
    CHECK_NOTHROW(driver.apply_power_on_state(true));
    REQUIRE(capture.warns.size() == 1);
    CHECK(capture.warns[0].second == "Could not apply the power-on state: scripted set failure");
}

// Issue #3922. Falsified by: power_port_switch_driver.h set_switch_value() without its write_mutex_ lock.
TEST_CASE("PowerPortSwitchDriver - of two concurrent writes the last one on the port is reported and saved",
          "[util][switch][power-port][unit]") {
    const alpacacore::test::TempPowerPortDir dir;
    TwoStepOutput state;
    alpacacore::test::Latch latch;
    std::atomic<bool> first{true};
    state.between = [&] {
        if (first.exchange(false)) latch.block();
    };
    auto profile = make_profile(1);
    profile.ports[0].pwm_enabled = true;
    PowerPortSwitchDriver<TwoStepPorts> driver(0, profile, state);
    driver.set_connected(true);

    std::thread older([&] { driver.set_switch_value(0, 30.0); });
    const alpacacore::test::ReleaseLatchOnExit release{latch};
    const bool held = latch.wait_entered();
    std::atomic<bool> newer_done{false};
    std::thread newer([&] {
        driver.set_switch_value(0, 70.0);
        newer_done = true;
    });
    // The newer write must wait for the held one: a write that overtakes it ends well within this bound.
    const bool overtook =
        alpacacore::test::wait_until([&] { return newer_done.load(); }, std::chrono::milliseconds(200));
    latch.release();
    older.join();
    newer.join();

    REQUIRE(held);
    CHECK_FALSE(overtook);
    CHECK(state.output == 70);
    CHECK(driver.get_switch_value(0) == 70.0);
    CHECK(alpacacore::util::PowerPortStateStore::load(driver.get_unique_id()).at(0) == 70.0);
}

// Issue #3922: ASCOM's GetSwitch is false at the minimum and true above it. Falsified by: power_port_switch_driver.h
// get_switch() comparing with 0.
TEST_CASE("PowerPortSwitchDriver - a sensor port reads true above its own minimum",
          "[util][switch][power-port][unit]") {
    TwoStepOutput state;
    auto profile = make_profile(1);
    profile.ports[0].writable = false;
    profile.ports[0].reading = alpacacore::util::PowerPortReadingRange{-11.0, 131.0, 0.01};
    PowerPortSwitchDriver<TwoStepPorts> driver(0, profile, state);
    driver.set_connected(true);
    state.reported = -11;
    CHECK_FALSE(driver.get_switch(0));
    state.reported = -10;
    CHECK(driver.get_switch(0));
    state.reported = 0;
    CHECK(driver.get_switch(0));
}

// Issue #3922. Falsified by: power_port_switch_driver.h set_switch_value() without the ensure_connected() under
// write_mutex_.
TEST_CASE("PowerPortSwitchDriver - a write that waited for another one past a Disconnect leaves the port alone",
          "[util][switch][power-port][unit]") {
    const alpacacore::test::TempPowerPortDir dir;
    TwoStepOutput state;
    alpacacore::test::Latch latch;
    std::atomic<bool> first{true};
    state.between = [&] {
        if (first.exchange(false)) latch.block();
    };
    auto profile = make_profile(1);
    profile.ports[0].pwm_enabled = true;
    PowerPortSwitchDriver<TwoStepPorts> driver(0, profile, state);
    driver.set_connected(true);

    std::thread older([&] { driver.set_switch_value(0, 30.0); });
    const alpacacore::test::ReleaseLatchOnExit release{latch};
    const bool held = latch.wait_entered();
    std::atomic<bool> started{false};
    int code = 0;
    std::thread waiting([&] {
        started = true;
        code = alpacacore::test::worker_code_of([&] { driver.set_switch_value(0, 70.0); });
    });
    const bool ran = alpacacore::test::wait_until([&] { return started.load(); }, std::chrono::seconds(20));
    // Time for the second write to reach the lock. One that comes later is refused all the same.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    driver.set_connected(false);
    latch.release();
    older.join();
    waiting.join();

    REQUIRE(held);
    REQUIRE(ran);
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(state.output == 30);
    CHECK(alpacacore::util::PowerPortStateStore::load(driver.get_unique_id()).at(0) == 30.0);
}
