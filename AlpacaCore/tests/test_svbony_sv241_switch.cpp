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

// The SVBONY SV241 Switch driver over FakeSvbonySv241 (fake_svbony_sv241.h). The driver runs on a FakeTaskClock, so
// a poll tick is an advance(), not a sleep.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/svbony/svbony_sv241_protocol_wrapper.h>
#include <alpacacore/vendor/svbony/svbony_sv241_switch_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_switch_driver.h>
#endif
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <vector>

#include "catch2_compat.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_svbony_sv241.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakeSvbonySv241;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace sv = alpacacore::vendor::svbony;
using namespace std::chrono_literals;

constexpr auto kTick = 2100ms;  // longer than the 2 s poll period
constexpr auto kBound = 5000ms;

// Switch ids (svbony_sv241_switch_driver.cpp).
constexpr int kDc1 = 0;
constexpr int kDc5 = 4;
constexpr int kUsb35 = 6;
constexpr int kAdjustable = 7;
constexpr int kPwm1 = 8;
constexpr int kPwm2 = 9;
constexpr int kInputVoltage = 10;
constexpr int kPower = 11;
constexpr int kAmbient = 12;
constexpr int kHumidity = 13;
constexpr int kDewPoint = 14;
constexpr int kLens = 15;

// serial_link.h's test seam for the write() under SerialLink::write_all(), installed until the scope ends. A pty's
// write() fails only once the far end is gone, so a write error the link survives has no test without it.
class WriteSeam {
public:
    explicit WriteSeam(alpacacore::util::TtyWriteFn fn)
        : saved_(alpacacore::util::tty_write_syscall_for_testing().exchange(fn)) {}
    ~WriteSeam() { alpacacore::util::tty_write_syscall_for_testing().store(saved_); }
    WriteSeam(const WriteSeam&) = delete;
    WriteSeam& operator=(const WriteSeam&) = delete;

private:
    alpacacore::util::TtyWriteFn saved_;
};

// EINVAL is no loss errno (is_serial_loss_errno()): the write fails and the link stays.
ssize_t write_einval(int, const void*, std::size_t) {
    errno = EINVAL;
    return -1;
}

// The next g_writes_left writes go through, then each fails with EIO, a pulled cable's errno.
std::atomic<int> g_writes_left{0};
ssize_t write_then_eio(int fd, const void* buf, std::size_t len) {
    if (g_writes_left.fetch_sub(1) > 0) return ::write(fd, buf, len);
    errno = EIO;
    return -1;
}

// The Connect's boot and warm-up retries and a write's read-back retries sleep on the driver's clock (decision 0005
// rule 1). They pace the fake box, so each sleep moves the virtual time itself, and the box's warm-up runs on it.
void pace_on_clock(FakeTaskClock& clock, FakeSvbonySv241& box) {
    clock.set_sleeps_advance(true);
    box.use_clock(clock);
}

struct Sv241Rig : alpacacore::test::PolledRig<FakeSvbonySv241, alpacacore::SwitchDriver> {
    Sv241Rig()
        : PolledRig({kTick, kBound}, [](FakeSvbonySv241& fake, FakeTaskClock& clock) {
              return sv::create_svbony_sv241_switch(0, fake.slave_path(), clock);
          }) {
        pace_on_clock(clock(), fake());
    }
};

}  // namespace

TEST_CASE("SVBONY SV241 Switch Driver - Defaults", "[svbony][sv241][switch][unit]") {
    auto d = sv::create_svbony_sv241_switch(3, "/dev/ttyUSB0");
    CHECK(d->get_device_number() == 3);
    CHECK(d->get_device_type() == alpacacore::DeviceType::Switch);
    CHECK_FALSE(d->get_connected());
    require_alpaca_error([] { (void)sv::create_svbony_sv241_switch(0, ""); }, AlpacaError::InvalidValue);
}

TEST_CASE("SVBONY SV241 Switch Driver - Device metadata", "[svbony][sv241][switch][unit]") {
    auto d = sv::create_svbony_sv241_switch(0, "/dev/ttyUSB0");
    CHECK(d->get_name() == "SVBONY SV241 Pro");
    CHECK(d->get_interface_version() == 3);
    CHECK(d->get_driver_version() == alpacacore::kVersion);
    CHECK(d->get_driver_info().find("SV241") != std::string::npos);
    CHECK(d->get_description().find("SV241") != std::string::npos);
    CHECK(d->get_max_switch() == 16);
    CHECK(d->get_device_state().empty());
}

// Falsified by: svbony_sv241_switch_driver.cpp connected_info() without its require_connected() (metadata answers
// while disconnected).
TEST_CASE("SVBONY SV241 Switch Driver - State machine", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    auto& d = rig.driver();
    require_alpaca_error([&] { (void)d.get_switch_value(kDc1); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_switch(kDc1); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { d.set_switch(kDc1, true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_switch_name(kDc1); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)d.get_can_write(kDc1); }, AlpacaError::NotConnected);
    CHECK(d.get_max_switch_value(kDc1) == 1.0);  // the ranges are static, for SetSwitchValue's range check
    CHECK(d.get_switch_step(kAdjustable) == 0.1);

    REQUIRE(rig.connect());
    CHECK(d.get_description() == "SVBONY SV241 Pro power box on " + rig.fake().slave_path());
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));

    d.set_connected(false);
    CHECK_FALSE(d.get_connected());
    require_alpaca_error([&] { (void)d.get_switch_value(kInputVoltage); }, AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
    REQUIRE(rig.connect());
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(20.0));
}

// Falsified by: svbony_sv241_switch_driver.cpp open_and_identify() sending a Set (the vendor driver's all-on/off
// toggle) or anything other than the six reads.
TEST_CASE("SVBONY SV241 Switch Driver - connecting and polling send only reads", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_port(kDc1, true);  // left on by the last session
    REQUIRE(rig.connect());
    rig.tick(2);
    rig.driver().set_connected(false);
    CHECK(rig.fake().sets().empty());
    for (const auto& r : rig.fake().requests()) CHECK((r.command >= 0x03 && r.command <= 0x08));
    CHECK(rig.fake().count(0x08) == 3);  // the connect's reading and two polls
    CHECK(rig.fake().bad_checksums() == 0);
    // The outputs are as they were: a connect and a disconnect change nothing.
    CHECK(rig.fake().status_bytes()[0] == 0xFF);
}

TEST_CASE("SVBONY SV241 Switch Driver - the readings", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    CHECK(d.get_switch_value(kPower) == Catch::Approx((15.57 * 30.75 + 269.39) / 1000.0));
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(20.0));
    CHECK(d.get_switch_value(kHumidity) == Catch::Approx(45.0));
    CHECK(d.get_switch_value(kLens) == Catch::Approx(18.5));
    CHECK(d.get_switch_value(kDewPoint) == Catch::Approx(7.66).margin(0.05));  // 20 degC at 45 %
    for (int id = kInputVoltage; id <= kLens; ++id) {
        INFO(id);
        CHECK_FALSE(d.get_can_write(id));
        const double v = d.get_switch_value(id);
        CHECK(v >= d.get_min_switch_value(id));
        CHECK(v <= d.get_max_switch_value(id));
        require_alpaca_error([&] { d.set_switch_value(id, d.get_min_switch_value(id)); }, AlpacaError::NotImplemented);
    }
    // A poll serves new readings.
    rig.fake().set_raw(0x05, 27650);  // 22.50 degC
    rig.tick();
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(22.5));
}

TEST_CASE("SVBONY SV241 Switch Driver - the outputs the box reports", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_status_byte(2, 0x01);  // DC3 on: any non-zero byte is on
    rig.fake().set_status_byte(7, 198);   // adjustable output
    rig.fake().set_status_byte(8, 120);   // PWM1
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK_FALSE(d.get_switch(kDc1));
    CHECK(d.get_switch(2));
    CHECK(d.get_switch_value(2) == 1.0);
    CHECK(d.get_switch_value(kAdjustable) == Catch::Approx(12.0));  // raw 198, 11.97 V
    CHECK(d.get_switch(kAdjustable));
    CHECK(d.get_switch_value(kPwm1) == 120.0);
    CHECK_FALSE(d.get_switch(kPwm2));
    // PWM1 is the box's automatic heater, so it is read-only: a write is refused and nothing is sent.
    CHECK_FALSE(d.get_can_write(kPwm1));
    CHECK(d.get_can_write(kPwm2));
    require_alpaca_error([&] { d.set_switch_value(kPwm1, 100.0); }, AlpacaError::NotImplemented);
    CHECK(rig.fake().sets().empty());
}

// Falsified by: svbony_sv241_switch_driver.cpp write_output() sending P2 = 1 for "on" (the vendor sends FF).
TEST_CASE("SVBONY SV241 Switch Driver - switching a port", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch(kDc5, true);
    CHECK(d.get_switch(kDc5));
    d.set_switch_value(kUsb35, 1.0);
    CHECK(d.get_switch_value(kUsb35) == 1.0);
    // Writing on to a port already on leaves it on: no toggle (the vendor driver's defect 3).
    d.set_switch(kDc5, true);
    CHECK(d.get_switch(kDc5));
    d.set_switch(kDc5, false);
    CHECK_FALSE(d.get_switch(kDc5));

    const auto sets = rig.fake().sets();
    REQUIRE(sets.size() == 4);
    CHECK((sets[0].p1 == 4 && sets[0].p2 == 0xFF));
    CHECK((sets[1].p1 == 6 && sets[1].p2 == 0xFF));
    CHECK((sets[2].p1 == 4 && sets[2].p2 == 0xFF));
    CHECK((sets[3].p1 == 4 && sets[3].p2 == 0x00));
    CHECK(rig.fake().bad_checksums() == 0);
}

// Issue #3922: a value goes to the nearest of the two states, as the reported 0 or 1 says. Falsified by:
// svbony_sv241_switch_driver.cpp write_output() taking any value above 0 as on.
TEST_CASE("SVBONY SV241 Switch Driver - an on/off output takes the nearest step", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(kDc5, 0.6);
    CHECK(d.get_switch_value(kDc5) == 1.0);
    d.set_switch_value(kDc5, 0.1);
    CHECK(d.get_switch_value(kDc5) == 0.0);
    const auto sets = rig.fake().sets();
    REQUIRE(sets.size() == 2);
    CHECK(sets[0].p2 == 0xFF);
    CHECK(sets[1].p2 == 0x00);
}

// Falsified by: svbony_sv241_switch_driver.cpp write_output() sending the volts (12) instead of the raw value (C6).
TEST_CASE("SVBONY SV241 Switch Driver - the adjustable output and the heaters", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_switch_step(kAdjustable) == 0.1);
    CHECK(d.get_max_switch_value(kAdjustable) == Catch::Approx(15.3));

    d.set_switch_value(kAdjustable, 12.0);
    CHECK(rig.fake().status_bytes()[7] == 0xC6);
    CHECK(d.get_switch_value(kAdjustable) == Catch::Approx(12.0));  // raw 198, served on the 0.1 V grid
    d.set_switch_value(kAdjustable, 9.9);
    CHECK(d.get_switch_value(kAdjustable) == Catch::Approx(9.9));
    d.set_switch(kAdjustable, false);
    CHECK(rig.fake().status_bytes()[7] == 0);

    d.set_switch_value(kPwm2, 100.0);
    CHECK(rig.fake().status_bytes()[9] == 100);
    CHECK(d.get_switch_value(kPwm2) == 100.0);
    d.set_switch_value(kPwm2, 253.0);
    CHECK(rig.fake().status_bytes()[9] == 253);
    CHECK(d.get_switch(kPwm2));

    const auto sets = rig.fake().sets();
    REQUIRE(sets.size() == 5);
    CHECK((sets[0].p1 == 7 && sets[0].p2 == 0xC6));
    CHECK((sets[3].p1 == 9 && sets[3].p2 == 100));
    CHECK((sets[4].p1 == 9 && sets[4].p2 == 253));
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_checksum() keeping a sum of exactly 255 as 0xFF (the fake,
// like the box, ignores the request and the write fails).
TEST_CASE("SVBONY SV241 Switch Driver - writes whose request sums to 255 apply", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_switch_value(kPwm2, 203.0);  // 24 06 01 09 CB: the rig's ConformU issue
    CHECK(rig.fake().status_bytes()[9] == 203);
    d.set_switch_value(kAdjustable, 12.4);  // raw 205: 24 06 01 07 CD
    CHECK(rig.fake().status_bytes()[7] == 205);
    CHECK(rig.fake().bad_checksums() == 0);
}

TEST_CASE("SVBONY SV241 Switch Driver - Value range validation", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    auto& d = rig.driver();
    // InvalidValue precedes the connection check (AGENTS.md): the ranges are static.
    require_alpaca_error([&] { d.set_switch_value(kDc1, 2.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kAdjustable, 15.4); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kDc1, 1.0); }, AlpacaError::NotConnected);
    REQUIRE(rig.connect());
    // A read-only switch refuses an out-of-range value as InvalidValue too, an in-range one as NotImplemented.
    require_alpaca_error([&] { d.set_switch_value(kPwm1, 254.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kPwm1, 10.0); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)d.get_switch_value(-1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)d.get_switch_value(16); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)d.get_switch_name(16); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kDc1, 2.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kDc1, -0.5); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kAdjustable, 15.4); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kAdjustable, -1.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kPwm2, 254.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { d.set_switch_value(kPwm2, std::numeric_limits<double>::quiet_NaN()); },
                         AlpacaError::InvalidValue);
    CHECK(rig.fake().sets().empty());
}

TEST_CASE("SVBONY SV241 Switch Driver - async is not supported and names are kept", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK_FALSE(d.get_can_async(kDc1));
    CHECK(d.get_state_change_complete(kDc1));
    require_alpaca_error([&] { d.set_async(kDc1, true); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { d.set_async_value(kDc1, 1.0); }, AlpacaError::MethodNotImplemented);
    CHECK(d.get_switch_name(kUsb35) == "USB3-5");
    d.set_switch_name(kUsb35, "Camera hub");
    CHECK(d.get_switch_name(kUsb35) == "Camera hub");
    CHECK(d.get_switch_description(kAdjustable).find("15.3") != std::string::npos);
    CHECK(rig.fake().sets().empty());
}

// Falsified by: alpacadriver.h command_bool() returning false instead of throwing.
TEST_CASE("SVBONY SV241 Switch Driver - Commands and Actions are refused and send nothing",
          "[svbony][sv241][switch][fake]") {
    const bool connected = GENERATE(false, true);
    CAPTURE(connected);
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    if (connected) REQUIRE(rig.connect());
    auto& d = rig.driver();
    const auto sent = rig.fake().requests().size();
    CHECK(d.get_supported_actions().empty());
    CHECK_FALSE(d.can_action("anything"));
    require_alpaca_error([&] { (void)d.action("anything", ""); }, AlpacaError::ActionNotImplemented);
    for (const bool raw : {false, true}) {
        require_alpaca_error([&] { (void)d.command_blind("x", raw); }, AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { (void)d.command_bool("x", raw); }, AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { (void)d.command_string("x", raw); }, AlpacaError::MethodNotImplemented);
    }
    CHECK(rig.fake().requests().size() == sent);
}

// Falsified by: svbony_sv241_switch_driver.cpp set_async() without its require_connected() (SetAsync while
// disconnected is not NotConnected).
TEST_CASE("SVBONY SV241 Switch Driver - the async members check the id, then the connection",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    auto& d = rig.driver();
    const auto refuse_all = [&](int id, int code) {
        CAPTURE(id);
        require_alpaca_error([&] { d.set_async(id, true); }, code);
        require_alpaca_error([&] { d.set_async_value(id, 1.0); }, code);
        require_alpaca_error([&] { d.cancel_async(id); }, code);
    };
    const auto refuse_reads = [&](int id, int code) {
        CAPTURE(id);
        require_alpaca_error([&] { (void)d.get_can_async(id); }, code);
        require_alpaca_error([&] { (void)d.get_state_change_complete(id); }, code);
    };
    for (const int id : {-1, 16}) {
        refuse_all(id, AlpacaError::InvalidValue);
        refuse_reads(id, AlpacaError::InvalidValue);
    }
    refuse_all(kDc1, AlpacaError::NotConnected);
    refuse_reads(kDc1, AlpacaError::NotConnected);
    REQUIRE(rig.connect());
    refuse_all(kDc1, AlpacaError::MethodNotImplemented);
    refuse_all(kAmbient, AlpacaError::MethodNotImplemented);
    CHECK(rig.fake().sets().empty());
}

// Falsified by: svbony_sv241_switch_driver.cpp disconnect_locked() without its close_link_locked() (the port stays
// claimed after the Disconnect).
TEST_CASE("SVBONY SV241 Switch Driver - Disconnect runs in the background, writes nothing and frees the port",
          "[svbony][sv241][switch][fake]") {
    alpacacore::test::Latch held;
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&held](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "run_connection_task: entry connect=false")
                                                     held.block();
                                             });
    const alpacacore::test::ReleaseLatchOnExit release{held};
    CHECK_FALSE(d.get_connecting());
    REQUIRE(alpacacore::util::serial_port_holder(rig.fake().slave_path()).has_value());
    d.disconnect();
    REQUIRE(held.wait_entered());
    CHECK(d.get_connecting());
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !d.get_connecting(); }, kBound));
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_last_connect_error().empty());
    require_alpaca_error([&] { (void)d.get_switch(kDc1); }, AlpacaError::NotConnected);
    CHECK(rig.fake().sets().empty());  // the outputs stay as they are
    CHECK_FALSE(alpacacore::util::serial_port_holder(rig.fake().slave_path()).has_value());
}

TEST_CASE("SVBONY SV241 Switch Driver - DeviceState", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    const auto state = rig.driver().get_device_state();
    CHECK(state.size() == 16 * 3 + 1);
    CHECK(state.back().name == "TimeStamp");
}

// Falsified by: svbony_sv241_switch_driver.cpp write_output() returning without the read-back (a box that ignores
// the write reads as switched).
TEST_CASE("SVBONY SV241 Switch Driver - a write the box does not apply fails", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    rig.fake().set_ignore_sets(true);
    const auto msg = alpaca_error_message([&] { d.set_switch(kDc1, true); }, AlpacaError::DriverException);
    CHECK(msg.find("still reports 0") != std::string::npos);
    CHECK_FALSE(d.get_switch(kDc1));  // served as the box reports it
    CHECK(d.get_connected());

    rig.fake().set_ignore_sets(false);
    rig.fake().set_muted(true);
    const auto silent = alpaca_error_message([&] { d.set_switch(kDc1, true); }, AlpacaError::DriverException);
    CHECK(silent.find("did not answer the read-back") != std::string::npos);
    CHECK(d.get_connected());
}

TEST_CASE("SVBONY SV241 Switch Driver - out-of-range readings are refused, a humidity overshoot reads 100",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_raw(0x06, 25400 + 10300);  // 103 %
    rig.fake().set_raw(0x03, 9000);           // 90 V
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_switch_value(kHumidity) == 100.0);
    CHECK(d.get_switch_value(kDewPoint) == Catch::Approx(20.0).margin(0.01));
    require_alpaca_error([&] { (void)d.get_switch_value(kInputVoltage); }, AlpacaError::DriverException);
    // DeviceState leaves out the one switch it cannot read.
    CHECK(d.get_device_state().size() == 15 * 3 + 1);
}

TEST_CASE("SVBONY SV241 Switch Driver - a booting box is waited out, noise before a reply is skipped",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().boot_next(3);
    rig.fake().set_reply_prefix("\x00\xFF garbage ");
    REQUIRE(rig.connect());
    CHECK(rig.driver().get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    CHECK(rig.fake().sets().empty());
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp open_sv241_link() setting 115200 on every open (each Connect
// restarts the box).
TEST_CASE("SVBONY SV241 Switch Driver - the first open restarts a freshly plugged box once, a reconnect does not",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    CHECK(rig.fake().in_reset());  // a fresh port's speed is not B0: the first open holds the box in reset
    rig.fake().set_power_on_outputs({0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x50});  // the rig's
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(rig.fake().boots() == 1);
    CHECK(d.get_switch(kDc1));  // what the box reports after its restart
    CHECK(d.get_switch_value(kPwm2) == 80.0);
    CHECK(d.get_device_firmware() == std::optional<std::string>("SV241Pro V1.3 2025-12-18"));

    d.set_connected(false);
    CHECK_FALSE(d.get_device_firmware().has_value());
    CHECK_FALSE(rig.fake().in_reset());  // the close left the port parked at B0
    REQUIRE(rig.connect());
    rig.tick();
    d.set_connected(false);
    REQUIRE(rig.connect());
    CHECK(rig.fake().boots() == 1);
    CHECK(d.get_device_firmware() == std::optional<std::string>("SV241Pro V1.3 2025-12-18"));  // kept from the restart
    CHECK(rig.fake().sets().empty());
}

// Falsified by: svbony_sv241_switch_driver.cpp open_and_identify() without its sv241_reset() fallback.
TEST_CASE("SVBONY SV241 Switch Driver - a box that does not answer a quiet open is restarted once",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_connected(false);

    rig.fake().set_hung(true);  // a restart recovers it
    REQUIRE(rig.connect());
    CHECK(rig.fake().boots() == 2);
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    d.set_connected(false);

    rig.fake().set_muted(true);  // a restart does not: one per Connect, then the refusal
    const auto msg = alpaca_error_message([&] { d.set_connected(true); }, AlpacaError::NotConnected);
    CHECK(msg.find("No SVBONY SV241 answered") != std::string::npos);
    CHECK(rig.fake().boots() == 3);
    CHECK(rig.fake().sets().empty());
}

// Falsified by: svbony_sv241_switch_driver.cpp open_and_identify() committing the first reading after a restart.
TEST_CASE("SVBONY SV241 Switch Driver - a restart's start-up readings are waited out",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_warmup(1200ms);
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(rig.fake().count(0x03) >= 2);  // readings until the placeholders were gone
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(20.0));
    CHECK(d.get_switch_value(kHumidity) == Catch::Approx(45.0));
    CHECK(d.get_switch_value(kLens) == Catch::Approx(18.5));
}

// Falsified by: svbony_sv241_switch_driver.cpp open_and_identify() waiting only after a restart it caused itself
// (without climate_startup()).
TEST_CASE("SVBONY SV241 Switch Driver - a quiet open during a start-up the driver did not cause waits it out",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    d.set_connected(false);

    rig.fake().start_warmup(1200ms);  // its 12 V was cycled: placeholders, but no restart over USB
    const auto before = rig.fake().count(0x05);
    REQUIRE(rig.connect());
    CHECK(rig.fake().boots() == 1);
    CHECK(rig.fake().count(0x05) - before >= 2);  // readings until the placeholders were gone
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(20.0));
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    d.set_connected(false);

    rig.fake().set_raw(0x03, 0);  // the 12 V input is off: a real 0 V, not a start-up, is served at once
    const auto quiet = rig.fake().count(0x03);
    REQUIRE(rig.connect());
    CHECK(rig.fake().count(0x03) - quiet == 1);
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(0.0));
    CHECK(rig.fake().sets().empty());
}

// Falsified by: svbony_sv241_switch_driver.cpp poll_once() committing the reading without merge_startup_locked().
TEST_CASE("SVBONY SV241 Switch Driver - start-up readings mid-session keep the last real value for the warm-up only",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    rig.fake().set_raw(0x05, 25600);  // ambient: its start-up placeholder (2.0 degC)
    rig.fake().set_raw(0x03, 0);      // input voltage: its start-up placeholder
    rig.fake().set_raw(0x06, 30000);  // humidity: a real change, served at once
    rig.tick();
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(20.0));
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    CHECK(d.get_switch_value(kHumidity) == Catch::Approx(46.0));
    rig.tick();
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(20.0));

    rig.clock().advance(16s);  // past kSv241Warmup: a voltage that stays 0 is served as read
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    rig.tick();
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(2.0));
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(0.0));

    rig.fake().set_raw(0x05, 27650);
    rig.tick();
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(22.5));
}

TEST_CASE("SVBONY SV241 Switch Driver - Identity refusals", "[svbony][sv241][switch][fake]") {
    {
        Sv241Rig rig;
        rig.fake().set_foreign_reply(std::string("{\"res\":{\"get\":{\"SN\":\"ESATTO30001\"}}}\r\n"));
        const auto msg = alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
        CHECK(msg.find("No SVBONY SV241 answered") != std::string::npos);
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
        CHECK(rig.fake().sets().empty());
    }
    {
        Sv241Rig rig;
        rig.fake().set_muted(true);
        require_alpaca_error([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
        CHECK_FALSE(rig.driver().get_connected());
    }
    {
        auto d = sv::create_svbony_sv241_switch(0, "/dev/nonexistent-sv241");
        require_alpaca_error([&] { d->set_connected(true); }, AlpacaError::NotConnected);
    }
}

TEST_CASE("SVBONY SV241 Switch Driver - a silent box faults the link and a reply restores it",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    rig.fake().set_muted(true);
    rig.tick(2);
    CHECK(d.get_link_fault().empty());  // two misses do not latch
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    rig.tick();
    CHECK(d.get_connected());
    CHECK_FALSE(d.get_link_fault().empty());
    const auto read = alpaca_error_message([&] { (void)d.get_switch_value(kDc1); }, AlpacaError::DriverException);
    CHECK(read.find("communications compromised") != std::string::npos);
    require_alpaca_error([&] { d.set_switch(kDc1, true); }, AlpacaError::DriverException);
    CHECK(rig.fake().sets().empty());  // nothing is written while faulted
    // Static metadata keeps answering.
    CHECK(d.get_switch_name(kDc1) == "DC1");

    rig.fake().set_muted(false);
    rig.tick();
    CHECK(d.get_link_fault().empty());
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));
}

// Falsified by: svbony_sv241_switch_driver.cpp note_poll_failure() never treating a stale fault as a loss.
TEST_CASE("SVBONY SV241 Switch Driver - a fault past the link-loss bound drops Connected",
          "[svbony][sv241][switch][fake][link-lost]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();

    rig.fake().set_muted(true);
    rig.tick(3);
    CHECK(d.get_connected());
    rig.clock().advance(31s);
    REQUIRE(rig.clock().wait_for_woken_settled(kBound));
    CHECK_FALSE(d.get_connected());
    require_alpaca_error([&] { (void)d.get_switch_value(kDc1); }, AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(rig.fake().slave_path()));
    CHECK(d.get_link_fault().find("stopped answering") != std::string::npos);

    rig.fake().set_muted(false);
    REQUIRE(rig.connect());
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    CHECK(d.get_link_fault().empty());
}

// Falsified by: svbony_sv241_switch_driver.cpp lose_link_locked() without its link_lost_at_.note(clock_.now()) call.
TEST_CASE("SVBONY SV241 Switch Driver - a lost link is stamped once and the next Connect clears it",
          "[svbony][sv241][switch][fake][link-lost]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    CHECK_FALSE(sv::consume_sv241_link_lost_at_for_testing(rig.driver()).has_value());

    const auto lose = [&] {
        rig.fake().set_muted(true);
        rig.tick(3);
        rig.clock().advance(31s);
        const auto lost_at = rig.clock().now();
        REQUIRE(rig.clock().wait_for_woken_settled(kBound));
        REQUIRE_FALSE(rig.driver().get_connected());
        return lost_at;
    };

    lose();
    rig.clock().advance(5s);
    rig.fake().set_muted(false);
    REQUIRE(rig.connect());
    CHECK_FALSE(sv::consume_sv241_link_lost_at_for_testing(rig.driver()).has_value());

    const auto lost_at = lose();
    rig.clock().advance(5s);
    CHECK(sv::consume_sv241_link_lost_at_for_testing(rig.driver()) == lost_at);
    CHECK_FALSE(sv::consume_sv241_link_lost_at_for_testing(rig.driver()).has_value());
}

// Falsified by: svbony_sv241_switch_driver.cpp poll_once() treating a dead link as a failed poll (DriverException).
TEST_CASE("SVBONY SV241 Switch Driver - a cable pulled during a poll loses the link at once",
          "[svbony][sv241][switch][fake][link-lost]") {
    FakeTaskClock clock;
    auto fake = std::make_unique<FakeSvbonySv241>();
    REQUIRE(fake->ok());
    alpacacore::test::ReplugPort port{*fake};
    const std::string node = fake->slave_path();
    auto driver = sv::create_svbony_sv241_switch(0, port.path.string(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));

    fake->gate_next();
    clock.advance(kTick);
    REQUIRE(fake->wait_gate_reached(kBound));
    fake->sever_link();
    REQUIRE(clock.wait_for_woken_settled(kBound));
    CHECK(clock.waiter_count() == 0);  // the poll ended in that tick
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_switch_value(kDc1); }, AlpacaError::NotConnected);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
    CHECK(driver->get_link_fault().find("serial link lost") != std::string::npos);

    // A replugged box comes back on the next Connect.
    auto replugged = std::make_unique<FakeSvbonySv241>();
    REQUIRE(replugged->ok());
    port.replug(*replugged);
    fake = std::move(replugged);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(driver->get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
}

// Falsified by: svbony_sv241_switch_driver.cpp write_output() treating a dead link as DriverException.
TEST_CASE("SVBONY SV241 Switch Driver - a write to an unplugged box loses the link",
          "[svbony][sv241][switch][fake][link-lost]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    rig.fake().sever_link();
    require_alpaca_error([&] { d.set_switch(kDc1, true); }, AlpacaError::NotConnected);
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_link_fault().find("serial link lost") != std::string::npos);
}

// Falsified by: svbony_sv241_switch_driver.cpp write_output() throwing NotConnected for a write that failed with no
// loss errno.
TEST_CASE("SVBONY SV241 Switch Driver - a write that cannot be sent fails, a lost read-back loses the link",
          "[svbony][sv241][switch][fake][link-lost]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    {
        const WriteSeam seam(write_einval);
        const auto msg = alpaca_error_message([&] { d.set_switch(kDc1, true); }, AlpacaError::DriverException);
        CHECK(msg.find("writing switch 0 failed") != std::string::npos);
    }
    CHECK(d.get_connected());  // the link survives a write error that is no loss
    CHECK(rig.fake().sets().empty());

    g_writes_left.store(1);  // the Set goes out, the read-back's Status request finds the cable gone
    {
        const WriteSeam seam(write_then_eio);
        require_alpaca_error([&] { d.set_switch(kDc1, true); }, AlpacaError::NotConnected);
    }
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_link_fault().find("serial link lost") != std::string::npos);
    CHECK(rig.fake().sets().size() == 1);
}

// Falsified by: svbony_sv241_switch_driver.cpp open_and_identify() treating a dead link during the reads as a silent
// box (the Connect would retry and restart a box that is gone).
TEST_CASE("SVBONY SV241 Switch Driver - a box unplugged during the Connect's reads fails it",
          "[svbony][sv241][switch][fake][link-lost]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    const std::string node = rig.fake().slave_path();
    g_writes_left.store(0);
    {
        const WriteSeam seam(write_then_eio);
        const auto msg = alpaca_error_message([&] { rig.driver().set_connected(true); }, AlpacaError::NotConnected);
        CHECK(msg.find("went away during the connect") != std::string::npos);
    }
    CHECK_FALSE(rig.driver().get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
    CHECK(rig.fake().boots() == 1);  // the open's restart only: no forced one for a box that is gone
}

// Falsified by: svbony_sv241_switch_driver.cpp open_and_identify() ignoring forced.dead after sv241_reset().
TEST_CASE("SVBONY SV241 Switch Driver - a box unplugged during the forced restart fails the Connect",
          "[svbony][sv241][switch][fake][link-lost]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    const std::string node = rig.fake().slave_path();
    REQUIRE(rig.connect());  // parks the port: the next open is quiet
    auto& d = rig.driver();
    d.set_connected(false);

    rig.fake().set_hung(true);  // the quiet open gets no answer, so the Connect restarts the box
    rig.fake().unplug_at(FakeSvbonySv241::Unplug::AtReset);
    const auto msg = alpaca_error_message([&] { d.set_connected(true); }, AlpacaError::NotConnected);
    CHECK(msg.find("failed while the box restarted") != std::string::npos);
    CHECK_FALSE(d.get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
}

// Falsified by: svbony_sv241_switch_driver.cpp poll_once() deciding the restart from reading_ (whose placeholders are
// merged away), which warned on every poll of the warm-up.
TEST_CASE("SVBONY SV241 Switch Driver - a box that restarts mid-session is reported", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    std::atomic<int> warnings{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.find("seems to have restarted") != std::string_view::npos)
                                                     warnings.fetch_add(1);
                                             });
    rig.fake().start_warmup(60s);  // every sensor sends its start-up placeholder, as after a power cycle
    rig.tick();
    CHECK(warnings.load() == 1);
    CHECK(d.get_switch_value(kAmbient) == Catch::Approx(20.0));  // the last real value, for the warm-up
    rig.tick();
    CHECK(warnings.load() == 1);  // once per restart, not once per poll
}

// Falsified by: svbony_sv241_switch_driver.cpp value_locked() serving a dew point for a humidity of 0.
TEST_CASE("SVBONY SV241 Switch Driver - a humidity of 0 has no dew point", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_raw(0x06, 25400);  // 0 %
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_switch_value(kHumidity) == Catch::Approx(0.0));
    const auto msg = alpaca_error_message([&] { (void)d.get_switch_value(kDewPoint); }, AlpacaError::DriverException);
    CHECK(msg.find("humidity above 0") != std::string::npos);
}

TEST_CASE("SVBONY SV241 Switch Driver - a refused poll thread fails the Connect", "[svbony][sv241][switch][fake]") {
    FakeSvbonySv241 fake;
    REQUIRE(fake.ok());
    FakeTaskClock clock;
    auto driver = sv::create_svbony_sv241_switch(0, fake.slave_path(), clock);
    pace_on_clock(clock, fake);
    sv::seams_for_testing(*driver).poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("SVBONY SV241 Switch Driver - destruction while connected releases the port",
          "[svbony][sv241][switch][fake]") {
    FakeSvbonySv241 fake;
    REQUIRE(fake.ok());
    {
        FakeTaskClock clock;
        auto driver = sv::create_svbony_sv241_switch(0, fake.slave_path(), clock);
        pace_on_clock(clock, fake);
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    CHECK(fake.sets().empty());
}

// --- Auto-detect ---

namespace {

using Info = sv::Sv241ConnectionConfig;

Info spawn(std::unique_ptr<FakeSvbonySv241>& fake) {
    fake = std::make_unique<FakeSvbonySv241>();
    return Info{fake->slave_path()};
}

alpacacore::test::DeferredFactory<Info> make_deferred() {
    return [](alpacacore::util::ConnectionResolver<Info> resolver) -> std::unique_ptr<alpacacore::AlpacaDriver> {
        return sv::create_svbony_sv241_switch_deferred(0, std::move(resolver));
    };
}

std::string canonical(const std::string& path) { return std::filesystem::canonical(path).string(); }

}  // namespace

TEST_CASE("SVBONY SV241 auto-detect - a failed scan refuses the connect, not construction",
          "[svbony][sv241][switch][unit]") {
    alpacacore::test::check_deferred_connect_refused<Info>(make_deferred(), "No SVBONY SV241 found");
}

TEST_CASE("SVBONY SV241 auto-detect - resolves at connect and reuses the endpoint", "[svbony][sv241][switch][fake]") {
    std::unique_ptr<FakeSvbonySv241> fake;
    alpacacore::test::check_deferred_connect_reuses_endpoint<Info>(make_deferred(), [&fake] { return spawn(fake); });
}

TEST_CASE("SVBONY SV241 auto-detect - re-scans when the resolved endpoint dies", "[svbony][sv241][switch][fake]") {
    // The old endpoint dies by removing its link, never by destroying its fake (the pts number would be freed for
    // another ctest process: see the ECCO case).
    std::vector<std::unique_ptr<FakeSvbonySv241>> fakes;
    std::unique_ptr<alpacacore::test::ReplugPort> link;
    alpacacore::test::check_deferred_connect_re_resolves<Info>(make_deferred(), [&fakes, &link] {
        link.reset();
        fakes.push_back(std::make_unique<FakeSvbonySv241>());
        link = std::make_unique<alpacacore::test::ReplugPort>(*fakes.back());
        return Info{link->path.string()};
    });
}

TEST_CASE("SVBONY SV241 auto-detect - the production factory constructs with no hardware",
          "[svbony][sv241][switch][unit]") {
    std::unique_ptr<alpacacore::SwitchDriver> driver;
    REQUIRE_NOTHROW(driver = sv::create_svbony_sv241_switch_by_index(0, 0));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error(
        [] { (void)sv::create_svbony_sv241_switch_deferred(0, alpacacore::util::ConnectionResolver<Info>{}); },
        AlpacaError::InvalidValue);
}

// Falsified by: svbony_sv241_switch_driver.cpp probe_sv241_port() returning true for any reply (the foreign port is
// listed).
TEST_CASE("SVBONY SV241 scan - finds the box among CH340 ports and never probes other bridges",
          "[svbony][sv241][autodetect][fake]") {
    // The rig (2026-12-09): the box's CH340 had a CH340-based device and three CP2102N devices beside it.
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSvbonySv241 box;
    FakeSvbonySv241 foreign;    // another CH340 device, without a USB serial number either: a raw node
    FakeSvbonySv241 cp210x;     // a CP2102N device: never probed
    FakeSvbonySv241 unrelated;  // an FTDI device: never probed
    foreign.set_foreign_reply(std::string("{\"res\":{\"get\":{\"SN\":\"ESATTO30001\"}}}\r\n"));
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", box.slave_path());
    tree.add_linked_port("ttyUSB3", foreign.slave_path(), "1a86", "", "USB Serial");
    tree.add_by_id_link("usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_3486f907-if00-port0",
                        cp210x.slave_path());
    tree.add_linked_port("ttyUSB5", unrelated.slave_path(), "0403", "FTDI", "FT232R USB UART");

    const auto ports = sv::enumerate_sv241_ports(tree.roots());
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].port_path == canonical(box.slave_path()));
    CHECK(ports[0].device_id == "usb-1a86_USB_Serial-if00-port0");
    CHECK(foreign.count(0x03) >= 1);  // probed, and refused
    CHECK(cp210x.requests().empty());
    CHECK(unrelated.requests().empty());
    CHECK(box.sets().empty());
    for (const auto& r : box.requests()) CHECK(r.command == 0x03);  // the probe sends one read

    CHECK(sv::resolve_sv241_by_index(0, tree.roots()).serial_port == canonical(box.slave_path()));
    require_alpaca_error([&] { (void)sv::resolve_sv241_by_index(1, tree.roots()); }, AlpacaError::InvalidValue);
}

TEST_CASE("SVBONY SV241 scan - skips held and silent ports, counts a connected box, finds raw nodes",
          "[svbony][sv241][autodetect][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSvbonySv241 raw;      // no by-id name: found through /dev/ttyUSB12
    FakeSvbonySv241 held;     // another device's link: never opened
    FakeSvbonySv241 mute;     // never answers
    FakeSvbonySv241 session;  // a connected SV241 holds it: counted, never probed
    mute.set_muted(true);
    tree.add_linked_port("ttyUSB12", raw.slave_path(), "1a86", "", "USB Serial");
    tree.add_by_id_link("usb-1a86_USB_Serial_HELD-if00-port0", held.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_MUTE-if00-port0", mute.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_SESS-if00-port0", session.slave_path());

    auto other =
        alpacacore::util::SerialPortClaim::acquire(held.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other");
    REQUIRE(other.held());
    FakeTaskClock clock;
    auto driver = sv::create_svbony_sv241_switch(0, session.slave_path(), clock);
    pace_on_clock(clock, session);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    const auto session_requests = session.requests().size();

    std::atomic<int> found_lines{0};
    std::atomic<bool> wrong_tag{false};
    std::atomic<int> counted_lines{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info,
        [&](alpacacore::logging::LogLevel, std::string_view tag, std::string_view message) {
            if (message.starts_with("Found ")) {
                ++found_lines;
                if (tag != "SVBONY SV241") wrong_tag = true;
            }
            if (message.starts_with("Counted ")) ++counted_lines;
        });
    const auto ports = sv::enumerate_sv241_ports(tree.roots());
    CHECK(found_lines.load() == 1);
    CHECK_FALSE(wrong_tag.load());
    CHECK(counted_lines.load() == 1);
    CHECK(ports.size() == 2);
    CHECK(std::count_if(ports.begin(), ports.end(),
                        [&](const auto& p) { return p.port_path == canonical(raw.slave_path()) && !p.held; }) == 1);
    CHECK(std::count_if(ports.begin(), ports.end(),
                        [&](const auto& p) { return p.port_path == canonical(session.slave_path()) && p.held; }) == 1);
    CHECK(held.requests().empty());
    CHECK(mute.count(0x03) >= 1);
    CHECK(session.requests().size() == session_requests);
    driver->set_connected(false);
}

// Falsified by: svbony_sv241_switch_driver.cpp probe_sv241_port() restarting a port that does not answer.
TEST_CASE("SVBONY SV241 scan - parks the ports it opens and restarts nothing that does not answer",
          "[svbony][sv241][autodetect][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSvbonySv241 box;
    FakeSvbonySv241 hung;
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", box.slave_path());
    tree.add_by_id_link("usb-1a86_USB_Serial_HUNG-if00-port0", hung.slave_path());
    REQUIRE(sv::enumerate_sv241_ports(tree.roots()).size() == 2);
    CHECK(box.boots() == 1);  // freshly plugged: the first open restarts each
    CHECK(hung.boots() == 1);

    hung.set_hung(true);
    const auto ports = sv::enumerate_sv241_ports(tree.roots());
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].port_path == canonical(box.slave_path()));
    CHECK(box.boots() == 1);
    CHECK(hung.boots() == 1);

    // The scan left the box's port parked: the Connect after it does not restart the box again.
    FakeTaskClock clock;
    auto driver = sv::create_svbony_sv241_switch(0, box.slave_path(), clock);
    pace_on_clock(clock, box);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(box.boots() == 1);
    driver->set_connected(false);
}

// Falsified by: svbony_sv241_switch_driver.cpp probe_sv241_port() returning false at the first boot text.
TEST_CASE("SVBONY SV241 scan - skips a node it cannot open and waits out a booting box",
          "[svbony][sv241][autodetect][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSvbonySv241 box;
    box.boot_next(1);  // the probe's first read gets boot text: the box is still starting
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", box.slave_path());
    // A CH340 name whose node is no tty: the open's line setup fails, and the probe skips it.
    const auto not_a_tty = tree.dev() / "not-a-tty";
    { std::ofstream(not_a_tty) << "x"; }
    tree.add_by_id_link("usb-1a86_USB_Serial_FILE-if00-port0", not_a_tty.string());
    const auto ports = sv::enumerate_sv241_ports(tree.roots());
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].port_path == canonical(box.slave_path()));
    CHECK(box.count(0x03) == 2);  // the boot text, then the reply
}

// Falsified by: svbony_sv241_switch_driver.cpp open_and_identify() without take_probe_restart().
TEST_CASE("SVBONY SV241 scan - the Connect after a probe that restarted the box waits out its start-up",
          "[svbony][sv241][autodetect][fake]") {
    // The rig (2026-12-09): auto-detect's probe restarted the freshly plugged box, and the Connect's quiet open read
    // all start-up placeholders 190 ms later.
    alpacacore::test::FakeUsbSerialTree tree;
    FakeTaskClock clock;
    FakeSvbonySv241 box;
    pace_on_clock(clock, box);  // before the probe's restart, which starts the warm-up on the box's clock
    box.set_warmup(1200ms);
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", box.slave_path());
    REQUIRE(sv::enumerate_sv241_ports(tree.roots()).size() == 1);
    REQUIRE(box.boots() == 1);

    auto driver = sv::create_svbony_sv241_switch(0, box.slave_path(), clock);
    const auto before = box.count(0x05);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(box.boots() == 1);
    CHECK(box.count(0x05) - before >= 2);
    CHECK(driver->get_switch_value(kAmbient) == Catch::Approx(20.0));
    CHECK(driver->get_switch_value(kInputVoltage) == Catch::Approx(12.30));
    CHECK(driver->get_device_firmware() == std::optional<std::string>("SV241Pro V1.3 2025-12-18"));

    driver->set_connected(false);  // the probe's record was taken: a reconnect waits for nothing
    const auto quiet = box.count(0x05);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(box.count(0x05) - quiet == 1);
    CHECK(box.sets().empty());
    driver->set_connected(false);
}

TEST_CASE("SVBONY SV241 scan - nothing found refuses NotConnected", "[svbony][sv241][autodetect][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    CHECK(sv::enumerate_sv241_ports(tree.roots()).empty());
    require_alpaca_error([&] { (void)sv::resolve_sv241_by_index(0, tree.roots()); }, AlpacaError::NotConnected);
}

// Falsified by: svbony_sv241_switch_driver.cpp sv241_usb_tokens() still listing the CP210x bridge (10c4).
TEST_CASE("SVBONY SV241 scan - USB tokens", "[svbony][sv241][autodetect][unit]") {
    const auto& tokens = sv::sv241_usb_tokens();
    CHECK(std::find(tokens.begin(), tokens.end(), "1a86") != tokens.end());  // the rig's CH340, 1a86:7523
    CHECK(std::find(tokens.begin(), tokens.end(), "10c4") == tokens.end());
    CHECK(std::find(tokens.begin(), tokens.end(), "CP210") == tokens.end());
}

// --- The wire functions over the fake (svbony_sv241_protocol_wrapper.cpp) ---

// Falsified by: svbony_sv241_protocol_wrapper.cpp open_sv241_link() returning the link when finish_reset() failed.
TEST_CASE("SVBONY SV241 wire - a box unplugged while it boots fails the open", "[svbony][sv241][wire][fake]") {
    FakeSvbonySv241 fake;
    REQUIRE(fake.ok());
    const std::string node = fake.slave_path();
    // Halfway through the boot text. (A unplug when the lines go up is the forced-restart case above: a fresh pty is
    // not parked, so its first open raises no edge the fake sees.)
    fake.unplug_at(FakeSvbonySv241::Unplug::MidBoot);
    sv::Sv241Boot boot;
    std::string error;
    auto link = sv::open_sv241_link(node, alpacacore::util::SerialClaimKind::Link, &boot, &error);
    CHECK_FALSE(link);
    CHECK(boot.reset);
    CHECK(boot.dead);
    CHECK(error.find("failed while the box restarted") != std::string::npos);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(node));
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_reset() going on to finish_reset() after its line change
// failed.
TEST_CASE("SVBONY SV241 wire - a lost link fails a restart and a request", "[svbony][sv241][wire][fake]") {
    FakeSvbonySv241 fake;
    REQUIRE(fake.ok());
    sv::Sv241Boot boot;
    std::string error;
    auto link = sv::open_sv241_link(fake.slave_path(), alpacacore::util::SerialClaimKind::Link, &boot, &error);
    REQUIRE(link);
    REQUIRE(sv::sv241_read_status(link).reply);
    fake.sever_link();

    const sv::Sv241Boot forced = sv::sv241_reset(link);
    CHECK(forced.dead);
    CHECK(forced.err == EIO);
    CHECK_FALSE(forced.reset);
    const sv::Sv241Exchange ex = sv::sv241_read_status(link);
    CHECK(ex.dead);
    CHECK_FALSE(ex.reply);
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_read_all() reporting a failed write as "no reply".
TEST_CASE("SVBONY SV241 wire - a request that cannot be written is named", "[svbony][sv241][wire][fake]") {
    FakeSvbonySv241 fake;
    REQUIRE(fake.ok());
    sv::Sv241Boot boot;
    std::string error;
    auto link = sv::open_sv241_link(fake.slave_path(), alpacacore::util::SerialClaimKind::Link, &boot, &error);
    REQUIRE(link);
    const WriteSeam seam(write_einval);
    const sv::Sv241ReadAll read = sv::sv241_read_all(link);
    CHECK_FALSE(read.reading);
    CHECK_FALSE(read.dead);
    CHECK(read.err == EINVAL);
    CHECK(read.failure.find("writing the input voltage request failed") != std::string::npos);
}

// Falsified by: svbony_sv241_switch_driver.cpp note_input_locked() without its kOverVoltage edge (no warning), or
// warning on every poll above it.
TEST_CASE("SVBONY SV241 Switch Driver - an input above its 12 V rating is warned about once, and served",
          "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    std::atomic<int> warnings{0};
    std::atomic<int> back{0};
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                             [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                                 if (message.find("above its 12 V rating") != std::string_view::npos &&
                                                     level == alpacacore::logging::LogLevel::Warn)
                                                     warnings.fetch_add(1);
                                                 if (message.find("input is back at") != std::string_view::npos)
                                                     back.fetch_add(1);
                                             });
    rig.fake().set_raw(0x03, 1920);  // 19.2 V: a laptop supply on a 12 V box
    REQUIRE(rig.connect());
    auto& d = rig.driver();
    CHECK(d.get_switch_value(kInputVoltage) == Catch::Approx(19.2));  // shown, not refused
    CHECK(warnings.load() == 1);
    rig.tick();
    CHECK(warnings.load() == 1);     // once, not once per poll
    rig.fake().set_raw(0x03, 1480);  // 14.8 V: under the warning, above the all-clear
    rig.tick();
    CHECK(back.load() == 0);
    rig.fake().set_raw(0x03, 1230);
    rig.tick();
    CHECK(back.load() == 1);
    rig.fake().set_raw(0x03, 1600);
    rig.tick();
    CHECK(warnings.load() == 2);  // a new episode warns again
}

// Falsified by: svbony_sv241_switch_driver.cpp kSwitches with the Power maximum back at 200 W (a 13.8 V supply at
// the box's 15 A trip draws more).
TEST_CASE("SVBONY SV241 Switch Driver - a power reading above 200 W is served", "[svbony][sv241][switch][fake]") {
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    rig.fake().set_raw(0x03, 1380);    // 13.8 V
    rig.fake().set_raw(0x07, 139500);  // about 300 W by the vendor's calibration
    REQUIRE(rig.connect());
    const double watts = sv::sv241_power_watts(139500, 13.8);
    REQUIRE(watts > 200.0);
    CHECK(rig.driver().get_switch_value(kPower) == Catch::Approx(watts));
    CHECK(rig.driver().get_max_switch_value(kPower) == 450.0);
}

// Falsified by: svbony_sv241_switch_driver.cpp probe_sv241_port() sleeping its boot retry on the default clock (the
// scan a Connect runs would wait in real time, not on the driver's clock).
TEST_CASE("SVBONY SV241 scan - a booting box's retry sleeps on the clock it is given",
          "[svbony][sv241][autodetect][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeTaskClock clock;
    FakeSvbonySv241 box;
    pace_on_clock(clock, box);
    REQUIRE(box.ok());
    box.boot_next(1);  // the probe's first read gets boot text
    tree.add_by_id_link("usb-1a86_USB_Serial-if00-port0", box.slave_path());
    const auto start = clock.now();
    const auto ports = sv::enumerate_sv241_ports(tree.roots(), clock);
    REQUIRE(ports.size() == 1);
    CHECK(clock.now() - start == sv::kSv241BootRetry);
    CHECK(sv::resolve_sv241_by_index(0, tree.roots(), clock).serial_port == ports[0].port_path);
}

// Falsified by: svbony_sv241_catalog.cpp building the explicit-port driver for a serial entry with no port (its
// factory refuses an empty port when the device is registered).
TEST_CASE("SVBONY SV241 catalog - a serial entry with no port falls back to auto-detect",
          "[svbony][sv241][catalog][unit]") {
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    alpacacore::catalog::register_builtin_factories(catalog);
    alpacacore::catalog::DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", std::string{});
    std::unique_ptr<alpacacore::AlpacaDriver> driver;
    REQUIRE_NOTHROW(driver = catalog.create({"svbony", alpacacore::DeviceType::Switch}, config, 0));
    REQUIRE(driver != nullptr);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: svbony_sv241_switch_driver.cpp set_connected() without its record_disconnect_if_connect_in_flight()
// check (the queued connect task runs after the client's Disconnect and connects).
TEST_CASE("SVBONY SV241 Switch Driver - Connected = false while a connect task is queued cancels it",
          "[svbony][sv241][switch][fake]") {
    alpacacore::test::Latch held;
    Sv241Rig rig;
    REQUIRE(rig.fake().ok());
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&held](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "run_connection_task: entry connect=true") held.block();
                                             });
    const alpacacore::test::ReleaseLatchOnExit release{held};
    rig.driver().connect();
    REQUIRE(held.wait_entered());
    rig.driver().set_connected(false);
    CHECK(rig.driver().get_connecting());  // it returned with the connect task still held
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver().get_connecting(); }, kBound));
    CHECK_FALSE(rig.driver().get_connected());
    CHECK(rig.fake().requests().empty());
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("SVBONY SV241 Switch Driver - the test seams refuse another vendor's driver",
          "[svbony][sv241][switch][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_switch(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::svbony::seams_for_testing(*other), std::bad_cast);
}
#endif
