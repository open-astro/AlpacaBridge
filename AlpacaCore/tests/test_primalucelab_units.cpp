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

// The cases the PrimaLuceLab ALTO cover motor and GIOTTO flat panel share: the unit link and the driver holder
// (primalucelab_unit.h), run once over each device. What only one of them does is in test_primalucelab_alto.cpp and
// test_primalucelab_giotto.cpp.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_link.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_primalucelab.h"
#include "fake_primalucelab_alto.h"
#include "fake_primalucelab_giotto.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "foreign_driver_stubs.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::CalibratorState;
using alpacacore::CoverState;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::FakePrimaLuceAlto;
using alpacacore::test::FakePrimaLuceGiotto;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace pll = alpacacore::vendor::primalucelab;
using Driver = alpacacore::CoverCalibratorDriver;

constexpr auto kPeriod = std::chrono::milliseconds(500);
constexpr auto kBound = std::chrono::milliseconds(5000);
// A silent poll waits out its reply timeouts (a first try and a retry) before it fails.
constexpr auto kSilentBound = std::chrono::milliseconds(10000);

pll::PrimaLuceConnectionConfig port_config(const std::string& port) {
    pll::PrimaLuceConnectionConfig cfg;
    cfg.serial_port = port;
    return cfg;
}

bool contains(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

struct Giotto;

// One device: its factories and seams, and what its own members read in the states the cases put it in.
struct Alto {
    using Fake = FakePrimaLuceAlto;
    using Link = pll::AltoLink;
    using Other = Giotto;
    static constexpr const char* kNoun = "ALTO";
    static constexpr const char* kWhat = "PrimaLuceLab ALTO telescope cover motor over USB serial";
    static constexpr const char* kModel = "PrimaLuceLab ALTO2";  // the Name once the fake's MODNAME was read
    static constexpr const char* kSerial = "ALTO200042";
    static constexpr const char* kFirmware = "1.03.11";
    static constexpr const char* kOtherModname = "GIOTTO";
    // The rig's ALTO-1 and ALTO-2 first.
    static std::vector<std::string> spellings() { return {"ALTO1", "ALTO2", "ALTO", "ALTO-2", "ALTO 3L", "Alto_1"}; }

    static constexpr auto create = [](int n, const std::string& port, auto&... clock) {
        return pll::create_primalucelab_alto(n, port, clock...);
    };
    static constexpr auto create_deferred = pll::create_primalucelab_alto_deferred;
    static constexpr auto create_by_index = [](int n, int i) { return pll::create_primalucelab_alto_by_index(n, i); };
    static constexpr auto resolve_by_index = pll::resolve_primalucelab_alto_by_index;
    static constexpr auto enumerate = pll::enumerate_primalucelab_alto_ports;
    static constexpr auto is_model = pll::primalucelab_is_alto;
    static constexpr auto seams = pll::alto_seams_for_testing;
    static constexpr auto consume_lost_at = pll::consume_primalucelab_alto_link_lost_at_for_testing;

    static void prepare(Fake&) {}
    static void check_specifics(Driver&, Fake& fake) {
        CHECK(fake.count("CAL_ALTO") == 0);  // calibration is never sent
    }
    static void spoil_first_status(Fake& fake) { fake.override_value("POSITION", "5000"); }
    static void check_idle(Driver& d) { CHECK(d.get_cover_state() == CoverState::Closed); }
    static void check_faulted(Driver& d) {
        CHECK(d.get_cover_state() == CoverState::Unknown);
        require_alpaca_error([&]() { (void)d.get_cover_moving(); }, AlpacaError::DriverException);
        require_alpaca_error([&]() { d.open_cover(); }, AlpacaError::DriverException);
        CHECK_FALSE(d.get_calibrator_changing());                        // static: still answers
        CHECK(d.get_calibrator_state() == CalibratorState::NotPresent);  // static: still answers
    }
    static void check_lost(Driver& d) {
        require_alpaca_error([&]() { (void)d.get_cover_state(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { d.open_cover(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { d.calibrator_off(); }, AlpacaError::NotConnected);
    }
};

struct Giotto {
    using Fake = FakePrimaLuceGiotto;
    using Link = pll::GiottoLink;
    using Other = Alto;
    static constexpr const char* kNoun = "GIOTTO";
    static constexpr const char* kWhat = "PrimaLuceLab GIOTTO flat field panel over USB serial";
    static constexpr const char* kModel = "PrimaLuceLab GIOTTO";
    static constexpr const char* kSerial = "GIOTTO15000042";
    static constexpr const char* kFirmware = "1.03.09";
    static constexpr const char* kOtherModname = "ALTO1";
    // The rig's unit behind the ALTO-1 first.
    static std::vector<std::string> spellings() { return {"GIOTTO", "Giotto", "GIOTTO-240", "giotto 300"}; }

    static constexpr auto create = [](int n, const std::string& port, auto&... clock) {
        return pll::create_primalucelab_giotto(n, port, clock...);
    };
    static constexpr auto create_deferred = pll::create_primalucelab_giotto_deferred;
    static constexpr auto create_by_index = [](int n, int i) { return pll::create_primalucelab_giotto_by_index(n, i); };
    static constexpr auto resolve_by_index = pll::resolve_primalucelab_giotto_by_index;
    static constexpr auto enumerate = pll::enumerate_primalucelab_giotto_ports;
    static constexpr auto is_model = pll::primalucelab_is_giotto;
    static constexpr auto seams = pll::giotto_seams_for_testing;
    static constexpr auto consume_lost_at = pll::consume_primalucelab_giotto_link_lost_at_for_testing;

    static void prepare(Fake& fake) { fake.set_max_brightness(4095); }  // not the fake's default
    static void check_specifics(Driver& d, Fake&) { CHECK(d.get_max_brightness() == 4095); }
    static void spoil_first_status(Fake& fake) { fake.override_value("LIGHT", "\"on\""); }
    static void check_idle(Driver& d) { CHECK(d.get_calibrator_state() == CalibratorState::Off); }
    static void check_faulted(Driver& d) {
        CHECK(d.get_calibrator_state() == CalibratorState::Unknown);
        require_alpaca_error([&]() { (void)d.get_calibrator_changing(); }, AlpacaError::DriverException);
        CHECK_FALSE(d.get_cover_moving());  // static: still answers
        require_alpaca_error([&]() { (void)d.get_brightness(); }, AlpacaError::DriverException);
        require_alpaca_error([&]() { d.calibrator_on(1); }, AlpacaError::DriverException);
        CHECK(d.get_cover_state() == CoverState::NotPresent);  // static: still answers
    }
    static void check_lost(Driver& d) {
        require_alpaca_error([&]() { (void)d.get_calibrator_state(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { d.calibrator_off(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { (void)d.get_cover_state(); }, AlpacaError::NotConnected);
    }
};

template <typename Unit>
std::string device() {
    return std::string("PrimaLuceLab ") + Unit::kNoun;
}

// A fake unit and a driver on a fake clock, connected and with its poll parked.
template <typename Unit>
struct Rig {
    Rig() { driver = Unit::create(0, fake.slave_path(), clock); }
    ~Rig() {
        try {
            if (driver && driver->get_connected()) driver->set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }
    bool connect() { return alpacacore::test::connect_and_park(*driver, clock, kBound); }
    void tick(int n = 1, std::chrono::milliseconds bound = kBound) {
        for (int i = 0; i < n; ++i) alpacacore::test::tick(clock, kPeriod, bound);
    }
    FakeTaskClock clock;
    typename Unit::Fake fake;
    std::unique_ptr<Driver> driver;
};

}  // namespace

// Falsified by: primalucelab_unit.h UnitHolder::name() not falling back to the product before a MODNAME reply.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - Defaults", "[primalucelab][covercalibrator][unit]", Alto, Giotto) {
    auto driver = TestType::create(0, "/dev/ttyUSB0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == device<TestType>());  // no MODNAME reply has named the model yet
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_device_firmware() == std::nullopt);
    CHECK(driver->get_link_fault().empty());
}

// Falsified by: fallback_unique_id() of one driver returning the other's prefix.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - Device metadata", "[primalucelab][covercalibrator][unit]", Alto,
                   Giotto) {
    auto driver = TestType::create(3, "/dev/ttyUSB0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == TestType::kWhat);
    CHECK(driver->get_driver_info() == "AlpacaCore " + device<TestType>() + " CoverCalibrator Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == std::string("PRIMALUCELAB_") + TestType::kNoun + "_3");
}

// Falsified by: primalucelab_unit.cpp modname_contains() not ignoring case or separators, or a model check taking the
// other unit's MODNAME.
TEMPLATE_TEST_CASE("PrimaLuceLab unit - MODNAME names the model in each spelling",
                   "[primalucelab][covercalibrator][unit]", Alto, Giotto) {
    for (const auto& name : TestType::spellings()) {
        CAPTURE(name);
        CHECK(TestType::is_model(name));
        CHECK_FALSE(TestType::Other::is_model(name));
    }
    CHECK_FALSE(TestType::is_model("ESATTO2"));
    CHECK_FALSE(TestType::is_model(""));
}

// Falsified by: primalucelab_unit.h UnitHolder::open() not keeping the identity, firmware() answering while
// disconnected, or the link writing to the unit at connect.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - Device specifics once connected",
                   "[primalucelab][covercalibrator][unit]", Alto, Giotto) {
    Rig<TestType> rig;
    TestType::prepare(rig.fake);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_name() == TestType::kModel);  // the MODNAME reply named the model
    REQUIRE(rig.driver->get_device_firmware().has_value());
    CHECK(*rig.driver->get_device_firmware() == TestType::kFirmware);
    CHECK(rig.driver->get_description() ==
          std::string(TestType::kWhat) + " on " + rig.fake.slave_path() + ", SN " + TestType::kSerial);
    TestType::check_specifics(*rig.driver, rig.fake);
    CHECK(rig.fake.count("\"set\"") == 0);  // nothing is written to the unit at connect

    rig.driver->set_connected(false);
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK(rig.driver->get_name() == TestType::kModel);  // the model stays known after a disconnect
}

// Falsified by: an action or command member of either driver answering anything but the base's not-implemented codes.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - Unsupported members", "[primalucelab][covercalibrator][unit]", Alto,
                   Giotto) {
    auto driver = TestType::create(0, "/dev/ttyUSB0");
    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); }, AlpacaError::MethodNotImplemented);
}

// Falsified by: primalucelab_unit.h kFaultThreshold above three, or a driver's state getter throwing on a faulted
// frame instead of reading Unknown.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - A silent unit faults, then recovers",
                   "[primalucelab][covercalibrator][fake]", Alto, Giotto) {
    Rig<TestType> rig;
    REQUIRE(rig.connect());
    rig.fake.set_silent(true);
    rig.tick(3, kSilentBound);
    CHECK(rig.driver->get_connected());  // a young fault keeps Connected
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    TestType::check_faulted(*rig.driver);

    rig.fake.set_silent(false);
    rig.tick(1, kSilentBound);
    TestType::check_idle(*rig.driver);
}

// Falsified by: primalucelab_unit.h UnitHolder::link_up() not reading the link's loss.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - An unplugged unit loses the link",
                   "[primalucelab][covercalibrator][link-lost]", Alto, Giotto) {
    Rig<TestType> rig;
    REQUIRE(rig.connect());
    rig.fake.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_link_fault().empty());
    TestType::check_lost(*rig.driver);
    rig.driver->set_connected(false);  // the teardown over a lost link does not throw
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());  // decision 0009 rule 5
}

// Falsified by: primalucelab_unit.h UnitHolder::probe() and its PolledState on_lost callback not calling
// link_lost_at_.note(), or open() not consuming the stamp.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - A lost link stamps its loss time once; a Connect consumes it",
                   "[primalucelab][covercalibrator][fake][link-lost]", Alto, Giotto) {
    using namespace std::chrono_literals;
    {
        Rig<TestType> rig;  // a port gone: the probe stamps the loss
        REQUIRE(rig.connect());
        CHECK_FALSE(TestType::consume_lost_at(*rig.driver).has_value());
        rig.fake.unplug();
        rig.clock.advance(kPeriod);
        const auto lost_at = rig.clock.now();
        REQUIRE(rig.clock.wait_for_woken_settled(kBound));
        REQUIRE_FALSE(rig.driver->get_connected());
        rig.clock.advance(5s);  // a later read keeps the first detection's time
        CHECK(TestType::consume_lost_at(*rig.driver) == lost_at);
        CHECK_FALSE(TestType::consume_lost_at(*rig.driver).has_value());
    }
    {
        Rig<TestType> rig;  // a silent unit past the staleness bound: on_lost stamps it, a Connect consumes it
        const auto lose = [&] {
            rig.fake.set_silent(true);
            rig.tick(3, kSilentBound);
            rig.clock.advance(31s);
            const auto lost_at = rig.clock.now();
            REQUIRE(rig.clock.wait_for_woken_settled(kSilentBound));
            REQUIRE_FALSE(rig.driver->get_connected());
            rig.fake.set_silent(false);
            return lost_at;
        };
        REQUIRE(rig.connect());
        lose();
        REQUIRE(rig.connect());
        CHECK_FALSE(TestType::consume_lost_at(*rig.driver).has_value());

        const auto lost_at = lose();
        CHECK(TestType::consume_lost_at(*rig.driver) == lost_at);
    }
}

// #3465: one Connect relinks a lost unit, so the lost-link error asks for that, not a Disconnect first.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - A lost link asks the client to Connect again once the unit is back",
                   "[primalucelab][covercalibrator][fake][link-lost]", Alto, Giotto) {
    Rig<TestType> rig;
    REQUIRE(rig.connect());
    rig.fake.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    REQUIRE_FALSE(rig.driver->get_connected());
    const auto why = alpaca_error_message([&] { (void)rig.driver->get_max_brightness(); }, AlpacaError::NotConnected);
    CHECK(contains(why, std::string("Connect again once the ") + TestType::kNoun + " is back"));
    CHECK_FALSE(contains(why, "set Connected false then true"));
}

// Falsified by: primalucelab_unit.cpp UnitLink::connect() taking a unit whose MODNAME is not its model.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - A port without the unit refuses the connect",
                   "[primalucelab][covercalibrator][fake]", Alto, Giotto) {
    auto absent = TestType::create(0, "/dev/alpacacore-primalucelab-unit-absent");
    require_alpaca_error([&]() { absent->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(absent->get_connected());

    typename TestType::Fake other;
    other.set_modname(TestType::kOtherModname);
    auto driver = TestType::create(0, other.slave_path());
    const auto why = alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(contains(why, TestType::kOtherModname));
    CHECK(contains(why, std::string(TestType::kNoun) + " only"));
    CHECK_FALSE(driver->get_connected());
    CHECK(other.count("\"set\"") == 0);
}

// Falsified by: primalucelab_unit.cpp UnitLink::connect() opening an empty port path, or taking a unit that refused
// every MODNAME get.
TEMPLATE_TEST_CASE("PrimaLuceLab unit link - connect refuses an empty port and a unit that never names itself",
                   "[primalucelab][covercalibrator][fake]", Alto, Giotto) {
    typename TestType::Link link;
    const auto empty = alpaca_error_message([&] { (void)link.connect(port_config("")); }, AlpacaError::NotConnected);
    CHECK(contains(empty, "no serial port"));

    typename TestType::Fake fake;
    fake.refuse("\"MODNAME\"");
    const auto why =
        alpaca_error_message([&] { (void)link.connect(port_config(fake.slave_path())); }, AlpacaError::NotConnected);
    CHECK(contains(why, "No " + device<TestType>() + " answered"));
    CHECK(fake.count("\"MODNAME\"") == 3);  // every handshake attempt was sent
    CHECK(link.link_fault().empty());       // nothing was held
}

// Falsified by: primalucelab_unit.h UnitHolder::open() returning when PolledState::start() published no frame.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - A first status with no usable state refuses the connect",
                   "[primalucelab][covercalibrator][fake]", Alto, Giotto) {
    typename TestType::Fake fake;
    TestType::spoil_first_status(fake);
    auto driver = TestType::create(0, fake.slave_path());
    const auto why = alpaca_error_message([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(contains(why, "first status poll"));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.count("\"set\"") == 0);
}

// Falsified by: primalucelab_unit.cpp UnitLink::optional_text() rethrowing a refused SN or SWVERS.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - A unit that answers no SN or firmware still connects",
                   "[primalucelab][covercalibrator][fake]", Alto, Giotto) {
    Rig<TestType> rig;
    rig.fake.refuse("\"SN\"");
    rig.fake.refuse("\"SWVERS\"");
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK_FALSE(contains(rig.driver->get_description(), "SN"));
}

// Falsified by: primalucelab_unit.h create_unit_deferred() accepting an empty resolver, or resolving at construction.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - A deferred driver needs a resolver; it resolves at connect",
                   "[primalucelab][covercalibrator][fake]", Alto, Giotto) {
    FakeTaskClock clock;
    require_alpaca_error([&] { (void)TestType::create_deferred(0, {}, clock); }, AlpacaError::InvalidValue);

    typename TestType::Fake fake;
    int resolved = 0;
    auto driver = TestType::create_deferred(
        0,
        [&] {
            ++resolved;
            return port_config(fake.slave_path());
        },
        clock);
    CHECK(resolved == 0);  // nothing is scanned at construction
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    CHECK(resolved == 1);
    driver->set_connected(false);

    auto empty = TestType::create_deferred(0, [] { return pll::PrimaLuceConnectionConfig{}; }, clock);
    require_alpaca_error([&] { empty->set_connected(true); }, AlpacaError::NotConnected);
}

// Falsified by: primalucelab_unit.cpp unit_port_by_index() taking an index past the units found, or an empty scan, as
// a port.
TEMPLATE_TEST_CASE("PrimaLuceLab unit - Auto-detect by index refuses an empty scan and an index past it",
                   "[primalucelab][covercalibrator][unit]", Alto, Giotto) {
    alpacacore::test::FakeUsbSerialTree tree;
    typename TestType::Fake fake;
    tree.add_linked_port("ttyUSB0", fake.slave_path(), "10c4", "Silicon Labs", "CP2102N USB to UART Bridge Controller");
    CHECK(TestType::resolve_by_index(0, tree.roots()).serial_port ==
          std::filesystem::canonical(fake.slave_path()).string());
    require_alpaca_error([&] { (void)TestType::resolve_by_index(1, tree.roots()); }, AlpacaError::InvalidValue);
    alpacacore::test::FakeUsbSerialTree empty;
    require_alpaca_error([&] { (void)TestType::resolve_by_index(0, empty.roots()); }, AlpacaError::NotConnected);
    auto by_index = TestType::create_by_index(0, 0);
    CHECK(by_index->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
}

// Falsified by: primalucelab_unit.h kAltoNames or kGiottoNames carrying another kind's owner name (that kind's scan
// would count a connected unit's port as its own sibling), or a unit's scan probing a port a connected unit holds.
TEMPLATE_TEST_CASE("PrimaLuceLab unit scan - finds its own units only; every other scan skips a connected one's port",
                   "[primalucelab][covercalibrator][unit]", Alto, Giotto) {
    alpacacore::test::FakeUsbSerialTree tree;
    typename TestType::Fake free_unit;
    typename TestType::Fake connected_unit;
    typename TestType::Other::Fake other;        // the ALTO a GIOTTO sits behind, or the reverse
    alpacacore::test::FakePrimaLuceLab focuser;  // an ESATTO on the same kind of bridge
    const char* cp210x = "Silicon Labs";
    const char* bridge = "CP2102N USB to UART Bridge Controller";
    tree.add_linked_port("ttyUSB0", free_unit.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB1", connected_unit.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB2", other.slave_path(), "10c4", cp210x, bridge);
    tree.add_linked_port("ttyUSB3", focuser.slave_path(), "10c4", cp210x, bridge);

    FakeTaskClock clock;
    auto driver = TestType::create(0, connected_unit.slave_path(), clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kBound));
    const int handshakes = connected_unit.count("\"MODNAME\"");
    const auto canonical = [](const std::string& path) { return std::filesystem::canonical(path).string(); };

    std::vector<std::string> found;
    {
        std::atomic<int> probing_lines{0};
        std::atomic<bool> other_tag{false};
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Info,
            [&](alpacacore::logging::LogLevel, std::string_view tag, std::string_view message) {
                if (!message.starts_with("Probing ")) return;
                ++probing_lines;
                if (tag != "PrimaLuceLab") other_tag.store(true);
            });
        for (const auto& p : TestType::enumerate(tree.roots())) found.push_back(p.port_path);
        CHECK(probing_lines.load() > 0);
        CHECK_FALSE(other_tag.load());  // under the vendor tag, not the owner name
    }
    CHECK(found.size() == 2);
    CHECK(std::count(found.begin(), found.end(), canonical(free_unit.slave_path())) == 1);
    CHECK(std::count(found.begin(), found.end(), canonical(connected_unit.slave_path())) == 1);  // kept its place

    const auto others = TestType::Other::enumerate(tree.roots());
    REQUIRE(others.size() == 1);
    CHECK(others[0].port_path == canonical(other.slave_path()));
    const auto focusers = pll::enumerate_primalucelab_ports(tree.roots());
    REQUIRE(focusers.size() == 1);
    CHECK(focusers[0].port_path == canonical(focuser.slave_path()));
    CHECK(connected_unit.count("\"MODNAME\"") == handshakes);  // no scan probed the held port
    CHECK(driver->get_connected());
    driver->set_connected(false);
    pll::reset_primalucelab_link_registry_for_testing();
}

// Falsified by: a driver's set_connected(false) not recording against an in-flight Connect, or its spawn seam not
// reaching the driver.
TEMPLATE_TEST_CASE("PrimaLuceLab unit driver - A synchronous Disconnect before an in-flight Connect keeps it down",
                   "[primalucelab][covercalibrator][fake]", Alto, Giotto) {
    typename TestType::Fake fake;
    auto held = std::make_shared<alpacacore::test::Latch>();
    auto driver = TestType::create(0, fake.slave_path());
    TestType::seams(*driver).connection_spawn.set([held](std::function<void()> body) {
        return std::thread([held, body = std::move(body)] {
            held->block();
            body();
        });
    });
    driver->connect();
    REQUIRE(held->wait_entered());
    REQUIRE(driver->get_connecting());
    driver->set_connected(false);  // recorded against the held Connect
    held->release();
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.requests().empty());  // the Connect never opened the port
}

TEST_CASE("PrimaLuceLab ALTO CoverCalibrator Driver - the test seams refuse another vendor's driver",
          "[primalucelab][covercalibrator][unit][test-seams]") {
    alpacacore::test::ForeignCoverCalibrator other;  // this executable links no other vendor
    CHECK_THROWS_AS(alpacacore::vendor::primalucelab::alto_seams_for_testing(other), std::bad_cast);
    const auto giotto = pll::create_primalucelab_giotto(0, "/dev/null");
    CHECK_THROWS_AS(pll::alto_seams_for_testing(*giotto), std::bad_cast);
}

TEST_CASE("PrimaLuceLab GIOTTO CoverCalibrator Driver - the test seams refuse another vendor's driver",
          "[primalucelab][covercalibrator][unit][test-seams]") {
    alpacacore::test::ForeignCoverCalibrator other;  // this executable links no other vendor
    CHECK_THROWS_AS(alpacacore::vendor::primalucelab::giotto_seams_for_testing(other), std::bad_cast);
    const auto alto = pll::create_primalucelab_alto(0, "/dev/null");
    CHECK_THROWS_AS(pll::giotto_seams_for_testing(*alto), std::bad_cast);
}
