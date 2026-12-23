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

// The Jackery BlueZ adapter (BluezJackeryBle, jackery_bluez_link.cpp) over the fake libsystemd of
// fake_jackery_bluez_bus.h (decision 0028 rule 12). The link and driver cases replace the adapter whole with
// FakeJackeryBle, so these are the only cases that run its own code: the D-Bus calls and their timeouts, the signal
// matches, the reading of BlueZ's replies and signals, the loss evidence and the close. Built into
// alpacacore_jackery_c_api_tests, which links neither libsystemd nor alpacacore_jackery. Synthetic identity only:
// serial TESTJACKERY0001, address AA:BB:CC:DD:EE:FF (AA:BB:CC:DD:EE:Fx for a bystander device).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/jackery/jackery_ble.h>
#include <systemd/sd-bus.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_jackery_bluez_bus.h"

namespace {

namespace fb = alpacacore::test::fake_bluez;
using alpacacore::test::CaseLogSink;
using alpacacore::vendor::jackery::BleAdvert;
using alpacacore::vendor::jackery::BleError;
using alpacacore::vendor::jackery::BleFailure;
using alpacacore::vendor::jackery::BluezTiming;
using alpacacore::vendor::jackery::JackeryBle;
using alpacacore::vendor::jackery::make_bluez_jackery_ble;
using fb::DBusValue;
using fb::FakeBluezBus;
using fb::FakeReply;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
namespace AlpacaError = alpacacore::AlpacaError;

constexpr const char* kAdapterPath = FakeBluezBus::kAdapterPath;
constexpr const char* kDevicePath = FakeBluezBus::kDevicePath;
constexpr const char* kWritePath = FakeBluezBus::kWritePath;
constexpr const char* kNotifyPath = FakeBluezBus::kNotifyPath;
constexpr const char* kAddress = FakeBluezBus::kAddress;
constexpr const char* kDeviceIface = "org.bluez.Device1";
constexpr const char* kCharIface = "org.bluez.GattCharacteristic1";
constexpr const char* kAdapterIface = "org.bluez.Adapter1";

// Generous budgets: the fake never blocks, so a step that is answered never waits; a case about a timeout sets the
// one budget it tests to a few milliseconds.
BluezTiming roomy() {
    BluezTiming t;
    t.local_call = 2000ms;
    t.connect_attempt = 2000ms;
    t.services_resolved = 2000ms;
    t.start_notify = 2000ms;
    t.write = 2000ms;
    t.close_call = 2000ms;
    t.wait_slice = 1ms;
    return t;
}

struct Thrown {
    bool threw = false;
    BleFailure failure = BleFailure::Bus;
    int code = 0;
    std::string message;
};

Thrown thrown_by(const std::function<void()>& fn) {
    Thrown t;
    try {
        fn();
    } catch (const BleError& e) {
        t.threw = true;
        t.failure = e.failure();
        t.code = e.error_code();
        t.message = e.what();
    }
    return t;
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// The value of `key` in an a{sv} the adapter sent, unwrapped from its variant, or nullptr.
const DBusValue* sent_option(const DBusValue& dict, const std::string& key) {
    for (const auto& entry : dict.items) {
        if (entry.items.size() == 2 && entry.items[0].text == key) return &entry.items[1].items.at(0);
    }
    return nullptr;
}

std::vector<std::uint8_t> frame(std::size_t size, std::uint8_t first = 0) {
    std::vector<std::uint8_t> bytes(size, 0xA5);
    if (size > 0) bytes[0] = first;
    return bytes;
}

struct Rig {
    FakeBluezBus& bus = fb::fake_bluez_bus();
    std::unique_ptr<JackeryBle> ble;

    explicit Rig(BluezTiming timing = roomy()) {
        bus.reset();
        bus.add_adapter();
        bus.add_jackery();
        ble = make_bluez_jackery_ble(timing);
    }
    ~Rig() {
        bus.on_wait = nullptr;  // it may name a case's local
        ble.reset();
        std::string violations;
        for (const auto& v : bus.violations) violations += v + "; ";
        CHECK(violations.empty());
        CHECK(bus.live_buses() == 0);
        CHECK(bus.live_slots() == 0);
        CHECK(bus.live_messages() == 0);
        bus.clear();
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;

    static Clock::time_point soon(Clock::duration d = 2s) { return Clock::now() + d; }

    std::uint16_t open() {
        ble->start_scan(nullptr);
        ble->stop_scan();
        return ble->connect(kAddress, soon(), nullptr);
    }
    std::size_t count(const char* member) const { return bus.count(member); }
};

}  // namespace

// ---- start_scan ----------------------------------------------------------------------------------------------------

TEST_CASE("Jackery BlueZ adapter - no system D-Bus refuses with the bluez package hint", "[jackery][bluez][unit]") {
    Rig rig;
    rig.bus.script("sd_bus_open_system", {-ENOENT});
    const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
    CHECK(t.failure == BleFailure::AdapterUnavailable);
    CHECK(t.code == AlpacaError::NotConnected);
    CHECK(t.message ==
          "Bluetooth is unavailable: the system D-Bus could not be opened (is the bluez package installed?)");
    CHECK(rig.bus.calls.empty());
}

TEST_CASE("Jackery BlueZ adapter - a refused adapter lookup maps to unavailable, timeout or bus",
          "[jackery][bluez][unit]") {
    Rig rig;
    SECTION("bluez is not running") {
        rig.bus.script_reply("GetManagedObjects", {{"org.freedesktop.DBus.Error.ServiceUnknown", "not activatable"}});
        const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
        CHECK(t.failure == BleFailure::AdapterUnavailable);
        CHECK(contains(t.message, "the bluez service is not running"));
    }
    SECTION("no reply in time") {
        rig.bus.script_reply("GetManagedObjects", {{"org.freedesktop.DBus.Error.NoReply", "timed out"}});
        const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
        CHECK(t.failure == BleFailure::Timeout);
        CHECK(t.message == "Bluetooth adapter lookup failed: org.freedesktop.DBus.Error.NoReply: timed out");
    }
    SECTION("another error") {
        rig.bus.script_reply("GetManagedObjects", {{"org.freedesktop.DBus.Error.AccessDenied", "denied"}});
        const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
        CHECK(t.failure == BleFailure::Bus);
        CHECK(t.code == AlpacaError::DriverException);
    }
    SECTION("a reply that does not read") {
        rig.bus.script("sd_bus_message_peek_type", {-EBADMSG});
        const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
        CHECK(t.failure == BleFailure::Bus);
        CHECK(contains(t.message, "Bluetooth adapter lookup failed"));
    }
    SECTION("the call cannot be built or sent") {
        rig.bus.script("sd_bus_message_new_method_call", {-ENOMEM});
        CHECK(thrown_by([&] { rig.ble->start_scan(nullptr); }).failure == BleFailure::Bus);
        rig.bus.script("sd_bus_call_async", {-ENOTCONN});
        CHECK(thrown_by([&] { rig.ble->start_scan(nullptr); }).failure == BleFailure::Bus);
    }
}

TEST_CASE("Jackery BlueZ adapter - no Adapter1 object refuses with no adapter found", "[jackery][bluez][unit]") {
    Rig rig;
    rig.bus.remove_object(kAdapterPath);
    const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
    CHECK(t.failure == BleFailure::AdapterUnavailable);
    CHECK(t.message == "No Bluetooth adapter found");
}

TEST_CASE("Jackery BlueZ adapter - each adapter power state gives its own text and the radio is never touched",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.bus.remove_object(kAdapterPath);
    std::string expected;
    SECTION("on") { rig.bus.add_adapter("on"); }
    SECTION("no PowerState, Powered true") { rig.bus.add_adapter(std::nullopt, true); }
    SECTION("off") {
        rig.bus.add_adapter("off", false);
        expected = "Bluetooth adapter hci0 is powered off; turn it on (sudo bluetoothctl power on), then Connect again";
    }
    SECTION("off-blocked") {
        rig.bus.add_adapter("off-blocked", false);
        expected =
            "Bluetooth adapter hci0 is blocked (rfkill). Run once: sudo rfkill unblock bluetooth, then Connect "
            "again";
    }
    SECTION("off-enabling") {
        rig.bus.add_adapter("off-enabling", false);
        expected = "Bluetooth adapter hci0 is still turning on; Connect again shortly";
    }
    SECTION("no PowerState, Powered false") {
        rig.bus.add_adapter(std::nullopt, false);
        expected = "Bluetooth adapter hci0 is powered off; turn it on (sudo bluetoothctl power on), then Connect again";
    }
    const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
    CHECK(t.threw == !expected.empty());
    CHECK(t.message == expected);
    if (t.threw) CHECK(t.failure == BleFailure::AdapterUnavailable);
    for (const auto& call : rig.bus.calls) {
        CHECK(call.member != "Set");
        CHECK(call.member != "RemoveDevice");
    }
}

TEST_CASE("Jackery BlueZ adapter - start_scan subscribes, filters for LE with duplicates and starts discovery",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    std::vector<std::string> rules;
    for (const auto& call : rig.bus.calls) {
        if (call.member == "AddMatch") rules.push_back(call.args.at(0).text);
    }
    CHECK(rules == std::vector<std::string>{
                       "type='signal',sender='org.bluez',interface='org.freedesktop.DBus.Properties',member='"
                       "PropertiesChanged',path_namespace='/org/bluez/hci0'",
                       "type='signal',sender='org.bluez',interface='org.freedesktop.DBus.ObjectManager',path='/'",
                       "type='signal',sender='org.freedesktop.DBus',interface='org.freedesktop.DBus',member='"
                       "NameOwnerChanged',arg0='org.bluez'"});
    const auto* filter = rig.bus.last("SetDiscoveryFilter");
    REQUIRE(filter);
    CHECK(filter->path == kAdapterPath);
    REQUIRE(filter->args.size() == 1);
    CHECK(filter->args[0].sig == "a{sv}");
    REQUIRE(sent_option(filter->args[0], "Transport"));
    CHECK(sent_option(filter->args[0], "Transport")->text == "le");
    REQUIRE(sent_option(filter->args[0], "DuplicateData"));
    CHECK(sent_option(filter->args[0], "DuplicateData")->number == 1);
    CHECK(rig.count("StartDiscovery") == 1);
    CHECK(rig.bus.property(kAdapterPath, kAdapterIface, "Discovering")->number == 1);
    const auto* start = rig.bus.last("StartDiscovery");
    CHECK(start->usec == 2000000);
}

TEST_CASE("Jackery BlueZ adapter - discovery already in progress is tolerated, other refusals fail the scan",
          "[jackery][bluez][unit]") {
    Rig rig;
    SECTION("InProgress") {
        rig.bus.script_reply("StartDiscovery", {{"org.bluez.Error.InProgress", "Operation already in progress"}});
        rig.ble->start_scan(nullptr);
        rig.ble->stop_scan();
        CHECK(rig.count("StopDiscovery") == 1);
    }
    SECTION("NotReady") {
        rig.bus.script_reply("StartDiscovery", {{"org.bluez.Error.NotReady", "Resource Not Ready"}});
        const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
        CHECK(t.failure == BleFailure::Bus);
        CHECK(t.message == "Bluetooth discovery failed: org.bluez.Error.NotReady: Resource Not Ready");
    }
    SECTION("the filter is refused") {
        rig.bus.script_reply("SetDiscoveryFilter", {{"org.bluez.Error.InvalidArguments", "Invalid arguments"}});
        const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
        CHECK(t.message == "Bluetooth discovery filter failed: org.bluez.Error.InvalidArguments: Invalid arguments");
        CHECK(rig.count("StartDiscovery") == 0);
    }
    SECTION("the filter cannot be built") {
        rig.bus.script("sd_bus_message_open_container", {-ENOMEM});
        const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
        CHECK(t.failure == BleFailure::Bus);
        CHECK(contains(t.message, "Bluetooth discovery filter failed: "));
        CHECK(rig.count("SetDiscoveryFilter") == 0);
    }
}

TEST_CASE("Jackery BlueZ adapter - each signal subscription failure fails the scan", "[jackery][bluez][unit]") {
    Rig rig;
    std::vector<int> codes;
    SECTION("PropertiesChanged") { codes = {-ENOMEM}; }
    SECTION("ObjectManager") { codes = {FakeBluezBus::kPass, -ENOMEM}; }
    SECTION("NameOwnerChanged") { codes = {FakeBluezBus::kPass, FakeBluezBus::kPass, -ENOMEM}; }
    rig.bus.script("sd_bus_add_match_async", codes);
    const auto t = thrown_by([&] { rig.ble->start_scan(nullptr); });
    CHECK(t.failure == BleFailure::Bus);
    CHECK(contains(t.message, "Bluetooth signal subscription failed: "));
    CHECK(rig.count("StartDiscovery") == 0);
}

// Decision 0028 rule 4: every wait of the open checks the cancel flag, start_scan's three calls included.
// Falsified by: jackery_bluez_link.cpp start_scan() passing nullptr instead of `cancel` to its request() calls (the
// call waits out its 2 s timeout, so the fake counts far more than one wait).
TEST_CASE("Jackery BlueZ adapter - a cancel ends each start_scan call at its next wait slice",
          "[jackery][bluez][unit]") {
    Rig rig;
    std::atomic<bool> cancel{false};
    std::string member;
    SECTION("GetManagedObjects") { member = "GetManagedObjects"; }
    SECTION("SetDiscoveryFilter") { member = "SetDiscoveryFilter"; }
    SECTION("StartDiscovery") { member = "StartDiscovery"; }
    rig.bus.script_reply(member, {{"", "", 0, true}});
    rig.bus.on_wait = [&] { cancel = true; };
    const auto t = thrown_by([&] { rig.ble->start_scan(&cancel); });
    CHECK(t.failure == BleFailure::Cancelled);
    CHECK(t.code == AlpacaError::DriverException);
    CHECK(t.message == "Jackery Bluetooth connect cancelled");
    CHECK(rig.bus.waits == 1);
    CHECK(rig.count("StopDiscovery") == 0);
}

// ---- next_advert ---------------------------------------------------------------------------------------------------

TEST_CASE("Jackery BlueZ adapter - an InterfacesAdded advert is returned with both datas", "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    rig.bus.interfaces_added(kDevicePath);
    const auto advert = rig.ble->next_advert(Rig::soon(), nullptr);
    REQUIRE(advert);
    CHECK(advert->address == kAddress);
    CHECK(advert->company_id == FakeBluezBus::kCompanyId);
    CHECK(advert->manufacturer ==
          std::vector<std::uint8_t>{'E', 'S', 'T', 'J', 'A', 'C', 'K', 'E', 'R', 'Y', '0', '0', '0', '1'});
    CHECK(advert->service_data == std::vector<std::uint8_t>{0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09,
                                                            0x0A, 0x0B, 0x0C, 0x0D});
    CHECK(rig.count("GetAll") == 0);
}

TEST_CASE("Jackery BlueZ adapter - a known device is returned only once BlueZ refreshes it, read with one GetAll",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    CHECK_FALSE(rig.ble->next_advert(Rig::soon(5ms), nullptr));  // seeded by GetManagedObjects, not fresh
    rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"RSSI", DBusValue::n(-58)}});
    rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"RSSI", DBusValue::n(-57)}});
    const auto advert = rig.ble->next_advert(Rig::soon(), nullptr);
    REQUIRE(advert);
    CHECK(advert->address == kAddress);
    CHECK(rig.count("GetAll") == 1);
    const auto* get_all = rig.bus.last("GetAll");
    CHECK(get_all->path == kDevicePath);
    CHECK(get_all->args.at(0).text == kDeviceIface);
}

// A unit BlueZ already holds connected (a crashed bridge, a dead bus connection, a leftover bluetoothctl session) no
// longer advertises; without the cached advert no Connect could find it until the unit was power-cycled.
// Falsified by: jackery_bluez_link.cpp start_scan() not calling offer_connected() (next_advert times out with no
// signal to offer the unit).
TEST_CASE("Jackery BlueZ adapter - a unit BlueZ already holds connected is offered from its cached advert",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.bus.set_property(kDevicePath, kDeviceIface, "Connected", DBusValue::b(true));
    rig.bus.set_property(kDevicePath, kDeviceIface, "ServicesResolved", DBusValue::b(true));
    // A connected device with no Jackery data, and a connected Jackery under another adapter, are not offered.
    rig.bus.add_object(std::string(kAdapterPath) + "/dev_AA_BB_CC_DD_EE_F1").interfaces = {
        {kDeviceIface, {{"Address", DBusValue::s("AA:BB:CC:DD:EE:F1")}, {"Connected", DBusValue::b(true)}}}};
    auto elsewhere = FakeBluezBus::jackery_device_properties();
    elsewhere[0].second = DBusValue::s("AA:BB:CC:DD:EE:F2");
    elsewhere[5].second = DBusValue::b(true);  // Connected
    rig.bus.add_object("/org/bluez/hci1/dev_AA_BB_CC_DD_EE_F2").interfaces = {{kDeviceIface, elsewhere}};
    rig.ble->start_scan(nullptr);
    const auto advert = rig.ble->next_advert(Rig::soon(), nullptr);  // no signal at all
    REQUIRE(advert);
    CHECK(advert->address == kAddress);
    CHECK(advert->company_id == FakeBluezBus::kCompanyId);
    CHECK(advert->service_data.size() == 14);
    CHECK(rig.count("GetAll") == 0);
    CHECK_FALSE(rig.ble->next_advert(Rig::soon(5ms), nullptr));  // offered once per scan
    rig.ble->stop_scan();
    rig.bus.script_reply("Connect", {{"org.bluez.Error.AlreadyConnected", "Already Connected"}});
    CHECK(rig.ble->connect(kAddress, Rig::soon(), nullptr) == 247);
}

TEST_CASE("Jackery BlueZ adapter - a connected unit cached without service data is not offered",
          "[jackery][bluez][unit]") {
    // A connected unit sends no fresh advert, so a cached one without 0xBDEE data would only make JackeryLink refuse
    // with the "heard without service data" text, which names the wrong fix for a unit that is merely held.
    Rig rig;
    auto props = FakeBluezBus::jackery_device_properties();
    props[5].second = DBusValue::b(true);  // Connected
    props.erase(props.begin() + 4);        // no ServiceData
    rig.bus.object(kDevicePath)->interfaces = {{kDeviceIface, props}};
    rig.ble->start_scan(nullptr);
    CHECK_FALSE(rig.ble->next_advert(Rig::soon(5ms), nullptr));
}

TEST_CASE("Jackery BlueZ adapter - adverts without usable data are skipped", "[jackery][bluez][unit]") {
    Rig rig;
    const std::string other = std::string(kAdapterPath) + "/dev_AA_BB_CC_DD_EE_F1";
    rig.ble->start_scan(nullptr);
    SECTION("no manufacturer data") {
        rig.bus.add_object(other).interfaces = {
            {kDeviceIface,
             {{"Address", DBusValue::s("AA:BB:CC:DD:EE:F1")},
              {"ServiceData", DBusValue::dict({{"0000bdee-0000-1000-8000-00805f9b34fb", DBusValue::bytes({1})}})}}}};
    }
    SECTION("manufacturer data of the wrong variant type") {
        rig.bus.add_object(other).interfaces = {
            {kDeviceIface,
             {{"Address", DBusValue::s("AA:BB:CC:DD:EE:F1")},
              {"ManufacturerData",
               DBusValue::array(
                   "{qv}", {DBusValue::entry(DBusValue::q(0x5401), DBusValue::variant(DBusValue::s("not bytes")))})},
              {"ServiceData", DBusValue::dict({{"0000bdee-0000-1000-8000-00805f9b34fb", DBusValue::bytes({1})}})}}}};
    }
    SECTION("an address of the wrong type") {
        auto props = FakeBluezBus::jackery_device_properties();
        props[0].second = DBusValue::b(true);
        rig.bus.add_object(other).interfaces = {{kDeviceIface, props}};
    }
    rig.bus.interfaces_added(other);
    rig.bus.properties_changed(other, kDeviceIface, {{"RSSI", DBusValue::n(-80)}});
    CHECK_FALSE(rig.ble->next_advert(Rig::soon(5ms), nullptr));
    rig.bus.interfaces_added(kDevicePath);
    const auto advert = rig.ble->next_advert(Rig::soon(), nullptr);
    REQUIRE(advert);
    CHECK(advert->address == kAddress);
}

TEST_CASE("Jackery BlueZ adapter - an advert without 0xBDEE service data is kept with empty service data",
          "[jackery][bluez][unit]") {
    // Rig 2026-12-10: a unit with its wireless asleep sends its serial only; JackeryLink names that in its refusal.
    Rig rig;
    const std::string other = std::string(kAdapterPath) + "/dev_AA_BB_CC_DD_EE_F1";
    rig.ble->start_scan(nullptr);
    SECTION("no ServiceData at all") {
        rig.bus.add_object(other).interfaces = {
            {kDeviceIface,
             {{"Address", DBusValue::s("AA:BB:CC:DD:EE:F1")},
              {"ManufacturerData",
               DBusValue::array(
                   "{qv}", {DBusValue::entry(DBusValue::q(0x5401), DBusValue::variant(DBusValue::bytes({1, 2})))})}}}};
    }
    SECTION("ServiceData under another UUID") {
        rig.bus.add_object(other).interfaces = {
            {kDeviceIface,
             {{"Address", DBusValue::s("AA:BB:CC:DD:EE:F1")},
              {"ManufacturerData",
               DBusValue::array(
                   "{qv}", {DBusValue::entry(DBusValue::q(0x5401), DBusValue::variant(DBusValue::bytes({1, 2})))})},
              {"ServiceData", DBusValue::dict({{"0000fe9f-0000-1000-8000-00805f9b34fb", DBusValue::bytes({1})}})}}}};
    }
    rig.bus.interfaces_added(other);
    const auto advert = rig.ble->next_advert(Rig::soon(), nullptr);
    REQUIRE(advert);
    CHECK(advert->address == "AA:BB:CC:DD:EE:F1");
    CHECK(advert->company_id == 0x5401);
    CHECK(advert->manufacturer == std::vector<std::uint8_t>{1, 2});
    CHECK(advert->service_data.empty());
}

TEST_CASE("Jackery BlueZ adapter - an empty manufacturer array and an upper-case service UUID still make an advert",
          "[jackery][bluez][unit]") {
    Rig rig;
    auto props = FakeBluezBus::jackery_device_properties();
    props[3].second =
        DBusValue::array("{qv}", {DBusValue::entry(DBusValue::q(0x5401), DBusValue::variant(DBusValue::bytes({})))});
    props[4].second = DBusValue::dict({{"0000BDEE-0000-1000-8000-00805F9B34FB", DBusValue::bytes({7})}});
    rig.bus.object(kDevicePath)->interfaces = {{kDeviceIface, props}};
    rig.ble->start_scan(nullptr);
    rig.bus.interfaces_added(kDevicePath);
    const auto advert = rig.ble->next_advert(Rig::soon(), nullptr);
    REQUIRE(advert);
    CHECK(advert->manufacturer.empty());
    CHECK(advert->service_data == std::vector<std::uint8_t>{7});
}

TEST_CASE("Jackery BlueZ adapter - next_advert ends at its deadline, on cancel, and skips a refused GetAll",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    SECTION("deadline already passed") { CHECK_FALSE(rig.ble->next_advert(Clock::now() - 1s, nullptr)); }
    SECTION("deadline reached while waiting") {
        const auto start = Clock::now();
        CHECK_FALSE(rig.ble->next_advert(start + 5ms, nullptr));
        CHECK(Clock::now() - start >= 5ms);
        CHECK(rig.bus.waits > 0);
    }
    SECTION("cancelled before") {
        std::atomic<bool> cancel{true};
        rig.bus.interfaces_added(kDevicePath);
        CHECK_FALSE(rig.ble->next_advert(Rig::soon(), &cancel));
    }
    SECTION("cancelled while waiting") {
        std::atomic<bool> cancel{false};
        rig.bus.on_wait = [&] { cancel = true; };
        CHECK_FALSE(rig.ble->next_advert(Rig::soon(), &cancel));
        CHECK(rig.bus.waits == 1);
    }
    SECTION("cancelled during a GetAll") {
        // Falsified by: jackery_bluez_link.cpp refresh() sending GetAll with a null cancel (it waits out its 2 s).
        std::atomic<bool> cancel{false};
        rig.bus.script_reply("GetAll", {{"", "", 0, true}});
        rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"RSSI", DBusValue::n(-58)}});
        rig.bus.on_wait = [&] { cancel = true; };
        CHECK_FALSE(rig.ble->next_advert(Rig::soon(), &cancel));
        CHECK(rig.count("GetAll") == 1);
        CHECK(rig.bus.waits == 1);
    }
    SECTION("a refused GetAll") {
        rig.bus.script_reply("GetAll", {{"org.freedesktop.DBus.Error.UnknownObject", "gone"}});
        rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"RSSI", DBusValue::n(-58)}});
        CHECK_FALSE(rig.ble->next_advert(Rig::soon(5ms), nullptr));
        rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"RSSI", DBusValue::n(-58)}});
        CHECK(rig.ble->next_advert(Rig::soon(), nullptr));
    }
    SECTION("devices that refuse GetAll past the deadline") {
        // BlueZ holds none of these objects, so each GetAll is refused. The first is asked; the deadline ends the rest.
        for (const char* device : {"F1", "F2", "F3"}) {
            rig.bus.properties_changed(std::string(kAdapterPath) + "/dev_AA_BB_CC_DD_EE_" + device, kDeviceIface,
                                       {{"RSSI", DBusValue::n(-58)}});
        }
        CHECK_FALSE(rig.ble->next_advert(Clock::now() - 1s, nullptr));
        CHECK(rig.count("GetAll") == 1);
    }
    SECTION("a wait-delivered advert") {
        rig.bus.later([&] { rig.bus.interfaces_added(kDevicePath); });
        CHECK(rig.ble->next_advert(Rig::soon(), nullptr));
    }
}

TEST_CASE("Jackery BlueZ adapter - the adapter going away during a scan refuses with its reason",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    SECTION("powered off") {
        rig.bus.properties_changed(kAdapterPath, kAdapterIface, {{"PowerState", DBusValue::s("off")}});
        const auto t = thrown_by([&] { (void)rig.ble->next_advert(Rig::soon(), nullptr); });
        CHECK(t.failure == BleFailure::AdapterUnavailable);
        CHECK(t.message == "Bluetooth adapter hci0 was powered off");
    }
    SECTION("bluetoothd stopped") {
        rig.bus.name_owner_changed("org.bluez", ":1.4", "");
        const auto t = thrown_by([&] { (void)rig.ble->next_advert(Rig::soon(), nullptr); });
        CHECK(t.message == "bluetoothd stopped");
    }
}

TEST_CASE("Jackery BlueZ adapter - adverts after stop_scan are ignored, and calls before start_scan are refused",
          "[jackery][bluez][unit]") {
    Rig rig;
    CHECK(thrown_by([&] { (void)rig.ble->next_advert(Rig::soon(), nullptr); }).failure == BleFailure::Gone);
    CHECK(thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); }).failure == BleFailure::Gone);
    rig.ble->stop_scan();  // before start_scan: nothing to stop
    CHECK(rig.bus.calls.empty());
    rig.ble->start_scan(nullptr);
    rig.ble->stop_scan();
    rig.ble->stop_scan();
    CHECK(rig.count("StopDiscovery") == 1);
    rig.bus.interfaces_added(kDevicePath);
    CHECK_FALSE(rig.ble->next_advert(Rig::soon(5ms), nullptr));
}

// ---- connect -------------------------------------------------------------------------------------------------------

TEST_CASE("Jackery BlueZ adapter - connect resolves services, finds EE01/EE02 and starts notify",
          "[jackery][bluez][unit]") {
    Rig rig;
    CHECK(rig.open() == 247);
    std::vector<std::string> sequence;
    for (const auto& call : rig.bus.calls) sequence.push_back(call.member + " " + call.path);
    const std::vector<std::string> tail(sequence.end() - 6, sequence.end());
    CHECK(tail == std::vector<std::string>{"AddMatch ", "AddMatch ", std::string("Connect ") + kDevicePath,
                                           std::string("Get ") + kDevicePath, "GetManagedObjects /",
                                           std::string("StartNotify ") + kNotifyPath});
    CHECK(rig.bus.calls[rig.bus.calls.size() - 6].args.at(0).text ==
          "type='signal',sender='org.bluez',interface='org.freedesktop.DBus.Properties',member='PropertiesChanged',"
          "path_namespace='/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF'");
    CHECK(rig.bus.calls[rig.bus.calls.size() - 5].args.at(0).text ==
          "type='signal',sender='org.bluez',interface='org.freedesktop.DBus.Properties',member='PropertiesChanged',"
          "path='/org/bluez/hci0'");
    CHECK(rig.bus.last("Get")->args.at(1).text == "ServicesResolved");
    CHECK(rig.bus.property(kNotifyPath, kCharIface, "Notifying")->number == 1);
    CHECK(rig.count("WriteValue") == 0);
    CHECK(rig.count("Pair") == 0);
}

TEST_CASE("Jackery BlueZ adapter - the MTU is reported, never refused", "[jackery][bluez][unit]") {
    Rig rig;
    SECTION("absent") {
        auto& props = *rig.bus.interface(kNotifyPath, kCharIface);
        props.erase(std::remove_if(props.begin(), props.end(), [](const auto& p) { return p.first == "MTU"; }),
                    props.end());
        CHECK(rig.open() == 0);
    }
    SECTION("23 before the exchange completes") {
        rig.bus.set_property(kNotifyPath, kCharIface, "MTU", DBusValue::q(23));
        CHECK(rig.open() == 23);
    }
}

TEST_CASE("Jackery BlueZ adapter - ServicesResolved already true at Get, or never", "[jackery][bluez][unit]") {
    SECTION("true at Get") {
        Rig rig;
        rig.bus.connect_resolves_services = false;
        rig.bus.set_property(kDevicePath, kDeviceIface, "ServicesResolved", DBusValue::b(true));
        CHECK(rig.open() == 247);
        CHECK(rig.bus.waits == 0);
    }
    SECTION("never") {
        auto timing = roomy();
        timing.services_resolved = 5ms;
        Rig rig(timing);
        rig.bus.connect_resolves_services = false;
        const auto t = thrown_by([&] { (void)rig.open(); });
        CHECK(t.failure == BleFailure::ConnectAborted);
        CHECK(t.message == "Bluetooth services did not resolve");
        CHECK(rig.count("Disconnect") == 1);
        CHECK(rig.bus.last("Disconnect")->path == kDevicePath);
    }
}

TEST_CASE("Jackery BlueZ adapter - Device1.Connect refusals map to retry, rescan, unavailable or bus",
          "[jackery][bluez][unit]") {
    Rig rig;
    std::string name;
    std::string message = "x";
    BleFailure expected = BleFailure::ConnectAborted;
    SECTION("le-connection-abort-by-local") {
        name = "org.bluez.Error.Failed";
        message = "le-connection-abort-by-local";
    }
    SECTION("InProgress") { name = "org.bluez.Error.InProgress"; }
    SECTION("NotReady") { name = "org.bluez.Error.NotReady"; }
    SECTION("NoReply") { name = "org.freedesktop.DBus.Error.NoReply"; }
    SECTION("UnknownObject") {
        name = "org.freedesktop.DBus.Error.UnknownObject";
        expected = BleFailure::DeviceRemoved;
    }
    SECTION("DoesNotExist") {
        name = "org.bluez.Error.DoesNotExist";
        expected = BleFailure::DeviceRemoved;
    }
    SECTION("ServiceUnknown") {
        name = "org.freedesktop.DBus.Error.ServiceUnknown";
        expected = BleFailure::AdapterUnavailable;
    }
    SECTION("AuthenticationFailed") {
        name = "org.bluez.Error.AuthenticationFailed";
        expected = BleFailure::Bus;
    }
    rig.ble->start_scan(nullptr);
    rig.ble->stop_scan();
    rig.bus.script_reply("Connect", {{name, message}});
    const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
    CHECK(t.failure == expected);
    CHECK(t.message == "Bluetooth connect failed: " + name + ": " + message);
    CHECK(rig.count("Disconnect") == 1);
    CHECK(rig.count("Get") == 0);
}

TEST_CASE("Jackery BlueZ adapter - AlreadyConnected is a connect", "[jackery][bluez][unit]") {
    Rig rig;
    rig.bus.set_property(kDevicePath, kDeviceIface, "ServicesResolved", DBusValue::b(true));
    rig.bus.script_reply("Connect", {{"org.bluez.Error.AlreadyConnected", "Already Connected"}});
    CHECK(rig.open() == 247);
}

TEST_CASE("Jackery BlueZ adapter - an attempt timeout and a cancel each drop the call and send Disconnect",
          "[jackery][bluez][unit]") {
    auto timing = roomy();
    timing.connect_attempt = 5ms;
    Rig rig(timing);
    rig.ble->start_scan(nullptr);
    rig.ble->stop_scan();
    rig.bus.script_reply("Connect", {{"", "", 0, true}});
    SECTION("attempt timeout") {
        const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
        CHECK(t.failure == BleFailure::ConnectAborted);
        CHECK(t.message == "Bluetooth connect failed: " + std::generic_category().message(ETIMEDOUT));
    }
    SECTION("the caller's deadline already passed") {
        const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Clock::now() - 1s, nullptr); });
        CHECK(t.failure == BleFailure::ConnectAborted);
        CHECK(rig.bus.last("Connect")->usec == 1);
    }
    SECTION("cancelled while waiting") {
        std::atomic<bool> cancel{false};
        rig.bus.on_wait = [&] { cancel = true; };
        const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), &cancel); });
        CHECK(t.failure == BleFailure::Cancelled);
        CHECK(t.message == "Jackery Bluetooth connect cancelled");
        CHECK(rig.bus.waits == 1);
    }
    CHECK(rig.count("Disconnect") == 1);
    CHECK(rig.bus.live_slots() == 4);  // the session's four matches; the Connect call's slot is gone
}

TEST_CASE("Jackery BlueZ adapter - a cancel set before connect sends nothing", "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    std::atomic<bool> cancel{true};
    const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), &cancel); });
    CHECK(t.failure == BleFailure::Cancelled);
    CHECK(rig.count("Connect") == 0);
}

TEST_CASE("Jackery BlueZ adapter - loss evidence while services resolve ends the attempt by its kind",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.bus.connect_resolves_services = false;
    BleFailure expected = BleFailure::ConnectAborted;
    std::string text;
    SECTION("Connected false") {
        rig.bus.later(
            [&] { rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"Connected", DBusValue::b(false)}}); });
        text = "BlueZ reported it disconnected";
    }
    SECTION("device removed") {
        rig.bus.later([&] { rig.bus.interfaces_removed(kDevicePath, {kDeviceIface}); });
        expected = BleFailure::DeviceRemoved;
        text = "BlueZ removed the device";
    }
    SECTION("adapter powered off") {
        rig.bus.later(
            [&] { rig.bus.properties_changed(kAdapterPath, kAdapterIface, {{"Powered", DBusValue::b(false)}}); });
        expected = BleFailure::AdapterUnavailable;
        text = "Bluetooth adapter hci0 was powered off";
    }
    SECTION("cancelled") {
        std::atomic<bool> cancel{false};
        rig.bus.on_wait = [&] { cancel = true; };
        rig.ble->start_scan(nullptr);
        const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), &cancel); });
        CHECK(t.failure == BleFailure::Cancelled);
        CHECK(rig.count("Disconnect") == 1);
        return;
    }
    rig.ble->start_scan(nullptr);
    const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
    CHECK(t.failure == expected);
    CHECK(t.message == text);
    CHECK(rig.count("Disconnect") == 1);
}

TEST_CASE("Jackery BlueZ adapter - a refused ServicesResolved read or object lookup ends the attempt",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    SECTION("Get on a removed device") {
        rig.bus.script_reply("Get", {{"org.freedesktop.DBus.Error.UnknownObject", "gone"}});
        const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
        CHECK(t.failure == BleFailure::DeviceRemoved);
        CHECK(t.message == "Bluetooth service discovery failed: org.freedesktop.DBus.Error.UnknownObject: gone");
    }
    SECTION("Get refused otherwise") {
        rig.bus.script_reply("Get", {{"org.freedesktop.DBus.Error.AccessDenied", "no"}});
        CHECK(thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); }).failure == BleFailure::Bus);
    }
    SECTION("GetManagedObjects refused") {
        rig.bus.script_reply("GetManagedObjects", {{"org.freedesktop.DBus.Error.AccessDenied", "no"}});
        const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
        CHECK(t.failure == BleFailure::Bus);
        CHECK(t.message == "Bluetooth characteristic lookup failed: org.freedesktop.DBus.Error.AccessDenied: no");
    }
    CHECK(rig.count("Disconnect") == 1);
}

TEST_CASE("Jackery BlueZ adapter - a missing EE01 or EE02, or a wrong flag, is a layout refusal",
          "[jackery][bluez][unit]") {
    Rig rig;
    SECTION("no EE01") { rig.bus.remove_object(kWritePath); }
    SECTION("EE01 without write-without-response") {
        rig.bus.set_property(kWritePath, kCharIface, "Flags", DBusValue::strings({"write"}));
    }
    SECTION("EE02 without notify") {
        rig.bus.set_property(kNotifyPath, kCharIface, "Flags", DBusValue::strings({"indicate"}));
    }
    SECTION("EE02 under another device") {
        const std::string elsewhere = std::string(kAdapterPath) + "/dev_AA_BB_CC_DD_EE_F1/service0010/char0013";
        rig.bus.add_object(elsewhere).interfaces = rig.bus.object(kNotifyPath)->interfaces;
        rig.bus.remove_object(kNotifyPath);
    }
    rig.ble->start_scan(nullptr);
    const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
    CHECK(t.failure == BleFailure::Protocol);
    CHECK(t.message == "Unexpected Jackery Bluetooth layout (EE01/EE02)");
    CHECK(rig.count("Disconnect") == 1);
    CHECK(rig.count("StartNotify") == 0);
}

TEST_CASE("Jackery BlueZ adapter - a refused StartNotify ends the attempt", "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    SECTION("not permitted") {
        rig.bus.script_reply("StartNotify", {{"org.bluez.Error.NotPermitted", "Notify not permitted"}});
        const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
        CHECK(t.failure == BleFailure::Protocol);
        CHECK(t.message == "Bluetooth StartNotify failed: org.bluez.Error.NotPermitted: Notify not permitted");
    }
    SECTION("the link dropped") {
        rig.bus.script_reply("StartNotify", {{"org.bluez.Error.Failed", "Not connected"}});
        CHECK(thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); }).failure ==
              BleFailure::ConnectAborted);
    }
    CHECK(rig.count("Disconnect") == 1);
    CHECK(rig.count("StopNotify") == 0);
}

TEST_CASE("Jackery BlueZ adapter - a retry clears a stale disconnect, and evidence left over stops the next attempt",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    rig.ble->stop_scan();
    rig.bus.script_reply("Connect", {{"org.bluez.Error.Failed", "le-connection-abort-by-local"}});
    CHECK(thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); }).failure ==
          BleFailure::ConnectAborted);
    // The abort's Disconnect signalled Connected false: stale for the next attempt, which succeeds.
    SECTION("retry succeeds") {
        CHECK(rig.ble->connect(kAddress, Rig::soon(), nullptr) == 247);
        CHECK(rig.count("AddMatch") == 5);  // the session matches are installed once per device
    }
    SECTION("the device was removed before the retry") {
        rig.bus.interfaces_removed(kDevicePath, {kDeviceIface});
        const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
        CHECK(t.failure == BleFailure::DeviceRemoved);
        CHECK(rig.count("Connect") == 1);
    }
    SECTION("bluetoothd stopped before the retry") {
        rig.bus.name_owner_changed("org.bluez", ":1.4", "");
        CHECK(thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); }).failure ==
              BleFailure::AdapterUnavailable);
    }
}

TEST_CASE("Jackery BlueZ adapter - a bus failure during a connect step is an unavailable adapter",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    rig.bus.script_reply("Connect", {{"", "", 1, false}});
    rig.bus.on_wait = [&] { rig.bus.script("sd_bus_process", {-ECONNRESET}); };
    const auto t = thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); });
    CHECK(t.failure == BleFailure::AdapterUnavailable);
    CHECK(contains(t.message, "the system D-Bus connection failed: "));
}

TEST_CASE("Jackery BlueZ adapter - every timeout reaches libsystemd as 1 us to 20 s", "[jackery][bluez][unit]") {
    SECTION("zero budgets are sent as 1 us, never libsystemd's default") {
        Rig rig(BluezTiming{0ms, 0ms, 0ms, 0ms, 0ms, 0ms, 0ms});
        rig.bus.connect_resolves_services = false;
        rig.bus.set_property(kDevicePath, kDeviceIface, "ServicesResolved", DBusValue::b(true));
        CHECK(rig.open() == 247);
        for (const auto& call : rig.bus.calls) {
            if (call.member != "AddMatch") CHECK(call.usec == 1);
        }
    }
    SECTION("over-long budgets are capped at 20 s") {
        Rig rig(BluezTiming{60000ms, 60000ms, 60000ms, 60000ms, 60000ms, 60000ms, 60000ms});
        rig.ble->start_scan(nullptr);
        CHECK(rig.bus.last("GetManagedObjects")->usec == 20000000);
        CHECK_FALSE(rig.ble->next_advert(Rig::soon(3ms), nullptr));
    }
    SECTION("the production defaults") {
        Rig rig(BluezTiming{});
        CHECK(rig.open() == 247);
        CHECK(rig.bus.last("Connect")->usec <= 20000000);
    }
}

// ---- write ---------------------------------------------------------------------------------------------------------

TEST_CASE("Jackery BlueZ adapter - write sends the bytes to EE01 as a command", "[jackery][bluez][unit]") {
    Rig rig;
    rig.open();
    const std::vector<std::uint8_t> bytes{0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99};
    rig.ble->write(bytes);
    const auto* call = rig.bus.last("WriteValue");
    REQUIRE(call);
    CHECK(call->path == kWritePath);
    CHECK(call->interface == kCharIface);
    CHECK(call->usec == 2000000);
    REQUIRE(call->args.size() == 2);
    CHECK(call->args[0].as_bytes() == bytes);
    REQUIRE(sent_option(call->args[1], "type"));
    CHECK(sent_option(call->args[1], "type")->text == "command");
    CHECK(call->args[1].items.size() == 1);
}

TEST_CASE("Jackery BlueZ adapter - write refusals map to gone, timeout or bus", "[jackery][bluez][unit]") {
    auto timing = roomy();
    timing.write = 5ms;
    Rig rig(timing);
    rig.open();
    BleFailure expected = BleFailure::Gone;
    FakeReply reply;
    SECTION("NotConnected") { reply = {"org.bluez.Error.NotConnected", "Not Connected"}; }
    SECTION("Failed: Not connected") { reply = {"org.bluez.Error.Failed", "Not connected"}; }
    SECTION("UnknownObject") { reply = {"org.freedesktop.DBus.Error.UnknownObject", "gone"}; }
    SECTION("ServiceUnknown") { reply = {"org.freedesktop.DBus.Error.ServiceUnknown", "gone"}; }
    SECTION("NoReply") {
        reply = {"org.freedesktop.DBus.Error.NoReply", "timed out"};
        expected = BleFailure::Timeout;
    }
    SECTION("Timeout") {
        reply = {"org.freedesktop.DBus.Error.Timeout", "timed out"};
        expected = BleFailure::Timeout;
    }
    SECTION("no answer within the write budget") {
        reply = {"", "", 0, true};
        expected = BleFailure::Timeout;
    }
    SECTION("Failed otherwise") {
        reply = {"org.bluez.Error.Failed", "Operation failed with ATT error: 0x0e"};
        expected = BleFailure::Bus;
    }
    rig.bus.script_reply("WriteValue", {reply});
    const auto t = thrown_by([&] { rig.ble->write(std::vector<std::uint8_t>{1}); });
    CHECK(t.failure == expected);
    if (expected == BleFailure::Gone) {
        CHECK(t.message.starts_with("BlueZ refused a write: "));
        CHECK(thrown_by([&] { (void)rig.ble->read(Clock::now()); }).failure == BleFailure::Gone);  // it stays Gone
    } else {
        CHECK(contains(t.message, "Bluetooth write failed: "));
        CHECK(rig.ble->read(Clock::now()).empty());  // a failed exchange keeps the link
    }
}

TEST_CASE("Jackery BlueZ adapter - write and read need a session and refuse after loss evidence",
          "[jackery][bluez][unit]") {
    Rig rig;
    CHECK(thrown_by([&] { rig.ble->write(std::vector<std::uint8_t>{1}); }).failure == BleFailure::Gone);
    rig.ble->start_scan(nullptr);
    CHECK(thrown_by([&] { (void)rig.ble->read(Clock::now()); }).failure == BleFailure::Gone);
    rig.ble->stop_scan();
    rig.ble->connect(kAddress, Rig::soon(), nullptr);
    rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"Connected", DBusValue::b(false)}});
    const auto t = thrown_by([&] { rig.ble->write(std::vector<std::uint8_t>{1}); });
    CHECK(t.failure == BleFailure::Gone);
    CHECK(t.code == AlpacaError::NotConnected);
    CHECK(t.message == "BlueZ reported it disconnected");  // JackeryLink adds the prefix once
    CHECK(rig.count("WriteValue") == 0);
    rig.ble->disconnect();
    CHECK(thrown_by([&] { rig.ble->write(std::vector<std::uint8_t>{1}); }).failure == BleFailure::Gone);
}

// ---- read ----------------------------------------------------------------------------------------------------------

TEST_CASE("Jackery BlueZ adapter - read returns EE02 notifications in arrival order", "[jackery][bluez][unit]") {
    Rig rig;
    rig.open();
    CHECK(rig.ble->read(Clock::now()).empty());  // a past deadline drains: nothing queued
    rig.bus.notify(frame(20, 1));
    rig.bus.notify(frame(173, 2));
    rig.bus.notify(frame(512, 3));
    rig.bus.notify(frame(513, 4));  // over kMaxNotificationBytes: dropped
    rig.bus.properties_changed(FakeBluezBus::kHeartbeatPath, kCharIface, {{"Value", DBusValue::bytes({9})}});
    const auto got = rig.ble->read(Clock::now());
    REQUIRE(got.size() == 3);
    CHECK(got[0] == frame(20, 1));
    CHECK(got[1] == frame(173, 2));
    CHECK(got[2] == frame(512, 3));
    CHECK(rig.ble->read(Clock::now()).empty());
}

TEST_CASE("Jackery BlueZ adapter - read waits for a notification until its deadline", "[jackery][bluez][unit]") {
    Rig rig;
    rig.open();
    SECTION("delivered on a wait") {
        rig.bus.later([&] { rig.bus.notify(frame(9, 7)); });
        const auto got = rig.ble->read(Rig::soon());
        REQUIRE(got.size() == 1);
        CHECK(got[0] == frame(9, 7));
    }
    SECTION("none before the deadline") {
        const auto start = Clock::now();
        CHECK(rig.ble->read(start + 5ms).empty());
        CHECK(Clock::now() - start >= 5ms);
    }
}

TEST_CASE("Jackery BlueZ adapter - at most 256 notifications are held, the oldest dropped first",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.open();
    std::vector<std::string> debug;
    CaseLogSink sink(alpacacore::logging::LogLevel::Debug,
                     [&](alpacacore::logging::LogLevel, std::string_view m) { debug.emplace_back(m); });
    for (int i = 0; i < 300; ++i) rig.bus.notify(frame(10, static_cast<std::uint8_t>(i)));
    const auto got = rig.ble->read(Clock::now());
    REQUIRE(got.size() == 256);
    CHECK(got.front()[0] == 44);
    CHECK(got.back()[0] == static_cast<std::uint8_t>(299));
    CHECK(std::find(debug.begin(), debug.end(),
                    "Dropped 44 older Bluetooth notifications (more than 256 between reads)") != debug.end());
}

TEST_CASE("Jackery BlueZ adapter - each loss signal makes read throw Gone, and it stays Gone",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.open();
    std::string reason;
    SECTION("Connected false") {
        rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"Connected", DBusValue::b(false)}});
        reason = "BlueZ reported it disconnected";
    }
    SECTION("device removed") {
        rig.bus.interfaces_removed(kDevicePath, {kDeviceIface});
        reason = "BlueZ removed the device";
    }
    SECTION("EE01 removed") {
        rig.bus.interfaces_removed(kWritePath, {kCharIface});
        reason = "BlueZ removed a characteristic";
    }
    SECTION("EE02 removed") {
        rig.bus.interfaces_removed(kNotifyPath, {kCharIface});
        reason = "BlueZ removed a characteristic";
    }
    SECTION("adapter removed") {
        rig.bus.interfaces_removed(kAdapterPath, {kAdapterIface});
        reason = "Bluetooth adapter hci0 was removed";
    }
    SECTION("adapter Powered false") {
        rig.bus.properties_changed(kAdapterPath, kAdapterIface, {{"Powered", DBusValue::b(false)}});
        reason = "Bluetooth adapter hci0 was powered off";
    }
    SECTION("adapter PowerState leaving on") {
        rig.bus.properties_changed(kAdapterPath, kAdapterIface, {{"PowerState", DBusValue::s("on-disabling")}});
        reason = "Bluetooth adapter hci0 was powered off";
    }
    SECTION("bluetoothd stopped") {
        rig.bus.name_owner_changed("org.bluez", ":1.4", "");
        reason = "bluetoothd stopped";
    }
    SECTION("Notifying false") {
        rig.bus.properties_changed(kNotifyPath, kCharIface, {{"Notifying", DBusValue::b(false)}});
        reason = "BlueZ stopped its notifications";
    }
    SECTION("sd_bus_process failed") {
        rig.bus.script("sd_bus_process", {-ECONNRESET});
        reason = "the system D-Bus connection failed: " + std::generic_category().message(ECONNRESET);
    }
    SECTION("sd_bus_wait failed") {
        rig.bus.script("sd_bus_wait", {-ECONNRESET});
        reason = "the system D-Bus connection failed: " + std::generic_category().message(ECONNRESET);
        const auto t = thrown_by([&] { (void)rig.ble->read(Rig::soon()); });
        CHECK(t.message == reason);
    }
    rig.bus.notify(frame(9));  // queued notifications do not hide the loss
    const auto t = thrown_by([&] { (void)rig.ble->read(Clock::now()); });
    CHECK(t.failure == BleFailure::Gone);
    CHECK(t.code == AlpacaError::NotConnected);
    CHECK(t.message == reason);
    CHECK(thrown_by([&] { (void)rig.ble->read(Clock::now()); }).failure == BleFailure::Gone);
}

// InterfacesRemoved names the interfaces that went, not the object: BlueZ drops a profile interface such as Battery1
// from a device on disconnect. A stale one from an earlier attempt's Disconnect must not stop the next attempt.
// Falsified by: jackery_bluez_link.cpp objects_changed() noting DeviceRemoved for any removal at the device path
// (the second connect throws DeviceRemoved and forces a rescan).
TEST_CASE("Jackery BlueZ adapter - a profile interface leaving the device is not the device removed",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    rig.ble->stop_scan();
    rig.bus.script_reply("Connect", {{"org.bluez.Error.Failed", "le-connection-abort-by-local"}});
    CHECK(thrown_by([&] { (void)rig.ble->connect(kAddress, Rig::soon(), nullptr); }).failure ==
          BleFailure::ConnectAborted);
    rig.bus.interfaces_removed(kDevicePath, {"org.bluez.Battery1"});
    CHECK(rig.ble->connect(kAddress, Rig::soon(), nullptr) == 247);
}

TEST_CASE("Jackery BlueZ adapter - malformed or unrelated signals are ignored", "[jackery][bluez][unit]") {
    Rig rig;
    rig.open();
    rig.bus.name_owner_changed("org.bluez", "", ":1.9");                                   // bluez (re)started
    rig.bus.properties_changed(kDevicePath, kDeviceIface, {{"RSSI", DBusValue::n(-40)}});  // device, no edge
    rig.bus.properties_changed(kAdapterPath, kAdapterIface, {{"PowerState", DBusValue::s("on")}});
    rig.bus.properties_changed(kNotifyPath, kCharIface, {{"Notifying", DBusValue::b(true)}});
    rig.bus.properties_changed(kNotifyPath, kCharIface, {{"Value", DBusValue::s("not bytes")}});
    rig.bus.interfaces_removed(std::string(kAdapterPath) + "/dev_AA_BB_CC_DD_EE_F1", {kDeviceIface});
    rig.bus.interfaces_removed(kDevicePath, {"org.bluez.Battery1"});  // a profile leaving, not the device
    rig.bus.interfaces_removed(kAdapterPath, {"org.bluez.Media1"});
    rig.bus.interfaces_removed(kNotifyPath, {"org.bluez.GattDescriptor1"});
    rig.bus.interfaces_added(kDevicePath);  // not scanning: no advert is collected
    rig.bus.signal("org.bluez", kDevicePath, "org.freedesktop.DBus.Properties", "PropertiesChanged",
                   {DBusValue::s(kDeviceIface)});  // too short
    rig.bus.signal("org.bluez", "/", "org.freedesktop.DBus.ObjectManager", "InterfacesRemoved",
                   {DBusValue::o(kDevicePath)});  // too short
    rig.bus.signal("org.freedesktop.DBus", "/org/freedesktop/DBus", "org.freedesktop.DBus", "NameOwnerChanged",
                   {DBusValue::s("org.bluez")});  // too short
    CHECK(rig.ble->read(Clock::now()).empty());
    rig.ble->write(std::vector<std::uint8_t>{1});
}

TEST_CASE("Jackery BlueZ adapter - an interrupted wait is not a lost bus", "[jackery][bluez][unit]") {
    Rig rig;
    rig.open();
    rig.bus.script("sd_bus_wait", {-EINTR});
    rig.bus.later([&] { rig.bus.notify(frame(9, 5)); });
    const auto waits_before = rig.bus.waits;
    const auto got = rig.ble->read(Rig::soon());
    REQUIRE(got.size() == 1);
    CHECK(got[0] == frame(9, 5));
    CHECK(rig.bus.waits == waits_before + 2);  // the interrupted wait, then the one that delivers
}

TEST_CASE("Jackery BlueZ adapter - a notification that does not read is dropped", "[jackery][bluez][unit]") {
    Rig rig;
    rig.open();
    rig.bus.notify(frame(9));
    rig.bus.script("sd_bus_message_read_array", {-EBADMSG});
    CHECK(rig.ble->read(Clock::now()).empty());
}

// ---- disconnect ----------------------------------------------------------------------------------------------------

TEST_CASE("Jackery BlueZ adapter - disconnect stops notify, disconnects, is idempotent and leaks nothing",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->disconnect();  // before any scan: nothing
    CHECK(rig.bus.calls.empty());
    rig.open();
    rig.ble->disconnect();
    rig.ble->disconnect();
    CHECK(rig.count("StopNotify") == 1);
    CHECK(rig.count("Disconnect") == 1);
    CHECK(rig.count("StopDiscovery") == 1);
    CHECK(rig.bus.last("StopNotify")->path == kNotifyPath);
    CHECK(rig.bus.last("Disconnect")->path == kDevicePath);
    CHECK(rig.bus.live_buses() == 0);
    CHECK(rig.bus.live_slots() == 0);
    CHECK(rig.bus.property(kDevicePath, kDeviceIface, "Connected")->number == 0);
}

TEST_CASE("Jackery BlueZ adapter - disconnect swallows refusals and silence", "[jackery][bluez][unit]") {
    auto timing = roomy();
    timing.close_call = 5ms;
    Rig rig(timing);
    rig.open();
    rig.bus.script_reply("StopNotify", {{"org.bluez.Error.Failed", "No notify session started"}});
    rig.bus.script_reply("Disconnect", {{"", "", 0, true}});
    rig.ble->disconnect();
    CHECK(rig.count("Disconnect") == 1);
    CHECK(rig.bus.live_slots() == 0);
}

TEST_CASE("Jackery BlueZ adapter - a scan that is never connected closes on destruction and on a rescan",
          "[jackery][bluez][unit]") {
    Rig rig;
    rig.ble->start_scan(nullptr);
    rig.ble->start_scan(nullptr);  // a rescan closes the first connection first
    CHECK(rig.count("StopDiscovery") == 1);
    CHECK(rig.count("Disconnect") == 0);
    CHECK(rig.bus.live_buses() == 1);
    rig.ble.reset();
    CHECK(rig.count("StopDiscovery") == 2);
}

TEST_CASE("FakeBluezBus - reset refuses a leaked bus and a 0 usec is a violation", "[jackery][bluez][fake-bluez]") {
    auto& bus = fb::fake_bluez_bus();
    bus.reset();
    sd_bus* raw = nullptr;
    REQUIRE(sd_bus_open_system(&raw) >= 0);
    CHECK(sd_bus_wait(raw, 0) == 0);
    CHECK(bus.violations == std::vector<std::string>{"sd_bus_wait carried usec 0"});
    CHECK_THROWS_AS(bus.reset(), std::logic_error);
    sd_bus_close_unref(raw);
    bus.reset();
    CHECK(bus.violations.empty());
}
