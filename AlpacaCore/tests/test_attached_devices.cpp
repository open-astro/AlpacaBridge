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

// The attacheddevices listing (#2312) over a fake by-id/sysfs tree and stub
// descriptors. Fake-only: no hardware, no vendor SDK, no real tty.

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_port_registry.h>
#include <sys/inotify.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "fake_usb_serial_tree.h"

// Designated initializers of Field<T> leave most members defaulted on purpose.
#if defined(__GNUC__)
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

using namespace alpacacore;
using namespace alpacacore::catalog;

namespace {

const Field<std::string> kConnectionType{.key = "connectionType", .default_value = "auto", .role = Role::Discriminator};
const Field<std::string> kSerialPort{.key = "portPath",
                                     .default_value = "",
                                     .role = Role::PortPath,
                                     .applies_when = AppliesWhen{"connectionType", "serial"}};
const Field<std::string> kWheelType{.key = "wheelType", .default_value = "integrated", .role = Role::Discriminator};
const Field<std::string> kHidPath{.key = "hidPath", .default_value = "", .role = Role::PortPath};
const Field<std::int64_t> kCameraIndex{.key = "cameraIndex", .default_value = 0, .role = Role::EnumerationIndex};
const Field<std::string> kSerialNumber{.key = "serialNumber", .default_value = ""};

const std::vector<FieldRef>& serial_fields() {
    static const std::vector<FieldRef> f{kConnectionType.ref(), kSerialPort.ref()};
    return f;
}
const std::vector<FieldRef>& wheel_fields() {
    static const std::vector<FieldRef> f{kWheelType.ref(), kConnectionType.ref(), kSerialPort.ref()};
    return f;
}
const std::vector<FieldRef>& hid_fields() {
    static const std::vector<FieldRef> f{kHidPath.ref()};
    return f;
}
const std::vector<FieldRef>& camera_fields() {
    static const std::vector<FieldRef> f{kCameraIndex.ref(), kSerialNumber.ref()};
    return f;
}

const DeviceKey kFocuser{"alpha", DeviceType::Focuser};
const DeviceKey kMount{"beta", DeviceType::Telescope};
const DeviceKey kWheel{"gamma", DeviceType::FilterWheel};
const DeviceKey kHid{"delta", DeviceType::Focuser};
const DeviceKey kCamera{"epsilon", DeviceType::Camera};

void add_schema(DeviceCatalog& catalog, const DeviceKey& key, const std::vector<FieldRef>& fields) {
    Schema schema;
    schema.key = key;
    schema.display_name = "Stub";
    schema.build_option = "ALPACACORE_ENABLE_STUB";
    schema.fields = fields;
    catalog.add(std::move(schema));
}

// Two CH340 entries (as Gemini and OnStep both list one) and a CP210x wheel.
DeviceCatalog make_catalog() {
    DeviceCatalog catalog;
    add_schema(catalog, kFocuser, serial_fields());
    add_schema(catalog, kMount, serial_fields());
    add_schema(catalog, kWheel, wheel_fields());
    add_schema(catalog, kHid, hid_fields());
    add_schema(catalog, kCamera, camera_fields());
    catalog.add_usb_serial_identity({kFocuser, {"1a86", "CH340", "CH341", "USB_Serial"}, {}});
    catalog.add_usb_serial_identity({kMount, {"Prolific", "1a86", "CH340"}, {}});
    catalog.add_usb_serial_identity({kWheel, {"10c4", "Silicon Labs", "CP210"}, {{"wheelType", "cfw3-usb"}}});
    return catalog;
}

std::string canonical(const std::string& path) { return std::filesystem::canonical(path).string(); }

const AttachedDevice* find_port(const AttachedDeviceList& list, const std::string& port) {
    for (const auto& device : list.devices) {
        if (device.port == port) return &device;
    }
    return nullptr;
}

std::string config_string(const DeviceConfig& config, const char* key) {
    const ConfigValue* value = config.find_value(key);
    const auto* text = value != nullptr ? std::get_if<std::string>(value) : nullptr;
    return text != nullptr ? *text : std::string("<unset>");
}

}  // namespace

TEST_CASE("Attached devices: a CH340 port is listed once with every catalog entry it could be", "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    const auto ch340 = tree.add_port("ttyUSB0", "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
    // A second CH340 whose by-id name collided: only its raw node and sysfs say what it is.
    const auto second = tree.add_port("ttyUSB1", "1a86", "", "USB Serial");
    tree.add_port("ttyUSB2", "0403", "FTDI", "FT232R USB UART");  // matches no entry: not listed
    const auto cp210x = tree.add_port("ttyACM0", "10c4", "Silicon Labs", "CP2102 USB to UART Bridge Controller");
    const DeviceCatalog catalog = make_catalog();

    const auto list = list_attached_devices(catalog, {}, tree.roots());

    REQUIRE(list.errors.empty());
    REQUIRE(list.devices.size() == 3);
    const std::string by_id = (tree.by_id() / "usb-1a86_USB_Serial-if00-port0").string();
    const AttachedDevice* first = find_port(list, by_id);
    REQUIRE(first != nullptr);
    CHECK(first->kind == AttachedKind::Serial);
    CHECK(first->node == canonical(ch340));
    CHECK(first->name == "usb-1a86_USB_Serial-if00-port0");
    REQUIRE(first->candidates.size() == 2);
    CHECK(first->candidates[0].key == kFocuser);
    CHECK(first->candidates[1].key == kMount);
    for (const auto& candidate : first->candidates) {
        CHECK(config_string(candidate.config, "connectionType") == "serial");
        CHECK(config_string(candidate.config, "portPath") == by_id);
    }
    CHECK(first->configured_as.empty());
    // The by-id port is not listed a second time under its raw node.
    CHECK(find_port(list, canonical(ch340)) == nullptr);

    const AttachedDevice* raw = find_port(list, canonical(second));
    REQUIRE(raw != nullptr);
    CHECK(raw->name == "USB Serial");
    CHECK(raw->candidates.size() == 2);

    const AttachedDevice* wheel = find_port(list, canonical(cp210x));
    REQUIRE(wheel != nullptr);
    REQUIRE(wheel->candidates.size() == 1);
    CHECK(wheel->candidates[0].key == kWheel);
    CHECK(config_string(wheel->candidates[0].config, "wheelType") == "cfw3-usb");
    CHECK(config_string(wheel->candidates[0].config, "connectionType") == "serial");
    CHECK(config_string(wheel->candidates[0].config, "portPath") == canonical(cp210x));
}

TEST_CASE("Attached devices: listing opens no port and takes no serial claim", "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    const auto held = tree.add_port("ttyUSB0", "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
    const auto probed = tree.add_port("ttyACM0", "10c4", "Silicon Labs", "CP2102");
    const auto free_port = tree.add_port("ttyUSB1", "1a86", "", "USB Serial");
    const DeviceCatalog catalog = make_catalog();

    // A connected device holds one port and another scan's probe holds a second:
    // a listing that claimed either would be refused or wait out the probe
    // (kSerialProbeClaimWait, 20 s).
    auto link = util::SerialPortClaim::acquire(held, util::SerialClaimKind::Link, "Gemini PDH");
    auto probe = util::SerialPortClaim::acquire(probed, util::SerialClaimKind::Probe, "QHY CFW3");
    REQUIRE(link.held());
    REQUIRE(probe.held());

    // Every open of a file in the fake /dev is an IN_OPEN event; listing the
    // directories is not (IN_ISDIR).
    const int watch_fd = ::inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    REQUIRE(watch_fd >= 0);
    REQUIRE(::inotify_add_watch(watch_fd, tree.dev().c_str(), IN_OPEN) >= 0);

    const auto started = std::chrono::steady_clock::now();
    const auto list = list_attached_devices(catalog, {}, tree.roots());
    const auto elapsed = std::chrono::steady_clock::now() - started;

    int file_opens = 0;
    alignas(inotify_event) char buffer[4096];
    for (;;) {
        const ssize_t n = ::read(watch_fd, buffer, sizeof(buffer));
        if (n <= 0) break;
        for (ssize_t offset = 0; offset < n;) {
            const auto* event = reinterpret_cast<const inotify_event*>(buffer + offset);
            if ((event->mask & IN_ISDIR) == 0 && event->len > 0) ++file_opens;
            offset += static_cast<ssize_t>(sizeof(inotify_event) + event->len);
        }
    }
    ::close(watch_fd);

    CHECK(file_opens == 0);
    CHECK(elapsed < std::chrono::seconds(5));
    CHECK(list.devices.size() == 3);
    CHECK(find_port(list, (tree.by_id() / "usb-1a86_USB_Serial-if00-port0").string()) != nullptr);
    const auto holder = util::serial_port_holder(held);
    REQUIRE(holder.has_value());
    CHECK(holder->kind == util::SerialClaimKind::Link);
    CHECK(holder->owner == "Gemini PDH");
    CHECK(util::serial_port_holder(probed)->owner == "QHY CFW3");
    CHECK_FALSE(util::serial_port_holder(free_port).has_value());
}

TEST_CASE("Attached devices: a configured port, HID path or camera serial names its device", "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    const auto ch340 = tree.add_port("ttyUSB0", "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
    const auto cp210x = tree.add_port("ttyACM0", "10c4", "Silicon Labs", "CP2102");
    const auto other = tree.add_port("ttyUSB1", "1a86", "", "USB Serial");
    DeviceCatalog catalog = make_catalog();
    catalog.add_hid_lister(kHid,
                           [] { return std::vector<AttachedHidDevice>{{"1-1:1.0", "Oasis"}, {"1-2:1.0", "Oasis"}}; });
    catalog.add_camera_lister(
        "epsilon", [] { return std::vector<AttachedCamera>{{0, "ASI432MM", "abc123"}, {1, "ASI120MM", "def456"}}; });

    std::vector<ConfiguredDevice> configured;
    // Configured through a by-path link: neither the by-id port nor the node,
    // but it resolves to the node.
    const auto by_path = tree.dev() / "serial" / "by-path";
    std::filesystem::create_directories(by_path);
    std::filesystem::create_symlink(ch340, by_path / "platform-xhci-usb-0:1.1:1.0-port0");
    DeviceConfig focuser;
    focuser.set("connectionType", std::string("serial"));
    focuser.set("portPath", (by_path / "platform-xhci-usb-0:1.1:1.0-port0").string());
    configured.push_back({kFocuser, 3, focuser});
    // A port field that does not apply (connectionType auto) names no port.
    DeviceConfig mount;
    mount.set("connectionType", std::string("auto"));
    mount.set("portPath", cp210x);
    configured.push_back({kMount, 1, mount});
    DeviceConfig hid;
    hid.set("hidPath", std::string("1-2:1.0"));
    configured.push_back({kHid, 4, hid});
    DeviceConfig camera;
    camera.set("serialNumber", std::string("def456"));
    configured.push_back({kCamera, 2, camera});
    // A serial-only listing cannot infer an identity from a stale index.
    DeviceConfig unnamed;
    unnamed.set("cameraIndex", std::int64_t{0});
    configured.push_back({kCamera, 6, unnamed});

    const auto list = list_attached_devices(catalog, configured, tree.roots());

    REQUIRE(list.errors.empty());
    const AttachedDevice* marked = find_port(list, (tree.by_id() / "usb-1a86_USB_Serial-if00-port0").string());
    REQUIRE(marked != nullptr);
    REQUIRE(marked->configured_as.size() == 1);
    CHECK(marked->configured_as[0].type == DeviceType::Focuser);
    CHECK(marked->configured_as[0].device_number == 3);
    const AttachedDevice* unmarked = find_port(list, canonical(cp210x));
    REQUIRE(unmarked != nullptr);
    CHECK(unmarked->configured_as.empty());
    const AttachedDevice* free_port = find_port(list, canonical(other));
    REQUIRE(free_port != nullptr);
    CHECK(free_port->configured_as.empty());

    const AttachedDevice* hid_free = find_port(list, "1-1:1.0");
    const AttachedDevice* hid_used = find_port(list, "1-2:1.0");
    REQUIRE(hid_free != nullptr);
    REQUIRE(hid_used != nullptr);
    CHECK(hid_free->kind == AttachedKind::Hid);
    CHECK(config_string(hid_free->candidates.at(0).config, "hidPath") == "1-1:1.0");
    CHECK(hid_free->configured_as.empty());
    REQUIRE(hid_used->configured_as.size() == 1);
    CHECK(hid_used->configured_as[0].device_number == 4);

    std::vector<const AttachedDevice*> cameras;
    for (const auto& device : list.devices) {
        if (device.kind == AttachedKind::Camera) cameras.push_back(&device);
    }
    REQUIRE(cameras.size() == 2);
    CHECK(cameras[0]->serial_number == "abc123");
    CHECK(cameras[0]->configured_as.empty());
    REQUIRE(cameras[0]->candidates.size() == 1);
    CHECK(cameras[0]->candidates[0].key == kCamera);
    CHECK(config_string(cameras[0]->candidates[0].config, "serialNumber") == "abc123");
    const ConfigValue* index = cameras[1]->candidates[0].config.find_value("cameraIndex");
    REQUIRE(index != nullptr);
    CHECK(std::get<std::int64_t>(*index) == 1);
    REQUIRE(cameras[1]->configured_as.size() == 1);
    CHECK(cameras[1]->configured_as[0].type == DeviceType::Camera);
    CHECK(cameras[1]->configured_as[0].device_number == 2);
}

TEST_CASE("Attached devices: a configured index-bound camera names its device", "[attached_devices]") {
    // #3868: For a descriptor without a serialNumber field,
    // the saved cameraIndex selects the camera, so it names the listed one.
    static const std::vector<FieldRef> index_only{kCameraIndex.ref()};
    const DeviceKey index_camera{"zeta", DeviceType::Camera};
    test::FakeUsbSerialTree tree;
    DeviceCatalog catalog;
    add_schema(catalog, index_camera, index_only);
    catalog.add_camera_lister(
        "zeta", [] { return std::vector<AttachedCamera>{{0, "Ceres 462M", "CAM0"}, {1, "Uranus-C", "CAM1"}}; });

    std::vector<ConfiguredDevice> configured;
    DeviceConfig explicit_index;
    explicit_index.set("cameraIndex", std::int64_t{1});
    configured.push_back({index_camera, 3, explicit_index});
    configured.push_back({index_camera, 0, DeviceConfig{}});  // the cameraIndex default, 0
    DeviceConfig other_vendor;                                // the same index under another vendor names nothing
    other_vendor.set("cameraIndex", std::int64_t{1});
    configured.push_back({kCamera, 5, other_vendor});

    const AttachedDeviceList list = list_attached_devices(catalog, configured, tree.roots());
    REQUIRE(list.devices.size() == 2);
    REQUIRE(list.devices[0].configured_as.size() == 1);
    CHECK(list.devices[0].configured_as[0].device_number == 0);
    REQUIRE(list.devices[1].configured_as.size() == 1);
    CHECK(list.devices[1].configured_as[0].device_number == 3);
    CHECK(list.devices[1].configured_as[0].type == DeviceType::Camera);
}

namespace {

// A vendor whose listing reads the serials of open cameras only (ToupTek, #4138).
const DeviceKey kOpenOnly{"kappa", DeviceType::Camera};

DeviceConfig open_only_entry(std::int64_t index, const std::string& serial, const std::string& name) {
    DeviceConfig config;
    config.set("cameraIndex", index);
    if (!serial.empty()) config.set("serialNumber", serial);
    if (!name.empty()) config.set("cameraName", name);
    return config;
}

std::vector<AttachedDevice> open_only_list(const std::vector<AttachedCamera>& cameras,
                                           const std::vector<ConfiguredDevice>& configured) {
    static const Field<std::string> kSerial{.key = "serialNumber", .default_value = ""};
    static const Field<std::string> kName{.key = "cameraName", .default_value = ""};
    static const std::vector<FieldRef> fields{kCameraIndex.ref(), kSerial.ref(), kName.ref()};
    const test::FakeUsbSerialTree tree;
    DeviceCatalog catalog;
    add_schema(catalog, kOpenOnly, fields);
    catalog.add_camera_lister("kappa", [&cameras] { return cameras; });
    return list_attached_devices(catalog, configured, tree.roots()).devices;
}

// The device numbers each listed camera is configured as, in listing order.
std::vector<std::vector<int>> open_only_marks(const std::vector<AttachedCamera>& cameras,
                                              const std::vector<ConfiguredDevice>& configured) {
    std::vector<std::vector<int>> marks;
    for (const AttachedDevice& device : open_only_list(cameras, configured)) {
        marks.emplace_back();
        for (const ConfiguredDeviceRef& ref : device.configured_as) marks.back().push_back(ref.device_number);
    }
    return marks;
}

using Marks = std::vector<std::vector<int>>;

}  // namespace

// #4138: the stored index names no camera for an entry with a serial, since the order may have changed.
TEST_CASE("Attached devices: a typed serial with no stored model is never matched by index", "[attached_devices]") {
    const std::vector<ConfiguredDevice> configured{{kOpenOnly, 4, open_only_entry(0, "TP1", "")}};
    CHECK(open_only_marks({{0, "G3M662C", "", true}, {1, "ATR2600M", "", true}}, configured) == Marks{{}, {}});
    // Open here, its serial is known wherever it is listed.
    CHECK(open_only_marks({{0, "G3M662C", "", true}, {1, "ATR2600M", "TP1", true}}, configured) == Marks{{}, {4}});
}

TEST_CASE("Attached devices: two cameras of one model are told apart only by a read serial", "[attached_devices]") {
    const ConfiguredDevice first{kOpenOnly, 4, open_only_entry(0, "TP1", "ATR2600M")};
    const ConfiguredDevice second{kOpenOnly, 5, open_only_entry(1, "TP2", "ATR2600M")};
    const AttachedCamera unread0{0, "ATR2600M", "", true};
    const AttachedCamera unread1{1, "ATR2600M", "", true};
    // Neither is open: no claim, for one entry or both.
    CHECK(open_only_marks({unread0, unread1}, {first}) == Marks{{}, {}});
    CHECK(open_only_marks({unread0, unread1}, {first, second}) == Marks{{}, {}});
    // Both open, listed in the other order.
    CHECK(open_only_marks({{0, "ATR2600M", "TP2", true}, {1, "ATR2600M", "TP1", true}}, {first, second}) ==
          Marks{{5}, {4}});
    // One open: the other camera is the one left for the other entry.
    CHECK(open_only_marks({unread0, {1, "ATR2600M", "TP1", true}}, {first, second}) == Marks{{5}, {4}});
    // One attached and not open: it can be either entry's.
    CHECK(open_only_marks({unread0}, {first, second}) == Marks{{}});
    CHECK(open_only_marks({unread0}, {first}) == Marks{{4}});
}

TEST_CASE("Attached devices: two models listed in another order keep their entries", "[attached_devices]") {
    const std::vector<ConfiguredDevice> configured{{kOpenOnly, 4, open_only_entry(0, "TP1", "G3M662C")},
                                                   {kOpenOnly, 5, open_only_entry(1, "TP2", "ATR2600M")}};
    CHECK(open_only_marks({{0, "ATR2600M", "", true}, {1, "G3M662C", "", true}}, configured) == Marks{{5}, {4}});
}

// A device added from the row of an open camera is bound to that camera from the start.
TEST_CASE("Attached devices: the config offered for a camera holds its serial only when it was read",
          "[attached_devices]") {
    const auto devices = open_only_list({{0, "G3M662C", "", true}, {1, "ATR2600M", "TP1", true}}, {});
    REQUIRE(devices.size() == 2);
    REQUIRE(devices[0].candidates.size() == 1);
    REQUIRE(devices[1].candidates.size() == 1);
    CHECK(config_string(devices[0].candidates[0].config, "serialNumber") == "<unset>");
    CHECK(config_string(devices[1].candidates[0].config, "serialNumber") == "TP1");
    CHECK(config_string(devices[1].candidates[0].config, "cameraName") == "ATR2600M");
}

// An entry that never connected has no serial and opens the camera at its index, also when that camera is open here
// (the thermal switch holds it).
TEST_CASE("Attached devices: an entry with no stored serial is matched by index in a listing of open serials",
          "[attached_devices]") {
    const std::vector<ConfiguredDevice> configured{{kOpenOnly, 6, open_only_entry(1, "", "")}};
    CHECK(open_only_marks({{0, "G3M662C", "", true}, {1, "ATR2600M", "", true}}, configured) == Marks{{}, {6}});
    CHECK(open_only_marks({{0, "G3M662C", "", true}, {1, "ATR2600M", "TP1", true}}, configured) == Marks{{}, {6}});
}

// #3868: an index that is not an integer, saved or declared, and a descriptor with no index field, name no camera.
// Falsified by: attached_devices.cpp int_value() reading a non-integer value as index 0.
TEST_CASE("Attached devices: a camera entry with no integer index names nothing", "[attached_devices]") {
    static const Field<std::string> kTextIndex{
        .key = "cameraIndex", .default_value = "first", .role = Role::EnumerationIndex};
    static const std::vector<FieldRef> int_index{kCameraIndex.ref()};
    static const std::vector<FieldRef> text_index{kTextIndex.ref()};
    static const Field<std::string> kName{.key = "cameraName", .default_value = ""};
    static const std::vector<FieldRef> no_index{kName.ref()};
    const DeviceKey int_camera{"eta", DeviceType::Camera};
    const DeviceKey text_camera{"theta", DeviceType::Camera};
    const DeviceKey plain_camera{"iota", DeviceType::Camera};
    test::FakeUsbSerialTree tree;
    DeviceCatalog catalog;
    add_schema(catalog, int_camera, int_index);
    add_schema(catalog, text_camera, text_index);
    add_schema(catalog, plain_camera, no_index);
    for (const char* vendor : {"eta", "theta", "iota"}) {
        catalog.add_camera_lister(vendor, [] { return std::vector<AttachedCamera>{{0, "Camera", ""}}; });
    }

    std::vector<ConfiguredDevice> configured;
    DeviceConfig text_value;  // a saved index that is not an integer
    text_value.set("cameraIndex", std::string("0"));
    configured.push_back({int_camera, 1, text_value});
    configured.push_back({text_camera, 2, DeviceConfig{}});   // the declared default is not an integer
    configured.push_back({plain_camera, 3, DeviceConfig{}});  // no index field at all

    const AttachedDeviceList list = list_attached_devices(catalog, configured, tree.roots());
    REQUIRE(list.devices.size() == 3);
    for (const auto& device : list.devices) {
        CHECK(device.configured_as.empty());
    }
}

TEST_CASE("Attached devices: a throwing lister leaves the other vendors' results", "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    tree.add_port("ttyUSB0", "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
    DeviceCatalog catalog = make_catalog();
    add_schema(catalog, DeviceKey{"zeta", DeviceType::Camera}, camera_fields());
    catalog.add_hid_lister(kHid,
                           []() -> std::vector<AttachedHidDevice> { throw std::runtime_error("hid_init failed"); });
    catalog.add_camera_lister("zeta", []() -> std::vector<AttachedCamera> {
        throw AlpacaException("SDK listing failed", AlpacaError::DriverException);
    });
    catalog.add_camera_lister("epsilon", [] { return std::vector<AttachedCamera>{{0, "ASI432MM", "abc123"}}; });

    const auto list = list_attached_devices(catalog, {}, tree.roots());

    REQUIRE(list.errors.size() == 2);
    CHECK(list.errors[0].source == "delta HID lister");
    CHECK(list.errors[0].message == "hid_init failed");
    CHECK(list.errors[1].source == "zeta camera lister");
    CHECK(list.errors[1].message.find("SDK listing failed") != std::string::npos);
    REQUIRE(list.devices.size() == 2);
    CHECK(list.devices[0].kind == AttachedKind::Serial);
    CHECK(list.devices[1].kind == AttachedKind::Camera);
    CHECK(list.devices[1].serial_number == "abc123");
}

// open-astro#2896
TEST_CASE("Attached devices: a configured entry whose port field does not apply names no port", "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    const auto ch340 = tree.add_port("ttyUSB0", "1a86", "", "USB Serial");
    DeviceCatalog catalog = make_catalog();
    // A schema whose port field names a discriminator the schema does not declare.
    const DeviceKey bare{"theta", DeviceType::Focuser};
    static const std::vector<FieldRef> bare_fields{kSerialPort.ref()};
    add_schema(catalog, bare, bare_fields);

    std::vector<ConfiguredDevice> configured;
    DeviceConfig not_text;  // connectionType is not a string: it reads as empty, not "serial"
    not_text.set("connectionType", std::int64_t{5});
    not_text.set("portPath", canonical(ch340));
    configured.push_back({kFocuser, 1, not_text});
    DeviceConfig defaulted;  // no connectionType: the field's default "auto" applies
    defaulted.set("portPath", canonical(ch340));
    configured.push_back({kMount, 2, defaulted});
    DeviceConfig undeclared;  // no connectionType and no such field: empty
    undeclared.set("portPath", canonical(ch340));
    configured.push_back({bare, 3, undeclared});

    const auto list = list_attached_devices(catalog, configured, tree.roots());

    const AttachedDevice* port = find_port(list, canonical(ch340));
    REQUIRE(port != nullptr);
    CHECK(port->configured_as.empty());
}

TEST_CASE("Attached devices: a port only an entry without a port field matches is not listed", "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    tree.add_port("ttyUSB0", "0403", "FTDI", "FT232R USB UART");
    DeviceCatalog catalog = make_catalog();
    catalog.add_usb_serial_identity({kCamera, {"0403"}, {}});  // a camera entry has no PortPath field
    const auto list = list_attached_devices(catalog, {}, tree.roots());
    CHECK(list.devices.empty());
}

TEST_CASE("Attached devices: an adapter with no by-id link and no descriptor strings is named by its node",
          "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    const auto node = tree.add_port("ttyUSB4", "1a86", "", "");
    const DeviceCatalog catalog = make_catalog();
    const auto list = list_attached_devices(catalog, {}, tree.roots());
    const AttachedDevice* port = find_port(list, canonical(node));
    REQUIRE(port != nullptr);
    CHECK(port->name == "ttyUSB4");
}

TEST_CASE("Attached devices: a camera entry with a cameraName field gets the listed camera's name",
          "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    DeviceCatalog catalog;
    static const Field<std::string> kCameraName{.key = "cameraName", .default_value = ""};
    static const std::vector<FieldRef> fields{kCameraIndex.ref(), kSerialNumber.ref(), kCameraName.ref()};
    add_schema(catalog, kCamera, fields);
    catalog.add_camera_lister("epsilon", [] { return std::vector<AttachedCamera>{{2, "ASI2600MM Pro", "s1"}}; });
    const auto list = list_attached_devices(catalog, {}, tree.roots());
    REQUIRE(list.devices.size() == 1);
    REQUIRE(list.devices[0].candidates.size() == 1);
    CHECK(config_string(list.devices[0].candidates[0].config, "cameraName") == "ASI2600MM Pro");
    CHECK(config_string(list.devices[0].candidates[0].config, "serialNumber") == "s1");
}

TEST_CASE("Attached devices: a lister that throws a non-std exception is reported as an unknown error",
          "[attached_devices]") {
    test::FakeUsbSerialTree tree;
    DeviceCatalog catalog = make_catalog();
    catalog.add_hid_lister(kHid, []() -> std::vector<AttachedHidDevice> { throw 7; });
    catalog.add_camera_lister("epsilon", []() -> std::vector<AttachedCamera> { throw 7; });
    const auto list = list_attached_devices(catalog, {}, tree.roots());
    REQUIRE(list.errors.size() == 2);
    CHECK(list.errors[0].source == "delta HID lister");
    CHECK(list.errors[0].message == "unknown error");
    CHECK(list.errors[1].source == "epsilon camera lister");
    CHECK(list.errors[1].message == "unknown error");
}
