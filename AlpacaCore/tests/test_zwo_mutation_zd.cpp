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

// Mull survivors of #3274 in the smaller ZWO files: the ASIAIR Plus pwm_gpio backend, the ASIAIR default configs, the
// camera identity helpers, the dew heater binding, the ZWO schemas and the catalog's create and bind hooks. Fakes
// only: the pwm_gpio ioctls land in the stub of fake_zwo_asiair_plus_ioctl.h, the camera binds over FakeZWOSDK and the
// catalog telescope talks to FakeZwoMount on the loopback.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/zwo/zwo_asiair_plus_switch_driver.h>
#include <alpacacore/vendor/zwo/zwo_asiair_switch_driver.h>
#include <alpacacore/vendor/zwo/zwo_camera_identity.h>
#include <fcntl.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "../src/catalog/builtin_descriptors.h"
#include "../src/vendors/zwo/pwm_gpio_misc_backend.h"
#include "../src/vendors/zwo/zwo_fields.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_zwo_asiair_plus_ioctl.h"
#include "fake_zwo_mount.h"
#include "fake_zwo_sdk.h"
#include "power_port_test_dir.h"
#include "zwo_mutation_helpers.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::DeviceType;
using alpacacore::catalog::BindContext;
using alpacacore::catalog::BindResult;
using alpacacore::catalog::DeviceCatalog;
using alpacacore::catalog::DeviceConfig;
using alpacacore::catalog::DeviceKey;
using alpacacore::catalog::PeerEntry;
using alpacacore::catalog::Source;
using alpacacore::test::error_code_of;
using alpacacore::test::ioctl_stub;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::StubDeviceFile;
using alpacacore::test::zwo::Messages;
using alpacacore::vendor::zwo::PwmGpioAbi;
using alpacacore::vendor::zwo::PwmGpioMiscBackend;
using alpacacore::vendor::zwo::ZwoConfiguredIdentity;
using alpacacore::vendor::zwo::ZwoEnumeratedCamera;

// The builtin catalog with every ZWO factory (the create hooks read no hardware).
const DeviceCatalog& zwo_catalog() {
    static const DeviceCatalog catalog = [] {
        DeviceCatalog c;
        alpacacore::catalog::register_builtin_schemas(c);
        alpacacore::catalog::register_builtin_factories(c);
        return c;
    }();
    return catalog;
}

// The kernel index of the last ioctl the stub answered or refused.
std::int32_t last_ioctl_index() {
    std::lock_guard<std::mutex> lock(ioctl_stub().m);
    return ioctl_stub().calls.empty() ? -1 : ioctl_stub().calls.back().index;
}

}  // namespace

// ---- pwm_gpio backend (pwm_gpio_misc_backend.cpp / .h) ----

TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - detection clears the driver name, and fills it only from a driver link",
          "[zwo][mutation][switch][asiair-plus][unit]") {
    StubDeviceFile plain;
    const int plain_fd = ::open(plain.path, O_RDONLY | O_CLOEXEC);
    REQUIRE(plain_fd >= 0);
    std::string name = "left from before";
    CHECK(alpacacore::vendor::zwo::detect_pwm_gpio_abi(plain_fd, plain.sysfs_root(), &name) == PwmGpioAbi::Legacy);
    CHECK(name.empty());  // a plain file has no driver: the old text is cleared
    CHECK(alpacacore::vendor::zwo::detect_pwm_gpio_abi(plain_fd, plain.sysfs_root()) == PwmGpioAbi::Legacy);
    ::close(plain_fd);

    StubDeviceFile compat(alpacacore::test::compat_device());
    const int compat_fd = ::open(compat.path, O_RDONLY | O_CLOEXEC);
    REQUIRE(compat_fd >= 0);
    name = "left from before";
    CHECK(alpacacore::vendor::zwo::detect_pwm_gpio_abi(compat_fd, compat.sysfs_root(), &name) == PwmGpioAbi::Compat);
    CHECK(name == "pwm_gpio_compat");
    // No name wanted: the detection still answers, and writes no name anywhere.
    CHECK(alpacacore::vendor::zwo::detect_pwm_gpio_abi(compat_fd, compat.sysfs_root()) == PwmGpioAbi::Compat);
    ::close(compat_fd);
}

TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - open logs the driver it found, or that there was no driver link",
          "[zwo][mutation][switch][asiair-plus][unit]") {
    {
        Messages log(alpacacore::logging::LogLevel::Info);
        StubDeviceFile plain;
        PwmGpioMiscBackend backend(plain.sysfs_root());
        (void)backend.open(plain.path, {0});
        CHECK(log.any_contains("(no driver link): legacy ioctl numbering"));
    }
    {
        Messages log(alpacacore::logging::LogLevel::Info);
        StubDeviceFile compat(alpacacore::test::compat_device());
        PwmGpioMiscBackend backend(compat.sysfs_root());
        {
            std::lock_guard<std::mutex> lock(ioctl_stub().m);
            ioctl_stub().pad[5] = 0;
        }
        (void)backend.open(compat.path, {0, 1});
        CHECK(log.any_contains("(driver pwm_gpio_compat): corrected ioctl numbering"));
        CHECK(log.any_contains("port levels at open: kernel index 4 on, kernel index 5 off"));
    }
    {
        Messages log(alpacacore::logging::LogLevel::Info);
        StubDeviceFile compat(alpacacore::test::compat_device());
        PwmGpioMiscBackend backend(compat.sysfs_root());
        {
            std::lock_guard<std::mutex> lock(ioctl_stub().m);
            ioctl_stub().fail_request = alpacacore::test::kGetLevel;
        }
        (void)backend.open(compat.path, {0});
        CHECK(log.any_contains("GET_LEVEL failed"));
        CHECK_FALSE(log.any_contains("port levels at open"));
    }
}

TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - a reopen maps the lines of the new open only",
          "[zwo][mutation][switch][asiair-plus][unit]") {
    StubDeviceFile dev;
    PwmGpioMiscBackend backend(dev.sysfs_root());
    (void)backend.open(dev.path, {0});
    CHECK(backend.write(0, true));
    CHECK(last_ioctl_index() == 4);  // DC port 1
    backend.close();
    (void)backend.open(dev.path, {1});
    CHECK(backend.write(0, true));
    CHECK(last_ioctl_index() == 5);  // DC port 2, the one line of this open
    CHECK_FALSE(backend.write(1, true));
}

TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - every refused ioctl is logged with its command and kernel index",
          "[zwo][mutation][switch][asiair-plus][unit]") {
    const struct {
        alpacacore::test::StubDeviceOptions device;
        unsigned long failing;
        const char* text;
    } cases[] = {
        {{}, alpacacore::test::kLegacySetMode, "PWM_GPIO_SET_MODE(GPIO) failed on kernel index 4"},
        {{}, alpacacore::test::kLegacyEnable, "PWM_GPIO_ENABLE failed on kernel index 4"},
        {{}, alpacacore::test::kLegacySetLevel, "PWM_GPIO_SET_LEVEL failed on kernel index 4"},
        {alpacacore::test::compat_device(), alpacacore::test::kAbiSetMode,
         "PWM_GPIO_ABI_SET_MODE(GPIO) failed on kernel index 4"},
        {alpacacore::test::compat_device(), alpacacore::test::kAbiSetLevel,
         "PWM_GPIO_ABI_SET_LEVEL failed on kernel index 4"},
    };
    for (const auto& c : cases) {
        CAPTURE(c.text);
        StubDeviceFile dev(c.device);
        PwmGpioMiscBackend backend(dev.sysfs_root());
        (void)backend.open(dev.path, {0});
        Messages log(alpacacore::logging::LogLevel::Error);
        {
            std::lock_guard<std::mutex> lock(ioctl_stub().m);
            ioctl_stub().fail_request = c.failing;
        }
        CHECK_FALSE(backend.write(0, true));
        CHECK(log.any_contains(c.text));
    }
}

TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - a device opened as fd 0 is written and closed like any other",
          "[zwo][mutation][switch][asiair-plus][unit]") {
    StubDeviceFile dev;
    PwmGpioMiscBackend backend(dev.sysfs_root());
    bool wrote = false;
    bool closed = false;
    {
        alpacacore::test::zwo::StdinSlot input;
        REQUIRE(input.release());
        (void)backend.open(dev.path, {0});
        REQUIRE(::fcntl(0, F_GETFD) != -1);  // the backend holds fd 0
        wrote = backend.write(0, true);
        backend.close();
        closed = ::fcntl(0, F_GETFD) == -1;
    }
    CHECK(wrote);
    CHECK(closed);
}

TEST_CASE("ZWO ASIAIR Plus pwm_gpio backend - destroying an open backend closes its device",
          "[zwo][mutation][switch][asiair-plus][unit]") {
    StubDeviceFile dev;
    {
        PwmGpioMiscBackend backend(dev.sysfs_root());
        (void)backend.open(dev.path, {0});
        REQUIRE(dev.open_fds() == 1);
    }
    CHECK(dev.open_fds() == 0);
}

// ---- ASIAIR default configs ----

TEST_CASE("ZWO ASIAIR switches - the default PWM frequency is 1000 Hz on the Pro and 50 Hz on the Plus RK3568",
          "[zwo][mutation][switch][asiair][unit]") {
    CHECK(alpacacore::vendor::zwo::default_asiair_pro_config().pwm_frequency_hz == 1000);
    CHECK(alpacacore::vendor::zwo::default_asiair_plus_rk3568_config().pwm_frequency_hz == 50);
}

// ---- camera identity helpers (zwo_camera_identity.cpp) ----

TEST_CASE("ZWO camera identity - a camera with no serial is never taken as claimed",
          "[zwo][mutation][camera][identity][unit]") {
    const std::set<std::string> claims_an_empty_serial{""};
    const std::vector<ZwoEnumeratedCamera> found{{0, 7, "ZWO ASI120MM Mini", ""}};

    ZwoConfiguredIdentity by_name;
    by_name.camera_name = "ZWO ASI120MM Mini";
    const auto named = alpacacore::vendor::zwo::resolve_zwo_camera(by_name, found, claims_an_empty_serial);
    REQUIRE(named.camera.has_value());
    CHECK(named.camera->camera_id == 7);

    ZwoConfiguredIdentity by_id;
    by_id.camera_id = 7;
    const auto identified = alpacacore::vendor::zwo::resolve_zwo_camera(by_id, found, claims_an_empty_serial);
    REQUIRE(identified.camera.has_value());
    CHECK(identified.camera->camera_id == 7);
}

TEST_CASE("ZWO camera identity - an unbound entry with no selector says so",
          "[zwo][mutation][camera][identity][unit]") {
    const std::string text = alpacacore::vendor::zwo::describe_unbound_zwo_camera({}, "nothing listed", nullptr);
    CHECK(text.find("no cameraIndex or cameraId matched no attached camera (nothing listed).") != std::string::npos);
}

TEST_CASE("ZWO camera identity - every unreadable slot is named, under a plural heading",
          "[zwo][mutation][camera][identity][unit]") {
    CHECK(alpacacore::vendor::zwo::describe_unreadable_zwo_slots({{0, "ASI_ERROR_A"}, {2, "ASI_ERROR_B"}}) ==
          "The SDK could not read ZWO camera slots 0 (ASI_ERROR_A), 2 (ASI_ERROR_B); power-cycle the camera (and any "
          "hub it powers)");
}

TEST_CASE("ZWO camera identity - a generated UniqueID uses all 64 random bits",
          "[zwo][mutation][camera][identity][unit]") {
    // Two 32-bit draws make the 16 hex digits; a high half of zero in all 64 IDs has odds of 2^-2048.
    bool high_half_seen = false;
    for (int i = 0; i < 64 && !high_half_seen; ++i) {
        const std::string id = alpacacore::vendor::zwo::generate_zwo_unique_id();
        REQUIRE(id.size() == 24);
        high_half_seen = id.substr(8, 8) != "00000000";
    }
    CHECK(high_half_seen);
}

// ---- dew heater binding (zwo_fields.h) ----

TEST_CASE("ZWO dew heater binding - cameraId 0 binds camera id 0", "[zwo][mutation][switch][catalog][unit]") {
    DeviceConfig config;
    config.set("cameraId", std::int64_t{0});
    const auto binding = alpacacore::catalog::zwo_dew_heater_binding(config);
    REQUIRE(binding.camera_id.has_value());
    CHECK(*binding.camera_id == 0);
}

// ---- schemas (zwo_schema.cpp) ----

TEST_CASE("ZWO catalog - a saved telescope with an unknown connection type is warned about and read as serial",
          "[catalog][zwo][mutation][unit]") {
    DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    DeviceConfig config;
    config.set("connectionType", std::string("carrier-pigeon"));
    config.set("portPath", std::string("/dev/ttyUSB-no-such-zwo"));
    const auto result = catalog.normalize({"zwo", DeviceType::Telescope}, config, Source::Persisted);
    CHECK_FALSE(result.rejection.has_value());
    CHECK(result.config.get(alpacacore::catalog::kZwoConnectionType) == "serial");
    bool warned = false;
    for (const auto& warning : result.warnings) {
        warned = warned || warning.rfind("saved config has connectionType \"carrier-pigeon\"", 0) == 0;
    }
    CHECK(warned);
}

TEST_CASE("ZWO catalog - a saved camera warns about a selector out of range and a serial that is not hex",
          "[catalog][zwo][mutation][camera][unit]") {
    DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    const DeviceKey key{"zwo", DeviceType::Camera};

    DeviceConfig selector;
    selector.set("cameraIndex", std::int64_t{0});
    selector.set("cameraId", std::int64_t{-7});
    const auto dropped = catalog.normalize(key, selector, Source::Persisted);
    REQUIRE(dropped.warnings.size() == 1);
    CHECK(dropped.warnings[0].rfind("cameraId is outside -1 to ", 0) == 0);

    DeviceConfig serial;
    serial.set("cameraIndex", std::int64_t{0});
    serial.set("serialNumber", std::string("not-hex"));
    const auto cleared = catalog.normalize(key, serial, Source::Persisted);
    REQUIRE(cleared.warnings.size() == 1);
    CHECK(cleared.warnings[0] == "serialNumber is not a hexadecimal serial of at most 64 digits");
}

TEST_CASE("ZWO catalog - an API camera entry with cameraId 0 alone is bound",
          "[catalog][zwo][mutation][camera][unit]") {
    DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    DeviceConfig config;
    config.set("cameraId", std::int64_t{0});
    CHECK_FALSE(catalog.normalize({"zwo", DeviceType::Camera}, config, Source::Api).rejection.has_value());
}

// ---- create and bind hooks (zwo_catalog.cpp) ----

namespace {

DeviceConfig with_int(const char* key, std::int64_t value) {
    DeviceConfig config;
    config.set(key, value);
    return config;
}

DeviceConfig port_record(std::optional<std::string> name, bool pwm, std::optional<std::int64_t> gpio = std::nullopt) {
    DeviceConfig port;
    if (name) port.set("name", *name);
    port.set("pwm", pwm);
    if (gpio) port.set("gpio", *gpio);
    return port;
}

}  // namespace

TEST_CASE("ZWO catalog - a wheel, focuser and rotator bind an id from 0 up, and an index otherwise",
          "[catalog][zwo][mutation][unit]") {
    const DeviceCatalog& catalog = zwo_catalog();
    const struct {
        DeviceType type;
        const char* id_key;
        const char* index_key;
        const char* prefix;
    } kinds[] = {{DeviceType::FilterWheel, "filterwheelId", "filterwheelIndex", "ZWO_EFW_"},
                 {DeviceType::Focuser, "focuserId", "focuserIndex", "ZWO_EAF_"},
                 {DeviceType::Rotator, "rotatorId", "rotatorIndex", "ZWO_CAA_"}};
    for (const auto& kind : kinds) {
        CAPTURE(kind.prefix);
        const DeviceKey key{"zwo", kind.type};
        const std::string prefix = kind.prefix;
        CHECK(catalog.create(key, with_int(kind.id_key, 0), 4)->get_unique_id() == prefix + "ID_0");
        CHECK(catalog.create(key, with_int(kind.id_key, 3), 4)->get_unique_id() == prefix + "ID_3");
        CHECK(catalog.create(key, with_int(kind.index_key, 1), 4)->get_unique_id() == prefix + "4");
    }
}

TEST_CASE("ZWO catalog - a wheel takes its configured filter names", "[catalog][zwo][mutation][unit]") {
    DeviceConfig config = with_int("filterwheelIndex", 0);
    config.set("filterNames", std::vector<std::string>{"L", "R", "G"});
    auto driver = zwo_catalog().create({"zwo", DeviceType::FilterWheel}, config, 2);
    CHECK(dynamic_cast<alpacacore::FilterWheelDriver&>(*driver).get_names() == std::vector<std::string>{"L", "R", "G"});
}

TEST_CASE("ZWO catalog - a switch create refuses what normalize refuses", "[catalog][zwo][mutation][switch][unit]") {
    DeviceConfig config;
    config.set("switchType", std::string("asiair"));
    config.set("gpioChip", std::string("/dev/gpiochip-not-the-board"));
    require_alpaca_error([&] { (void)zwo_catalog().create({"zwo", DeviceType::Switch}, config, 1); },
                         AlpacaError::InvalidValue);
}

TEST_CASE("ZWO catalog - an ASIAIR switch takes its configured ports, names and PWM flags",
          "[catalog][zwo][mutation][switch][unit]") {
    const DeviceCatalog& catalog = zwo_catalog();
    const DeviceKey key{"zwo", DeviceType::Switch};
    for (const std::string type : {"asiair", "asiair-plus-rk3568"}) {
        CAPTURE(type);
        DeviceConfig config;
        config.set("switchType", type);
        config.set("ports",
                   std::vector<DeviceConfig>{port_record("Dew A", true, 12), port_record(std::nullopt, false, 13),
                                             port_record(std::nullopt, true, 26)});
        auto driver = catalog.create(key, config, 1);
        auto& sw = dynamic_cast<alpacacore::SwitchDriver&>(*driver);
        REQUIRE(sw.get_max_switch() == 3);
        CHECK(sw.get_switch_name(0) == "Dew A");
        CHECK(sw.get_switch_name(1) == "Port 2");
        CHECK(sw.get_switch_name(2) == "Port 3");
        CHECK(sw.get_max_switch_value(0) == 100.0);
        CHECK(sw.get_max_switch_value(1) == 1.0);

        // No ports, or an empty list, keeps the board's four.
        DeviceConfig defaults;
        defaults.set("switchType", type);
        CHECK(dynamic_cast<alpacacore::SwitchDriver&>(*catalog.create(key, defaults, 2)).get_max_switch() == 4);
        defaults.set("ports", std::vector<DeviceConfig>{});
        CHECK(dynamic_cast<alpacacore::SwitchDriver&>(*catalog.create(key, defaults, 3)).get_max_switch() == 4);
    }
}

TEST_CASE("ZWO catalog - an ASIAIR switch takes its configured PWM frequency",
          "[catalog][zwo][mutation][switch][unit]") {
    // The soft-PWM ports refuse a frequency above 100 kHz when the driver is built: only a frequency that reached
    // them is refused (create bypasses normalize here).
    for (const std::string type : {"asiair", "asiair-plus-rk3568"}) {
        CAPTURE(type);
        DeviceConfig config;
        config.set("switchType", type);
        config.set("pwmFrequencyHz", std::int64_t{200000});
        CHECK(error_code_of([&] { (void)zwo_catalog().create({"zwo", DeviceType::Switch}, config, 1); }) ==
              AlpacaError::InvalidValue);
    }
}

TEST_CASE("ZWO catalog - an ASIAIR Plus RK3568 switch takes its configured power-on state",
          "[catalog][zwo][mutation][switch][unit][power-on]") {
    // The catalog pins the Plus to /dev/pwm-gpio-misc: on a host without one, an Off start fails to open it and says
    // so; a start that plans nothing opens nothing. Never run where the real device exists.
    if (std::filesystem::exists("/dev/pwm-gpio-misc")) {
        WARN("skipped: this host has /dev/pwm-gpio-misc");
        return;
    }
    alpacacore::test::TempPowerPortDir dir;
    DeviceConfig config;
    config.set("switchType", std::string("asiair-plus-rk3568"));
    config.set("powerOnState", std::string("off"));
    auto driver = zwo_catalog().create({"zwo", DeviceType::Switch}, config, 1);
    Messages log(alpacacore::logging::LogLevel::Warn);
    driver->apply_power_on_state(true);
    CHECK(log.any_contains("Could not apply the power-on state"));
}

namespace {

struct CameraRig {
    alpacacore::test::FakeZWOSDK sdk;
    DeviceCatalog catalog;
    CameraRig() {
        alpacacore::catalog::register_builtin_schemas(catalog);
        alpacacore::catalog::register_zwo_camera_factory(catalog, sdk);
    }
    BindResult bind(const DeviceConfig& config, int number, Source source, std::vector<PeerEntry> peers = {},
                    std::function<void(const DeviceConfig&)> store = {}) {
        return catalog.bind({"zwo", DeviceType::Camera}, config, number,
                            BindContext{source, std::move(peers), std::move(store)});
    }
};

PeerEntry serial_peer(int number, const std::string& serial) {
    DeviceConfig config = with_int("cameraIndex", number);
    config.set("serialNumber", serial);
    return {number, std::move(config)};
}

}  // namespace

TEST_CASE("ZWO catalog - a camera entry binds cameraId 0", "[catalog][zwo][mutation][camera][unit]") {
    CameraRig rig;
    rig.sdk.set_units({{0, "1111222233334444"}});
    const BindResult result = rig.bind(with_int("cameraId", 0), 2, Source::Api);  // no store to learn into
    REQUIRE(result.driver != nullptr);
    Messages log(alpacacore::logging::LogLevel::Warn);
    result.driver->set_connected(true);
    CHECK(rig.sdk.holders(0) == 1);
    CHECK_FALSE(log.any_contains("Could not store the learned camera identity"));
    result.driver->set_connected(false);
}

TEST_CASE("ZWO catalog - another entry's different serial is no duplicate", "[catalog][zwo][mutation][camera][unit]") {
    CameraRig rig;
    DeviceConfig config = with_int("cameraIndex", 0);
    config.set("serialNumber", std::string("5555666677778888"));
    const BindResult result = rig.bind(config, 2, Source::Api, {serial_peer(1, "1111222233334444")});
    CHECK_FALSE(result.rejection.has_value());
    CHECK(result.driver != nullptr);
}

TEST_CASE("ZWO catalog - a stored duplicate serial is dropped from the binding as well",
          "[catalog][zwo][mutation][camera][unit]") {
    CameraRig rig;
    rig.sdk.set_units({{3, "1111222233334444"}, {5, "5555666677778888"}});
    DeviceConfig config = with_int("cameraIndex", 0);
    config.set("serialNumber", std::string("5555666677778888"));
    const BindResult result = rig.bind(config, 2, Source::Persisted, {serial_peer(1, "5555666677778888")});
    REQUIRE(result.driver != nullptr);
    result.driver->set_connected(true);  // by index 0, not by the serial the other entry holds
    CHECK(rig.sdk.holders(3) == 1);
    CHECK(rig.sdk.holders(5) == 0);
    result.driver->set_connected(false);
}

TEST_CASE("ZWO catalog - a camera with no model name stores its serial only",
          "[catalog][zwo][mutation][camera][unit]") {
    CameraRig rig;
    rig.sdk.camera.name = "";
    std::optional<DeviceConfig> stored;
    const BindResult result =
        rig.bind(with_int("cameraIndex", 0), 3, Source::Api, {}, [&](const DeviceConfig& config) { stored = config; });
    REQUIRE(result.driver != nullptr);
    result.driver->set_connected(true);
    REQUIRE(stored.has_value());
    CHECK(stored->find_value("serialNumber") != nullptr);
    CHECK(stored->find_value("cameraName") == nullptr);
    result.driver->set_connected(false);
}

TEST_CASE("ZWO catalog - a network telescope takes its endpoint, optics and site elevation",
          "[catalog][zwo][mutation][telescope][unit]") {
    alpacacore::test::FakeZwoMount mount(alpacacore::util::default_task_clock());
    REQUIRE(mount.ok());
    DeviceConfig config;
    config.set("connectionType", std::string("network"));
    config.set("host", std::string("127.0.0.1"));
    config.set("tcpPort", std::int64_t{mount.port()});
    config.set("apertureDiameter", 0.2);
    config.set("focalLength", 1.25);
    config.set("siteElevation", 120.0);
    auto driver = zwo_catalog().create({"zwo", DeviceType::Telescope}, config, 3);
    auto& scope = dynamic_cast<alpacacore::TelescopeDriver&>(*driver);
    scope.set_connected(true);
    REQUIRE(scope.get_connected());
    CHECK(scope.get_aperture_diameter() == 0.2);
    CHECK(scope.get_focal_length() == 1.25);
    CHECK(scope.get_site_elevation() == 120.0);
    scope.set_connected(false);
}

TEST_CASE("ZWO catalog - a serial telescope opens its configured port", "[catalog][zwo][mutation][telescope][unit]") {
    DeviceConfig config;
    config.set("connectionType", std::string("serial"));
    config.set("portPath", std::string("/dev/ttyUSB-no-such-zwo-3274"));
    auto driver = zwo_catalog().create({"zwo", DeviceType::Telescope}, config, 3);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) != 0);
    CHECK(message.find("/dev/ttyUSB-no-such-zwo-3274") != std::string::npos);
}

TEST_CASE("ZWO catalog - a network telescope waits as long as its configured response timeout",
          "[catalog][zwo][mutation][telescope][unit]") {
    // Transport latency in real time: the first :GVP# reply comes late, well inside the configured timeout and well
    // outside it.
    for (const bool inside : {true, false}) {
        CAPTURE(inside);
        alpacacore::test::FakeZwoMount mount(alpacacore::util::default_task_clock());
        REQUIRE(mount.ok());
        mount.delay_next(":GVP", std::chrono::milliseconds(inside ? 400 : 1500));
        DeviceConfig config;
        config.set("connectionType", std::string("network"));
        config.set("host", std::string("127.0.0.1"));
        config.set("tcpPort", std::int64_t{mount.port()});
        config.set("responseTimeoutMs", std::int64_t{inside ? 3000 : 200});
        auto driver = zwo_catalog().create({"zwo", DeviceType::Telescope}, config, 3);
        const int code = error_code_of([&] { driver->set_connected(true); });
        if (inside) {
            CHECK(code == 0);
            CHECK(driver->get_connected());
        } else {
            CHECK(code != 0);
            CHECK_FALSE(driver->get_connected());
        }
        if (driver->get_connected()) driver->set_connected(false);
    }
}
