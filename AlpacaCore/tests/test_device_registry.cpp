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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/device_capabilities.h>
#include <alpacacore/device_registry.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/util/logging.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "catch2_compat.h"

namespace {

class FakeDriver final : public alpacacore::AlpacaDriver {
public:
    FakeDriver(alpacacore::DeviceType type,
               int number,
               std::string name,
               std::string unique_id)
        : type_(type)
        , number_(number)
        , name_(std::move(name))
        , unique_id_(std::move(unique_id)) {}

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return name_; }
    alpacacore::DeviceType get_device_type() const override { return type_; }
    std::string fallback_unique_id() const override { return unique_id_; }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }

    bool get_connected() const override { return connected_; }
    void set_connected(bool connected) override { connected_ = connected; }

    std::vector<std::string> get_supported_actions() const override {
        return {"ping"};
    }

    std::string action(std::string_view action_name,
                       std::string_view action_parameters) override {
        (void)action_parameters;
        return std::string(action_name);
    }

    bool can_action(std::string_view action_name) const override {
        return action_name == "ping";
    }

    std::string command_blind(std::string_view command, bool raw) override {
        (void)command;
        (void)raw;
        return "ok";
    }

    bool command_bool(std::string_view command, bool raw) override {
        (void)command;
        (void)raw;
        return true;
    }

    std::string command_string(std::string_view command, bool raw) override {
        (void)command;
        (void)raw;
        return "ok";
    }

private:
    alpacacore::DeviceType type_;
    int number_{};
    std::string name_;
    std::string unique_id_;
    bool connected_{false};
};

// FakeDriver that reports firmware and/or SDK version, to pin the two web-UI-only
// hooks surfaced in the management configureddevices response.
class FirmwareDriver final : public alpacacore::AlpacaDriver {
public:
    explicit FirmwareDriver(std::optional<std::string> firmware, std::optional<std::string> sdk_version = std::nullopt)
        : firmware_(std::move(firmware)), sdk_version_(std::move(sdk_version)) {}

    int get_device_number() const override { return 0; }
    std::string get_name() const override { return "FirmwareDriver"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::Camera; }
    std::string fallback_unique_id() const override { return "firmware-0"; }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    bool get_connected() const override { return true; }
    void set_connected(bool) override {}
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

    std::optional<std::string> get_device_firmware() const override { return firmware_; }
    std::optional<std::string> get_device_sdk_version() const override { return sdk_version_; }

private:
    std::optional<std::string> firmware_;
    std::optional<std::string> sdk_version_;
};

// Overrides ONLY get_device_firmware(): the AlpacaDriver default for
// get_device_sdk_version() is what the test below pins.
class FirmwareOnlyDriver final : public alpacacore::AlpacaDriver {
public:
    int get_device_number() const override { return 0; }
    std::string get_name() const override { return "FirmwareDriver"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::Camera; }
    std::string fallback_unique_id() const override { return "firmware-0"; }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    bool get_connected() const override { return true; }
    void set_connected(bool) override {}
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

    std::optional<std::string> get_device_firmware() const override { return "2025-05-04"; }
};

struct RegistryGuard {
    RegistryGuard() { alpacacore::management::DeviceRegistry::instance().clear(); }
    ~RegistryGuard() { alpacacore::management::DeviceRegistry::instance().clear(); }
};

} // namespace

TEST_CASE("AlpacaDriver firmware/SDK hooks default to empty", "[driver][firmware]") {
    FakeDriver driver(alpacacore::DeviceType::Camera, 0, "Cam0", "cam-0");
    // Drivers that do not override the hooks report nothing, so the web UI shows
    // no firmware/SDK rows and DriverInfo stays clean.
    REQUIRE(driver.get_device_firmware() == std::nullopt);
    REQUIRE(driver.get_device_sdk_version() == std::nullopt);
}

TEST_CASE("AlpacaDriver firmware and SDK version are independent hooks", "[driver][firmware]") {
    // Real device firmware (e.g. WandererCover, a mount handset, SVBONY camera).
    // The base-class default for the SDK hook must stay empty: a default that
    // forwarded to get_device_firmware() would show firmware as the SDK version.
    FirmwareOnlyDriver firmware_only;
    REQUIRE(firmware_only.get_device_firmware() == std::optional<std::string>("2025-05-04"));
    REQUIRE(firmware_only.get_device_sdk_version() == std::nullopt);

    // Vendor SDK version only (e.g. ZWO ASI camera, no firmware call in its SDK).
    FirmwareDriver sdk_only(std::nullopt, std::string("1.7.7.0"));
    REQUIRE(sdk_only.get_device_firmware() == std::nullopt);
    REQUIRE(sdk_only.get_device_sdk_version() == std::optional<std::string>("1.7.7.0"));

    FirmwareDriver unknown(std::nullopt);
    REQUIRE(unknown.get_device_firmware() == std::nullopt);
    REQUIRE(unknown.get_device_sdk_version() == std::nullopt);
}

TEST_CASE("DeviceRegistry register, lookup, and unregister", "[registry]") {
    RegistryGuard guard;
    auto& registry = alpacacore::management::DeviceRegistry::instance();

    auto cam0 = std::make_shared<FakeDriver>(alpacacore::DeviceType::Camera, 0, "Cam0", "cam-0");
    auto cam1 = std::make_shared<FakeDriver>(alpacacore::DeviceType::Camera, 1, "Cam1", "cam-1");

    REQUIRE(registry.register_device(cam0));
    REQUIRE(registry.register_device(cam1));
    REQUIRE(registry.device_count() == 2);

    REQUIRE(registry.get_device(alpacacore::DeviceType::Camera, 0) == cam0);
    REQUIRE(registry.get_device(alpacacore::DeviceType::Camera, 2) == nullptr);

    auto cameras = registry.get_devices_by_type(alpacacore::DeviceType::Camera);
    REQUIRE(cameras.size() == 2);

    auto duplicate = std::make_shared<FakeDriver>(alpacacore::DeviceType::Camera, 0, "Dup", "dup");
    REQUIRE_FALSE(registry.register_device(duplicate));

    REQUIRE(registry.unregister_device(alpacacore::DeviceType::Camera, 0));
    REQUIRE_FALSE(registry.unregister_device(alpacacore::DeviceType::Camera, 0));
    REQUIRE(registry.device_count() == 1);
}

TEST_CASE("DeviceRegistry destroys a removed device after releasing its lock", "[registry]") {
    RegistryGuard guard;
    auto& registry = alpacacore::management::DeviceRegistry::instance();
    // A device whose destruction waits for another thread's registry lookup, as a driver that joins its poll thread
    // does (a conditions safety monitor, #3658). Under the registry lock the lookup cannot run: it is given 5 s, and
    // a lookup that did not finish is left to finish once the lock is free, so a regression fails instead of hanging.
    std::atomic<int> lookups{0};
    const auto make = [&lookups](int number) {
        return std::shared_ptr<FakeDriver>(
            new FakeDriver(alpacacore::DeviceType::Camera, number, "Cam", "cam-" + std::to_string(number)),
            [&lookups](FakeDriver* d) {
                auto done = std::make_shared<std::promise<void>>();
                auto finished = done->get_future();
                std::thread([done] {
                    static_cast<void>(alpacacore::management::DeviceRegistry::instance().get_device(
                        alpacacore::DeviceType::Camera, 9));
                    done->set_value();
                }).detach();
                if (finished.wait_for(std::chrono::seconds(5)) == std::future_status::ready) lookups.fetch_add(1);
                delete d;
            });
    };
    REQUIRE(registry.register_device(make(0)));
    REQUIRE(registry.register_device(make(1)));

    REQUIRE(registry.unregister_device(alpacacore::DeviceType::Camera, 0));
    CHECK(lookups.load() == 1);
    registry.clear();
    CHECK(lookups.load() == 2);
}

TEST_CASE("DeviceRegistry reports device capabilities", "[registry]") {
    RegistryGuard guard;
    auto& registry = alpacacore::management::DeviceRegistry::instance();

    auto scope0 = std::make_shared<FakeDriver>(alpacacore::DeviceType::Telescope, 0, "Scope0", "scope-0");
    auto scope1 = std::make_shared<FakeDriver>(alpacacore::DeviceType::Telescope, 1, "Scope1", "scope-1");

    REQUIRE(registry.register_device(scope0));
    REQUIRE(registry.register_device(scope1));

    auto caps = registry.get_all_device_capabilities();
    REQUIRE(caps.size() == 2);

    auto find_by_unique_id = [&](const std::string& unique_id) {
        return std::find_if(caps.begin(), caps.end(),
                            [&](const alpacacore::DeviceCapabilities& cap) {
                                return cap.unique_id == unique_id;
                            });
    };

    auto cap0 = find_by_unique_id("scope-0");
    REQUIRE(cap0 != caps.end());
    REQUIRE(cap0->name == "Scope0");
    REQUIRE(cap0->driver_info == "fake driver");
    REQUIRE(cap0->driver_version == "0.0.1");
    REQUIRE(cap0->interface_version == 1);
}

namespace {

// Minimal focuser used to pin the DeviceState omit-on-throw contract: a getter
// that throws -- AlpacaException or any unwrapped vendor exception -- means the
// property is omitted, never that get_device_state() itself throws.
class ThrowingFocuser final : public alpacacore::FocuserDriver {
public:
    int get_device_number() const override { return 0; }
    std::string get_name() const override { return "ThrowingFocuser"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::Focuser; }
    std::string fallback_unique_id() const override { return "throwing-focuser"; }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 4; }
    bool get_connected() const override { return true; }
    void set_connected(bool) override {}
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

    bool get_absolute() const override { return true; }
    bool get_is_moving() const override { return false; }
    int get_max_step() const override { return 1000; }
    int get_max_increment() const override { return 1000; }
    int get_position() const override { throw std::runtime_error("unwrapped vendor SDK error"); }
    double get_step_size() const override { return 1.0; }
    bool get_temp_comp_available() const override { return false; }
    bool get_temp_comp() const override { return false; }
    void set_temp_comp(bool) override {}
    double get_temperature() const override {
        throw alpacacore::AlpacaException("not implemented", alpacacore::AlpacaError::NotImplemented);
    }
    void halt() override {}
    void move(int) override {}
};

}  // namespace

TEST_CASE("DeviceState omits properties whose getters throw", "[driver]") {
    ThrowingFocuser focuser;

    std::vector<alpacacore::DeviceState> state;
    REQUIRE_NOTHROW(state = focuser.get_device_state());

    auto has = [&state](const std::string& name) {
        return std::any_of(state.begin(), state.end(),
                           [&](const alpacacore::DeviceState& entry) { return entry.name == name; });
    };

    // Healthy getter and the mandatory TimeStamp are reported.
    CHECK(has("IsMoving"));
    CHECK(has("TimeStamp"));
    // Position throws an unwrapped std::runtime_error, Temperature a proper
    // AlpacaException -- both are omitted rather than propagated.
    CHECK_FALSE(has("Position"));
    CHECK_FALSE(has("Temperature"));
}

// open-astro#2896
namespace {

// Runs @p fn with no log sink installed, so log() writes through the default stderr sink, and returns what it wrote.
template <typename Fn>
std::string default_sink_output(Fn&& fn) {
    const auto previous_sink = alpacacore::logging::get_log_sink();
    const auto previous_level = alpacacore::logging::get_log_level();
    alpacacore::logging::set_log_sink(nullptr);
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
    std::ostringstream captured;
    std::streambuf* const saved = std::cerr.rdbuf(captured.rdbuf());
    fn();
    std::cerr.rdbuf(saved);
    alpacacore::logging::set_log_level(previous_level);
    alpacacore::logging::set_log_sink(previous_sink);
    return captured.str();
}

}  // namespace

TEST_CASE("DeviceRegistry - a null device is refused with an error line", "[registry]") {
    RegistryGuard guard;
    bool registered = true;
    const std::string out = default_sink_output(
        [&] { registered = alpacacore::management::DeviceRegistry::instance().register_device(nullptr); });
    CHECK_FALSE(registered);
    CHECK(out.find("[ERROR] [DeviceRegistry] Attempted to register null device") != std::string::npos);
    CHECK(alpacacore::management::DeviceRegistry::instance().device_count() == 0);
}

TEST_CASE("Logging - the default sink names the critical level and an unknown one", "[registry]") {
    const std::string out = default_sink_output([] {
        alpacacore::logging::log(alpacacore::logging::LogLevel::Critical, "Test", "critical line");
        alpacacore::logging::log(static_cast<alpacacore::logging::LogLevel>(42), "Test", "odd line");
    });
    CHECK(out.find("[CRIT ] [Test] critical line") != std::string::npos);
    CHECK(out.find("[UNKNW] [Test] odd line") != std::string::npos);
}

TEST_CASE("Device capabilities - the free function reads the device registry", "[registry]") {
    RegistryGuard guard;
    auto scope = std::make_shared<FakeDriver>(alpacacore::DeviceType::Telescope, 3, "Scope3", "scope-3");
    REQUIRE(alpacacore::management::DeviceRegistry::instance().register_device(scope));
    const auto caps = alpacacore::get_all_device_capabilities();
    REQUIRE(caps.size() == 1);
    CHECK(caps[0].unique_id == "scope-3");
}

TEST_CASE("AlpacaDriver - the base DeviceState is empty", "[driver]") {
    const FakeDriver driver(alpacacore::DeviceType::Camera, 0, "Cam0", "cam-0");
    CHECK(driver.get_device_state().empty());
}
