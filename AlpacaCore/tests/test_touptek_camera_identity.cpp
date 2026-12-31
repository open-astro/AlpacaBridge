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

// Issue #4124: a ToupTek camera and its thermal switch are bound to one physical camera by serial number, so a changed
// listing order never swaps two cameras. Over FakeToupTekSDK, most cases through the catalog factories the router uses.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>
#include <alpacacore/vendor/touptek/touptek_thermal_switch_driver.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "../src/catalog/builtin_descriptors.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_touptek_sdk.h"

using namespace alpacacore;
using namespace alpacacore::catalog;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeToupTekSDK;
using alpacacore::vendor::touptek::ToupCameraBinding;

namespace {

const DeviceKey kCamera{"touptek", DeviceType::Camera};
const DeviceKey kSwitch{"touptek", DeviceType::Switch};

// The rig of #4119: a guide camera without a heater and a cooled main camera.
struct Rig {
    FakeToupTekSDK fake;
    DeviceCatalog catalog;
    std::vector<DeviceConfig> stored;  // what each connect learned, in order

    Rig() {
        auto guide = FakeToupTekSDK::default_camera("id-guide", "G3M662C");
        guide.supports_cooler = guide.supports_heat = guide.supports_fan = false;
        fake.cameras = {guide, FakeToupTekSDK::default_camera("id-main", "ATR2600M")};
        fake.serials = {{"id-guide", "TPGUIDE1"}, {"id-main", "TPMAIN22"}};
        register_builtin_schemas(catalog);
        register_touptek_camera_factories(catalog, fake);
    }
    void swap_order() { std::swap(fake.cameras[0], fake.cameras[1]); }

    std::unique_ptr<AlpacaDriver> bind(const DeviceKey& key, const DeviceConfig& config, int number = 0) {
        BindContext context{Source::Persisted, {}};
        context.learned_at_connect = [this](const DeviceConfig& learned) { stored.push_back(learned); };
        return catalog.bind(key, config, number, context).driver;
    }
};

DeviceKey camera_brand([[maybe_unused]] Rig& rig) {
    DeviceKey key = kCamera;
#ifdef ALPACACORE_ENABLE_ALTAIR
    register_altair_camera_factory(rig.catalog, rig.fake);
    key.vendor = GENERATE(as<std::string>{}, "touptek", "altair");
#endif
    return key;
}

DeviceConfig camera_config(std::int64_t index, const std::string& serial = {}, const std::string& name = {}) {
    DeviceConfig config;
    config.set("cameraIndex", index);
    if (!serial.empty()) config.set("serialNumber", serial);
    if (!name.empty()) config.set("cameraName", name);
    return config;
}

DeviceConfig thermal_config(std::int64_t index, const std::string& serial = {}) {
    DeviceConfig config = camera_config(index, serial);
    config.set("switchType", std::string("thermal"));
    return config;
}

std::string text(const DeviceConfig& config, const char* key) {
    const ConfigValue* value = config.find_value(key);
    return value == nullptr ? "(absent)" : std::get<std::string>(*value);
}

}  // namespace

TEST_CASE("ToupTek camera - a stored serial number opens its camera in either listing order",
          "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    auto main = rig.bind(kCamera, camera_config(1, "TPMAIN22"), 0);
    auto guide = rig.bind(kCamera, camera_config(0, "TPGUIDE1"), 1);
    for (int round = 0; round < 2; ++round) {
        CAPTURE(round);
        main->set_connected(true);
        CHECK(main->get_name() == "ToupTek ATR2600M");
        CHECK(rig.fake.ref_count("id-main") == 1);
        CHECK(rig.fake.ref_count("id-guide") == 0);  // opened to read its serial at most, and closed again
        guide->set_connected(true);
        CHECK(guide->get_name() == "ToupTek G3M662C");
        CHECK(rig.fake.ref_count("id-main") == 1);
        CHECK(rig.fake.ref_count("id-guide") == 1);
        main->set_connected(false);
        guide->set_connected(false);
        rig.swap_order();
    }
    CHECK(rig.fake.physical_opens == rig.fake.physical_closes);
    CHECK(rig.fake.underflow_closes == 0);
}

TEST_CASE("ToupTek camera - an index-only entry stores the serial number and model at the first connect",
          "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    auto main = rig.bind(kCamera, camera_config(1));
    main->set_connected(true);
    REQUIRE(rig.stored.size() == 1);
    CHECK(text(rig.stored[0], "serialNumber") == "TPMAIN22");
    CHECK(text(rig.stored[0], "cameraName") == "ATR2600M");
    main->set_connected(false);

    rig.swap_order();  // the same driver keeps to its camera, and has nothing new to store
    main->set_connected(true);
    CHECK(rig.fake.ref_count("id-main") == 1);
    CHECK(rig.fake.ref_count("id-guide") == 0);
    CHECK(rig.stored.size() == 1);
}

TEST_CASE("ToupTek camera - a missing serial number refuses the connect, names the camera and opens no other",
          "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    rig.fake.cameras.pop_back();  // only the guide camera is attached
    auto main = rig.bind(kCamera, camera_config(0, "TPMAIN22", "ATR2600M"));
    std::string message;
    CHECK(error_code_of([&] { main->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(message ==
          "ToupTek camera ATR2600M with serial number TPMAIN22 is not attached. Attached: G3M662C (index 0). To use "
          "another camera, clear the serial number in this device's settings.");
    CHECK_FALSE(main->get_connected());
    CHECK(rig.fake.ref_count("id-guide") == 0);
    CHECK(rig.fake.call_count("put_trigger_mode") == 0);  // the other camera was not written to

    rig.fake.cameras.clear();
    CHECK(error_code_of([&] { main->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(
        message ==
        "ToupTek camera ATR2600M with serial number TPMAIN22 is not attached. To use another camera, clear the serial "
        "number in this device's settings.");
}

TEST_CASE("ToupTek camera - a camera that cannot be opened does not hide the one with the serial number",
          "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    rig.fake.refused_opens = {"id-guide"};
    auto main = rig.bind(kCamera, camera_config(0, "TPMAIN22"));
    main->set_connected(true);
    CHECK(rig.fake.ref_count("id-main") == 1);
    main->set_connected(false);

    rig.fake.cameras.pop_back();
    std::string message;
    CHECK(error_code_of([&] { main->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(message.find("Could not read: G3M662C (index 0): fake: open of 'id-guide' refused.") != std::string::npos);
}

// An open starts the cooler of a cooled camera, so the search opens as few as it can.
TEST_CASE("ToupTek camera - the serial search tries the stored index, then the stored model",
          "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    rig.fake.cameras.push_back(FakeToupTekSDK::default_camera("id-other", "ATR585M"));
    rig.fake.serials["id-other"] = "TPOTHER3";
    SECTION("the index still fits: one open") {
        auto main = rig.bind(kCamera, camera_config(1, "TPMAIN22"));
        main->set_connected(true);
        CHECK(rig.fake.physical_opens == 1);
    }
    SECTION("the order changed: the index, then the model, and the third stays closed") {
        std::swap(rig.fake.cameras[1], rig.fake.cameras[2]);  // guide, other, main
        auto main = rig.bind(kCamera, camera_config(1, "TPMAIN22", "ATR2600M"));
        main->set_connected(true);
        CHECK(rig.fake.physical_opens == 2);
        CHECK(rig.fake.ref_count("id-main") == 1);
    }
}

// After an order change, an entry that never learned its camera points at one another entry is bound to. The open is
// shared, so a write would reach a camera that may be exposing.
TEST_CASE("ToupTek camera - an index entry never takes the camera another entry is bound to",
          "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    auto main = rig.bind(kCamera, camera_config(1, "TPMAIN22"), 0);
    main->set_connected(true);
    rig.swap_order();
    auto guide = rig.bind(kCamera, camera_config(0), 1);
    const int writes = rig.fake.call_count("put_auto_exposure");
    std::string message;
    CHECK(error_code_of([&] { guide->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(message.find("serial number TPMAIN22 is already used by another camera device") != std::string::npos);
    CHECK(rig.fake.call_count("put_auto_exposure") == writes);
    CHECK(rig.fake.ref_count("id-main") == 1);
    CHECK(main->get_connected());

    // Two entries with one stored serial: the second is refused before it opens anything.
    auto twin = rig.bind(kCamera, camera_config(0, "TPMAIN22"), 2);
    const int opens = rig.fake.call_count("open_camera_by_id");
    CHECK(error_code_of([&] { twin->set_connected(true); }) == AlpacaError::NotConnected);
    CHECK(rig.fake.call_count("open_camera_by_id") == opens);

    main.reset();  // the entry is removed: its camera is free
    guide->set_connected(true);
    CHECK(guide->get_name() == "ToupTek ATR2600M");
}

TEST_CASE("ToupTek camera - a connect that fails learns nothing and frees the camera",
          "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    auto first = rig.bind(kCamera, camera_config(1), 0);
    rig.fake.throw_from.insert("start_pull_mode");
    CHECK(error_code_of([&] { first->set_connected(true); }) == AlpacaError::DriverException);
    rig.fake.throw_from.clear();
    CHECK(rig.stored.empty());
    CHECK(rig.fake.ref_count("id-main") == 0);

    auto second = rig.bind(kCamera, camera_config(1), 1);
    second->set_connected(true);
    CHECK(second->get_connected());
}

TEST_CASE("ToupTek camera - a camera with no usable serial number stays bound by index",
          "[touptek][camera][unit][fakesdk]") {
    const std::string serial = GENERATE(as<std::string>{}, "", "0000000000");
    CAPTURE(serial);
    Rig rig;
    rig.fake.serials = {{"id-guide", serial}, {"id-main", serial}};
    auto guide = rig.bind(kCamera, camera_config(0), 0);
    auto main = rig.bind(kCamera, camera_config(1), 1);
    guide->set_connected(true);
    main->set_connected(true);
    CHECK(rig.fake.ref_count("id-guide") == 1);
    CHECK(rig.fake.ref_count("id-main") == 1);
    CHECK(rig.stored.empty());
}

TEST_CASE("ToupTek camera - a serial number that could not be saved is saved by the next connect",
          "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    int calls = 0;
    ToupCameraBinding binding;
    binding.camera_index = 1;
    binding.on_identity_learned = [&](const std::string& serial, const std::string&) {
        CHECK(serial == "TPMAIN22");
        if (++calls == 1) throw std::runtime_error("disk full");
    };
    auto main = vendor::touptek::create_touptek_camera(0, binding, rig.fake);
    main->set_connected(true);
    CHECK(main->get_connected());  // a failed save never fails the connect
    main->set_connected(false);
    main->set_connected(true);
    main->set_connected(false);
    main->set_connected(true);
    CHECK(calls == 2);
}

TEST_CASE("ToupTek camera - the stored model names the device before a connect", "[touptek][camera][unit][fakesdk]") {
    Rig rig;
    rig.swap_order();  // index 1 is the guide camera now
    CHECK(rig.bind(kCamera, camera_config(1, "TPMAIN22", "ATR2600M"))->get_name() == "ToupTek ATR2600M");
    rig.fake.cameras.clear();
    CHECK(rig.bind(kCamera, camera_config(1, "TPMAIN22", "ATR2600M"))->get_name() == "ToupTek ATR2600M");
}

TEST_CASE("ToupTek thermal switch - a stored serial number opens its camera in either listing order",
          "[touptek][switch][unit][fakesdk]") {
    Rig rig;
    auto heater = rig.bind(kSwitch, thermal_config(1));
    heater->set_connected(true);
    REQUIRE(rig.stored.size() == 1);
    CHECK(text(rig.stored[0], "serialNumber") == "TPMAIN22");
    heater->set_connected(false);

    rig.swap_order();  // the same driver, then one built from the stored entry
    heater->set_connected(true);
    CHECK(rig.fake.ref_count("id-main") == 1);
    CHECK(rig.stored.size() == 1);
    heater->set_connected(false);
    auto restarted = rig.bind(kSwitch, thermal_config(1, "TPMAIN22"));
    restarted->set_connected(true);
    CHECK(restarted->get_name() == "ToupTek ATR2600M Thermal Switch");
    CHECK(rig.fake.ref_count("id-guide") == 0);
    restarted->set_connected(false);

    rig.fake.cameras.pop_back();  // the main camera is at index 0 after the swap
    rig.fake.cameras[0] = FakeToupTekSDK::default_camera("id-guide", "G3M662C");
    std::string message;
    CHECK(error_code_of([&] { restarted->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(message.find("ToupTek camera with serial number TPMAIN22 is not attached.") == 0);
    CHECK(rig.fake.physical_opens == rig.fake.physical_closes);
}

// Auto is "the one attached camera with a heater", whichever it is; a camera with no usable serial cannot be named.
TEST_CASE("ToupTek thermal switch - Auto or a camera with no serial number stores nothing",
          "[touptek][switch][unit][fakesdk]") {
    Rig rig;
    std::int64_t index = -1;
    SECTION("Auto") {}
    SECTION("no serial number") {
        index = 1;
        rig.fake.serials["id-main"] = "";
    }
    SECTION("a serial number that names no camera") {
        index = 1;
        rig.fake.serials["id-main"] = "0000";
    }
    auto heater = rig.bind(kSwitch, thermal_config(index));
    heater->set_connected(true);
    CHECK(rig.stored.empty());
}

TEST_CASE("ToupTek thermal switch - an entry for camera index 0 stores its serial number",
          "[touptek][switch][unit][fakesdk]") {
    Rig rig;
    rig.swap_order();  // the camera with a heater is the first one
    auto heater = rig.bind(kSwitch, thermal_config(0));
    heater->set_connected(true);
    REQUIRE(rig.stored.size() == 1);
    CHECK(text(rig.stored.front(), "serialNumber") == "TPMAIN22");
}

TEST_CASE("ToupTek thermal switch - a serial number that could not be saved is saved by the next connect",
          "[touptek][switch][unit][fakesdk]") {
    Rig rig;
    int calls = 0;
    vendor::touptek::ToupThermalBinding binding;
    binding.camera_index = 1;
    binding.on_serial_learned = [&](const std::string&) {
        if (++calls == 1) throw std::runtime_error("disk full");
    };
    auto heater = vendor::touptek::create_touptek_thermal_switch(0, binding, rig.fake);
    heater->set_connected(true);
    CHECK(heater->get_connected());
    heater->set_connected(false);
    heater->set_connected(true);
    heater->set_connected(false);
    heater->set_connected(true);
    CHECK(calls == 2);
}

TEST_CASE("ToupTek and Altair refuse another camera's serial on save and clear a stored duplicate",
          "[catalog][camera][touptek][altair][unit][fakesdk][4333]") {
    Rig rig;
    const auto key = camera_brand(rig);
    CAPTURE(key.vendor);
    const auto main = camera_config(0, "TPMAIN22", "ATR2600M");
    const auto duplicate = camera_config(1, "TPMAIN22", "ATR2600M");
    const std::vector<PeerEntry> peers{{3, main}, {4, duplicate}};
    const BindContext api{Source::Api, peers};
    const auto refused = rig.catalog.bind(key, duplicate, 4, api);
    CHECK_FALSE(refused.driver);
    REQUIRE(refused.rejection);
    CHECK(refused.rejection->find("serialNumber") != std::string::npos);
    CHECK(rig.catalog.bind(key, main, 3, api).rejection.has_value());  // the other owner follows this entry

    const std::vector<PeerEntry> edits{{3, main}, {4, camera_config(1)}};
    const BindContext edit{Source::Api, edits};
    auto own = rig.catalog.bind(key, main, 3, edit);
    REQUIRE(own.driver);
    CHECK_FALSE(own.rejection);
    own.driver.reset();
    CHECK(rig.catalog.bind(key, camera_config(1), 4, edit).driver != nullptr);

    // An earlier malformed entry remains in the peer snapshot but never registered a driver.
    {
        rig.swap_order();
        const auto survivor = rig.catalog.bind(key, duplicate, 4, {Source::Persisted, peers});
        REQUIRE(survivor.driver);
        CHECK(survivor.warnings.empty());
        CHECK(survivor.erased.empty());
        CHECK(survivor.driver->get_name().find("ATR2600M") != std::string::npos);
        const std::vector<PeerEntry> failed{{3, main}};
        BindContext keep{Source::Api, failed};
        keep.replaces_device_number = 4;
        CHECK(rig.catalog.bind(key, duplicate, 4, keep).driver != nullptr);
        CHECK(rig.catalog.bind(key, duplicate, 5, keep).driver != nullptr);
        rig.swap_order();
    }

    // Startup passes the whole stored list, including entries that will register later.
    const auto first = rig.catalog.bind(key, main, 3, {Source::Persisted, peers});
    REQUIRE(first.driver);
    CHECK(first.warnings.empty());
    CHECK(first.erased.empty());
    CHECK(first.driver->get_name().find("ATR2600M") != std::string::npos);
    rig.swap_order();  // index 1 now points at the guide camera
    DeviceConfig learned;
    const auto saved = rig.catalog.bind(
        key, duplicate, 4, {Source::Persisted, peers, [&](const DeviceConfig& config) { learned = config; }});
    REQUIRE(saved.driver);
    CHECK_FALSE(saved.rejection);
    REQUIRE_FALSE(saved.warnings.empty());
    CHECK(saved.warnings.front().find("serialNumber") != std::string::npos);
    CHECK(saved.erased == std::vector<std::string>{"serialNumber", "cameraName"});
    CHECK(saved.driver->get_name().find("G3M662C") != std::string::npos);
    saved.driver->set_connected(true);
    CHECK(text(learned, "serialNumber") == "TPGUIDE1");
    CHECK(text(learned, "cameraName") == "G3M662C");
    saved.driver->set_connected(false);
}

TEST_CASE("ToupTek and Altair keep a stored serial that only a failed entry shares while another camera is in use",
          "[catalog][camera][touptek][altair][unit][fakesdk][4333]") {
    Rig rig;
    const auto key = camera_brand(rig);
    CAPTURE(key.vendor);
    const auto guide = camera_config(1, "TPGUIDE1", "G3M662C");
    const auto camera = camera_config(0, "TPMAIN22", "ATR2600M");
    // Entry 5 has the serial too, but it never registered a driver, so no device holds that serial.
    const std::vector<PeerEntry> peers{{3, guide}, {4, camera}, {5, camera}};
    const BindContext startup{Source::Persisted, peers};
    const auto other = rig.catalog.bind(key, guide, 3, startup);
    REQUIRE(other.driver);
    const auto kept = rig.catalog.bind(key, camera, 4, startup);
    REQUIRE(kept.driver);
    CHECK(kept.erased.empty());
    CHECK(kept.warnings.empty());
}

TEST_CASE("ToupTek and Altair reserve a serial across saves with the same peer snapshot",
          "[catalog][camera][touptek][altair][unit][fakesdk][4333]") {
    Rig rig;
    const auto key = camera_brand(rig);
    CAPTURE(key.vendor);
    // Two requests took the same snapshot before either registered a driver.
    const BindContext api{Source::Api, {}};
    const auto camera = camera_config(1, "TPMAIN22");
    auto first = rig.catalog.bind(key, camera, 3, api);
    REQUIRE(first.driver);
    CHECK(rig.catalog.bind(key, camera, 4, api).rejection.has_value());

    auto move = api;
    move.replaces_device_number = 3;
    auto replacement = rig.catalog.bind(key, camera, 5, move);
    REQUIRE(replacement.driver);
    replacement.driver.reset();  // registration failed, so the old driver still owns the serial
    CHECK(rig.catalog.bind(key, camera, 4, api).rejection.has_value());
    replacement = rig.catalog.bind(key, camera, 5, move);
    REQUIRE(replacement.driver);
    first.driver.reset();  // registration succeeded
    CHECK(rig.catalog.bind(key, camera, 4, api).rejection.has_value());
    replacement.driver.reset();
    REQUIRE(rig.catalog.bind(key, camera, 4, api).driver != nullptr);
}
