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

#include <alpacacore/catalog/builtin_catalog.h>

#include <string_view>

#include "../src/catalog/builtin_descriptors.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_playerone_sdk.h"
#include "fake_usb_serial_tree.h"

using namespace alpacacore;
using namespace alpacacore::catalog;

namespace {
const DeviceKey kPlayer{"playerone", DeviceType::Camera};
const DeviceKey kIcam{"ioptron", DeviceType::Camera};

DeviceConfig pin(std::string serial) {
    DeviceConfig c;
    c.set("serialNumber", std::move(serial));
    return c;
}

struct Cameras {
    test::FakePlayerOneSDK sdk;
    DeviceCatalog catalog;
    std::vector<DeviceConfig> stored;
    BindContext context{Source::Api, {}, [this](const DeviceConfig& c) { stored.push_back(c); }};

    Cameras() {
        sdk.set_camera_name("Main");
        auto guide = sdk.enumerate_cameras().front();
        guide.name = "Guide";
        guide.camera_id = 18;
        guide.serial_number = "guide-18";
        sdk.add_listed_camera(guide, {});
        register_builtin_schemas(catalog);
        register_playerone_camera_factories(catalog, sdk);
    }
};
}  // namespace

TEST_CASE("Player One and iCAM select only the saved serial in either order", "[playerone][catalog][4329]") {
    Cameras rig;
    const auto& key = GENERATE(false, true) ? kPlayer : kIcam;
    rig.sdk.set_listing(true, true);
    auto camera = rig.catalog.bind(key, pin("fake-17"), 0, rig.context).driver;
    REQUIRE(camera);
    CHECK(camera->get_name() == "Player One Main");
    for (bool reversed : {false, true}) {
        rig.sdk.set_listing(true, reversed);
        camera->set_connected(true);
        CHECK(rig.sdk.open_refs(17) == 1);
        CHECK(rig.sdk.open_refs(18) == 0);
        camera->set_connected(false);
    }
    CHECK(rig.sdk.open_count() == 2);
    rig.sdk.set_listing(false, false);
    for (bool empty : {false, true}) {
        rig.sdk.set_no_cameras(empty);
        const auto [code, reason] = test::thrown_by([&] { camera->set_connected(true); });
        CHECK(code == AlpacaError::NotConnected);
        CHECK(reason.find("fake-17") != std::string::npos);
        CHECK(reason.find("Main") != std::string::npos);
        CHECK(rig.sdk.open_count() == 2);
    }
}

TEST_CASE("Player One learns only on success and keeps the serial across reconnects", "[playerone][catalog][4329]") {
    Cameras rig;
    DeviceConfig config;
    config.set("cameraIndex", std::int64_t{1});
    rig.sdk.set_listing(true, true);
    auto camera = rig.catalog.bind(kPlayer, config, 0, rig.context).driver;
    rig.sdk.set_init_failure(true);
    REQUIRE_THROWS(camera->set_connected(true));
    CHECK(rig.stored.empty());
    rig.sdk.set_init_failure(false);
    camera->set_connected(true);
    REQUIRE(rig.stored.size() == 1);
    REQUIRE(rig.stored[0].has("serialNumber"));
    REQUIRE(rig.stored[0].has("cameraName"));
    CHECK(std::get<std::string>(*rig.stored[0].find_value("serialNumber")) == "fake-17");
    CHECK(std::get<std::string>(*rig.stored[0].find_value("cameraName")) == "Main");
    camera->set_connected(false);
    rig.sdk.set_listing(true, false);
    camera->set_connected(true);
    CHECK(rig.sdk.open_refs(17) == 1);
    CHECK(rig.stored.size() == 1);
}

TEST_CASE("Player One without a serial keeps its index", "[playerone][catalog][4329]") {
    Cameras rig;
    rig.sdk.set_serial("");
    auto camera = rig.catalog.bind(kPlayer, {}, 0, rig.context).driver;
    camera->set_connected(true);
    CHECK(rig.stored.empty());
    CHECK(rig.sdk.open_refs(17) == 1);
}

TEST_CASE("Player One and iCAM reject duplicate camera claims before opening", "[playerone][catalog][4329]") {
    Cameras rig;
    const auto config = pin("fake-17");
    const std::vector<PeerEntry> peers{{0, config}, {1, {}}};
    const BindContext api{Source::Api, peers};
    auto duplicate = rig.catalog.bind(kPlayer, config, 1, api);
    REQUIRE(duplicate.rejection);
    CHECK(duplicate.rejection->find("serialNumber") != std::string::npos);
    auto owner = rig.catalog.bind(kPlayer, config, 0, api).driver;
    REQUIRE(owner);
    CHECK(rig.catalog.bind(kIcam, config, 2, rig.context).rejection.has_value());
    auto other = rig.catalog.bind(kIcam, {}, 2, rig.context).driver;
    test::require_alpaca_error([&] { other->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(rig.sdk.open_count() == 0);
    owner.reset();
    other->set_connected(true);
    CHECK(rig.sdk.open_refs(17) == 1);
}

TEST_CASE("Player One list identifies an iCAM by serial and an unbound camera by index", "[playerone][catalog][4329]") {
    Cameras rig;
    test::FakeUsbSerialTree tree;
    register_playerone_camera_lister(rig.catalog, rig.sdk);
    rig.sdk.set_camera_name("Main [é]");
    rig.sdk.set_listing(true, true);
    const std::vector<ConfiguredDevice> entries{{kIcam, 3, pin("fake-17")}, {kPlayer, 5, {}}};
    const auto list = list_attached_devices(rig.catalog, entries, tree.roots());
    REQUIRE(list.devices.size() == 2);
    REQUIRE(list.devices[0].configured_as.size() == 1);
    CHECK(list.devices[0].configured_as[0].device_number == 5);
    CHECK(list.devices[1].name == "Main [é]");
    REQUIRE(list.devices[1].configured_as.size() == 1);
    CHECK(list.devices[1].configured_as[0].device_number == 3);
    REQUIRE(list.devices[1].candidates.size() == 1);
    const auto& candidate = list.devices[1].candidates.front();
    REQUIRE(candidate.config.has("serialNumber"));
    CHECK_FALSE(candidate.config.has("cameraName"));
    CHECK_FALSE(rig.catalog.normalize(candidate.key, candidate.config, Source::Api).rejection);
    rig.sdk.set_serial("bad\xff");
    rig.sdk.set_listing(true, false);
    const auto filtered = list_attached_devices(rig.catalog, {}, tree.roots());
    REQUIRE(filtered.devices.size() == 1);
    CHECK(filtered.devices.front().camera_index == 1);
    CHECK(rig.sdk.open_count() == 0);
}

TEST_CASE("Player One refuses malformed identities and a serial that changes during open",
          "[playerone][catalog][4329]") {
    Cameras rig;
    CHECK(rig.catalog.normalize(kPlayer, pin("bad\n"), Source::Api).rejection.has_value());
    CHECK_FALSE(rig.catalog.normalize(kIcam, pin("fake-17"), Source::Api).rejection.has_value());
    auto camera = rig.catalog.bind(kPlayer, pin("fake-17"), 0, rig.context).driver;
    const auto changed_at = GENERATE("open_camera", "init_camera", "failed_read");
    bool initialized = false;
    bool configured = false;
    rig.sdk.before_call = [&](const std::string& call) {
        if (call == "init_camera") initialized = true;
        if (call == "set_image_format") configured = true;
        if (std::string_view(changed_at) == "failed_read" && call == "get_camera_properties_by_id")
            throw std::runtime_error("read failed");
        if (call == changed_at) rig.sdk.set_serial("replacement");
    };
    test::require_alpaca_error([&] { camera->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(initialized == (std::string_view(changed_at) == "init_camera"));
    CHECK_FALSE(configured);
    CHECK(rig.sdk.open_refs(17) == 0);
    CHECK(rig.stored.empty());
}

TEST_CASE("A Player One edit can renumber its own camera without releasing it to a third driver",
          "[playerone][catalog][4329]") {
    Cameras rig;
    const auto config = pin("fake-17");
    auto original = rig.catalog.bind(kPlayer, config, 0, rig.context).driver;
    auto edit = rig.context;
    edit.replaces_device_number = 0;
    auto replacement = rig.catalog.bind(kPlayer, config, 1, edit).driver;
    REQUIRE(replacement);
    test::require_alpaca_error([&] { replacement->set_connected(true); }, AlpacaError::NotConnected);
    original.reset();
    CHECK(rig.catalog.bind(kPlayer, config, 2, rig.context).rejection.has_value());
    auto duplicate = rig.catalog.bind(kPlayer, config, 2, {Source::Persisted, {}});
    REQUIRE(duplicate.driver);
    CHECK_FALSE(duplicate.warnings.empty());
    test::require_alpaca_error([&] { duplicate.driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(rig.sdk.open_count() == 0);
    replacement.reset();
    CHECK(rig.catalog.bind(kIcam, config, 3, rig.context).rejection.has_value());
    duplicate.driver->set_connected(true);
    CHECK(rig.sdk.open_refs(17) == 1);
}

TEST_CASE("Player One keeps an invalid saved serial from selecting by index", "[playerone][catalog][4329]") {
    Cameras rig;
    auto pinned = pin("fake-17");
    pinned.set("cameraIndex", std::int64_t{-1});
    const auto repaired = rig.catalog.normalize(kPlayer, pinned, Source::Persisted);
    REQUIRE(repaired.config.has("cameraIndex"));
    CHECK(std::get<std::int64_t>(*repaired.config.find_value("cameraIndex")) == 0);
    CHECK(std::get<std::string>(*repaired.config.find_value("serialNumber")) == "fake-17");
    auto bad = pin("bad\n");
    bad.set("cameraName", std::string("Valid"));
    const auto named = rig.catalog.normalize(kPlayer, bad, Source::Persisted);
    CHECK(named.warnings.size() == 1);
    CHECK(named.config.has("cameraName"));
    bad.set("cameraName", std::string(276, 'X'));
    CHECK(rig.catalog.normalize(kPlayer, bad, Source::Api).rejection == "Invalid value for serialNumber");
    const auto saved = rig.catalog.normalize(kPlayer, bad, Source::Persisted);
    CHECK(saved.warnings.size() == 2);
    CHECK(saved.config.has("serialNumber"));
    CHECK_FALSE(saved.config.has("cameraName"));
    auto camera = rig.catalog.bind(kPlayer, saved.config, 0, rig.context).driver;
    test::require_alpaca_error([&] { camera->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(rig.sdk.open_count() == 0);
}

TEST_CASE("Player One retries a failed identity save after reconnect", "[playerone][catalog][4329]") {
    Cameras rig;
    int attempts = 0;
    rig.context.learned_at_connect = [&](const DeviceConfig&) {
        if (++attempts == 1) throw std::runtime_error("save failed");
    };
    auto camera = rig.catalog.bind(kPlayer, {}, 0, rig.context).driver;
    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    camera->set_connected(false);
    camera->set_connected(true);
    CHECK(attempts == 2);
}

TEST_CASE("Player One keeps malformed SDK bytes out of learned config", "[playerone][catalog][4329]") {
    Cameras rig;
    rig.sdk.set_serial("bad\xff");
    auto camera = rig.catalog.bind(kPlayer, {}, 0, rig.context).driver;
    test::require_alpaca_error([&] { camera->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(rig.sdk.open_count() == 0);
    CHECK(rig.stored.empty());
    rig.sdk.set_serial("good");
    rig.sdk.set_camera_name("model [\xff]");
    camera->set_connected(true);
    REQUIRE(rig.stored.size() == 1);
    REQUIRE(rig.stored.front().has("cameraName"));
    CHECK(std::get<std::string>(*rig.stored.front().find_value("cameraName")).empty());
    camera->set_connected(false);
    rig.sdk.set_camera_name("Main");
    camera->set_connected(true);
    REQUIRE(rig.stored.size() == 2);
    REQUIRE(rig.stored.back().has("cameraName"));
    CHECK(std::get<std::string>(*rig.stored.back().find_value("cameraName")) == "Main");
}

TEST_CASE("An invalid saved camera index cannot teach Player One or iCAM the first serial",
          "[playerone][catalog][4329]") {
    Cameras rig;
    const auto& key = GENERATE(false, true) ? kPlayer : kIcam;
    DeviceConfig config;
    config.set("cameraIndex", GENERATE(std::int64_t{-1}, std::int64_t{1} << 32));
    const auto saved = rig.catalog.normalize(key, config, Source::Persisted);
    REQUIRE_FALSE(saved.warnings.empty());
    auto camera = rig.catalog.bind(key, saved.config, 0, rig.context).driver;
    REQUIRE(camera);
    test::require_alpaca_error([&] { camera->set_connected(true); }, AlpacaError::InvalidValue);
    CHECK(rig.sdk.open_count() == 0);
    CHECK(rig.stored.empty());
}

TEST_CASE("Duplicate Player One hardware serials block both learning and reconnect", "[playerone][catalog][4329]") {
    Cameras rig;
    rig.sdk.set_serial("guide-18");
    test::FakeUsbSerialTree tree;
    register_playerone_camera_lister(rig.catalog, rig.sdk);
    const auto config = GENERATE(false, true) ? pin("guide-18") : DeviceConfig{};
    auto camera = rig.catalog.bind(kPlayer, config, 0, rig.context).driver;
    REQUIRE(camera);
    for (bool reversed : {false, true}) {
        rig.sdk.set_listing(true, reversed);
        CHECK(list_attached_devices(rig.catalog, {}, tree.roots()).devices.empty());
        test::require_alpaca_error([&] { camera->set_connected(true); }, AlpacaError::NotConnected);
        CHECK(rig.sdk.open_count() == 0);
        CHECK(rig.stored.empty());
    }
}

TEST_CASE("Player One never learns a shifted camera after a failed enumeration read", "[playerone][catalog][4329]") {
    Cameras rig;
    rig.sdk.skip_first_slot(true);
    auto camera = rig.catalog.bind(kPlayer, {}, 0, rig.context).driver;
    REQUIRE(camera);
    test::require_alpaca_error([&] { camera->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(rig.sdk.open_count() == 0);
    CHECK(rig.stored.empty());
    rig.sdk.set_serial("guide-18");
    auto pinned = rig.catalog.bind(kIcam, pin("guide-18"), 1, rig.context).driver;
    REQUIRE(pinned);
    test::require_alpaca_error([&] { pinned->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(rig.sdk.open_count() == 0);
    rig.sdk.set_serial("fake-17");
    rig.sdk.skip_first_slot(false);
    camera->set_connected(true);
    CHECK(rig.sdk.open_refs(17) == 1);
    REQUIRE(rig.stored.size() == 1);
    REQUIRE(rig.stored.front().has("serialNumber"));
    CHECK(std::get<std::string>(*rig.stored.front().find_value("serialNumber")) == "fake-17");
}

TEST_CASE("Player One cameras that report no serial are separate cameras, and nothing is saved for them",
          "[playerone][catalog][4329][mutation]") {
    Cameras rig;
    rig.sdk.set_serial("");
    auto second = rig.sdk.enumerate_cameras().front();
    second.name = "Second";
    second.camera_id = 19;
    rig.sdk.add_listed_camera(second, {});
    REQUIRE(rig.sdk.enumerate_cameras().size() == 3);  // Main, Guide, Second
    DeviceConfig slot;
    slot.set("cameraIndex", std::int64_t{2});
    auto camera = rig.catalog.bind(kPlayer, {}, 0, rig.context).driver;
    auto other = rig.catalog.bind(kIcam, slot, 1, rig.context).driver;
    camera->set_connected(true);
    CHECK_NOTHROW(other->set_connected(true));
    CHECK(rig.sdk.open_refs(17) == 1);
    CHECK(rig.sdk.open_refs(19) == 1);
    CHECK(rig.stored.empty());
}

TEST_CASE("Player One camera entries - the limits of a serial, and damaged values in a stored entry",
          "[playerone][catalog][4329][mutation]") {
    Cameras rig;
    const auto normalize = [&](const DeviceConfig& config, Source source) {
        return rig.catalog.normalize(kPlayer, config, source);
    };
    SECTION("a serial may hold each printable character, up to 64 of them") {
        CHECK_FALSE(normalize(pin("a ~" + std::string(61, 'x')), Source::Api).rejection);
        const std::string bad = GENERATE(std::string("a\x1f"), std::string("a\x7f"), std::string(65, 'x'));
        CHECK(normalize(pin(bad), Source::Api).rejection.has_value());
    }
    SECTION("a stored serial or name that is no text goes") {
        DeviceConfig damaged;
        damaged.set("serialNumber", std::int64_t{5});
        damaged.set("cameraName", std::int64_t{5});
        const auto stored = normalize(damaged, Source::Persisted);
        CHECK_FALSE(stored.warnings.empty());
        CHECK_FALSE(stored.config.has("serialNumber"));
        CHECK_FALSE(stored.config.has("cameraName"));
    }
    SECTION("a connect with an invalid stored serial names the serial as the cause") {
        auto camera = rig.catalog.bind(kPlayer, pin("bad\n"), 0, rig.context).driver;
        const auto [code, reason] = test::thrown_by([&] { camera->set_connected(true); });
        CHECK(code == AlpacaError::NotConnected);
        CHECK(reason.find("Invalid saved Player One serial number") != std::string::npos);
    }
    SECTION("an entry that has nowhere to save its identity logs no failed save") {
        test::CaseLog log;
        auto camera = rig.catalog.bind(kPlayer, {}, 0, {Source::Api, {}}).driver;
        camera->set_connected(true);
        CHECK(log.count("Could not store camera identity") == 0);
        camera->set_connected(false);
    }
}
