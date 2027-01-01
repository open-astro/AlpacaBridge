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

// The Alnitak catalog factory and its attached-device identity, through register_builtin_factories().

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/alnitak/alnitak_protocol_wrapper.h>

#include <algorithm>
#include <string>

#include "catch2_compat.h"
#include "driver_rig.h"

// Falsified by: alnitak_catalog.cpp sending a configured serial port to the by-index scan, or not registering the
// panel's USB identity.
TEST_CASE("Alnitak catalog - a serial entry connects to its own port and the panel is listed as attached",
          "[alnitak][catalog][unit]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    const DeviceKey key{"alnitak", alpacacore::DeviceType::CoverCalibrator};

    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    serial.set("portPath", std::string{"/dev/ttyACM_alnitak_test"});
    auto by_port = catalog.create(key, serial, 0);
    REQUIRE(by_port);
    CHECK(alpacacore::test::alpaca_error_message([&] { by_port->set_connected(true); },
                                                 alpacacore::AlpacaError::NotConnected)
              .find("ttyACM_alnitak_test") != std::string::npos);  // the configured port, not a scan

    auto by_index = catalog.create(key, DeviceConfig{}, 0);
    REQUIRE(by_index);
    CHECK_FALSE(by_index->get_connected());

    const auto& identities = catalog.usb_serial_identities();
    const auto row = std::find_if(identities.begin(), identities.end(), [&](const auto& i) { return i.key == key; });
    REQUIRE(row != identities.end());
    CHECK(row->tokens == alpacacore::vendor::alnitak::alnitak_usb_tokens());
}

// Falsified by: alnitak_schema.cpp rejecting a saved entry with no port, which drops the "serial" it was given, so the
// factory builds the by-index scan.
TEST_CASE("Alnitak catalog - a saved entry with an unknown connection type never scans", "[alnitak][catalog][unit]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    const DeviceKey key{"alnitak", alpacacore::DeviceType::CoverCalibrator};
    DeviceConfig saved;
    saved.set("connectionType", std::string{"usb"});
    const auto result = catalog.normalize(key, saved, Source::Persisted);
    auto driver = catalog.create(key, result.config, 0);
    REQUIRE(driver);
    CHECK(alpacacore::test::alpaca_error_message([&] { driver->set_connected(true); },
                                                 alpacacore::AlpacaError::NotConnected) ==
          "Alnitak flat panel: set portPath, or choose auto-detect with a panel index");
}
