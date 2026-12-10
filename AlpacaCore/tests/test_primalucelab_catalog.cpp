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

// The PrimaLuceLab catalog factories through register_builtin_factories(). This case stays in alpacacore_tests,
// which links alpacacore_builtins and every vendor; the other PrimaLuceLab cases run in
// alpacacore_primalucelab_tests (tests/CMakeLists.txt says why).

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/error_handling.h>

#include <cstdint>
#include <limits>
#include <string>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::require_alpaca_error;

}  // namespace

// Falsified by: primalucelab_catalog.cpp building the by-index driver for a configured serial port (or the reverse),
// or accepting a negative primaluceIndex or one past INT_MAX (cut to an int, it would wrap).
TEST_CASE("PrimaLuceLab catalog - a serial port or an index builds each device", "[primalucelab][catalog][unit]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    for (const auto type : {alpacacore::DeviceType::Focuser, alpacacore::DeviceType::Rotator}) {
        DeviceConfig serial;
        serial.set("connectionType", std::string{"serial"});
        serial.set("portPath", std::string{"/dev/ttyUSB_primalucelab_test"});
        auto by_port = catalog.create({"primalucelab", type}, serial, 0);
        REQUIRE(by_port);
        try {
            by_port->set_connected(true);  // the configured port, not a scan: the error names it
            FAIL("connected to a port that does not exist");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(std::string(e.what()).find("ttyUSB_primalucelab_test") != std::string::npos);
        }

        DeviceConfig indexed;
        indexed.set("primaluceIndex", static_cast<std::int64_t>(1));
        auto by_index = catalog.create({"primalucelab", type}, indexed, 0);
        REQUIRE(by_index);
        CHECK_FALSE(by_index->get_connected());

        DeviceConfig negative;
        negative.set("primaluceIndex", static_cast<std::int64_t>(-1));
        require_alpaca_error([&] { (void)catalog.create({"primalucelab", type}, negative, 0); },
                             AlpacaError::InvalidValue);

        DeviceConfig too_large;
        too_large.set("primaluceIndex", static_cast<std::int64_t>(std::numeric_limits<int>::max()) + 1);
        require_alpaca_error([&] { (void)catalog.create({"primalucelab", type}, too_large, 0); },
                             AlpacaError::InvalidValue);
    }
}
