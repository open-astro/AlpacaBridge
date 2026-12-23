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

#include <alpacacore/util/device_description.h>

#include <string>

#include "catch2_compat.h"

using alpacacore::util::describe_device;
using alpacacore::util::kMaxDescriptionLength;
using alpacacore::util::short_port_name;

// Falsified by: device_description.h describe_device() appending a detail whatever the length.
TEST_CASE("Device description - a detail that does not fit in 64 characters is left out whole", "[util][unit]") {
    const std::string base(60, 'a');
    CHECK(describe_device(base, {}) == base);
    CHECK(describe_device(base, {"1234"}) == base + "1234");  // 64: the last length that fits
    CHECK(describe_device(base, {"12345"}) == base);
    CHECK(describe_device(base, {"12345", "", "67"}) == base + "67");  // a later detail still gets its chance
    CHECK(kMaxDescriptionLength == 64);
}

// Falsified by: device_description.h short_port_name() returning the path as it is.
TEST_CASE("Device description - a by-id port goes by its link name", "[util][unit]") {
    CHECK(short_port_name("/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0") == "usb-1a86_USB_Serial-if00-port0");
    CHECK(short_port_name("/dev/ttyUSB0") == "/dev/ttyUSB0");
}
