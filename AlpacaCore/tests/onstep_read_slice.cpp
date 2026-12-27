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

// Installs the OnStep test binary's TCP read slice before any case runs (onstep_read_slice.h, #3274).

#include "onstep_read_slice.h"

namespace {

const bool kTestReadSliceSet = [] {
    alpacacore::vendor::onstep::detail::set_tcp_read_slice_for_testing(alpacacore::test::kOnStepTestTcpReadSlice);
    return true;
}();

}  // namespace
