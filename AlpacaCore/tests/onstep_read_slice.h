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

// The OnStep TCP read slice of the test binary (#3274). Every blind command over TCP drains one whole read slice (200
// ms in production), and the binary connects thousands of times, so onstep_read_slice.cpp sets a shorter slice for
// the whole binary through detail::set_tcp_read_slice_for_testing(). It is still real time (decision 0005 rule 6).
// A case that times the production slice holds a ProductionOnStepReadSlice for its run.
#pragma once

#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>

#include <chrono>

namespace alpacacore::test {

// Long enough for a loopback fake's ack under a loaded Mull run, a quarter of the production slice.
inline constexpr std::chrono::milliseconds kOnStepTestTcpReadSlice{50};

// The production TCP read slice while it lives; the test slice again after.
class ProductionOnStepReadSlice {
public:
    ProductionOnStepReadSlice() {
        alpacacore::vendor::onstep::detail::set_tcp_read_slice_for_testing(std::chrono::milliseconds::zero());
    }
    ~ProductionOnStepReadSlice() {
        alpacacore::vendor::onstep::detail::set_tcp_read_slice_for_testing(kOnStepTestTcpReadSlice);
    }
    ProductionOnStepReadSlice(const ProductionOnStepReadSlice&) = delete;
    ProductionOnStepReadSlice& operator=(const ProductionOnStepReadSlice&) = delete;
};

}  // namespace alpacacore::test
