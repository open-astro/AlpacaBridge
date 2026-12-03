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

#pragma once

#ifdef FAKE_CONFORMU_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_dome_driver.h>

#include "alpaca_upstream_script.h"

namespace alpacacore::test::conformu {

inline std::unique_ptr<DomeDriver> make_remotealpaca_dome(int device_number) {
    static AlpacaUpstreamScript upstream(AlpacaUpstreamScript::Kind::Dome);
    static FakeHttpClient http;
    static const bool installed = [] {
        upstream.enable_timed_dome(util::default_task_clock());
        upstream.install(http);
        return true;
    }();
    (void)installed;
    vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 32323;
    return vendor::remotealpaca::create_remotealpaca_dome(device_number, config, http.client(), {},
                                                          util::default_task_clock());
}

}  // namespace alpacacore::test::conformu
#endif
