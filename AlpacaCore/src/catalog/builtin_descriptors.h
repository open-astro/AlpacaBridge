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

// Declares each vendor's schema/factory registration functions
// (open-astro#664). No vendor header: this file is in the layering gate's
// catalog file set (scripts/check_layering.py), which must include none,
// ever. register_astroasis_schema() is defined in astroasis_schema.cpp
// (compiles in every build, also no vendor header); register_astroasis_factory()
// is defined in astroasis_catalog.cpp (vendor header allowed, compiled only
// under ALPACACORE_ENABLE_ASTROASIS). The Sky-Watcher pair (open-astro#744),
// WeeWX (open-astro#731), SVBONY, gphoto, Player One, Bisque, OnStep, Celestron, SynScan, QHY, ToupTek, Gemini,
// WandererAstro, ZWO, Altair, iOptron, remotealpaca, Jackery and Rainbow Astro follow the same split, e.g. WeeWX in
// weewx_schema.cpp and weewx_catalog.cpp. All are called only from builtin_catalog.cpp (the alpacacore_builtins
// library, open-astro#710).

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/catalog/device_catalog.h>

namespace alpacacore::vendor::zwo {
class ZWOSDK;
}
namespace alpacacore::vendor::touptek {
class ToupTekSDK;
}
namespace alpacacore::vendor::playerone {
class PlayerOneSDK;
}
namespace alpacacore::vendor::svbony {
class SVBSDK;
}

namespace alpacacore::catalog {

void register_altair_schema(DeviceCatalog& catalog);
void register_altair_factory(DeviceCatalog& catalog);
// The Altair camera factory over `sdk`. register_altair_factory() passes the process-wide SDK; a test passes a fake
// (defined in altair_catalog.cpp, so only with ALPACACORE_ENABLE_ALTAIR).
void register_altair_camera_factory(DeviceCatalog& catalog, vendor::touptek::ToupTekSDK& sdk);
void register_astroasis_schema(DeviceCatalog& catalog);
void register_astroasis_factory(DeviceCatalog& catalog);
void register_deepskydad_schema(DeviceCatalog& catalog);
void register_deepskydad_factory(DeviceCatalog& catalog);
void register_pegasusastro_schema(DeviceCatalog& catalog);
void register_pegasusastro_factory(DeviceCatalog& catalog);
void register_primalucelab_schema(DeviceCatalog& catalog);
void register_primalucelab_factory(DeviceCatalog& catalog);
void register_rainbowastro_schema(DeviceCatalog& catalog);
void register_rainbowastro_factory(DeviceCatalog& catalog, const AttachedDeviceRoots& roots = {});
void register_skywatcher_schema(DeviceCatalog& catalog);
void register_skywatcher_factory(DeviceCatalog& catalog);
void register_weewx_schema(DeviceCatalog& catalog);
void register_weewx_factory(DeviceCatalog& catalog);
void register_openmeteo_schema(DeviceCatalog& catalog);
void register_openmeteo_factory(DeviceCatalog& catalog);
void register_openweather_schema(DeviceCatalog& catalog);
void register_openweather_factory(DeviceCatalog& catalog);
void register_remotealpaca_schema(DeviceCatalog& catalog);
void register_remotealpaca_factory(DeviceCatalog& catalog);
void register_svbony_schema(DeviceCatalog& catalog);
void register_svbony_factory(DeviceCatalog& catalog);
// The SVBONY camera factory over `sdk`. register_svbony_factory() passes the process-wide SDK; a test passes a fake
// (defined in svbony_catalog.cpp, so only with ALPACACORE_ENABLE_SVBONY).
void register_svbony_camera_factory(DeviceCatalog& catalog, vendor::svbony::SVBSDK& sdk);
void register_svbony_power_factory(DeviceCatalog& catalog);
void register_svbony_focuser_factory(DeviceCatalog& catalog);
void register_gphoto_schema(DeviceCatalog& catalog);
void register_gphoto_factory(DeviceCatalog& catalog);
void register_playerone_schema(DeviceCatalog& catalog);
void register_playerone_factory(DeviceCatalog& catalog);
void register_bisque_schema(DeviceCatalog& catalog);
void register_bisque_factory(DeviceCatalog& catalog);
void register_onstep_schema(DeviceCatalog& catalog);
void register_onstep_factory(DeviceCatalog& catalog);
void register_celestron_schema(DeviceCatalog& catalog);
void register_celestron_factory(DeviceCatalog& catalog);
void register_synscan_schema(DeviceCatalog& catalog);
void register_synscan_factory(DeviceCatalog& catalog);
void register_qhy_schema(DeviceCatalog& catalog);
void register_qhy_factory(DeviceCatalog& catalog, const AttachedDeviceRoots& roots = {});
void register_touptek_schema(DeviceCatalog& catalog);
void register_touptek_factory(DeviceCatalog& catalog);
// The camera and switch factories over `sdk`. register_touptek_factory() passes the process-wide SDK; a test passes a
// fake (defined in touptek_catalog.cpp, so only with ALPACACORE_ENABLE_TOUPTEK).
void register_touptek_camera_factories(DeviceCatalog& catalog, vendor::touptek::ToupTekSDK& sdk);
void register_gemini_schema(DeviceCatalog& catalog);
void register_gemini_factory(DeviceCatalog& catalog);
void register_wandererastro_schema(DeviceCatalog& catalog);
void register_wandererastro_factory(DeviceCatalog& catalog, const AttachedDeviceRoots& roots = {});
void register_ioptron_schema(DeviceCatalog& catalog);
void register_ioptron_factory(DeviceCatalog& catalog);
void register_jackery_schema(DeviceCatalog& catalog);
void register_jackery_factory(DeviceCatalog& catalog);
void register_conditions_schema(DeviceCatalog& catalog);
void register_conditions_factory(DeviceCatalog& catalog);
void register_allsky_schema(DeviceCatalog& catalog);
void register_allsky_factory(DeviceCatalog& catalog);
// The iOptron iCAM camera is a rebadged Player One: its factory is defined in
// playerone_catalog.cpp and registered under ALPACACORE_ENABLE_PLAYERONE.
void register_ioptron_icam_factory(DeviceCatalog& catalog);
void register_zwo_schema(DeviceCatalog& catalog);
void register_zwo_factory(DeviceCatalog& catalog);
// The ZWO camera factory over `sdk`: the driver its bind hook creates reaches the
// cameras through it at connect. register_zwo_factory() passes the process-wide SDK; a test
// passes a fake (defined in zwo_catalog.cpp, so only with ALPACACORE_ENABLE_ZWO).
void register_zwo_camera_factory(DeviceCatalog& catalog, vendor::zwo::ZWOSDK& sdk);
// Camera listers for the thermal-switch camera picker (defined in
// <vendor>_thermal_listing.cpp).
void register_zwo_thermal_camera_lister(DeviceCatalog& catalog);
void register_touptek_thermal_camera_lister(DeviceCatalog& catalog);
// The attachedcameras listers over `sdk` (#2313), defined in <vendor>_camera_listing.cpp and called from the
// vendor's register_*_factory(); the *_c_api_tests run them over the fake C libraries.
void register_touptek_camera_lister(DeviceCatalog& catalog, vendor::touptek::ToupTekSDK& sdk);
void register_playerone_camera_lister(DeviceCatalog& catalog, vendor::playerone::PlayerOneSDK& sdk);

}  // namespace alpacacore::catalog
