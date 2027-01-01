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

#include "builtin_descriptors.h"

namespace alpacacore::catalog {

void register_builtin_schemas(DeviceCatalog& catalog) {
    register_alnitak_schema(catalog);
    register_altair_schema(catalog);
    register_astroasis_schema(catalog);
    register_deepskydad_schema(catalog);
    register_pegasusastro_schema(catalog);
    register_primalucelab_schema(catalog);
    register_rainbowastro_schema(catalog);
    register_skywatcher_schema(catalog);
    register_weewx_schema(catalog);
    register_openmeteo_schema(catalog);
    register_openweather_schema(catalog);
    register_remotealpaca_schema(catalog);
    register_svbony_schema(catalog);
    register_gphoto_schema(catalog);
    register_playerone_schema(catalog);
    register_bisque_schema(catalog);
    register_onstep_schema(catalog);
    register_celestron_schema(catalog);
    register_synscan_schema(catalog);
    register_qhy_schema(catalog);
    register_touptek_schema(catalog);
    register_gemini_schema(catalog);
    register_wandererastro_schema(catalog);
    register_zwo_schema(catalog);
    register_ioptron_schema(catalog);
    register_jackery_schema(catalog);
    register_conditions_schema(catalog);
    register_allsky_schema(catalog);
}

void register_builtin_factories([[maybe_unused]] DeviceCatalog& catalog) {
#ifdef ALPACACORE_ENABLE_ALNITAK
    register_alnitak_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_ALTAIR
    register_altair_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
    register_astroasis_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
    register_deepskydad_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
    register_pegasusastro_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
    register_primalucelab_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
    register_rainbowastro_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
    register_skywatcher_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_WEEWX
    register_weewx_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_OPENMETEO
    register_openmeteo_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
    register_openweather_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
    register_remotealpaca_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_SVBONY
    register_svbony_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_POWER
    register_svbony_power_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
    register_svbony_focuser_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
    register_gphoto_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
    register_playerone_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
    register_bisque_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
    register_onstep_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
    register_celestron_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
    register_synscan_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_QHY
    register_qhy_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
    register_touptek_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
    register_gemini_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    register_wandererastro_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_ZWO
    register_zwo_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
    register_ioptron_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_JACKERY
    register_jackery_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_CONDITIONS
    register_conditions_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_ALLSKY
    register_allsky_factory(catalog);
#endif
#ifdef ALPACACORE_ENABLE_ZWO
    register_zwo_thermal_camera_lister(catalog);
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
    register_touptek_thermal_camera_lister(catalog);
#endif
}

}  // namespace alpacacore::catalog
