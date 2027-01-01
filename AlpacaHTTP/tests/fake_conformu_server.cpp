// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// Test-only server for the hardware-free ConformU job (scripts/run_fake_conformu.sh, issue #2078).
// It serves one device: the row of scripts/conformu_fake_runs.tsv named on its command line, through a test
// catalog descriptor ("<vendor>-fake") whose factory builds the real driver over that row's fake. The hosts are
// the table below; a row the table does not know is refused, so the run list cannot ask for a host this server
// cannot build. The run script registers device 0 with POST /management/v1/configuredevice (the router's own
// path). Not installed or packaged, and not linked into alpacabridge or alpacahttp_server. A ConformU run against
// it is fake evidence only: it says nothing about hardware.
//
// The descriptor reaches the catalog through Server::router_for_test(), the same seam the catalog tests use.
// Everything the Schema borrows has static storage (schema.h): the display name, the build option and the vendor
// key are string literals in the host table, and the field span is empty.
//
//   fake_conformu_server <http-port> <vendor> <deviceType> <fakeHeader>
//   fake_conformu_server --describe <vendor> <deviceType> <fakeHeader>
//
// --describe prints the fake's description, which the run script puts in the report's FAKE REPORT line.

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/device_registry.h>
#include <alpacahttp/config.h>
#include <alpacahttp/server.h>

#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "conformu_camera_factories.h"
#include "conformu_covercalibrator_factories.h"
#include "conformu_dome_factories.h"
#include "conformu_filterwheel_factories.h"
#include "conformu_focuser_factories.h"
#include "conformu_observingconditions_factories.h"
#include "conformu_rotator_factories.h"
#include "conformu_switch_factories.h"
#include "conformu_telescope_factories.h"
#ifdef FAKE_CONFORMU_SKYWATCHER
#include "conformu_skywatcher_factory.h"
#endif

namespace {

namespace catalog = alpacacore::catalog;

volatile std::sig_atomic_t g_stop = 0;

void on_signal(int) { g_stop = 1; }

// One ConformU host: a run-list row (vendor, deviceType, fakeHeader), the descriptor it registers and how to build
// its driver over the fake. `ready` reports whether the fake came up (a bound port, an open pty).
struct ConformuHost {
    std::string_view vendor;
    std::string_view device_type;
    std::string_view fake_header;
    alpacacore::DeviceType type;
    const char* descriptor_vendor;  // the catalog vendor key the run script registers
    const char* display_name;
    const char* build_option;
    const char* description;  // the FAKE REPORT line's "ConformU against ..." text
    std::function<bool()> ready;
    std::function<std::unique_ptr<alpacacore::AlpacaDriver>(int device_number)> make;
};

// Static storage: the fake outlives every driver the factory builds. Each fake is built only when its row is served.
#ifdef FAKE_CONFORMU_SKYWATCHER
alpacacore::test::FakeSkyWatcherMount& skywatcher_mount() {
    static alpacacore::test::FakeSkyWatcherMount mount;
    return mount;
}

alpacacore::test::FakeSkyWatcherSerialBoard& skywatcher_serial_board() {
    static alpacacore::test::FakeSkyWatcherSerialBoard board;
    return board;
}
#endif

namespace cu = alpacacore::test::conformu;
// A host's factory: a typed factory of conformu_<type>_factories.h, as the generic driver the descriptor builds.
template <typename Make>
std::function<std::unique_ptr<alpacacore::AlpacaDriver>(int)> driver_of(Make make) {
    return [make](int device_number) -> std::unique_ptr<alpacacore::AlpacaDriver> { return make(device_number); };
}

// Each host is compiled only with its vendor (the FAKE_CONFORMU_<VENDOR> macros, AlpacaHTTP/CMakeLists.txt).
const std::vector<ConformuHost> kHosts = {
#ifdef FAKE_CONFORMU_SKYWATCHER
    {"skywatcher", "telescope", "fake_skywatcher_mount.h", alpacacore::DeviceType::Telescope, "skywatcher-fake",
     "Sky-Watcher (fake mount, test only)", "ALPACACORE_ENABLE_SKYWATCHER",
     "FakeSkyWatcherMount (simulated mount over loopback UDP)", [] { return skywatcher_mount().ok(); },
     [](int device_number) -> std::unique_ptr<alpacacore::AlpacaDriver> {
         return alpacacore::test::make_fake_skywatcher_telescope(device_number, skywatcher_mount());
     }},
    {"skywatcher", "telescope", "fake_skywatcher_serial_board.h", alpacacore::DeviceType::Telescope, "skywatcher-fake",
     "Sky-Watcher (fake serial motor board, test only)", "ALPACACORE_ENABLE_SKYWATCHER",
     "FakeSkyWatcherSerialBoard (simulated motor board over a pseudo-terminal)",
     [] { return !skywatcher_serial_board().slave_path().empty(); },
     [](int device_number) -> std::unique_ptr<alpacacore::AlpacaDriver> {
         return alpacacore::test::make_fake_skywatcher_serial_telescope(device_number, skywatcher_serial_board());
     }},
#endif
#ifdef FAKE_CONFORMU_REMOTEALPACA
    {"remotealpaca", "telescope", "fake_http_client.h", alpacacore::DeviceType::Telescope, "remotealpaca-fake",
     "Remote Alpaca Telescope (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca Telescope device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_telescope)},
#endif
#ifdef FAKE_CONFORMU_IOPTRON
    {"ioptron", "telescope", "fake_ioptron_mount.h", alpacacore::DeviceType::Telescope, "ioptron-fake",
     "iOptron mount (fake, test only)", "ALPACACORE_ENABLE_IOPTRON",
     "FakeIoptronMount (simulated HAE16 EQ over loopback TCP, motion from FakeMountMotionModel)",
     [] { return cu::ioptron_mount().ok(); }, driver_of(cu::make_ioptron_telescope)},
#endif
#ifdef FAKE_CONFORMU_BISQUE
    {"bisque", "telescope", "fake_bisque_mount.h", alpacacore::DeviceType::Telescope, "bisque-fake",
     "Bisque Paramount (fake TheSkyX, test only)", "ALPACACORE_ENABLE_BISQUE",
     "FakeBisqueMount (simulated TheSkyX scripting server over loopback TCP, motion from FakeMountMotionModel)",
     [] { return cu::bisque_mount().server.ok(); }, driver_of(cu::make_bisque_telescope)},
#endif
#ifdef FAKE_CONFORMU_CELESTRON
    {"celestron", "telescope", "fake_celestron_cgx_mount.h", alpacacore::DeviceType::Telescope, "celestron-fake",
     "Celestron CGX (fake USB mount, test only)", "ALPACACORE_ENABLE_CELESTRON",
     "FakeCelestronCgxMount (simulated AUX motor controllers over a pseudo-terminal)",
     [] { return !cu::cgx_host<alpacacore::test::FakeCelestronCgxMount>().transport.slave_path().empty(); },
     driver_of(cu::make_cgx_telescope)},
    {"celestron", "telescope", "fake_celestron_aux_tcp_adapter.h", alpacacore::DeviceType::Telescope, "celestron-fake",
     "Celestron CGX (fake WiFi adapter, test only)", "ALPACACORE_ENABLE_CELESTRON",
     "FakeCelestronAuxTcpAdapter (simulated AUX motor controllers over loopback TCP)",
     [] { return cu::cgx_host<alpacacore::test::FakeCelestronAuxTcpAdapter>().transport.ok(); },
     driver_of(cu::make_cgx_tcp_telescope)},
    {"celestron", "telescope", "fake_mount_server.h", alpacacore::DeviceType::Telescope, "celestron-fake",
     "Celestron CPC on an equatorial wedge (fake, test only)", "ALPACACORE_ENABLE_CELESTRON",
     "FakeCelestronHandset (simulated CPC on an equatorial wedge over loopback TCP, motion from FakeMountMotionModel)",
     [] { return cu::nexstar_mount().server.ok(); }, driver_of(cu::make_nexstar_telescope)},
#endif
#ifdef FAKE_CONFORMU_SYNSCAN
    {"synscan", "telescope", "fake_mount_server.h", alpacacore::DeviceType::Telescope, "synscan-fake",
     "SynScan mount (fake, test only)", "ALPACACORE_ENABLE_SYNSCAN",
     "FakeSynScanHandset (simulated SynScan hand controller over loopback TCP, motion from FakeMountMotionModel)",
     [] { return cu::synscan_mount().server.ok(); }, driver_of(cu::make_synscan_telescope)},
#endif
#ifdef FAKE_CONFORMU_REMOTEALPACA
    {"remotealpaca", "focuser", "fake_http_client.h", alpacacore::DeviceType::Focuser, "remotealpaca-fake",
     "Remote Alpaca Focuser (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca Focuser device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_focuser)},
#endif
#ifdef FAKE_CONFORMU_ZWO
    {"zwo", "telescope", "fake_mount_server.h", alpacacore::DeviceType::Telescope, "zwo-fake",
     "ZWO AM mount (fake, test only)", "ALPACACORE_ENABLE_ZWO",
     "FakeZwoMount (simulated ZWO AM mount over loopback TCP, motion from FakeMountMotionModel)",
     [] { return cu::zwo_mount().ok(); }, driver_of(cu::make_zwo_telescope)},
    {"zwo", "focuser", "fake_zwo_eaf_sdk.h", alpacacore::DeviceType::Focuser, "zwo-fake",
     "ZWO EAF (fake SDK, test only)", "ALPACACORE_ENABLE_ZWO", "FakeZWOEAFSDK (simulated EAF SDK, in process)",
     [] { return true; }, driver_of(cu::make_zwo_focuser)},
#endif
#ifdef FAKE_CONFORMU_CELESTRON
    {"celestron", "focuser", "fake_celestron_focuser.h", alpacacore::DeviceType::Focuser, "celestron-fake",
     "Celestron focus motor (fake AUX bus, test only)", "ALPACACORE_ENABLE_CELESTRON",
     "FakeCelestronFocuser (simulated focus motor over a pseudo-terminal)",
     [] { return !cu::celestron_focuser().slave_path().empty(); }, driver_of(cu::make_celestron_focuser)},
#endif
#ifdef FAKE_CONFORMU_ONSTEP
    {"onstep", "telescope", "fake_mount_server.h", alpacacore::DeviceType::Telescope, "onstep-fake",
     "OnStepX mount (fake, test only)", "ALPACACORE_ENABLE_ONSTEP",
     "FakeOnStepMount (simulated OnStepX mount over loopback TCP, motion from FakeMountMotionModel)",
     [] { return cu::onstep_mount().server.ok(); }, driver_of(cu::make_onstep_telescope)},
    {"onstep", "focuser", "fake_mount_server.h", alpacacore::DeviceType::Focuser, "onstep-fake",
     "OnStepX focuser (fake controller, test only)", "ALPACACORE_ENABLE_ONSTEP",
     "the OnStepX controller model of onstep_controller_model.h (focuser 1, over loopback TCP)",
     [] { return cu::onstep_controller_host().server.ok(); }, driver_of(cu::make_onstep_focuser)},
#endif
#ifdef FAKE_CONFORMU_IOPTRON
    {"ioptron", "focuser", "fake_ioptron_ieaf.h", alpacacore::DeviceType::Focuser, "ioptron-fake",
     "iOptron iEAF (fake, test only)", "ALPACACORE_ENABLE_IOPTRON",
     "FakeIoptronIeaf (simulated iEAF over a pseudo-terminal)", [] { return !cu::ioptron_ieaf().slave_path().empty(); },
     driver_of(cu::make_ioptron_ieaf_focuser)},
    {"ifr", "focuser", "fake_ioptron_ifr.h", alpacacore::DeviceType::Focuser, "ifr-fake",
     "iOptron iFR focuser (fake, test only)", "ALPACACORE_ENABLE_IOPTRON",
     "FakeIoptronIfr (simulated iFR over a pseudo-terminal)", [] { return !cu::ioptron_ifr().slave_path().empty(); },
     driver_of(cu::make_ifr_focuser)},
#endif
#ifdef FAKE_CONFORMU_PRIMALUCELAB
    {"primalucelab", "focuser", "fake_primalucelab.h", alpacacore::DeviceType::Focuser, "primalucelab-fake",
     "PrimaLuceLab ESATTO focuser (fake, test only)", "ALPACACORE_ENABLE_PRIMALUCELAB",
     "FakePrimaLuceLab (simulated ESATTO with an ARCO over a pseudo-terminal)",
     [] { return !cu::primalucelab_unit().slave_path().empty(); }, driver_of(cu::make_primalucelab_focuser)},
    {"primalucelab", "rotator", "fake_primalucelab.h", alpacacore::DeviceType::Rotator, "primalucelab-fake",
     "PrimaLuceLab ARCO rotator (fake, test only)", "ALPACACORE_ENABLE_PRIMALUCELAB",
     "FakePrimaLuceLab (simulated ESATTO with an ARCO over a pseudo-terminal)",
     [] { return !cu::primalucelab_unit().slave_path().empty(); }, driver_of(cu::make_primalucelab_rotator)},
    {"primalucelab", "covercalibrator", "fake_primalucelab_alto.h", alpacacore::DeviceType::CoverCalibrator,
     "primalucelab-fake", "PrimaLuceLab ALTO cover motor (fake, test only)", "ALPACACORE_ENABLE_PRIMALUCELAB",
     "FakePrimaLuceAlto (simulated ALTO over a pseudo-terminal)",
     [] { return !cu::primalucelab_alto().slave_path().empty(); }, driver_of(cu::make_primalucelab_alto)},
    {"primalucelab", "covercalibrator", "fake_primalucelab_giotto.h", alpacacore::DeviceType::CoverCalibrator,
     "primalucelab-fake", "PrimaLuceLab GIOTTO flat panel (fake, test only)", "ALPACACORE_ENABLE_PRIMALUCELAB",
     "FakePrimaLuceGiotto (simulated GIOTTO over a pseudo-terminal)",
     [] { return !cu::primalucelab_giotto().slave_path().empty(); }, driver_of(cu::make_primalucelab_giotto)},
#endif
#ifdef FAKE_CONFORMU_ASTROASIS
    {"astroasis", "focuser", "fake_astroasis_hid.h", alpacacore::DeviceType::Focuser, "astroasis-fake",
     "Astroasis Oasis focuser (fake HID, test only)", "ALPACACORE_ENABLE_ASTROASIS",
     "FakeHidTransport (simulated Oasis focuser HID, in process)", [] { return true; },
     driver_of(cu::make_astroasis_focuser)},
#endif
#ifdef FAKE_CONFORMU_GEMINI
    {"gemini", "focuser", "fake_gemini_focuser.h", alpacacore::DeviceType::Focuser, "gemini-fake",
     "Gemini focuser (fake, test only)", "ALPACACORE_ENABLE_GEMINI",
     "FakeGeminiFocuser (simulated focuser over a pseudo-terminal)",
     [] { return !cu::gemini_focuser().slave_path().empty(); }, driver_of(cu::make_gemini_focuser)},
#endif
#ifdef FAKE_CONFORMU_QHY
    {"qhy", "focuser", "fake_qhy_qfocuser.h", alpacacore::DeviceType::Focuser, "qhy-fake",
     "QHY Q-Focuser (fake, test only)", "ALPACACORE_ENABLE_QHY",
     "FakeQhyQFocuser (simulated Q-Focuser over a pseudo-terminal)",
     [] { return !cu::qhy_qfocuser().slave_path().empty(); }, driver_of(cu::make_qhy_focuser)},
#endif
#ifdef FAKE_CONFORMU_SVBONY_FOCUSER
    {"svbony", "focuser", "fake_svbony_sv242.h", alpacacore::DeviceType::Focuser, "svbony-fake",
     "SVBONY SV242 focuser (fake, test only)", "ALPACACORE_ENABLE_SVBONY_FOCUSER",
     "FakeSvbonySv242 (simulated SV242 over a pseudo-terminal)",
     [] { return !cu::svbony_sv242().slave_path().empty(); }, driver_of(cu::make_svbony_sv242_focuser)},
#endif
#ifdef FAKE_CONFORMU_ZWO
    {"zwo", "filterwheel", "fake_zwo_efw_sdk.h", alpacacore::DeviceType::FilterWheel, "zwo-fake",
     "ZWO EFW (fake SDK, test only)", "ALPACACORE_ENABLE_ZWO", "FakeZWOEFWSDK (simulated EFW SDK, in process)",
     [] { return true; }, driver_of(cu::make_zwo_filterwheel)},
#endif
#ifdef FAKE_CONFORMU_IOPTRON
    {"ioptron", "filterwheel", "fake_ioptron_ieaf.h", alpacacore::DeviceType::FilterWheel, "ioptron-fake",
     "iOptron iEFW (fake, test only)", "ALPACACORE_ENABLE_IOPTRON",
     "FakeIoptronIeaf (simulated iEFW-15 over a pseudo-terminal)",
     [] { return !cu::ioptron_iefw().slave_path().empty(); }, driver_of(cu::make_ioptron_filterwheel)},
#endif
#ifdef FAKE_CONFORMU_QHY
    {"qhy", "filterwheel", "fake_qhy_cfw3.h", alpacacore::DeviceType::FilterWheel, "qhy-fake",
     "QHYCFW3 (fake, test only)", "ALPACACORE_ENABLE_QHY", "FakeQhyCfw3 (simulated CFW3 over a pseudo-terminal)",
     [] { return !cu::qhy_cfw3().slave_path().empty(); }, driver_of(cu::make_qhy_cfw3_filterwheel)},
    {"qhy", "filterwheel", "fake_qhy_sdk.h", alpacacore::DeviceType::FilterWheel, "qhy-fake",
     "QHY CFW on the camera handle (fake SDK, test only)", "ALPACACORE_ENABLE_QHY",
     "FakeQHYSDK (simulated QHYCCD SDK with a miniCam8M integrated CFW, in process)", [] { return true; },
     driver_of(cu::make_qhy_filterwheel)},
#endif
#ifdef FAKE_CONFORMU_PLAYERONE
    {"playerone", "filterwheel", "fake_playerone_pw_sdk.h", alpacacore::DeviceType::FilterWheel, "playerone-fake",
     "Player One Phoenix (fake SDK, test only)", "ALPACACORE_ENABLE_PLAYERONE",
     "FakePlayerOnePWSDK (simulated Phoenix wheel SDK, in process)", [] { return true; },
     driver_of(cu::make_playerone_filterwheel)},
#endif
#ifdef FAKE_CONFORMU_WANDERERASTRO
    {"wandererastro", "filterwheel", "fake_serial_streamer.h", alpacacore::DeviceType::FilterWheel,
     "wandererastro-fake", "WandererAstro SFW (fake, test only)", "ALPACACORE_ENABLE_WANDERERASTRO",
     "FakeSerialStreamer (a streamed SFW status frame over a pseudo-terminal)",
     [] { return !cu::wandererastro_sfw().slave_path().empty(); }, driver_of(cu::make_wandererastro_filterwheel)},
#endif
#ifdef FAKE_CONFORMU_ZWO
    {"zwo", "rotator", "fake_zwo_caa_sdk.h", alpacacore::DeviceType::Rotator, "zwo-fake",
     "ZWO CAA (fake SDK, test only)", "ALPACACORE_ENABLE_ZWO", "FakeZWOCAASDK (simulated CAA SDK, in process)",
     [] { return true; }, driver_of(cu::make_zwo_rotator)},
#endif
#ifdef FAKE_CONFORMU_ONSTEP
    {"onstep", "rotator", "fake_mount_server.h", alpacacore::DeviceType::Rotator, "onstep-fake",
     "OnStepX rotator (fake controller, test only)", "ALPACACORE_ENABLE_ONSTEP",
     "the OnStepX controller model of onstep_controller_model.h (rotator, over loopback TCP)",
     [] { return cu::onstep_controller_host().server.ok(); }, driver_of(cu::make_onstep_rotator)},
#endif
#ifdef FAKE_CONFORMU_IOPTRON
    {"ifr", "rotator", "fake_ioptron_ifr.h", alpacacore::DeviceType::Rotator, "ifr-fake",
     "iOptron iFR rotator (fake, test only)", "ALPACACORE_ENABLE_IOPTRON",
     "FakeIoptronIfr (simulated iFR over a pseudo-terminal)", [] { return !cu::ioptron_ifr().slave_path().empty(); },
     driver_of(cu::make_ifr_rotator)},
#endif
#ifdef FAKE_CONFORMU_WANDERERASTRO
    {"wandererastro", "rotator", "fake_wandererastro_rotator.h", alpacacore::DeviceType::Rotator, "wandererastro-fake",
     "WandererAstro WandererRotator Mini (fake, test only)", "ALPACACORE_ENABLE_WANDERERASTRO",
     "FakeWandererRotator (a simulated WandererRotator Mini over a pseudo-terminal)",
     [] { return !cu::wandererastro_rotator().slave_path().empty(); }, driver_of(cu::make_wandererastro_rotator)},
#endif
#ifdef FAKE_CONFORMU_PEGASUSASTRO
    {"pegasusastro", "rotator", "fake_pegasusastro_falcon.h", alpacacore::DeviceType::Rotator, "pegasusastro-fake",
     "Pegasus Astro Falcon Rotator v2 (fake, test only)", "ALPACACORE_ENABLE_PEGASUSASTRO",
     "FakePegasusFalcon (a simulated Falcon Rotator v2 over a pseudo-terminal)",
     [] { return !cu::pegasusastro_falcon().slave_path().empty(); }, driver_of(cu::make_pegasusastro_rotator)},
#endif
#ifdef FAKE_CONFORMU_ALNITAK
    {"alnitak", "covercalibrator", "fake_alnitak_flatpanel.h", alpacacore::DeviceType::CoverCalibrator, "alnitak-fake",
     "Alnitak Flip-Flat (fake, test only)", "ALPACACORE_ENABLE_ALNITAK",
     "FakeAlnitakFlatPanel (simulated ArduinoFlatBox firmware over a pseudo-terminal)",
     [] { return !cu::alnitak_flatpanel().slave_path().empty(); }, driver_of(cu::make_alnitak_flatpanel)},
#endif
#ifdef FAKE_CONFORMU_DEEPSKYDAD
    {"deepskydad", "covercalibrator", "fake_deepskydad_flatpanel.h", alpacacore::DeviceType::CoverCalibrator,
     "deepskydad-fake", "Deep Sky Dad FP2 (fake, test only)", "ALPACACORE_ENABLE_DEEPSKYDAD",
     "FakeDeepSkyDadFlatPanel (simulated FP2 firmware over a pseudo-terminal)",
     [] { return !cu::deepskydad_flatpanel().slave_path().empty(); }, driver_of(cu::make_deepskydad_flatpanel)},
#endif
#ifdef FAKE_CONFORMU_GEMINI
    {"gemini", "covercalibrator", "fake_gemini_flatpanel.h", alpacacore::DeviceType::CoverCalibrator, "gemini-fake",
     "Gemini Flat Panel Pro (fake, test only)", "ALPACACORE_ENABLE_GEMINI",
     "FakeGeminiFlatPanel (simulated Motorized Flat Panel V3 firmware over a pseudo-terminal)",
     [] { return !cu::gemini_flatpanel().slave_path().empty(); }, driver_of(cu::make_gemini_flatpanel_pro)},
    {"gemini", "covercalibrator", "fake_gemini_flatpanel_rev2.h", alpacacore::DeviceType::CoverCalibrator,
     "gemini-fake", "Gemini Automatic FlatPanel v2 (fake, test only)", "ALPACACORE_ENABLE_GEMINI",
     "FakeGeminiFlatPanelRev2 (simulated Astro Automatic FlatPanel v2 firmware over a pseudo-terminal)",
     [] { return !cu::gemini_flatpanel_rev2().slave_path().empty(); }, driver_of(cu::make_gemini_flatpanel_v2)},
    {"gemini", "covercalibrator", "fake_gemini_flatpanel_lite.h", alpacacore::DeviceType::CoverCalibrator,
     "gemini-fake", "Gemini Flat Panel Cover Lite (fake, test only)", "ALPACACORE_ENABLE_GEMINI",
     "FakeGeminiFlatPanelLite (simulated Astro Flat Panel Cover Lite firmware over a pseudo-terminal)",
     [] { return !cu::gemini_flatpanel_lite().slave_path().empty(); }, driver_of(cu::make_gemini_flatpanel_lite)},
#endif
#ifdef FAKE_CONFORMU_REMOTEALPACA
    {"remotealpaca", "covercalibrator", "fake_http_client.h", alpacacore::DeviceType::CoverCalibrator,
     "remotealpaca-fake", "Remote Alpaca CoverCalibrator (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca CoverCalibrator device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_covercalibrator)},
#endif
#ifdef FAKE_CONFORMU_WANDERERASTRO
    {"wandererastro", "covercalibrator", "fake_serial_streamer.h", alpacacore::DeviceType::CoverCalibrator,
     "wandererastro-fake", "WandererAstro WandererCover V4 Pro (fake, test only)", "ALPACACORE_ENABLE_WANDERERASTRO",
     "FakeSerialStreamer (a streamed WandererCover status frame over a pseudo-terminal)",
     [] { return !cu::wandererastro_cover().slave_path().empty(); }, driver_of(cu::make_wandererastro_covercalibrator)},
#endif
#ifdef FAKE_CONFORMU_WANDERERASTRO
    {"wandererastro", "switch", "fake_serial_streamer.h", alpacacore::DeviceType::Switch, "wandererastro-fake",
     "WandererAstro WandererBox Pro V3 (fake, test only)", "ALPACACORE_ENABLE_WANDERERASTRO",
     "FakeSerialStreamer (a streamed WandererBox status frame over a pseudo-terminal)",
     [] { return !cu::wandererastro_box().slave_path().empty(); }, driver_of(cu::make_wandererastro_box_switch)},
#endif
#ifdef FAKE_CONFORMU_REMOTEALPACA
    {"remotealpaca", "switch", "fake_http_client.h", alpacacore::DeviceType::Switch, "remotealpaca-fake",
     "Remote Alpaca Switch (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca Switch device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_switch)},
#endif
#ifdef FAKE_CONFORMU_ONSTEP
    {"onstep", "switch", "fake_mount_server.h", alpacacore::DeviceType::Switch, "onstep-fake",
     "OnStepX auxiliary features (fake controller, test only)", "ALPACACORE_ENABLE_ONSTEP",
     "the OnStepX controller model of onstep_controller_model.h (auxiliary features, over loopback TCP)",
     [] { return cu::onstep_controller_host().server.ok(); }, driver_of(cu::make_onstep_switch)},
#endif
#if defined(FAKE_CONFORMU_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
    {"ioptron", "switch", "fake_ioptron_gpio.h", alpacacore::DeviceType::Switch, "ioptron-fake",
     "iOptron iMate PowerBox (fake GPIO, test only)", "ALPACACORE_ENABLE_IOPTRON",
     "FakeIoptronGpio (simulated iMate GPIO lines, in process)", [] { return true; },
     driver_of(cu::make_ioptron_switch)},
#endif
#ifdef FAKE_CONFORMU_GEMINI
    {"gemini", "switch", "fake_gemini_pdh.h", alpacacore::DeviceType::Switch, "gemini-fake",
     "Gemini Power & Data Hub (fake, test only)", "ALPACACORE_ENABLE_GEMINI",
     "FakeGeminiPdh (simulated Power & Data Hubs Advanced 3 over a pseudo-terminal)",
     [] { return !cu::gemini_pdh().slave_path().empty(); }, driver_of(cu::make_gemini_pdh_switch)},
#endif
#ifdef FAKE_CONFORMU_CELESTRON
    {"celestron", "switch", "fake_celestron_dew_heater.h", alpacacore::DeviceType::Switch, "celestron-fake",
     "Celestron Smart DewHeater Controller (fake, test only)", "ALPACACORE_ENABLE_CELESTRON",
     "FakeCelestronDewHeater (simulated 2x over a pseudo-terminal)",
     [] { return !cu::celestron_dew_heater().slave_path().empty(); }, driver_of(cu::make_celestron_dew_heater_switch)},
#endif
#ifdef FAKE_CONFORMU_SKYWATCHER
    {"skywatcher", "switch", "fake_skywatcher_synlink_sysfs.h", alpacacore::DeviceType::Switch, "skywatcher-fake",
     "Sky-Watcher SynLink dew heaters and sensors (fake, test only)", "ALPACACORE_ENABLE_SKYWATCHER",
     "FakeSynlinkSysfs (the SynLink's PWM, SARADC and thermal sysfs files, in process)", [] { return true; },
     driver_of(cu::make_skywatcher_switch)},
#endif
#if defined(FAKE_CONFORMU_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
    {"touptek", "switch", "fake_touptek_powerbox_sdk.h", alpacacore::DeviceType::Switch, "touptek-fake",
     "ToupTek StellaVita power box (fake, test only)", "ALPACACORE_ENABLE_TOUPTEK",
     "FakeTouptekPowerboxSDK (simulated StellaVita GPIO ports, in process)", [] { return true; },
     driver_of(cu::make_touptek_switch)},
#endif
#ifdef FAKE_CONFORMU_PLAYERONE
    {"playerone", "switch", "fake_playerone_sdk.h", alpacacore::DeviceType::Switch, "playerone-fake",
     "Player One thermal switch (fake SDK, test only)", "ALPACACORE_ENABLE_PLAYERONE",
     "FakePlayerOneSDK (a simulated Player One camera with a dew heater and fan, in process)", [] { return true; },
     driver_of(cu::make_playerone_switch)},
#endif
#ifdef FAKE_CONFORMU_TOUPTEK
    {"touptek", "switch", "fake_touptek_sdk.h", alpacacore::DeviceType::Switch, "touptek-fake",
     "ToupTek camera thermal switch (fake SDK, test only)", "ALPACACORE_ENABLE_TOUPTEK",
     "FakeToupTekSDK (a simulated cooled ToupTek camera's dew heater, fan and tail light, in process)",
     [] { return true; }, driver_of(cu::make_touptek_thermal_switch)},
    {"touptek", "filterwheel", "fake_touptek_sdk.h", alpacacore::DeviceType::FilterWheel, "touptek-fake",
     "ToupTek AFW (fake SDK, test only)", "ALPACACORE_ENABLE_TOUPTEK",
     "FakeToupTekSDK (a simulated ToupTek AFW filter wheel, in process)", [] { return true; },
     driver_of(cu::make_touptek_filterwheel)},
    {"touptek", "focuser", "fake_touptek_sdk.h", alpacacore::DeviceType::Focuser, "touptek-fake",
     "ToupTek AAF (fake SDK, test only)", "ALPACACORE_ENABLE_TOUPTEK",
     "FakeToupTekSDK (a simulated ToupTek AAF focuser, in process)", [] { return true; },
     driver_of(cu::make_touptek_focuser)},
#endif
#ifdef FAKE_CONFORMU_ZWO
    {"zwo", "switch", "fake_zwo_sdk.h", alpacacore::DeviceType::Switch, "zwo-fake",
     "ZWO Dew Heater (fake SDK, test only)", "ALPACACORE_ENABLE_ZWO",
     "FakeZWOSDK (the anti-dew heater of a simulated ASI camera, in process)", [] { return true; },
     driver_of(cu::make_zwo_dew_heater_switch)},
    {"zwo", "switch", "fake_zwo_asiair_gpiod.h", alpacacore::DeviceType::Switch, "zwo-fake",
     "ZWO ASIAIR Pro (fake GPIO chip, test only)", "ALPACACORE_ENABLE_ZWO",
     "the libgpiod stub chip of fake_zwo_asiair_gpiod.h (simulated ASIAIR Pro GPIO lines, in process)",
     [] { return true; }, driver_of(cu::make_zwo_asiair_switch)},
    {"zwo", "switch", "fake_zwo_asiair_plus_ioctl.h", alpacacore::DeviceType::Switch, "zwo-fake",
     "ZWO ASIAIR Plus RK3568 (fake kernel module, test only)", "ALPACACORE_ENABLE_ZWO",
     "the ioctl stub of fake_zwo_asiair_plus_ioctl.h (simulated pwm_gpio_compat module, in process)",
     [] { return !cu::zwo_asiair_plus_device().sysfs_root().empty(); }, driver_of(cu::make_zwo_asiair_plus_switch)},
    {"zwo", "camera", "fake_zwo_sdk.h", alpacacore::DeviceType::Camera, "zwo-fake",
     "ZWO ASI camera (fake SDK, test only)", "ALPACACORE_ENABLE_ZWO",
     "FakeZWOSDK (simulated ASI camera SDK, in process)", [] { return true; }, driver_of(cu::make_zwo_camera)},
#endif
#ifdef FAKE_CONFORMU_IOPTRON
    {"iguider", "camera", "fake_iguider_v4l2.h", alpacacore::DeviceType::Camera, "iguider-fake",
     "iOptron iGuider (fake V4L2, test only)", "ALPACACORE_ENABLE_IOPTRON",
     "FakeIGuiderV4L2 (simulated iGuider UVC camera, in process)", [] { return true; },
     driver_of(cu::make_iguider_camera)},
#endif
#ifdef FAKE_CONFORMU_QHY
    {"qhy", "camera", "fake_qhy_sdk.h", alpacacore::DeviceType::Camera, "qhy-fake", "QHY camera (fake SDK, test only)",
     "ALPACACORE_ENABLE_QHY", "FakeQHYSDK (simulated QHYCCD SDK, in process)", [] { return true; },
     driver_of(cu::make_qhy_camera)},
#endif
#ifdef FAKE_CONFORMU_PLAYERONE
    {"playerone", "camera", "fake_playerone_sdk.h", alpacacore::DeviceType::Camera, "playerone-fake",
     "Player One camera (fake SDK, test only)", "ALPACACORE_ENABLE_PLAYERONE",
     "FakePlayerOneSDK (simulated Player One camera SDK, in process)", [] { return true; },
     driver_of(cu::make_playerone_camera)},
    // The iCAM is built by the Player One driver under the Player One option (register_playerone_camera_factories()).
    {"ioptron", "camera", "fake_playerone_sdk.h", alpacacore::DeviceType::Camera, "ioptron-fake",
     "iOptron iCAM (fake Player One SDK, test only)", "ALPACACORE_ENABLE_PLAYERONE",
     "FakePlayerOneSDK (simulated iOptron iCAM178M on the Player One camera SDK, in process)", [] { return true; },
     driver_of(cu::make_ioptron_camera)},
#endif
#ifdef FAKE_CONFORMU_TOUPTEK
    {"touptek", "camera", "fake_touptek_sdk.h", alpacacore::DeviceType::Camera, "touptek-fake",
     "ToupTek camera (fake SDK, test only)", "ALPACACORE_ENABLE_TOUPTEK",
     "FakeToupTekSDK (simulated ToupTek camera SDK, in process)", [] { return true; },
     driver_of(cu::make_touptek_camera)},
#endif
#ifdef FAKE_CONFORMU_ALTAIR
    {"altair", "camera", "fake_touptek_sdk.h", alpacacore::DeviceType::Camera, "altair-fake",
     "Altair camera (fake SDK, test only)", "ALPACACORE_ENABLE_ALTAIR",
     "FakeToupTekSDK (simulated ToupTek-family SDK under the Altair driver, in process)", [] { return true; },
     driver_of(cu::make_altair_camera)},
#endif
#ifdef FAKE_CONFORMU_SVBONY
    {"svbony", "camera", "fake_svbony_sdk.h", alpacacore::DeviceType::Camera, "svbony-fake",
     "SVBONY camera (fake SDK, test only)", "ALPACACORE_ENABLE_SVBONY",
     "FakeSVBSDK (simulated SVBONY camera SDK, in process)", [] { return true; }, driver_of(cu::make_svbony_camera)},
#endif
#ifdef FAKE_CONFORMU_REMOTEALPACA
    {"remotealpaca", "camera", "fake_http_client.h", alpacacore::DeviceType::Camera, "remotealpaca-fake",
     "Remote Alpaca Camera (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca Camera device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_camera)},
    {"remotealpaca", "rotator", "fake_http_client.h", alpacacore::DeviceType::Rotator, "remotealpaca-fake",
     "Remote Alpaca Rotator (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca Rotator device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_rotator)},
    {"remotealpaca", "observingconditions", "fake_http_client.h", alpacacore::DeviceType::ObservingConditions,
     "remotealpaca-fake", "Remote Alpaca Observing Conditions (fake upstream, test only)",
     "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca ObservingConditions device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_observingconditions)},
    {"remotealpaca", "safetymonitor", "fake_http_client.h", alpacacore::DeviceType::SafetyMonitor, "remotealpaca-fake",
     "Remote Alpaca SafetyMonitor (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca SafetyMonitor device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_safetymonitor)},
    {"remotealpaca", "filterwheel", "fake_http_client.h", alpacacore::DeviceType::FilterWheel, "remotealpaca-fake",
     "Remote Alpaca FilterWheel (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca FilterWheel device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_filterwheel)},
#endif
#ifdef FAKE_CONFORMU_REMOTEALPACA
    {"remotealpaca", "dome", "fake_http_client.h", alpacacore::DeviceType::Dome, "remotealpaca-fake",
     "Remote Alpaca Dome (fake upstream, test only)", "ALPACACORE_ENABLE_REMOTEALPACA",
     "AlpacaUpstreamScript over FakeHttpClient (a scripted upstream Alpaca Dome device, in process)",
     [] { return true; }, driver_of(cu::make_remotealpaca_dome)},
#endif
#ifdef FAKE_CONFORMU_JACKERY
    {"jackery", "safetymonitor", "fake_jackery_ble.h", alpacacore::DeviceType::SafetyMonitor, "jackery-fake",
     "Jackery SafetyMonitor (fake power station, test only)", "ALPACACORE_ENABLE_JACKERY",
     "FakeJackeryUnit over FakeJackeryBle (scripted Explorer 1000 v2 with real RC4/CRC/paged replies)",
     [] { return true; }, driver_of(cu::make_jackery_safetymonitor)},
    {"jackery", "switch", "fake_jackery_ble.h", alpacacore::DeviceType::Switch, "jackery-fake",
     "Jackery Switch (fake power station, test only)", "ALPACACORE_ENABLE_JACKERY",
     "FakeJackeryUnit over FakeJackeryBle (scripted Explorer 1000 v2 with real RC4/CRC/paged replies)",
     [] { return true; }, driver_of(cu::make_jackery_switch)},
#endif
#ifdef FAKE_CONFORMU_WEEWX
    {"weewx", "observingconditions", "fake_http_client.h", alpacacore::DeviceType::ObservingConditions, "weewx-fake",
     "WeeWX Observing Conditions (fake feed, test only)", "ALPACACORE_ENABLE_WEEWX",
     "FakeHttpClient (a scripted WeeWX JSON feed with seven sensors, in process)", [] { return true; },
     driver_of(cu::make_weewx_observingconditions)},
#endif
#ifdef FAKE_CONFORMU_OPENMETEO
    {"openmeteo", "observingconditions", "fake_http_client.h", alpacacore::DeviceType::ObservingConditions,
     "openmeteo-fake", "Open-Meteo Observing Conditions (fake reply, test only)", "ALPACACORE_ENABLE_OPENMETEO",
     "FakeHttpClient (a scripted Open-Meteo reply with nine sensors, in process)", [] { return true; },
     driver_of(cu::make_openmeteo_observingconditions)},
#endif
#ifdef FAKE_CONFORMU_OPENWEATHER
    {"openweather", "observingconditions", "fake_http_client.h", alpacacore::DeviceType::ObservingConditions,
     "openweather-fake", "OpenWeather Observing Conditions (fake reply, test only)", "ALPACACORE_ENABLE_OPENWEATHER",
     "FakeHttpClient (a scripted OpenWeather Current Weather reply with nine sensors, in process)", [] { return true; },
     driver_of(cu::make_openweather_observingconditions)},
#endif
#ifdef FAKE_CONFORMU_PRIMALUCELAB
    {"primalucelab", "observingconditions", "fake_primalucelab_ecco.h", alpacacore::DeviceType::ObservingConditions,
     "primalucelab-fake", "PrimaLuceLab ECCO2 Observing Conditions (fake, test only)", "ALPACACORE_ENABLE_PRIMALUCELAB",
     "FakePrimaLuceLabEcco (simulated ECCO2 over a pseudo-terminal)",
     [] { return !cu::primalucelab_ecco().slave_path().empty(); },
     driver_of(cu::make_primalucelab_ecco_observingconditions)},
#endif
#ifdef FAKE_CONFORMU_SVBONY_POWER
    {"svbony", "switch", "fake_svbony_sv241.h", alpacacore::DeviceType::Switch, "svbony-fake",
     "SVBONY SV241 Pro power box (fake, test only)", "ALPACACORE_ENABLE_SVBONY_POWER",
     "FakeSvbonySv241 (simulated SV241 Pro over a pseudo-terminal)",
     [] { return !cu::svbony_sv241().slave_path().empty(); }, driver_of(cu::make_svbony_sv241_switch)},
#endif
#ifdef FAKE_CONFORMU_GPHOTO
    {"gphoto", "camera", "fake_gphoto_sdk.h", alpacacore::DeviceType::Camera, "gphoto-fake",
     "GPhoto camera (fake libgphoto2, test only)", "ALPACACORE_ENABLE_GPHOTO",
     "FakeGPhotoSDK and FakeRawDecoder (a simulated Nikon D5300, in process)", [] { return true; },
     driver_of(cu::make_gphoto_camera)},
#endif
};

const ConformuHost* find_host(std::string_view vendor, std::string_view device_type, std::string_view fake_header) {
    for (const auto& host : kHosts) {
        if (host.vendor == vendor && host.device_type == device_type && host.fake_header == fake_header) return &host;
    }
    return nullptr;
}

catalog::Schema make_schema(const ConformuHost& host) {
    catalog::Schema schema;
    schema.key = catalog::DeviceKey{host.descriptor_vendor, host.type};
    schema.display_name = host.display_name;
    schema.build_option = host.build_option;
    return schema;  // fields: empty span
}

catalog::Factory make_factory(const ConformuHost& host) {
    catalog::Factory factory;
    factory.key = catalog::DeviceKey{host.descriptor_vendor, host.type};
    factory.create = [&host](const catalog::DeviceConfig&,
                             int device_number) -> std::unique_ptr<alpacacore::AlpacaDriver> {
        return host.make(device_number);
    };
    return factory;
}

int usage() {
    std::cerr << "usage: fake_conformu_server <http-port> <vendor> <deviceType> <fakeHeader>\n"
                 "       fake_conformu_server --describe <vendor> <deviceType> <fakeHeader>\n";
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 5) return usage();
    const std::string_view first = argv[1];
    const ConformuHost* host = find_host(argv[2], argv[3], argv[4]);
    if (host == nullptr) {
        std::cerr << "no ConformU host for {" << argv[2] << ", " << argv[3] << ", " << argv[4]
                  << "}: add one to kHosts in AlpacaHTTP/tests/fake_conformu_server.cpp\n";
        return 2;
    }
    if (first == "--describe") {
        std::cout << host->description << std::endl;
        return 0;
    }
    const int port = std::atoi(argv[1]);
    if (port <= 0 || port > 65535) return usage();
    if (!host->ready()) {
        std::cerr << "the fake for {" << argv[2] << ", " << argv[3] << ", " << argv[4] << "} did not start\n";
        return 1;
    }

    alpacahttp::Config config;
    config.set_http_port(static_cast<std::uint16_t>(port));
    config.set_discovery_enabled(false);
    config.set_server_name("FakeConformU");
    // ConformU's protocol check runs from one address and leaves connections open until the server's idle limit, so a
    // fast fake mount can bring it over the default cap, and the refused requests fail the check.
    config.set_max_connections_per_ip(0);

    alpacahttp::Server server(config);
    auto& router = server.router_for_test();
    router.catalog().add(make_schema(*host));
    router.catalog().add(make_factory(*host));

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    server.start_async();
    std::cout << "fake ConformU server for " << argv[2] << " " << argv[3] << " on port " << port << std::endl;
    while (g_stop == 0 && server.is_running()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    server.stop();
    // Destroy the driver while its fake still exists. Both are statics: the registry is built before the fake, so it
    // is destroyed after it, and the destructor of a driver that is still connected would call a dead fake (#4305).
    alpacacore::management::DeviceRegistry::instance().clear();
    return 0;
}
