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

// Test-only: each cover calibrator driver over its roster fake, for the fake ConformU server
// (fake_conformu_server.cpp, #2078 slice 6). One factory per kFakeConnectableRoster cover calibrator row, each guarded
// by the FAKE_CONFORMU_<VENDOR> macro the server's CMake sets when that vendor is built. Each fake is a function-local
// static, built when its row is served, so it outlives every driver the server builds. It lives here, not in
// AlpacaHTTP, so the vendor headers stay out of AlpacaHTTP (scripts/check_layering.py).

#include <alpacacore/covercalibrator_driver.h>

#include <chrono>
#include <memory>

#ifdef FAKE_CONFORMU_ALNITAK
#include <alpacacore/vendor/alnitak/alnitak_covercalibrator_driver.h>

#include "fake_alnitak_flatpanel.h"
#endif
#ifdef FAKE_CONFORMU_DEEPSKYDAD
#include <alpacacore/vendor/deepskydad/deepskydad_covercalibrator_driver.h>

#include "fake_deepskydad_flatpanel.h"
#endif
#ifdef FAKE_CONFORMU_PRIMALUCELAB
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>

#include "fake_primalucelab_alto.h"
#include "fake_primalucelab_giotto.h"
#endif
#ifdef FAKE_CONFORMU_GEMINI
#include <alpacacore/vendor/gemini/gemini_flatpanel_driver.h>

#include "fake_gemini_flatpanel.h"
#include "fake_gemini_flatpanel_lite.h"
#include "fake_gemini_flatpanel_rev2.h"
#endif
#ifdef FAKE_CONFORMU_WANDERERASTRO
#include <alpacacore/vendor/wandererastro/wandererastro_covercalibrator_driver.h>

#include "fake_serial_streamer.h"
#endif

#ifdef FAKE_CONFORMU_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_covercalibrator_driver.h>

#include "alpaca_upstream_script.h"
#endif

namespace alpacacore::test::conformu {

#ifdef FAKE_CONFORMU_REMOTEALPACA
inline std::unique_ptr<CoverCalibratorDriver> make_remotealpaca_covercalibrator(int device_number) {
    static AlpacaUpstreamScript upstream(AlpacaUpstreamScript::Kind::CoverCalibrator);
    static FakeHttpClient http;
    static const bool installed = [] {
        upstream.set_cover_completion_clock(util::default_task_clock());
        upstream.install(http);
        return true;
    }();
    (void)installed;
    vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 32323;
    return vendor::remotealpaca::create_remotealpaca_covercalibrator(device_number, config, http.client(), {},
                                                                     util::default_task_clock());
}
#endif

#ifdef FAKE_CONFORMU_ALNITAK
// The ArduinoFlatBox cover takes about 15 s at the speed its sketch sets (not measured on a unit), so it takes that
// long here too: a move over before ConformU can see it would make it judge the cover synchronous.
inline constexpr std::chrono::milliseconds kAlnitakCoverTravel{15000};
inline FakeAlnitakFlatPanel& alnitak_flatpanel() {
    static FakeAlnitakFlatPanel fake;
    static const bool configured = [] {
        fake.set_move_time(kAlnitakCoverTravel);
        return true;
    }();
    (void)configured;
    return fake;
}
inline std::unique_ptr<CoverCalibratorDriver> make_alnitak_flatpanel(int device_number) {
    return vendor::alnitak::create_alnitak_covercalibrator(device_number, alnitak_flatpanel().slave_path());
}
#endif

#ifdef FAKE_CONFORMU_DEEPSKYDAD
// The FP2 flap travels in 11 s on the real panel (AlpacaCore/conformu/DeepSkyDad/FP2/), so it takes that long here
// too: a move over before ConformU can see it would make it judge the cover synchronous.
inline constexpr std::chrono::milliseconds kDeepSkyDadCoverTravel{11000};
inline FakeDeepSkyDadFlatPanel& deepskydad_flatpanel() {
    static FakeDeepSkyDadFlatPanel fake;
    static const bool configured = [] {
        fake.set_move_time(kDeepSkyDadCoverTravel);
        return true;
    }();
    (void)configured;
    return fake;
}
inline std::unique_ptr<CoverCalibratorDriver> make_deepskydad_flatpanel(int device_number) {
    return vendor::deepskydad::create_deepskydad_covercalibrator(device_number, deepskydad_flatpanel().slave_path());
}
#endif

#ifdef FAKE_CONFORMU_PRIMALUCELAB
// The ALTO's travel time is not measured yet; 20 status polls (about 10 s at the driver's 500 ms poll) keep the move
// visible to ConformU, which would otherwise judge the cover synchronous.
inline constexpr int kPrimaLuceAltoTravelPolls = 20;
inline FakePrimaLuceAlto& primalucelab_alto() {
    static FakePrimaLuceAlto fake;
    static const bool configured = [] {
        fake.set_polls(kPrimaLuceAltoTravelPolls);
        return true;
    }();
    (void)configured;
    return fake;
}
inline std::unique_ptr<CoverCalibratorDriver> make_primalucelab_alto(int device_number) {
    return vendor::primalucelab::create_primalucelab_alto(device_number, primalucelab_alto().slave_path());
}
// The fake fades as the rig's GIOTTO 150 does, for one poll (about 0.5 s): ConformU sees CalibratorOn go
// NotReady, then Ready, with no knob.
inline FakePrimaLuceGiotto& primalucelab_giotto() {
    static FakePrimaLuceGiotto fake;
    return fake;
}
inline std::unique_ptr<CoverCalibratorDriver> make_primalucelab_giotto(int device_number) {
    return vendor::primalucelab::create_primalucelab_giotto(device_number, primalucelab_giotto().slave_path());
}
#endif

#ifdef FAKE_CONFORMU_GEMINI
// The Motorized Flat Panel V3 (Pro) firmware, fake_gemini_flatpanel.h's default. The real panel acks an open or
// close only once the cover has travelled (about 10 s), so the cover takes that long here too; without it the move is
// over before ConformU can see it, and it judges the cover synchronous.
inline constexpr std::chrono::milliseconds kGeminiCoverTravel{10000};
inline FakeGeminiFlatPanel& gemini_flatpanel() {
    static FakeGeminiFlatPanel fake;
    static const bool configured = [] {
        fake.set_reply_delay(">O#", kGeminiCoverTravel);
        fake.set_reply_delay(">C#", kGeminiCoverTravel);
        return true;
    }();
    (void)configured;
    return fake;
}
inline std::unique_ptr<CoverCalibratorDriver> make_gemini_flatpanel_pro(int device_number) {
    return vendor::gemini::create_gemini_flatpanel_pro(device_number, gemini_flatpanel().slave_path());
}
// The Astro Automatic FlatPanel v2 (Rev2) firmware. Its cover acks an open or close at the end of travel too, which
// ConformU timed at 12.6 s on the real panel (AlpacaCore/conformu/Gemini/Astro Automatic FlatPanel v2/).
inline constexpr std::chrono::milliseconds kGeminiRev2CoverTravel{12000};
inline FakeGeminiFlatPanelRev2& gemini_flatpanel_rev2() {
    static FakeGeminiFlatPanelRev2 fake;
    static const bool configured = [] {
        fake.set_reply_delay(">O#", kGeminiRev2CoverTravel);
        fake.set_reply_delay(">C#", kGeminiRev2CoverTravel);
        return true;
    }();
    (void)configured;
    return fake;
}
inline std::unique_ptr<CoverCalibratorDriver> make_gemini_flatpanel_v2(int device_number) {
    return vendor::gemini::create_gemini_flatpanel_v2(device_number, gemini_flatpanel_rev2().slave_path());
}
// The Astro Flat Panel Cover Lite firmware: light only, so there is no cover travel to model.
inline FakeGeminiFlatPanelLite& gemini_flatpanel_lite() {
    static FakeGeminiFlatPanelLite fake;
    return fake;
}
inline std::unique_ptr<CoverCalibratorDriver> make_gemini_flatpanel_lite(int device_number) {
    return vendor::gemini::create_gemini_flatpanel(device_number, gemini_flatpanel_lite().slave_path());
}
#endif

#ifdef FAKE_CONFORMU_WANDERERASTRO
// The WandererCover V4 Pro status frame of the WandererAstro cover tests (close angle 10.0, open angle 270.0, the
// cover closed, brightness 0), streamed every 300 ms. Cover mode: the angle follows an open or close command at 20
// degrees a second, as the bench cover does (ConformU on the V4 Pro: an open or close took 12.5 s, 250 degrees to
// within the driver's 10 degree tolerance). The brightness field follows the light commands.
inline constexpr double kWandererCoverDegPerSecond = 20.0;
inline FakeSerialStreamer& wandererastro_cover() {
    static FakeSerialStreamer streamer("WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n",
                                       std::chrono::milliseconds(300), std::chrono::milliseconds(0),
                                       std::chrono::milliseconds(0), kWandererCoverDegPerSecond);
    return streamer;
}
inline std::unique_ptr<CoverCalibratorDriver> make_wandererastro_covercalibrator(int device_number) {
    return vendor::wandererastro::create_wandererastro_covercalibrator(device_number,
                                                                       wandererastro_cover().slave_path());
}
#endif

}  // namespace alpacacore::test::conformu
