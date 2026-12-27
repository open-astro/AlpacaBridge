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

// Test-only: each switch driver over its roster fake, for the fake ConformU server (fake_conformu_server.cpp, #2078
// slice 6). One factory per kFakeConnectableRoster switch row, each guarded by the FAKE_CONFORMU_<VENDOR> macro the
// server's CMake sets when that vendor is built. Each fake is a function-local static, built when its row is served,
// so it outlives every driver the server builds. It lives here, not in AlpacaHTTP, so the vendor headers stay out of
// AlpacaHTTP (scripts/check_layering.py). The iOptron and ToupTek power boxes are compiled only with libgpiod, so their
// factories also wait for the ALPACACORE_IOPTRON_POWERBOX and ALPACACORE_TOUPTEK_STELLAVITA macros the build sets then.
// The ZWO build always needs libgpiod; its two ASIAIR switches run their real backends over the libgpiod and ioctl()
// stubs that zwo_asiair_stubs.cpp, compiled into the server, defines.

#include <alpacacore/switch_driver.h>

#include <chrono>
#include <memory>

#ifdef FAKE_CONFORMU_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_switch_driver.h>

#include "alpaca_upstream_script.h"
#endif
#ifdef FAKE_CONFORMU_JACKERY
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/jackery/jackery_switch_driver.h>

#include "conformu_observingconditions_factories.h"  // jackery_unit(): one power station serves both devices
#include "fake_jackery_ble.h"
#endif
#ifdef FAKE_CONFORMU_ZWO
#include <alpacacore/vendor/zwo/zwo_asiair_plus_switch_driver.h>
#include <alpacacore/vendor/zwo/zwo_asiair_switch_driver.h>
#include <alpacacore/vendor/zwo/zwo_switch_driver.h>

#include "fake_zwo_asiair_gpiod.h"
#include "fake_zwo_asiair_plus_ioctl.h"
#include "fake_zwo_sdk.h"
#endif
#ifdef FAKE_CONFORMU_ONSTEP
#include <alpacacore/vendor/onstep/onstep_switch_driver.h>

#include "conformu_focuser_factories.h"  // onstep_controller_host(): one controller serves focuser, rotator, switch
#include "onstep_controller_model.h"
#endif
#if defined(FAKE_CONFORMU_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
#include <alpacacore/vendor/ioptron/ioptron_switch_driver.h>

#include "fake_ioptron_gpio.h"
#endif
#ifdef FAKE_CONFORMU_SKYWATCHER
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/skywatcher/skywatcher_synlink_switch_driver.h>

#include "fake_skywatcher_synlink_sysfs.h"
#endif
#ifdef FAKE_CONFORMU_GEMINI
#include <alpacacore/vendor/gemini/gemini_pdh_switch_driver.h>

#include "fake_gemini_pdh.h"
#endif
#ifdef FAKE_CONFORMU_CELESTRON
#include <alpacacore/vendor/celestron/celestron_dew_heater_switch_driver.h>

#include "fake_celestron_dew_heater.h"
#endif
#ifdef FAKE_CONFORMU_WANDERERASTRO
#include <alpacacore/vendor/wandererastro/wandererastro_box_switch_driver.h>

#include "fake_serial_streamer.h"
#endif
#ifdef FAKE_CONFORMU_SVBONY_POWER
#include <alpacacore/vendor/svbony/svbony_sv241_switch_driver.h>

#include "fake_svbony_sv241.h"
#endif
#ifdef FAKE_CONFORMU_PLAYERONE
#include <alpacacore/util/thermal_camera_choice.h>
#include <alpacacore/vendor/playerone/playerone_switch_driver.h>

#include "fake_playerone_sdk.h"
#endif
#if defined(FAKE_CONFORMU_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
#include <alpacacore/vendor/touptek/touptek_switch_driver.h>

#include "fake_touptek_powerbox_sdk.h"
#endif
#ifdef FAKE_CONFORMU_TOUPTEK
#include <alpacacore/vendor/touptek/touptek_thermal_switch_driver.h>

#include "fake_touptek_sdk.h"
#include "locked_touptek_sdk.h"
#endif

namespace alpacacore::test::conformu {

#ifdef FAKE_CONFORMU_REMOTEALPACA
inline std::unique_ptr<SwitchDriver> make_remotealpaca_switch(int device_number) {
    static AlpacaUpstreamScript upstream(AlpacaUpstreamScript::Kind::Switch);
    static FakeHttpClient http;
    static const bool installed = [] {
        upstream.set_switch_clock(util::default_task_clock());
        upstream.install(http);
        return true;
    }();
    (void)installed;
    vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 32323;
    return vendor::remotealpaca::create_remotealpaca_switch(device_number, config, http.client(), {},
                                                            util::default_task_clock());
}
#endif

#ifdef FAKE_CONFORMU_ZWO
// The dew heater of the fake ASI camera (its AntiDewHeater control), through the dew heater's own SDK seam.
inline vendor::zwo::ZWOSdkDewHeaterSdk& zwo_dew_heater_sdk() {
    static FakeZWOSDK sdk;
    static vendor::zwo::ZWOSdkDewHeaterSdk dew_sdk{sdk};
    return dew_sdk;
}
inline std::unique_ptr<SwitchDriver> make_zwo_dew_heater_switch(int device_number) {
    return vendor::zwo::create_zwo_dew_heater_switch_by_index(device_number, 0, zwo_dew_heater_sdk());
}

// The ASIAIR Pro over the libgpiod stub chip, every line high as the stock boot leaves it.
inline std::unique_ptr<SwitchDriver> make_zwo_asiair_switch(int device_number) {
    static const bool booted = [] {
        stub_reset_levels(1);
        return true;
    }();
    (void)booted;
    return vendor::zwo::create_zwo_asiair_switch(device_number, stub_asiair_pro_config());
}

// The ASIAIR Plus (RK3568) over the ioctl stub playing pwm_gpio_compat, the OpenAstro image's module: the harsher of
// the two stub modules, which refuses every command the GPIO path must not send.
inline StubDeviceFile& zwo_asiair_plus_device() {
    static StubDeviceFile device(compat_device());
    return device;
}
inline std::unique_ptr<SwitchDriver> make_zwo_asiair_plus_switch(int device_number) {
    auto config = vendor::zwo::default_asiair_plus_rk3568_config();
    config.device_path = zwo_asiair_plus_device().path;
    return vendor::zwo::create_zwo_asiair_plus_switch(device_number, config, zwo_asiair_plus_device().sysfs_root());
}
#endif

#ifdef FAKE_CONFORMU_ONSTEP
inline std::unique_ptr<SwitchDriver> make_onstep_switch(int device_number) {
    return vendor::onstep::create_onstep_switch(device_number,
                                                onstep_controller::endpoint(onstep_controller_host().server.port()));
}
#endif

#if defined(FAKE_CONFORMU_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
inline FakeIoptronGpio& ioptron_gpio() {
    static FakeIoptronGpio gpio;
    return gpio;
}
inline std::unique_ptr<SwitchDriver> make_ioptron_switch(int device_number) {
    // The wall clock, not the bundle's virtual one: ConformU waits in real time.
    return vendor::ioptron::create_ioptron_switch(device_number, vendor::ioptron::default_imate_powerbox_config(),
                                                  ioptron_gpio().gpio);
}
#endif

#ifdef FAKE_CONFORMU_GEMINI
inline FakeGeminiPdh& gemini_pdh() {
    static FakeGeminiPdh fake;
    return fake;
}
inline std::unique_ptr<SwitchDriver> make_gemini_pdh_switch(int device_number) {
    return vendor::gemini::create_gemini_pdh_switch(device_number, gemini_pdh().slave_path());
}
#endif

#ifdef FAKE_CONFORMU_CELESTRON
inline FakeCelestronDewHeater& celestron_dew_heater() {
    static FakeCelestronDewHeater fake;
    // Both rings have their thermistor: a missing one raises on its id.
    [[maybe_unused]] static const bool ringed = [] {
        fake.set_thermistor(1, true);
        return true;
    }();
    return fake;
}
inline std::unique_ptr<SwitchDriver> make_celestron_dew_heater_switch(int device_number) {
    return vendor::celestron::create_celestron_dew_heater_switch(device_number, celestron_dew_heater().slave_path());
}
#endif

#if defined(FAKE_CONFORMU_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
inline FakeTouptekPowerbox& touptek_powerbox() {
    static FakeTouptekPowerbox box;
    return box;
}
inline std::unique_ptr<SwitchDriver> make_touptek_switch(int device_number) {
    // The wall clock, not the bundle's virtual one: ConformU waits in real time.
    return vendor::touptek::create_touptek_switch(device_number, vendor::touptek::default_stellavita_config(),
                                                  touptek_powerbox().gpio);
}
#endif

#ifdef FAKE_CONFORMU_SKYWATCHER
// The SynLink's dew heaters and sensors over an in-process sysfs, with the probe in the sensor port. The wall clock,
// not a virtual one: ConformU waits in real time.
inline std::unique_ptr<SwitchDriver> make_skywatcher_switch(int device_number) {
    static FakeSynlinkSysfs sysfs;
    return vendor::skywatcher::create_synlink_switch(device_number, vendor::skywatcher::SynlinkSwitchConfig{}, sysfs,
                                                     util::default_task_clock());
}
#endif

#ifdef FAKE_CONFORMU_PLAYERONE
// The fake's default camera with a dew heater and a fan (0-100 percent each), bound by Auto as the one camera that
// has them. Its own SDK instance: the server serves one row, so it never shares a camera with the camera row.
inline FakePlayerOneSDK& playerone_thermal_sdk() {
    static FakePlayerOneSDK sdk;
    [[maybe_unused]] static const bool thermal = [] {
        sdk.set_thermal_controls(true, true);
        return true;
    }();
    return sdk;
}
inline std::unique_ptr<SwitchDriver> make_playerone_switch(int device_number) {
    return vendor::playerone::create_playerone_switch(device_number, util::kAutoThermalCamera, "",
                                                      playerone_thermal_sdk());
}
#endif

#ifdef FAKE_CONFORMU_TOUPTEK
// One cooled camera on the fake ToupTek SDK, behind the per-call lock: dew heater 0..10, fan 0..3 and the tail light,
// bound by index 0. The cooler stays off, so the fan interlock (#1993) never refuses a fan-off write.
struct ToupTekThermalHost {
    FakeToupTekSDK fake;
    LockedToupTekSDK sdk{fake};
    ToupTekThermalHost() { fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One")); }
};
inline ToupTekThermalHost& touptek_thermal_host() {
    static ToupTekThermalHost host;
    return host;
}
inline std::unique_ptr<SwitchDriver> make_touptek_thermal_switch(int device_number) {
    return vendor::touptek::create_touptek_thermal_switch(device_number, 0, touptek_thermal_host().sdk);
}
#endif

#ifdef FAKE_CONFORMU_WANDERERASTRO
// The WandererBox Pro V3 status frame of the WandererAstro box tests with its three probes connected (a missing one
// raises on its id), streamed every 500 ms. The box mode is on: the driver serves what the frames say about an output.
inline FakeSerialStreamer& wandererastro_box() {
    static FakeSerialStreamer streamer(
        "ZXWBProV3A20250410A12.50A13.50A14.50A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n",
        std::chrono::milliseconds(500), std::chrono::milliseconds(0), std::chrono::milliseconds(0), 0.0, true);
    return streamer;
}
inline std::unique_ptr<SwitchDriver> make_wandererastro_box_switch(int device_number) {
    return vendor::wandererastro::create_wandererastro_box_switch(device_number, wandererastro_box().slave_path());
}
#endif

#ifdef FAKE_CONFORMU_SVBONY_POWER
// The SV241 Pro over a pseudo-terminal: writes apply and read back, the six sensors read their default raw values.
inline FakeSvbonySv241& svbony_sv241() {
    static FakeSvbonySv241 box;
    return box;
}
inline std::unique_ptr<SwitchDriver> make_svbony_sv241_switch(int device_number) {
    return vendor::svbony::create_svbony_sv241_switch(device_number, svbony_sv241().slave_path());
}
#endif

#ifdef FAKE_CONFORMU_JACKERY
// The Jackery gauges over the same scripted unit as the SafetyMonitor (jackery_unit() in
// conformu_observingconditions_factories.h): six read-only gauges from its default status; the poll runs on the real
// task clock every 5 s.
inline std::unique_ptr<SwitchDriver> make_jackery_switch(int device_number) {
    return vendor::jackery::create_jackery_switch(device_number, jackery_config(),
                                                  fake_jackery_ble_factory(jackery_unit()), util::default_task_clock());
}
#endif

}  // namespace alpacacore::test::conformu
