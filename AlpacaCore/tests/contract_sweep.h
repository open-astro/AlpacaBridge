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

// Cross-driver contract sweep registry (issue #571).
//
// One entry per (vendor, device type) pair that Router::register_device_from_config()
// can construct. Each entry is a hardware-free factory (the same call the vendor's
// own "Defaults" case makes) plus the per-driver expectations and where each one
// comes from. test_contract_sweep.cpp expands CONTRACT_SWEEP_ENTRIES() into one
// TEST_CASE per (entry, case), so ctest lists every (driver, case) pair by name.
//
// Rules read by scripts/check_contract_sweep.py (do not restructure without
// updating it):
//   * every entry id is `<vendor>_<devicetype>` and appears as `X(<id>)` inside
//     exactly one CS_<GUARD>(X) list macro;
//   * each list macro sits under `#if` conditions naming its
//     ALPACACORE_ENABLE_<VENDOR> guard, with an empty `#else` twin, so a
//     vendors-off build sweeps what it has;
//   * every constructed router pair is here, or in the gate's ALLOWLIST with a
//     reason;
//   * AlpacaCore/tests/CMakeLists.txt defines the guards for alpacacore_tests
//     (they are NOT inherited from the vendor targets, so without that the
//     registry would compile to zero entries and the sweep would pass vacuously).
//
// The kFakeConnectableRoster at the bottom lists the drivers that can connect to
// an in-process fake; scripts/check_docs_drift.py pins it to the fake_*.h files on
// disk in both directions.
// kSnapshotAdopterRoster after it lists the drivers whose ADR 0010 Adoption row is `adopted`; rule 6 of
// scripts/check_contract_sweep.py holds it to that table and to the snapshot hooks in test_contract_sweep.cpp.

#pragma once

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/alpacadriver.h>

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#ifdef ALPACACORE_ENABLE_ZWO
#include <alpacacore/vendor/zwo/zwo_asiair_plus_switch_driver.h>
#include <alpacacore/vendor/zwo/zwo_asiair_switch_driver.h>
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>
#include <alpacacore/vendor/zwo/zwo_filterwheel_driver.h>
#include <alpacacore/vendor/zwo/zwo_focuser_driver.h>
#include <alpacacore/vendor/zwo/zwo_rotator_driver.h>
#include <alpacacore/vendor/zwo/zwo_switch_driver.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_QHY
#include <alpacacore/vendor/qhy/qhy_camera_driver.h>
#include <alpacacore/vendor/qhy/qhy_cfw3_filterwheel_driver.h>
#include <alpacacore/vendor/qhy/qhy_filterwheel_driver.h>
#include <alpacacore/vendor/qhy/qhy_focuser_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#include <alpacacore/vendor/ioptron/ioptron_filterwheel_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ieaf_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_rotator_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_iguider_camera_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_switch_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
#include <alpacacore/vendor/skywatcher/skywatcher_synlink_switch_driver.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
#include <alpacacore/vendor/onstep/onstep_focuser_driver.h>
#include <alpacacore/vendor/onstep/onstep_rotator_driver.h>
#include <alpacacore/vendor/onstep/onstep_switch_driver.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_WEEWX
#include <alpacacore/vendor/weewx/weewx_observingconditions_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_OPENMETEO
#include <alpacacore/vendor/openmeteo/openmeteo_observingconditions_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_ALLSKY
#include <alpacacore/vendor/allsky/allsky_observingconditions_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_JACKERY
#include <alpacacore/vendor/jackery/jackery_config.h>
#include <alpacacore/vendor/jackery/jackery_safetymonitor_driver.h>
#include <alpacacore/vendor/jackery/jackery_switch_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_CONDITIONS
#include <alpacacore/vendor/conditions/conditions_safetymonitor_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_camera_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_covercalibrator_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_dome_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_filterwheel_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_focuser_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_observingconditions_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_rotator_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_safetymonitor_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_switch_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
#include <alpacacore/vendor/gemini/gemini_flatpanel_driver.h>
#include <alpacacore/vendor/gemini/gemini_focuser_driver.h>
#include <alpacacore/vendor/gemini/gemini_pdh_switch_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_SVBONY
#include <alpacacore/vendor/svbony/svbony_camera_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_POWER
#include <alpacacore/vendor/svbony/svbony_sv241_switch_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
#include <alpacacore/vendor/svbony/svbony_sv242_focuser_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
#include <alpacacore/vendor/celestron/celestron_cgx_telescope_driver.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_switch_driver.h>
#include <alpacacore/vendor/celestron/celestron_focuser_driver.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>
#include <alpacacore/vendor/touptek/touptek_filterwheel_driver.h>
#include <alpacacore/vendor/touptek/touptek_focuser_driver.h>
#include <alpacacore/vendor/touptek/touptek_switch_driver.h>
#include <alpacacore/vendor/touptek/touptek_thermal_switch_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_ALTAIR
#include <alpacacore/vendor/altair/altair_camera_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
#include <alpacacore/vendor/playerone/playerone_camera_driver.h>
#include <alpacacore/vendor/playerone/playerone_filterwheel_driver.h>
#include <alpacacore/vendor/playerone/playerone_switch_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
#include <alpacacore/vendor/wandererastro/wandererastro_box_switch_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_covercalibrator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_rotator_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
#include <alpacacore/vendor/astroasis/astroasis_focuser_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
#include <alpacacore/vendor/pegasusastro/pegasusastro_rotator_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_ALNITAK
#include <alpacacore/vendor/alnitak/alnitak_covercalibrator_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
#include <alpacacore/vendor/deepskydad/deepskydad_covercalibrator_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
#include <alpacacore/vendor/gphoto/gphoto_camera_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>
#endif

namespace alpacacore::test::contract {

using DriverFactory = std::function<std::unique_ptr<AlpacaDriver>(int device_number)>;

// Can* getters. The Can getters case is registered for the types that have something to read while disconnected
// (they must not throw): telescope (all but CanMoveAxis, which is checked per axis and against can_move_axis),
// camera, rotator, focuser (Absolute) and switch (CanWrite and CanAsync on switch_writable_id). Not registered,
// because the interface (AlpacaCore/include/alpacacore/*_driver.h) declares no Can* getter: filter wheel, cover
// calibrator, observing conditions. A switch entry states which of the two its driver does for CanWrite(id) and
// CanAsync(id) (answered from static configuration, or NotConnected; any other code is a defect, decided in
// #655), with its source. The sweep pins exactly the stated mode, so a driver that changes flips the case and
// the entry is updated. MaxSwitch is checked by "operations throw NotConnected".
// How a per-id capability read behaves while disconnected: answered from static configuration, or NotConnected.
enum class DisconnectedRead { Static, NotConnected };

struct ContractEntry {
    const char* id;           // "<vendor>_<devicetype>", the ctest case name stem
    const char* vendor;       // router vendor string
    const char* device_type;  // router deviceType string
    DeviceType type;
    DriverFactory make;  // hardware-free construction, no connect
    // ASCOM Platform 7 InterfaceVersion for `type`.
    int interface_version;
    // Telescope only: expected get_can_move_axis(0), (1), (2) while disconnected.
    std::array<bool, 3> can_move_axis;
    // Custom actions the driver advertises through SupportedActions (empty for most drivers).
    std::vector<std::string> actions;
    // True when Command{Blind,Bool,String} forward to the device, so a disconnected call
    // throws NotConnected; false when they are unsupported and throw NotImplemented.
    bool command_passthrough;
    // Why there is no static out-of-range probe for this device type, or empty
    // when the type has one (telescope axis, switch id, filter position, ...).
    const char* no_invalid_probe_reason;
    // Where the expectations above come from: "protocol document", "hardware run"
    // or "assumption", with the reference. The sweep requires one of those words.
    const char* source;
    // Switch only (with_switch_caps): what MaxSwitch and CanWrite/CanAsync do while disconnected, where that
    // is read from, and a writable id for the set_switch probe. A writable id is one the connected device
    // reports writable; every driver checks the connection before writability, so a read-only id answers
    // NotConnected while disconnected too (the sweep also probes id 0).
    DisconnectedRead switch_max_disconnected = DisconnectedRead::Static;
    DisconnectedRead switch_caps_disconnected = DisconnectedRead::Static;
    int switch_writable_id = -1;
    const char* switch_caps_source = "";
    // Switch only (with_static_switch_range): the MaxSwitchValue of switch_writable_id from static configuration, or
    // -1 when the range is read from the device. When set, the sweep probes SetSwitchValue just outside 0..max while
    // disconnected and requires InvalidValue (value checks precede the connection check).
    double switch_static_max_value = -1.0;
};

// Platform 7 interface versions per device type.
inline int platform7_interface_version(DeviceType t) {
    switch (t) {
        case DeviceType::Telescope:
        case DeviceType::Camera:
        case DeviceType::Focuser:
        case DeviceType::Rotator:
            return 4;
        case DeviceType::FilterWheel:
        case DeviceType::Switch:
        case DeviceType::SafetyMonitor:
        case DeviceType::Dome:
            return 3;
        case DeviceType::CoverCalibrator:
        case DeviceType::ObservingConditions:
            return 2;
        default:
            return -1;
    }
}

inline const char* invalid_probe_reason_for(DeviceType t) {
    // A camera has static probes since #2259 (duration, bin, NumX/NumY and StartX/StartY).
    switch (t) {
        case DeviceType::Focuser:  // every focuser clamps a Move to 0..MaxStep (with_clamping_focuser says so)
            return "no argument with a static out-of-range value that is validated before the connection check "
                   "(assumption)";
        case DeviceType::SafetyMonitor:
            return "ISafetyMonitor has no member that takes an argument: IsSafe is its one member (protocol document, "
                   "ASCOM ISafetyMonitorV3)";
        default:
            return "";
    }
}

inline ContractEntry make_entry(const char* id, const char* vendor, const char* device_type, DeviceType type,
                                DriverFactory make, const char* source) {
    return ContractEntry{id,
                         vendor,
                         device_type,
                         type,
                         std::move(make),
                         platform7_interface_version(type),
                         {true, true, false},
                         {},
                         false,
                         invalid_probe_reason_for(type),
                         source};
}

inline ContractEntry with_command_passthrough(ContractEntry e) {
    // Command* forward to the mount protocol when connected (driver source; assumption for the
    // disconnected NotConnected code, checked by the sweep itself). Source string is kept.
    e.command_passthrough = true;
    return e;
}

// A focuser clamps an out-of-range move() instead of throwing (ascom-contract.instructions.md, #2028), so it has no
// InvalidValue probe; `why` cites the driver's clamp.
inline ContractEntry with_clamping_focuser(ContractEntry e, const char* why) {
    e.no_invalid_probe_reason = why;
    return e;
}

// The ZWO EAF, ToupTek AAF and iOptron iEAF list the SetZero action (read from each driver's
// get_supported_actions(); assumption: not checked against a hardware run).
inline ContractEntry with_set_zero_action(ContractEntry e) {
    e.actions = {"SetZero"};
    return e;
}

inline ContractEntry with_switch_caps(ContractEntry e, DisconnectedRead max_switch, DisconnectedRead can_write_async,
                                      int writable_id, const char* source) {
    e.switch_max_disconnected = max_switch;
    e.switch_caps_disconnected = can_write_async;
    e.switch_writable_id = writable_id;
    e.switch_caps_source = source;
    return e;
}

inline ContractEntry with_static_switch_range(ContractEntry e, double max_value) {
    e.switch_static_max_value = max_value;
    return e;
}

// Source strings, kept short so every entry states one.
inline constexpr const char* kSrcAgents =
    "protocol document: driver-lifecycle.instructions.md ASCOM contract precedence + ASCOM Platform 7 interface docs; "
    "assumption: the factory arguments are placeholders copied from the vendor Defaults case, not a hardware run";
inline constexpr const char* kSrcAgentsAxis =
    "protocol document: driver-lifecycle.instructions.md ASCOM contract precedence + ASCOM ITelescopeV4 CanMoveAxis "
    "(axes 0/1 movable, 2 tertiary not); "
    "the per-vendor disconnected unit tests this sweep replaced (fake/disconnected only, not a hardware run); "
    "Command* passthrough flag and Bisque's absence of it are assumptions read from driver source";
inline constexpr const char* kSrcCelestronCgx =
    "protocol document: Celestron AUX MC_MOVE_POS/MC_MOVE_NEG expose fixed rates but not measured degrees/second; "
    "assumption: MoveAxis stays unavailable until CGX motor rates are hardware-calibrated";

#ifdef ALPACACORE_ENABLE_ZWO
inline ContractEntry contract_entry_zwo_camera() {
    return make_entry(
        "zwo_camera", "zwo", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::zwo::ZwoCameraBinding binding;
            binding.identity.camera_index = 0;
            binding.unique_id = vendor::zwo::generate_zwo_unique_id();
            return vendor::zwo::create_zwo_camera_bound(n, binding);
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_zwo_telescope() {
    return with_command_passthrough(make_entry(
        "zwo_telescope", "zwo", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::zwo::ConnectionInfo conn;
            conn.type = vendor::zwo::ConnectionType::Serial;
            conn.port_path = "/dev/null";
            return vendor::zwo::create_zwo_telescope(n, conn);
        },
        kSrcAgentsAxis));
}
inline ContractEntry contract_entry_zwo_filterwheel() {
    return make_entry(
        "zwo_filterwheel", "zwo", "filterwheel", DeviceType::FilterWheel,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::zwo::create_zwo_efw_filterwheel_by_index(n, 0); },
        kSrcAgents);
}
inline ContractEntry contract_entry_zwo_focuser() {
    return with_set_zero_action(with_clamping_focuser(
        make_entry(
            "zwo_focuser", "zwo", "focuser", DeviceType::Focuser,
            [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::zwo::create_zwo_eaf_focuser_by_index(n, 0); },
            kSrcAgents),
        "zwo_focuser_driver.cpp move() clamps a position outside 0..MaxStep to the range (ConformU requires clamping, "
        "#2028)"));
}
inline ContractEntry contract_entry_zwo_rotator() {
    return make_entry(
        "zwo_rotator", "zwo", "rotator", DeviceType::Rotator,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::zwo::create_zwo_caa_rotator_by_index(n, 0); },
        kSrcAgents);
}
inline ContractEntry contract_entry_zwo_switch() {
    return with_switch_caps(
        make_entry(
            "zwo_switch", "zwo", "switch", DeviceType::Switch,
            [](int n) -> std::unique_ptr<AlpacaDriver> {
                return vendor::zwo::create_zwo_dew_heater_switch_by_index(n, 0);
            },
            "protocol document: driver-lifecycle.instructions.md + ASCOM ISwitchV3; assumption: the ASIAIR switch "
            "drivers behind the same descriptor have their own entries below"),
        DisconnectedRead::Static, DisconnectedRead::NotConnected, 0,
        "ZWODewHeaterSwitchDriver: MaxSwitch returns 1; CanWrite and CanAsync validate the id then "
        "ensure_connected()");
}
// Second and third backends behind the same (zwo, switch) router pair: the on-board GPIO switch of the
// ASIAIR Pro and Plus (Pi CM4), and the ASIAIR Plus (RK3568) switch.
inline ContractEntry contract_entry_zwo_switch_asiair() {
    return with_static_switch_range(
        with_switch_caps(make_entry(
                             "zwo_switch_asiair", "zwo", "switch", DeviceType::Switch,
                             [](int n) -> std::unique_ptr<AlpacaDriver> {
                                 return vendor::zwo::create_zwo_asiair_switch(n,
                                                                              vendor::zwo::default_asiair_pro_config());
                             },
                             kSrcAgents),
                         DisconnectedRead::Static, DisconnectedRead::Static, 0,
                         "util::PowerPortSwitchDriver over SoftPwmPorts: MaxSwitch is the configured "
                         "port count; CanWrite is true and CanAsync false, both after validate_id only"),
        1.0);
}
inline ContractEntry contract_entry_zwo_switch_asiair_plus() {
    return with_static_switch_range(
        with_switch_caps(make_entry(
                             "zwo_switch_asiair_plus", "zwo", "switch", DeviceType::Switch,
                             [](int n) -> std::unique_ptr<AlpacaDriver> {
                                 return vendor::zwo::create_zwo_asiair_plus_switch(
                                     n, vendor::zwo::default_asiair_plus_rk3568_config());
                             },
                             kSrcAgents),
                         DisconnectedRead::Static, DisconnectedRead::Static, 0,
                         "util::PowerPortSwitchDriver over SoftPwmPorts: MaxSwitch is the configured "
                         "port count; CanWrite is true and CanAsync false, both after validate_id only"),
        1.0);
}
#endif

#ifdef ALPACACORE_ENABLE_QHY
inline ContractEntry contract_entry_qhy_camera() {
    return make_entry(
        "qhy_camera", "qhy", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::qhy::create_qhy_camera_by_index(n, 0); },
        kSrcAgents);
}
inline ContractEntry contract_entry_qhy_filterwheel() {
    return make_entry(
        "qhy_filterwheel", "qhy", "filterwheel", DeviceType::FilterWheel,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::qhy::create_qhy_filterwheel_by_index(n, 0); },
        kSrcAgents);
}
// Second backend behind the same (qhy, filterwheel) catalog pair: the standalone CFW3 on a serial port.
inline ContractEntry contract_entry_qhy_filterwheel_cfw3() {
    return make_entry(
        "qhy_filterwheel_cfw3", "qhy", "filterwheel", DeviceType::FilterWheel,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::qhy::create_qhy_cfw3_filterwheel(n, "/dev/qhy-cfw3-absent");
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_qhy_focuser() {
    return with_clamping_focuser(make_entry(
                                     "qhy_focuser", "qhy", "focuser", DeviceType::Focuser,
                                     [](int n) -> std::unique_ptr<AlpacaDriver> {
                                         return vendor::qhy::create_qhy_focuser(n, "/dev/qhy-qfocuser-absent");
                                     },
                                     kSrcAgents),
                                 "qhy_focuser_driver.cpp move() clamps a position outside 0..MaxStep to the range "
                                 "(ConformU requires clamping, #2028)");
}
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
inline ContractEntry contract_entry_ioptron_telescope() {
    return with_command_passthrough(make_entry(
        "ioptron_telescope", "ioptron", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::ioptron::ConnectionInfo conn;
            conn.type = vendor::ioptron::ConnectionType::Serial;
            conn.port_path = "/dev/null";
            return vendor::ioptron::create_ioptron_telescope(n, conn);
        },
        kSrcAgentsAxis));
}
inline ContractEntry contract_entry_ioptron_focuser() {
    return with_set_zero_action(
        with_clamping_focuser(make_entry(
                                  "ioptron_focuser", "ioptron", "focuser", DeviceType::Focuser,
                                  [](int n) -> std::unique_ptr<AlpacaDriver> {
                                      return vendor::ioptron::create_ieaf_focuser(n, "/dev/ttyUSB0");
                                  },
                                  kSrcAgents),
                              "ioptron_ieaf_focuser_driver.cpp move() clamps a position outside 0..MaxStep to the "
                              "range (ConformU requires clamping, #2028)"));
}
inline ContractEntry contract_entry_ioptron_filterwheel() {
    return make_entry(
        "ioptron_filterwheel", "ioptron", "filterwheel", DeviceType::FilterWheel,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::ioptron::create_iefw_filterwheel_by_index(n, 0); },
        kSrcAgents);
}
// The iFR focuser-rotator has its own catalog vendor ("ifr"), built under the iOptron flag (GUARD_OVERRIDE in the
// gate).
inline ContractEntry contract_entry_ifr_focuser() {
    return with_clamping_focuser(make_entry(
                                     "ifr_focuser", "ifr", "focuser", DeviceType::Focuser,
                                     [](int n) -> std::unique_ptr<AlpacaDriver> {
                                         return vendor::ioptron::create_ifr_focuser(n, "/dev/ttyUSB0");
                                     },
                                     kSrcAgents),
                                 "ioptron_ifr_focuser_driver.cpp move() clamps a position outside 0..MaxStep to the "
                                 "range (ConformU requires clamping, #2028)");
}
inline ContractEntry contract_entry_ifr_rotator() {
    return make_entry(
        "ifr_rotator", "ifr", "rotator", DeviceType::Rotator,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::ioptron::create_ifr_rotator(n, "/dev/ttyUSB0"); },
        kSrcAgents);
}
// The iGuider guide camera has its own catalog vendor ("iguider") but is an
// iOptron driver built under the iOptron flag (GUARD_OVERRIDE in the gate).
inline ContractEntry contract_entry_iguider_camera() {
    return make_entry(
        "iguider_camera", "iguider", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::ioptron::create_iguider_camera(n); }, kSrcAgents);
}
#endif

#if defined(ALPACACORE_ENABLE_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
inline ContractEntry contract_entry_ioptron_switch() {
    return with_static_switch_range(
        with_switch_caps(make_entry(
                             "ioptron_switch", "ioptron", "switch", DeviceType::Switch,
                             [](int n) -> std::unique_ptr<AlpacaDriver> {
                                 return vendor::ioptron::create_ioptron_switch(
                                     n, vendor::ioptron::default_imate_powerbox_config());
                             },
                             kSrcAgents),
                         DisconnectedRead::Static, DisconnectedRead::Static, 1,
                         "util::PowerPortSwitchDriver<util::OwnedSoftPwmPorts<util::GpiodLineBackend>> and "
                         "default_imate_powerbox_config(): "
                         "static port table; id 0 (DC3 always on) is read-only, id 1 (DC1) is writable"),
        1.0);
}
#endif

#ifdef ALPACACORE_ENABLE_JACKERY
// The Jackery Explorer power station's SafetyMonitor and read-only gauge Switch (decision 0028). Tier 1 builds them
// through the production factories with the synthetic serial and never connects them: a connect would reach the host's
// Bluetooth radio (jackery.instructions.md, Tests). Tier 2 connects them over fake_jackery_ble.h instead.
inline vendor::jackery::JackeryConfig jackery_sweep_config() {
    return vendor::jackery::JackeryConfig{"TESTJACKERY0001"};
}
inline ContractEntry contract_entry_jackery_safetymonitor() {
    return make_entry(
        "jackery_safetymonitor", "jackery", "safetymonitor", DeviceType::SafetyMonitor,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::jackery::create_jackery_safetymonitor(n, jackery_sweep_config());
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_jackery_switch() {
    return with_switch_caps(
        make_entry(
            "jackery_switch", "jackery", "switch", DeviceType::Switch,
            [](int n) -> std::unique_ptr<AlpacaDriver> {
                return vendor::jackery::create_jackery_switch(n, jackery_sweep_config());
            },
            kSrcAgents),
        DisconnectedRead::Static, DisconnectedRead::NotConnected, 0,
        "JackerySwitchDriver kGauges: MaxSwitch is the 6-gauge table and answers disconnected; CanWrite and CanAsync "
        "check the connection first; every gauge is read-only, so id 0 stands in for the writable id (the sweep's "
        "write probes need only NotConnected while disconnected)");
}
#endif

#ifdef ALPACACORE_ENABLE_CONDITIONS
// The conditions safety monitor (issue #3631) measures nothing: it reads other ObservingConditions devices of the
// same bridge. Disconnected it touches none of them, so the sweep needs no source registered.
inline ContractEntry contract_entry_conditions_safetymonitor() {
    auto e = make_entry(
        "conditions_safetymonitor", "conditions", "safetymonitor", DeviceType::SafetyMonitor,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::conditions::ConditionsSafetyConfig cfg;
            cfg.weather_device = 0;
            return vendor::conditions::create_conditions_safetymonitor(n, cfg);
        },
        kSrcAgents);
    e.actions = {"status"};  // conditions_safetymonitor_driver.cpp get_supported_actions()
    return e;
}
#endif

#ifdef ALPACACORE_ENABLE_PLAYERONE
// The router builds ioptron/camera from the Player One camera driver (iCAM
// cameras are rebadged Player One), so it is guarded by the Player One flag.
inline ContractEntry with_playerone_actions(ContractEntry e) {
    // Action list read from playerone_camera_driver.cpp get_supported_actions() (assumption: not
    // checked against a hardware run). Source string is kept.
    e.actions = {"GetHeaterPower", "SetHeaterPower", "GetFanPower", "SetFanPower"};
    return e;
}
inline ContractEntry contract_entry_ioptron_camera() {
    return with_playerone_actions(make_entry(
        "ioptron_camera", "ioptron", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::playerone::create_playerone_camera(n, 0); },
        "assumption: the ioptron/camera descriptor reuses the Player One camera driver (playerone_catalog.cpp); "
        "protocol document: driver-lifecycle.instructions.md contract"));
}
inline ContractEntry contract_entry_playerone_camera() {
    return with_playerone_actions(make_entry(
        "playerone_camera", "playerone", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::playerone::create_playerone_camera(n, 0); },
        kSrcAgents));
}
inline ContractEntry contract_entry_playerone_filterwheel() {
    return make_entry(
        "playerone_filterwheel", "playerone", "filterwheel", DeviceType::FilterWheel,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::playerone::create_playerone_filterwheel(n, 0); },
        kSrcAgents);
}
inline ContractEntry contract_entry_playerone_switch() {
    return with_switch_caps(
        make_entry(
            "playerone_switch", "playerone", "switch", DeviceType::Switch,
            [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::playerone::create_playerone_switch(n, 0); },
            kSrcAgents),
        DisconnectedRead::Static, DisconnectedRead::NotConnected, 0,
        "PlayerOneSwitchDriver: MaxSwitch returns kMaxThermalElements while disconnected; CanWrite and "
        "CanAsync ensure_connected()");
}
#endif

#ifdef ALPACACORE_ENABLE_SYNSCAN
inline ContractEntry contract_entry_synscan_telescope() {
    return with_command_passthrough(make_entry(
        "synscan_telescope", "synscan", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::synscan::ConnectionInfo conn;
            conn.type = vendor::synscan::ConnectionType::Serial;
            conn.port_path = "/dev/null";
            return vendor::synscan::create_synscan_telescope(n, conn, vendor::synscan::SynScanVersion::Auto);
        },
        kSrcAgentsAxis));
}
#endif

#ifdef ALPACACORE_ENABLE_SKYWATCHER
inline ContractEntry contract_entry_skywatcher_telescope() {
    return with_command_passthrough(make_entry(
        "skywatcher_telescope", "skywatcher", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::skywatcher::ConnectionInfo conn;
            conn.type = vendor::skywatcher::ConnectionType::Serial;
            conn.port_path = "/dev/null";
            return vendor::skywatcher::create_skywatcher_telescope(n, conn);
        },
        kSrcAgentsAxis));
}

inline ContractEntry contract_entry_skywatcher_switch() {
    return with_static_switch_range(
        with_switch_caps(make_entry(
                             "skywatcher_switch", "skywatcher", "switch", DeviceType::Switch,
                             [](int n) -> std::unique_ptr<AlpacaDriver> {
                                 return vendor::skywatcher::create_synlink_switch(
                                     n, vendor::skywatcher::SynlinkSwitchConfig{});
                             },
                             kSrcAgents),
                         DisconnectedRead::Static, DisconnectedRead::Static, 0,
                         "util::PowerPortSwitchDriver over the SynLink sysfs ports: static port table, two writable "
                         "dew heaters (0-100) and three read-only sensors"),
        100.0);
}
#endif

#ifdef ALPACACORE_ENABLE_ONSTEP
inline ContractEntry contract_entry_onstep_telescope() {
    return with_command_passthrough(make_entry(
        "onstep_telescope", "onstep", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::onstep::ConnectionInfo conn;
            conn.type = vendor::onstep::ConnectionType::Network;
            conn.host = "127.0.0.1";
            conn.tcp_port = 9;
            return vendor::onstep::create_onstep_telescope(n, conn);
        },
        kSrcAgentsAxis));
}
// The OnStepX focuser on the controller's shared link (#2223).
inline ContractEntry contract_entry_onstep_focuser() {
    return with_clamping_focuser(make_entry(
                                     "onstep_focuser", "onstep", "focuser", DeviceType::Focuser,
                                     [](int n) -> std::unique_ptr<AlpacaDriver> {
                                         vendor::onstep::ConnectionInfo conn;
                                         conn.type = vendor::onstep::ConnectionType::Network;
                                         conn.host = "127.0.0.1";
                                         conn.tcp_port = 9;
                                         return vendor::onstep::create_onstep_focuser(n, conn, 1);
                                     },
                                     kSrcAgents),
                                 "onstep_focuser_driver.cpp move() clamps a position outside 0..MaxStep to the range "
                                 "(ConformU requires clamping, #2028)");
}
// The OnStepX rotator on the controller's shared link (#2221).
inline ContractEntry contract_entry_onstep_rotator() {
    return make_entry(
        "onstep_rotator", "onstep", "rotator", DeviceType::Rotator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::onstep::ConnectionInfo conn;
            conn.type = vendor::onstep::ConnectionType::Network;
            conn.host = "127.0.0.1";
            conn.tcp_port = 9;
            return vendor::onstep::create_onstep_rotator(n, conn);
        },
        kSrcAgents);
}
// The OnStepX auxiliary features as a Switch on the controller's shared link (#2222). The slots are read at connect,
// so MaxSwitch and the per-id capabilities are NotConnected while disconnected.
inline ContractEntry contract_entry_onstep_switch() {
    return with_switch_caps(make_entry(
                                "onstep_switch", "onstep", "switch", DeviceType::Switch,
                                [](int n) -> std::unique_ptr<AlpacaDriver> {
                                    vendor::onstep::ConnectionInfo conn;
                                    conn.type = vendor::onstep::ConnectionType::Network;
                                    conn.host = "127.0.0.1";
                                    conn.tcp_port = 9;
                                    return vendor::onstep::create_onstep_switch(n, conn);
                                },
                                kSrcAgents),
                            DisconnectedRead::NotConnected, DisconnectedRead::NotConnected, 0,
                            "onstep_switch_driver.cpp slot_at(): the static 0-7 id check, then NotConnected (the "
                            "slots are read at connect, OnStepX Features.command.cpp :GXY0#)");
}
#endif

#ifdef ALPACACORE_ENABLE_CELESTRON
inline ContractEntry contract_entry_celestron_telescope() {
    return with_command_passthrough(make_entry(
        "celestron_telescope", "celestron", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::celestron::ConnectionInfo conn;
            conn.type = vendor::celestron::ConnectionType::Serial;
            conn.port_path = "/dev/null";
            return vendor::celestron::create_celestron_telescope(n, conn);
        },
        kSrcAgentsAxis));
}
inline ContractEntry contract_entry_celestron_cgx_telescope() {
    ContractEntry entry = make_entry(
        "celestron_telescope_cgx", "celestron", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::celestron::CelestronCgxConnectionInfo info;
            info.port_path = "/dev/null";
            info.site_latitude_degrees = 0.0;
            info.site_longitude_degrees = 0.0;
            return vendor::celestron::create_celestron_cgx_telescope(n, info);
        },
        kSrcCelestronCgx);
    entry.can_move_axis = {true, true, false};
    return entry;
}
// The same CGX driver over the SkyPortal WiFi adapter (AUX over TCP): a non-empty host selects the transport. The
// sweep's calls run disconnected and open no socket.
inline ContractEntry contract_entry_celestron_cgx_tcp_telescope() {
    ContractEntry entry = make_entry(
        "celestron_telescope_cgx_tcp", "celestron", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::celestron::CelestronCgxConnectionInfo info;
            info.host = "127.0.0.1";
            info.tcp_port = 1;  // closed: a connect is refused at once
            info.site_latitude_degrees = 0.0;
            info.site_longitude_degrees = 0.0;
            return vendor::celestron::create_celestron_cgx_telescope(n, info);
        },
        kSrcCelestronCgx);
    entry.can_move_axis = {true, true, false};
    return entry;
}
inline ContractEntry contract_entry_celestron_focuser() {
    auto entry = make_entry(
        "celestron_focuser", "celestron", "focuser", DeviceType::Focuser,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::celestron::create_celestron_focuser(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
    // Action list read from celestron_focuser_driver.cpp get_supported_actions() (assumption: not
    // checked against a hardware run).
    entry.actions = {"Calibrate", "AbortCalibration", "CalibrationStatus"};
    return entry;
}
inline ContractEntry contract_entry_celestron_switch() {
    return with_static_switch_range(
        with_switch_caps(make_entry(
                             "celestron_switch", "celestron", "switch", DeviceType::Switch,
                             [](int n) -> std::unique_ptr<AlpacaDriver> {
                                 return vendor::celestron::create_celestron_dew_heater_switch(n, "/dev/ttyACM0");
                             },
                             kSrcAgents),
                         DisconnectedRead::Static, DisconnectedRead::Static, 0,
                         "CelestronDewHeaterSwitchDriver: the fixed 2x layout, MaxSwitch 20; CanWrite and CanAsync "
                         "after validate_id only; id 0 (Dew Heater 1 Power, 0..100) is writable"),
        100.0);
}
#endif

#ifdef ALPACACORE_ENABLE_BISQUE
inline ContractEntry contract_entry_bisque_telescope() {
    return make_entry(
        "bisque_telescope", "bisque", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::bisque::ConnectionInfo conn;
            conn.host = "localhost";
            conn.tcp_port = 3040;
            return vendor::bisque::create_bisque_telescope(n, conn);
        },
        kSrcAgentsAxis);
}
#endif

#ifdef ALPACACORE_ENABLE_WEEWX
inline ContractEntry contract_entry_weewx_observingconditions() {
    return make_entry(
        "weewx_observingconditions", "weewx", "observingconditions", DeviceType::ObservingConditions,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::weewx::WeeWxHttpConfig config;
            config.url = "http://localhost:9999/dummy";
            return vendor::weewx::create_weewx_observingconditions(n, config);
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_OPENMETEO
inline ContractEntry contract_entry_openmeteo_observingconditions() {
    return make_entry(
        "openmeteo_observingconditions", "openmeteo", "observingconditions", DeviceType::ObservingConditions,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::openmeteo::OpenMeteoConfig config;
            return vendor::openmeteo::create_openmeteo_observingconditions(n, config);
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_OPENWEATHER
// No tier-1 probe reaches OpenWeather: the placeholder key is never sent.
inline ContractEntry contract_entry_openweather_observingconditions() {
    return make_entry(
        "openweather_observingconditions", "openweather", "observingconditions", DeviceType::ObservingConditions,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::openweather::OpenWeatherConfig config;
            config.api_key = "0123456789abcdef0123456789abcdef";
            return vendor::openweather::create_openweather_observingconditions(n, config);
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_ALLSKY
// No tier-1 probe reaches the camera: the placeholder URL is never requested.
inline ContractEntry contract_entry_allsky_observingconditions() {
    return make_entry(
        "allsky_observingconditions", "allsky", "observingconditions", DeviceType::ObservingConditions,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::allsky::AllskyCameraConfig config;
            config.image_url = "http://allsky.invalid/image.jpg";
            return vendor::allsky::create_allsky_observingconditions(n, config);
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
// A proxied device (decision 0023): no tier-1 probe reaches the upstream, so the placeholder upstream is never called.
inline ContractEntry contract_entry_remotealpaca_observingconditions() {
    return make_entry(
        "remotealpaca_observingconditions", "remotealpaca", "observingconditions", DeviceType::ObservingConditions,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::remotealpaca::RemoteObservingConditionsConfig config;
            config.host = "127.0.0.1";
            config.port = 32323;
            return vendor::remotealpaca::create_remotealpaca_observingconditions(n, config);
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_remotealpaca_safetymonitor() {
    return make_entry(
        "remotealpaca_safetymonitor", "remotealpaca", "safetymonitor", DeviceType::SafetyMonitor,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::remotealpaca::RemoteDeviceConfig config;
            config.host = "127.0.0.1";
            config.port = 32323;
            return vendor::remotealpaca::create_remotealpaca_safetymonitor(n, config);
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_remotealpaca_rotator() {
    return make_entry(
        "remotealpaca_rotator", "remotealpaca", "rotator", DeviceType::Rotator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::remotealpaca::RemoteDeviceConfig config;
            config.host = "127.0.0.1";
            config.port = 32323;
            return vendor::remotealpaca::create_remotealpaca_rotator(n, config);
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_remotealpaca_filterwheel() {
    return make_entry(
        "remotealpaca_filterwheel", "remotealpaca", "filterwheel", DeviceType::FilterWheel,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::remotealpaca::RemoteDeviceConfig config;
            config.host = "127.0.0.1";
            config.port = 32323;
            return vendor::remotealpaca::create_remotealpaca_filterwheel(n, config);
        },
        kSrcAgents);
}
// The upstream's switches are read at Connect, so MaxSwitch and the per-id capabilities are NotConnected while
// disconnected; only a negative id is InvalidValue before the connection check.
inline ContractEntry contract_entry_remotealpaca_switch() {
    return with_switch_caps(
        make_entry(
            "remotealpaca_switch", "remotealpaca", "switch", DeviceType::Switch,
            [](int n) -> std::unique_ptr<AlpacaDriver> {
                vendor::remotealpaca::RemoteDeviceConfig config;
                config.host = "127.0.0.1";
                config.port = 32323;
                return vendor::remotealpaca::create_remotealpaca_switch(n, config);
            },
            kSrcAgents),
        DisconnectedRead::NotConnected, DisconnectedRead::NotConnected, 0,
        "remotealpaca_switch_driver.cpp info(): the negative-id check, then NotConnected (MaxSwitch "
        "and CanWrite/CanAsync are the upstream's, read at Connect); id 0 of the scripted "
        "upstream (alpaca_upstream_script.h) is writable");
}
// The capabilities answer while disconnected: false before any Connect read the upstream's, CanMoveAxis included
// (remotealpaca_telescope_driver.cpp can()). Command* are not forwarded.
inline ContractEntry contract_entry_remotealpaca_telescope() {
    ContractEntry entry = make_entry(
        "remotealpaca_telescope", "remotealpaca", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::remotealpaca::RemoteDeviceConfig config;
            config.host = "127.0.0.1";
            config.port = 32323;
            return vendor::remotealpaca::create_remotealpaca_telescope(n, config);
        },
        kSrcAgents);
    entry.can_move_axis = {false, false, false};
    return entry;
}
inline ContractEntry contract_entry_remotealpaca_focuser() {
    return with_clamping_focuser(
        make_entry(
            "remotealpaca_focuser", "remotealpaca", "focuser", DeviceType::Focuser,
            [](int n) -> std::unique_ptr<AlpacaDriver> {
                vendor::remotealpaca::RemoteDeviceConfig config;
                config.host = "127.0.0.1";
                config.port = 32323;
                return vendor::remotealpaca::create_remotealpaca_focuser(n, config);
            },
            kSrcAgents),
        "RemoteAlpacaFocuserDriver::move() clamps an absolute position outside 0..MaxStep to the range (ConformU "
        "requires clamping); a relative step goes to the upstream as given");
}
inline ContractEntry contract_entry_remotealpaca_camera() {
    return make_entry(
        "remotealpaca_camera", "remotealpaca", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::remotealpaca::RemoteDeviceConfig config;
            config.host = "127.0.0.1";
            config.port = 32323;
            return vendor::remotealpaca::create_remotealpaca_camera(n, config);
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_remotealpaca_dome() {
    return make_entry(
        "remotealpaca_dome", "remotealpaca", "dome", DeviceType::Dome,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::remotealpaca::RemoteDeviceConfig config;
            config.host = "127.0.0.1";
            config.port = 32323;
            return vendor::remotealpaca::create_remotealpaca_dome(n, config);
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_remotealpaca_covercalibrator() {
    return make_entry(
        "remotealpaca_covercalibrator", "remotealpaca", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::remotealpaca::RemoteDeviceConfig config;
            config.host = "127.0.0.1";
            config.port = 32323;
            return vendor::remotealpaca::create_remotealpaca_covercalibrator(n, config);
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
inline ContractEntry contract_entry_gemini_covercalibrator() {
    return make_entry(
        "gemini_covercalibrator", "gemini", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::gemini::create_gemini_flatpanel(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
}
// Second and third backends behind the same (gemini, covercalibrator) catalog pair: the Flat Panel v2 and
// the Motorized Flat Panel V3 (Pro). The entry above is the Cover Lite (create_gemini_flatpanel).
inline ContractEntry contract_entry_gemini_covercalibrator_v2() {
    return make_entry(
        "gemini_covercalibrator_v2", "gemini", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::gemini::create_gemini_flatpanel_v2(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_gemini_covercalibrator_pro() {
    return make_entry(
        "gemini_covercalibrator_pro", "gemini", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::gemini::create_gemini_flatpanel_pro(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_gemini_focuser() {
    return with_clamping_focuser(
        make_entry(
            "gemini_focuser", "gemini", "focuser", DeviceType::Focuser,
            [](int n) -> std::unique_ptr<AlpacaDriver> {
                return vendor::gemini::create_gemini_focuser(n, "/dev/ttyUSB0");
            },
            kSrcAgents),
        "GeminiFocuserDriver::move() clamps a position outside 0..max to the range (ConformU requires clamping)");
}
inline ContractEntry contract_entry_gemini_switch() {
    return with_switch_caps(make_entry(
                                "gemini_switch", "gemini", "switch", DeviceType::Switch,
                                [](int n) -> std::unique_ptr<AlpacaDriver> {
                                    return vendor::gemini::create_gemini_pdh_switch(n, "/dev/null");
                                },
                                kSrcAgents),
                            DisconnectedRead::Static, DisconnectedRead::NotConnected, 0,
                            "GeminiPdhSwitchDriver and kSwitches: MaxSwitch is kPdhSwitchCount; "
                            "CanWrite and CanAsync ensure_connected(); id 0 (USB A) is writable");
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY
inline ContractEntry contract_entry_svbony_camera() {
    return make_entry(
        "svbony_camera", "svbony", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::svbony::create_svbony_camera(n, 0); }, kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_POWER
inline ContractEntry contract_entry_svbony_switch() {
    return with_static_switch_range(
        with_switch_caps(make_entry(
                             "svbony_switch", "svbony", "switch", DeviceType::Switch,
                             [](int n) -> std::unique_ptr<AlpacaDriver> {
                                 return vendor::svbony::create_svbony_sv241_switch(n, "/dev/null");
                             },
                             kSrcAgents),
                         DisconnectedRead::Static, DisconnectedRead::NotConnected, 0,
                         "Sv241SwitchDriver and kSwitches: MaxSwitch is kSwitchCount; CanWrite and CanAsync "
                         "connected_info(); id 0 (DC1) is writable"),
        1.0);
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
inline ContractEntry contract_entry_svbony_focuser() {
    return with_clamping_focuser(make_entry(
                                     "svbony_focuser", "svbony", "focuser", DeviceType::Focuser,
                                     [](int n) -> std::unique_ptr<AlpacaDriver> {
                                         return vendor::svbony::create_svbony_sv242_focuser(n, "/dev/null");
                                     },
                                     kSrcAgents),
                                 "svbony_sv242_focuser_driver.cpp move() clamps a position outside 0..MaxStep to the "
                                 "range (ConformU requires clamping, #2028)");
}
#endif

#ifdef ALPACACORE_ENABLE_GPHOTO
inline ContractEntry contract_entry_gphoto_camera() {
    return make_entry(
        "gphoto_camera", "gphoto", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::gphoto::create_gphoto_camera(n, 0); }, kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_ALTAIR
// Built on the real Altair SDK singleton, disconnected: like touptek_camera,
// construction enumerates but opens nothing.
inline ContractEntry contract_entry_altair_camera() {
    return make_entry(
        "altair_camera", "altair", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::altair::create_altair_camera(n, 0); }, kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
inline ContractEntry contract_entry_touptek_camera() {
    return make_entry(
        "touptek_camera", "touptek", "camera", DeviceType::Camera,
        [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::touptek::create_touptek_camera(n, 0); },
        kSrcAgents);
}
inline ContractEntry contract_entry_touptek_filterwheel() {
    return make_entry(
        "touptek_filterwheel", "touptek", "filterwheel", DeviceType::FilterWheel,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::touptek::create_touptek_filterwheel_by_index(n, 0);
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_touptek_focuser() {
    return with_set_zero_action(
        with_clamping_focuser(make_entry(
                                  "touptek_focuser", "touptek", "focuser", DeviceType::Focuser,
                                  [](int n) -> std::unique_ptr<AlpacaDriver> {
                                      return vendor::touptek::create_touptek_focuser_by_index(n, 0);
                                  },
                                  kSrcAgents),
                              "touptek_focuser_driver.cpp move() clamps a position outside 0..MaxStep to the range "
                              "(ConformU requires clamping, #2028)"));
}
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
// Second backend behind the same (touptek, switch) catalog pair; needs no libgpiod.
inline ContractEntry contract_entry_touptek_switch_thermal() {
    return with_switch_caps(
        make_entry(
            "touptek_switch_thermal", "touptek", "switch", DeviceType::Switch,
            [](int n) -> std::unique_ptr<AlpacaDriver> { return vendor::touptek::create_touptek_thermal_switch(n, 0); },
            kSrcAgents),
        DisconnectedRead::Static, DisconnectedRead::NotConnected, 0,
        "ToupTekThermalSwitchDriver: MaxSwitch is the probed count or the kMaxThermalElements upper "
        "bound; CanWrite and CanAsync ensure_connected()");
}
#endif

#if defined(ALPACACORE_ENABLE_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
inline ContractEntry contract_entry_touptek_switch() {
    return with_static_switch_range(
        with_switch_caps(make_entry(
                             "touptek_switch", "touptek", "switch", DeviceType::Switch,
                             [](int n) -> std::unique_ptr<AlpacaDriver> {
                                 return vendor::touptek::create_touptek_switch(
                                     n, vendor::touptek::default_stellavita_config());
                             },
                             kSrcAgents),
                         DisconnectedRead::Static, DisconnectedRead::Static, 0,
                         "util::PowerPortSwitchDriver<util::OwnedSoftPwmPorts<util::GpiodLineBackend>> and "
                         "default_stellavita_config(): static port table, "
                         "all four ports writable"),
        1.0);
}
#endif

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
inline ContractEntry contract_entry_wandererastro_covercalibrator() {
    return make_entry(
        "wandererastro_covercalibrator", "wandererastro", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::wandererastro::create_wandererastro_covercalibrator(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_wandererastro_filterwheel() {
    return make_entry(
        "wandererastro_filterwheel", "wandererastro", "filterwheel", DeviceType::FilterWheel,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::wandererastro::create_wandererastro_filterwheel(n, "/dev/null");
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_wandererastro_rotator() {
    return make_entry(
        "wandererastro_rotator", "wandererastro", "rotator", DeviceType::Rotator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::wandererastro::create_wandererastro_rotator(n, "/dev/null");
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_wandererastro_switch() {
    return with_switch_caps(make_entry(
                                "wandererastro_switch", "wandererastro", "switch", DeviceType::Switch,
                                [](int n) -> std::unique_ptr<AlpacaDriver> {
                                    return vendor::wandererastro::create_wandererastro_box_switch(n, "/dev/null");
                                },
                                kSrcAgents),
                            DisconnectedRead::Static, DisconnectedRead::NotConnected, 2,
                            "WandererBoxSwitchDriver and kSwitches: MaxSwitch is kBoxSwitchCount; CanWrite and "
                            "CanAsync ensure_connected(); ids 0-1 are read-only, id 2 (DC3-4) is writable");
}
#endif

#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
inline ContractEntry contract_entry_pegasusastro_rotator() {
    return make_entry(
        "pegasusastro_rotator", "pegasusastro", "rotator", DeviceType::Rotator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::pegasusastro::create_pegasusastro_rotator(n, "/dev/ttyACM0");
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_ALNITAK
inline ContractEntry contract_entry_alnitak_covercalibrator() {
    return make_entry(
        "alnitak_covercalibrator", "alnitak", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::alnitak::create_alnitak_covercalibrator(n, "/dev/ttyACM0");
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
inline ContractEntry contract_entry_deepskydad_covercalibrator() {
    return make_entry(
        "deepskydad_covercalibrator", "deepskydad", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::deepskydad::create_deepskydad_covercalibrator(n, "/dev/ttyACM0");
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
inline ContractEntry contract_entry_primalucelab_focuser() {
    return with_clamping_focuser(make_entry(
                                     "primalucelab_focuser", "primalucelab", "focuser", DeviceType::Focuser,
                                     [](int n) -> std::unique_ptr<AlpacaDriver> {
                                         return vendor::primalucelab::create_primalucelab_focuser(n, "/dev/ttyUSB0");
                                     },
                                     kSrcAgents),
                                 "primalucelab_focuser_driver.cpp move() clamps a position outside 0..MaxStep to "
                                 "the range (ConformU requires clamping, #2028)");
}
inline ContractEntry contract_entry_primalucelab_rotator() {
    return make_entry(
        "primalucelab_rotator", "primalucelab", "rotator", DeviceType::Rotator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::primalucelab::create_primalucelab_rotator(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
}
inline ContractEntry contract_entry_primalucelab_observingconditions() {
    auto entry = make_entry(
        "primalucelab_observingconditions", "primalucelab", "observingconditions", DeviceType::ObservingConditions,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::primalucelab::create_primalucelab_ecco(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
    entry.actions = {"eccoprobes"};
    return entry;
}

inline ContractEntry contract_entry_primalucelab_covercalibrator() {
    return make_entry(
        "primalucelab_covercalibrator", "primalucelab", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::primalucelab::create_primalucelab_alto(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
}

// Second backend behind the same (primalucelab, covercalibrator) catalog pair: the GIOTTO flat panel
// (primaluceCoverModel "giotto"). The entry above is the ALTO.
inline ContractEntry contract_entry_primalucelab_covercalibrator_giotto() {
    return make_entry(
        "primalucelab_covercalibrator_giotto", "primalucelab", "covercalibrator", DeviceType::CoverCalibrator,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            return vendor::primalucelab::create_primalucelab_giotto(n, "/dev/ttyUSB0");
        },
        kSrcAgents);
}
#endif

#ifdef ALPACACORE_ENABLE_ASTROASIS
inline ContractEntry contract_entry_astroasis_focuser() {
    return with_clamping_focuser(
        make_entry(
            "astroasis_focuser", "astroasis", "focuser", DeviceType::Focuser,
            [](int n) -> std::unique_ptr<AlpacaDriver> {
                return vendor::astroasis::create_astroasis_focuser(n, "/dev/hidraw0");
            },
            kSrcAgents),
        "AstroasisFocuserDriver::move() clamps a position outside 0..max to the range (ConformU requires "
        "clamping)");
}
#endif

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
// The Rainbow Astro RST/MC mount over a network endpoint the constructor never opens (#659): the discard port on
// loopback. One entry: create_rainbowastro_telescope_auto() folds into this factory's name (check_contract_sweep.py
// FACTORY_VARIANT_SUFFIXES), and the catalog never calls the _deferred factory. No Command* passthrough (base
// defaults) and no action listed while disconnected (both are listed only while connected), so `actions` stays empty.
inline ContractEntry contract_entry_rainbowastro_telescope() {
    return make_entry(
        "rainbowastro_telescope", "rainbowastro", "telescope", DeviceType::Telescope,
        [](int n) -> std::unique_ptr<AlpacaDriver> {
            vendor::rainbowastro::ConnectionInfo conn;
            conn.type = vendor::rainbowastro::ConnectionType::Network;
            conn.host = "127.0.0.1";
            conn.tcp_port = 9;
            return vendor::rainbowastro::create_rainbowastro_telescope(n, conn);
        },
        kSrcAgentsAxis);
}
#endif

}  // namespace alpacacore::test::contract

// ---------------------------------------------------------------------------
// The registry. Each CS_<GUARD>(X) list is one guard; the gate parses these.
// ---------------------------------------------------------------------------

#ifdef ALPACACORE_ENABLE_ZWO
// The formatter does not reach a fixed point on this continuation list.
// clang-format off
#define CS_ZWO(X) \
    X(zwo_camera) \
    X(zwo_telescope) \
    X(zwo_filterwheel) \
    X(zwo_focuser) \
    X(zwo_rotator) \
    X(zwo_switch) \
    X(zwo_switch_asiair) \
    X(zwo_switch_asiair_plus)
// clang-format on
#else
#define CS_ZWO(X)
#endif
#ifdef ALPACACORE_ENABLE_QHY
#define CS_QHY(X) X(qhy_camera) X(qhy_filterwheel) X(qhy_filterwheel_cfw3) X(qhy_focuser)
#else
#define CS_QHY(X)
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#define CS_IOPTRON(X) \
    X(ioptron_telescope) X(ioptron_focuser) X(ioptron_filterwheel) X(iguider_camera) X(ifr_focuser) X(ifr_rotator)
#else
#define CS_IOPTRON(X)
#endif
#if defined(ALPACACORE_ENABLE_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
#define CS_IOPTRON_POWERBOX(X) X(ioptron_switch)
#else
#define CS_IOPTRON_POWERBOX(X)
#endif
#ifdef ALPACACORE_ENABLE_JACKERY
#define CS_JACKERY(X) X(jackery_safetymonitor) X(jackery_switch)
#else
#define CS_JACKERY(X)
#endif
#ifdef ALPACACORE_ENABLE_CONDITIONS
#define CS_CONDITIONS(X) X(conditions_safetymonitor)
#else
#define CS_CONDITIONS(X)
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
#define CS_PLAYERONE(X) X(playerone_camera) X(playerone_filterwheel) X(playerone_switch) X(ioptron_camera)
#else
#define CS_PLAYERONE(X)
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
#define CS_SYNSCAN(X) X(synscan_telescope)
#else
#define CS_SYNSCAN(X)
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
#define CS_SKYWATCHER(X) X(skywatcher_telescope) X(skywatcher_switch)
#else
#define CS_SKYWATCHER(X)
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
#define CS_ONSTEP(X) X(onstep_telescope) X(onstep_focuser) X(onstep_rotator) X(onstep_switch)
#else
#define CS_ONSTEP(X)
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
#define CS_CELESTRON(X)    \
    X(celestron_telescope) \
    X(celestron_cgx_telescope) X(celestron_cgx_tcp_telescope) X(celestron_focuser) X(celestron_switch)
#else
#define CS_CELESTRON(X)
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
#define CS_BISQUE(X) X(bisque_telescope)
#else
#define CS_BISQUE(X)
#endif
#ifdef ALPACACORE_ENABLE_WEEWX
#define CS_WEEWX(X) X(weewx_observingconditions)
#else
#define CS_WEEWX(X)
#endif
#ifdef ALPACACORE_ENABLE_OPENMETEO
#define CS_OPENMETEO(X) X(openmeteo_observingconditions)
#else
#define CS_OPENMETEO(X)
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
#define CS_OPENWEATHER(X) X(openweather_observingconditions)
#else
#define CS_OPENWEATHER(X)
#endif
#ifdef ALPACACORE_ENABLE_ALLSKY
#define CS_ALLSKY(X) X(allsky_observingconditions)
#else
#define CS_ALLSKY(X)
#endif
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#define CS_REMOTEALPACA(X)              \
    X(remotealpaca_observingconditions) \
    X(remotealpaca_safetymonitor)       \
    X(remotealpaca_rotator)             \
    X(remotealpaca_filterwheel)         \
    X(remotealpaca_switch)              \
    X(remotealpaca_telescope)           \
    X(remotealpaca_focuser) X(remotealpaca_covercalibrator) X(remotealpaca_dome) X(remotealpaca_camera)
#else
#define CS_REMOTEALPACA(X)
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
// The formatter does not reach a fixed point on this continuation list.
// clang-format off
#define CS_GEMINI(X) \
    X(gemini_covercalibrator) \
    X(gemini_covercalibrator_v2) \
    X(gemini_covercalibrator_pro) \
    X(gemini_focuser) \
    X(gemini_switch)
// clang-format on
#else
#define CS_GEMINI(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY
#define CS_SVBONY(X) X(svbony_camera)
#else
#define CS_SVBONY(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_POWER
#define CS_SVBONY_POWER(X) X(svbony_switch)
#else
#define CS_SVBONY_POWER(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
#define CS_SVBONY_FOCUSER(X) X(svbony_focuser)
#else
#define CS_SVBONY_FOCUSER(X)
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
#define CS_GPHOTO(X) X(gphoto_camera)
#else
#define CS_GPHOTO(X)
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
#define CS_TOUPTEK(X) X(touptek_camera) X(touptek_filterwheel) X(touptek_focuser) X(touptek_switch_thermal)
#else
#define CS_TOUPTEK(X)
#endif
#ifdef ALPACACORE_ENABLE_ALTAIR
#define CS_ALTAIR(X) X(altair_camera)
#else
#define CS_ALTAIR(X)
#endif
#if defined(ALPACACORE_ENABLE_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
#define CS_TOUPTEK_STELLAVITA(X) X(touptek_switch)
#else
#define CS_TOUPTEK_STELLAVITA(X)
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
#define CS_WANDERERASTRO(X) \
    X(wandererastro_covercalibrator) X(wandererastro_filterwheel) X(wandererastro_rotator) X(wandererastro_switch)
#else
#define CS_WANDERERASTRO(X)
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
// The formatter does not reach a fixed point on this continuation list.
// clang-format off
#define CS_PRIMALUCELAB(X) \
    X(primalucelab_focuser) \
    X(primalucelab_rotator) \
    X(primalucelab_observingconditions) \
    X(primalucelab_covercalibrator) \
    X(primalucelab_covercalibrator_giotto)
// clang-format on
#else
#define CS_PRIMALUCELAB(X)
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
#define CS_ASTROASIS(X) X(astroasis_focuser)
#else
#define CS_ASTROASIS(X)
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
#define CS_PEGASUSASTRO(X) X(pegasusastro_rotator)
#else
#define CS_PEGASUSASTRO(X)
#endif
#ifdef ALPACACORE_ENABLE_ALNITAK
#define CS_ALNITAK(X) X(alnitak_covercalibrator)
#else
#define CS_ALNITAK(X)
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
#define CS_DEEPSKYDAD(X) X(deepskydad_covercalibrator)
#else
#define CS_DEEPSKYDAD(X)
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
#define CS_RAINBOWASTRO(X) X(rainbowastro_telescope)
#else
#define CS_RAINBOWASTRO(X)
#endif

// The formatter does not reach a fixed point on this continuation list.
// clang-format off
#define CONTRACT_SWEEP_ENTRIES(X) \
    CS_ZWO(X) \
    CS_QHY(X) \
    CS_IOPTRON(X) \
    CS_IOPTRON_POWERBOX(X) \
    CS_JACKERY(X) \
    CS_CONDITIONS(X) \
    CS_PLAYERONE(X) \
    CS_SYNSCAN(X) \
    CS_SKYWATCHER(X) \
    CS_ONSTEP(X) \
    CS_CELESTRON(X) \
    CS_BISQUE(X) \
    CS_WEEWX(X) \
    CS_OPENMETEO(X) \
    CS_OPENWEATHER(X) \
    CS_ALLSKY(X) \
    CS_REMOTEALPACA(X) \
    CS_GEMINI(X) \
    CS_SVBONY(X) \
    CS_SVBONY_POWER(X) \
    CS_SVBONY_FOCUSER(X) \
    CS_GPHOTO(X) \
    CS_TOUPTEK(X) \
    CS_TOUPTEK_STELLAVITA(X) \
    CS_ALTAIR(X) \
    CS_WANDERERASTRO(X) \
    CS_ASTROASIS(X) \
    CS_ALNITAK(X) \
    CS_DEEPSKYDAD(X) \
    CS_PEGASUSASTRO(X) \
    CS_PRIMALUCELAB(X) \
    CS_RAINBOWASTRO(X)
// clang-format on

namespace alpacacore::test::contract {

inline std::vector<ContractEntry> contract_entries() {
    std::vector<ContractEntry> entries;
#define CS_PUSH(id) entries.push_back(contract_entry_##id());
    CONTRACT_SWEEP_ENTRIES(CS_PUSH)
#undef CS_PUSH
    return entries;
}

// ---------------------------------------------------------------------------
// Fake-connectable roster (tier 2): the drivers that can connect to an
// in-process fake today. Pinned to AlpacaCore/tests/fake_*.h by
// scripts/check_docs_drift.py (check 13): a fake on disk that is neither here
// nor a helper fake fails, and a row whose fake no longer exists fails. The
// tier-2 cases over this roster are in test_contract_sweep.cpp: the array stays a
// literal three-field list because check 13 parses it, so each row's connect recipe
// and the registry entry it hosts live in CONTRACT_SWEEP_TIER2_HOSTS there, and the
// case "Contract sweep tier 2 - hosts match kFakeConnectableRoster" pins the two
// together. Every row hosts every applicable case and no case is registered where it would assert
// nothing: target flags on telescopes only, InvalidValue only on types with a static out-of-range probe
// (invalid_probe_reason_for() states why the others have none), ImageArray before any exposure on cameras
// only (issue #1167). A row whose fake cannot hold a connect
// open states why and the source in its connecting_unobservable reason there instead of skipping the
// Connecting check silently. A row whose fake covers
// less than its registry entry says so inline.
// ---------------------------------------------------------------------------

struct FakeRosterRow {
    const char* vendor;
    const char* device_type;
    const char* fake_header;
};

inline constexpr FakeRosterRow kFakeConnectableRoster[] = {
    {"skywatcher", "telescope", "fake_skywatcher_mount.h"},
    {"skywatcher", "telescope", "fake_skywatcher_serial_board.h"},  // hosted as skywatcher_telescope_serial
    {"skywatcher", "switch", "fake_skywatcher_synlink_sysfs.h"},
    {"zwo", "telescope", "fake_mount_server.h"},
    {"zwo", "camera", "fake_zwo_sdk.h"},
    {"zwo", "filterwheel", "fake_zwo_efw_sdk.h"},
    {"zwo", "focuser", "fake_zwo_eaf_sdk.h"},
    {"zwo", "rotator", "fake_zwo_caa_sdk.h"},
    {"zwo", "switch", "fake_zwo_sdk.h"},                // the dew heater of the fake camera: zwo_switch
    {"zwo", "switch", "fake_zwo_asiair_gpiod.h"},       // the ASIAIR Pro over the libgpiod stub: zwo_switch_asiair
    {"zwo", "switch", "fake_zwo_asiair_plus_ioctl.h"},  // the ASIAIR Plus RK3568: zwo_switch_asiair_plus
    {"celestron", "telescope", "fake_mount_server.h"},
    {"celestron", "telescope", "fake_celestron_cgx_mount.h"},        // direct USB backend
    {"celestron", "telescope", "fake_celestron_aux_tcp_adapter.h"},  // the CGX over the SkyPortal WiFi adapter
    {"celestron", "focuser", "fake_celestron_focuser.h"},
    {"celestron", "switch", "fake_celestron_dew_heater.h"},
    {"synscan", "telescope", "fake_mount_server.h"},
    {"bisque", "telescope", "fake_bisque_mount.h"},  // the TheSkyX scripting server
    {"onstep", "telescope", "fake_mount_server.h"},
    {"onstep", "focuser", "fake_mount_server.h"},  // the focuser on the controller's shared link (#2223)
    {"onstep", "rotator", "fake_mount_server.h"},  // the rotator on the controller's shared link (#2221)
    {"onstep", "switch", "fake_mount_server.h"},   // the auxiliary features on the controller's shared link (#2222)
    {"rainbowastro", "telescope", "fake_mount_server.h"},  // FakeRainbowAstroMount behind a FakeMountServer
    {"ioptron", "telescope", "fake_ioptron_mount.h"},
    {"ioptron", "focuser", "fake_ioptron_ieaf.h"},
    {"ioptron", "filterwheel", "fake_ioptron_ieaf.h"},  // the iEFW on the iEAF fake (model code 99)
    {"ifr", "focuser", "fake_ioptron_ifr.h"},
    {"ifr", "rotator", "fake_ioptron_ifr.h"},
    // The iMate PowerBox, compiled only with libgpiod.
    {"ioptron", "switch", "fake_ioptron_gpio.h"},
    {"iguider", "camera", "fake_iguider_v4l2.h"},
    {"jackery", "safetymonitor", "fake_jackery_ble.h"},  // FakeJackeryUnit over FakeJackeryBle
    {"jackery", "switch", "fake_jackery_ble.h"},         // the same unit, its gauges as a Switch
    {"astroasis", "focuser", "fake_astroasis_hid.h"},
    {"primalucelab", "focuser", "fake_primalucelab.h"},
    {"primalucelab", "rotator", "fake_primalucelab.h"},
    {"primalucelab", "observingconditions", "fake_primalucelab_ecco.h"},
    {"primalucelab", "covercalibrator", "fake_primalucelab_alto.h"},
    {"primalucelab", "covercalibrator", "fake_primalucelab_giotto.h"},  // primalucelab_covercalibrator_giotto
    {"remotealpaca", "observingconditions", "fake_http_client.h"},  // a scripted upstream (alpaca_upstream_script.h)
    {"remotealpaca", "safetymonitor", "fake_http_client.h"},        // the same, as a SafetyMonitor
    {"remotealpaca", "rotator", "fake_http_client.h"},              // the same, as a Rotator
    {"remotealpaca", "filterwheel", "fake_http_client.h"},          // the same, as a FilterWheel
    {"remotealpaca", "switch", "fake_http_client.h"},               // the same, as a Switch
    {"remotealpaca", "telescope", "fake_http_client.h"},            // the same, as a Telescope
    {"remotealpaca", "focuser", "fake_http_client.h"},              // the same, as a Focuser
    {"remotealpaca", "camera", "fake_http_client.h"},               // the same, as a Camera
    {"remotealpaca", "dome", "fake_http_client.h"},                 // the same, as a Dome
    {"remotealpaca", "covercalibrator", "fake_http_client.h"},      // the same, as a CoverCalibrator
    {"weewx", "observingconditions", "fake_http_client.h"},         // a scripted WeeWX JSON feed
    {"openmeteo", "observingconditions", "fake_http_client.h"},     // a scripted Open-Meteo reply
    {"openweather", "observingconditions", "fake_http_client.h"},   // a scripted OpenWeather reply
    {"allsky", "observingconditions", "fake_http_client.h"},        // a scripted camera server (HEAD, then the frame)
    {"alnitak", "covercalibrator", "fake_alnitak_flatpanel.h"},
    {"deepskydad", "covercalibrator", "fake_deepskydad_flatpanel.h"},
    {"pegasusastro", "rotator", "fake_pegasusastro_falcon.h"},
    {"gemini", "focuser", "fake_gemini_focuser.h"},
    {"gemini", "covercalibrator", "fake_gemini_flatpanel.h"},       // the Pro firmware: gemini_covercalibrator_pro
    {"gemini", "covercalibrator", "fake_gemini_flatpanel_rev2.h"},  // the same fake as Rev2: gemini_covercalibrator_v2
    {"gemini", "covercalibrator", "fake_gemini_flatpanel_lite.h"},  // the same fake as Lite: gemini_covercalibrator
    {"gemini", "switch", "fake_gemini_pdh.h"},
    {"qhy", "camera", "fake_qhy_sdk.h"},
    {"qhy", "filterwheel", "fake_qhy_cfw3.h"},  // CFW3 serial backend: qhy_filterwheel_cfw3
    {"qhy", "filterwheel", "fake_qhy_sdk.h"},   // the CFW on the camera handle: hosted as qhy_filterwheel_sdk
    {"qhy", "focuser", "fake_qhy_qfocuser.h"},
    {"playerone", "camera", "fake_playerone_sdk.h"},
    {"playerone", "filterwheel", "fake_playerone_pw_sdk.h"},
    {"ioptron", "camera", "fake_playerone_sdk.h"},    // the iCAM: the Player One driver behind the iOptron factory
    {"playerone", "switch", "fake_playerone_sdk.h"},  // the thermal switch over the camera SDK fake
    {"touptek", "camera", "fake_touptek_sdk.h"},
    {"touptek", "switch", "fake_touptek_sdk.h"},  // the thermal switch backend: touptek_switch_thermal
    {"touptek", "filterwheel", "fake_touptek_sdk.h"},
    {"touptek", "focuser", "fake_touptek_sdk.h"},
    // The StellaVita backend.
    {"touptek", "switch", "fake_touptek_powerbox_sdk.h"},
    {"altair", "camera", "fake_touptek_sdk.h"},  // the ToupTek camera driver behind the Altair factory
    {"svbony", "camera", "fake_svbony_sdk.h"},
    {"svbony", "switch", "fake_svbony_sv241.h"},
    {"svbony", "focuser", "fake_svbony_sv242.h"},
    {"gphoto", "camera", "fake_gphoto_sdk.h"},
    {"wandererastro", "covercalibrator", "fake_serial_streamer.h"},
    {"wandererastro", "filterwheel", "fake_serial_streamer.h"},
    {"wandererastro", "rotator", "fake_wandererastro_rotator.h"},
    {"wandererastro", "switch", "fake_serial_streamer.h"},
};

// ---------------------------------------------------------------------------
// Snapshot-adopter roster (decision 0010, rule 6): the drivers whose Adoption row in
// docs/adoption/0010-snapshot-served-state.md is `adopted`. Unlike the arrays above it is not under a vendor
// guard. scripts/check_contract_sweep.py (rule 6) fails when an `adopted` row has no entry here, when an entry
// is not `adopted`, or when an entry has no CONTRACT_SWEEP_SNAPSHOT_ADOPTERS hook in test_contract_sweep.cpp (and
// the reverse). `source` is the
// ADR row's Source column, verbatim; `vendor` is the router vendor string.
// ---------------------------------------------------------------------------

struct SnapshotAdopterRow {
    const char* id;
    const char* vendor;
    const char* source;
};

inline constexpr SnapshotAdopterRow kSnapshotAdopterRoster[] = {
    {"zwo_telescope", "zwo", "AlpacaCore/src/vendors/zwo/zwo_telescope_driver.cpp"},
    {"skywatcher_telescope", "skywatcher", "AlpacaCore/src/vendors/skywatcher/skywatcher_telescope_driver.cpp"},
    {"celestron_telescope", "celestron", "AlpacaCore/src/vendors/celestron/celestron_telescope_driver.cpp"},
    {"bisque_telescope", "bisque", "AlpacaCore/src/vendors/bisque/bisque_telescope_driver.cpp"},
    {"synscan_telescope", "synscan", "AlpacaCore/src/vendors/synscan/synscan_telescope_driver.cpp"},
    {"ioptron_telescope", "ioptron", "AlpacaCore/src/vendors/ioptron/ioptron_telescope_driver.cpp"},
    {"onstep_telescope", "onstep", "AlpacaCore/src/vendors/onstep/onstep_telescope_driver.cpp"},
    {"onstep_focuser", "onstep", "AlpacaCore/src/vendors/onstep/onstep_focuser_driver.cpp"},
    {"onstep_rotator", "onstep", "AlpacaCore/src/vendors/onstep/onstep_rotator_driver.cpp"},
    {"onstep_switch", "onstep", "AlpacaCore/src/vendors/onstep/onstep_switch_driver.cpp"},
    {"rainbowastro_telescope", "rainbowastro", "AlpacaCore/src/vendors/rainbowastro/rainbowastro_telescope_driver.cpp"},
    {"gemini_focuser", "gemini", "AlpacaCore/src/vendors/gemini/gemini_focuser_driver.cpp"},
    {"qhy_focuser", "qhy", "AlpacaCore/src/vendors/qhy/qhy_focuser_driver.cpp"},
    {"svbony_focuser", "svbony", "AlpacaCore/src/vendors/svbony/svbony_sv242_focuser_driver.cpp"},
    {"astroasis_focuser", "astroasis", "AlpacaCore/src/vendors/astroasis/astroasis_focuser_driver.cpp"},
    {"celestron_focuser", "celestron", "AlpacaCore/src/vendors/celestron/celestron_focuser_driver.cpp"},
    {"celestron_cgx_telescope", "celestron", "AlpacaCore/src/vendors/celestron/celestron_cgx_telescope_driver.cpp"},
    {"celestron_switch", "celestron", "AlpacaCore/src/vendors/celestron/celestron_dew_heater_switch_driver.cpp"},
    {"remotealpaca_observingconditions", "remotealpaca",
     "AlpacaCore/src/vendors/remotealpaca/remotealpaca_observingconditions_driver.cpp"},
    {"remotealpaca_safetymonitor", "remotealpaca",
     "AlpacaCore/src/vendors/remotealpaca/remotealpaca_safetymonitor_driver.cpp"},
    {"remotealpaca_rotator", "remotealpaca", "AlpacaCore/src/vendors/remotealpaca/remotealpaca_rotator_driver.cpp"},
    {"remotealpaca_filterwheel", "remotealpaca",
     "AlpacaCore/src/vendors/remotealpaca/remotealpaca_filterwheel_driver.cpp"},
    {"remotealpaca_switch", "remotealpaca", "AlpacaCore/src/vendors/remotealpaca/remotealpaca_switch_driver.cpp"},
    {"remotealpaca_telescope", "remotealpaca", "AlpacaCore/src/vendors/remotealpaca/remotealpaca_telescope_driver.cpp"},
    {"remotealpaca_focuser", "remotealpaca", "AlpacaCore/src/vendors/remotealpaca/remotealpaca_focuser_driver.cpp"},
    {"remotealpaca_camera", "remotealpaca", "AlpacaCore/src/vendors/remotealpaca/remotealpaca_camera_driver.cpp"},
    {"remotealpaca_dome", "remotealpaca", "AlpacaCore/src/vendors/remotealpaca/remotealpaca_dome_driver.cpp"},
    {"remotealpaca_covercalibrator", "remotealpaca",
     "AlpacaCore/src/vendors/remotealpaca/remotealpaca_covercalibrator_driver.cpp"},
    {"pegasusastro_rotator", "pegasusastro", "AlpacaCore/src/vendors/pegasusastro/pegasusastro_rotator_driver.cpp"},
    {"alnitak_covercalibrator", "alnitak", "AlpacaCore/src/vendors/alnitak/alnitak_covercalibrator_driver.cpp"},
    {"deepskydad_covercalibrator", "deepskydad",
     "AlpacaCore/src/vendors/deepskydad/deepskydad_covercalibrator_driver.cpp"},
    {"primalucelab_covercalibrator", "primalucelab",
     "AlpacaCore/src/vendors/primalucelab/primalucelab_alto_driver.cpp"},
    {"primalucelab_covercalibrator_giotto", "primalucelab",
     "AlpacaCore/src/vendors/primalucelab/primalucelab_giotto_driver.cpp"},
    {"jackery_safetymonitor", "jackery", "AlpacaCore/src/vendors/jackery/jackery_safetymonitor_driver.cpp"},
    {"jackery_switch", "jackery", "AlpacaCore/src/vendors/jackery/jackery_switch_driver.cpp"},
};

}  // namespace alpacacore::test::contract
